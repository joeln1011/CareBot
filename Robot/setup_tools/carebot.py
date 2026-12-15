#!/usr/bin/env python3
# CareBot delivery robot on a GoPiGo3 (Raspberry Pi).
#
# It waits in the dock under the dispenser. When the dispenser drops a dose
# into its cup and says "go" over WiFi, it:
#   1. backs out of the dock and turns round,
#   2. drives to wherever the PATIENT's UWB tag is right now (stops ~0.7 m away),
#   3. flashes its eyes and beeps until the patient presses TAKEN,
#   4. drives by UWB to the APPROACH spot 1 m in front of the dock,
#   5. turns to face the dock using the IMU compass and creeps in straight,
#      until the distance sensor says it is at the dock's back wall.
# The lidar (and the distance sensor) stop it before it drives into anything.
# If something goes wrong on the way OUT it stops and calls for help: the dose
# is still in the cup and a person should deal with it.
#
# Hardware: GoPiGo3 + Raspberry Pi, UWB robot tag on a USB port, RPLidar on a
# USB port, IMU on AD1, distance sensor on I2C, Grove button (TAKEN) on AD2.
# Settings: carebot_config.py.  Dock spots: dock_points.json (made by setup_dock.py).
# Run:  python3 carebot.py      (or as a service, see the README)
import atexit
import json
import math
import os
import struct
import subprocess
import threading
import time
import urllib.request
import wave

import easygopigo3

import carebot_config as cfg
import uwb_pi as uwb

HERE = os.path.dirname(os.path.abspath(__file__))
POINTS_FILE = os.path.join(HERE, "dock_points.json")
BEEP_FILE = "/tmp/carebot_beep.wav"


def log(*args):
    print(time.strftime("%H:%M:%S"), *args, flush=True)


def angle_diff(a, b):
    """a - b in degrees, between -180 and 180."""
    return (a - b + 180) % 360 - 180


def circ_mean(a, b):
    """Average of two angles in degrees (so 350 and 10 give 0, not 180)."""
    x = math.cos(math.radians(a)) + math.cos(math.radians(b))
    y = math.sin(math.radians(a)) + math.sin(math.radians(b))
    return math.degrees(math.atan2(y, x)) % 360


# ---------------------------------------------------------------- lidar
class Lidar:
    """Reads the RPLidar in the background and keeps the nearest thing in front."""
    def __init__(self, port):
        self.port = port
        self.front_mm = None
        self.t = 0
        self.running = True
        self.lidar = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        from rplidar import RPLidar
        while self.running:
            try:
                self.lidar = RPLidar(self.port)
                self.lidar.clean_input()
                for scan in self.lidar.iter_scans():
                    near = None
                    for _q, angle, mm in scan:
                        if mm < cfg.LIDAR_MIN_MM:
                            continue
                        if abs(angle_diff(angle, cfg.LIDAR_FRONT_DEG)) <= cfg.LIDAR_SIDE_DEG:
                            if near is None or mm < near:
                                near = mm
                    self.front_mm = near if near is not None else 99999
                    self.t = time.monotonic()
                    if not self.running:
                        break
            except Exception as e:                  # unplugged, bad start bytes ...
                log("Lidar problem:", e)
                time.sleep(2)
            finally:
                self.close()

    def front(self):
        """Nearest thing in front in mm, or None if the lidar has gone quiet."""
        if time.monotonic() - self.t > 1.0:
            return None
        return self.front_mm

    def close(self):
        if self.lidar:
            try:
                self.lidar.stop()
                self.lidar.stop_motor()
                self.lidar.disconnect()
            except Exception:
                pass
            self.lidar = None


# ---------------------------------------------------------------- the robot
class Robot:
    def __init__(self):
        self.gpg = easygopigo3.EasyGoPiGo3()
        self.gpg.set_speed(cfg.SPEED)
        try:
            self.dist = self.gpg.init_distance_sensor()
            self.dist.read_mm()
        except Exception as e:
            self.dist = None
            log("No distance sensor on I2C (%s)." % e)
        self.button = self.gpg.init_button_sensor(cfg.BUTTON_PORT) if cfg.BUTTON_PORT else None
        self.imu = None
        try:
            from di_sensors.easy_inertial_measurement_unit import EasyIMUSensor
            self.imu = EasyIMUSensor(port=cfg.IMU_PORT)
            time.sleep(0.5)
            self.compass()
        except Exception as e:
            self.imu = None
            log("No IMU (%s). Turning by wheel counts only; docking is less accurate." % e)

    # --- sensors ---
    def compass(self):
        """IMU heading in degrees, 0-360, getting bigger clockwise."""
        return self.imu.safe_read_euler()[0] % 360

    def front_mm(self):
        """Distance sensor straight ahead, mm (about 3000 = nothing there)."""
        try:
            return self.dist.read_mm() if self.dist else 3000
        except Exception:
            return 3000

    def pressed(self):
        if self.button is None:
            return False
        return bool(self.button.is_button_pressed())

    def held(self, seconds):
        """True if TAKEN stays pressed this long."""
        end = time.monotonic() + seconds
        while self.pressed():
            if time.monotonic() >= end:
                return True
            time.sleep(0.02)
        return False

    # --- eyes and sound ---
    def eyes(self, rgb):
        if rgb:
            self.gpg.set_eye_color(rgb)
            self.gpg.open_eyes()
        else:
            self.gpg.close_eyes()

    def beep(self):
        if cfg.SOUND:
            try:
                subprocess.Popen(["aplay", "-q", BEEP_FILE],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                pass

    # --- moving ---
    def stop(self):
        self.gpg.stop()

    def turn(self, deg_cw):
        """Turn on the spot. Positive = clockwise (right)."""
        if abs(deg_cw) < 3:
            return
        self.gpg.set_speed(cfg.SPEED)
        self.gpg.turn_degrees(deg_cw, blocking=True)
        time.sleep(0.2)

    def go(self, cm, speed, blocked=None):
        """Drive straight cm (negative = backwards). Stops early if blocked()
        says so. Returns how far it really went (cm)."""
        self.gpg.set_speed(speed)
        start = self.gpg.read_encoders_average()
        self.gpg.drive_cm(cm, blocking=False)
        limit = time.monotonic() + abs(cm) / (speed / 360.0 * 20.4) * 2 + 2   # 20.4 cm per wheel turn
        moved = 0
        while time.monotonic() < limit:
            moved = abs(self.gpg.read_encoders_average() - start)
            if moved >= abs(cm) - 0.5:
                break
            if blocked and cm > 0 and blocked():
                break
            time.sleep(0.02)
        self.stop()
        time.sleep(0.2)
        return moved


# ---------------------------------------------------------------- which way we face
class Heading:
    """Keeps track of which way the robot faces on the UWB map (degrees,
    anticlockwise from the x axis, like atan2).
    With the IMU: map heading = offset - compass. The offset is learned from
    the UWB (the direction we really went on each straight leg) and saved.
    Without the IMU: we just remember the last direction UWB measured and add our turns."""
    def __init__(self, robot, offset=None):
        self.r = robot
        self.offset = offset
        self.dr = None

    def now(self):
        if self.r.imu and self.offset is not None:
            return (self.offset - self.r.compass()) % 360
        return self.dr

    def leg_start(self):
        self.c0 = self.r.compass() if self.r.imu else None

    def learn(self, map_dir):
        """We just drove straight and UWB says we went this way."""
        if self.r.imu:
            c = circ_mean(self.c0, self.r.compass())
            sample = (map_dir + c) % 360
            if self.offset is None:
                self.offset = sample
            else:   # move 30% of the way towards the new sample
                self.offset = (self.offset + 0.3 * angle_diff(sample, self.offset)) % 360
        else:
            self.dr = map_dir

    def turn_to(self, want):
        """Turn to face `want` on the map. False if we don't know where we face."""
        h = self.now()
        if h is None:
            return False
        self.r.turn(angle_diff(h, want))          # map angles go anticlockwise, turns go clockwise
        if self.r.imu:
            err = angle_diff(self.now(), want)
            if abs(err) > 6:                       # wheels slipped: one small correction
                self.r.turn(err)
        else:
            self.dr = want
        return True

    def turned(self, deg_cw):
        """Tell us about a turn made some other way (only matters without the IMU)."""
        if self.dr is not None:
            self.dr = (self.dr - deg_cw) % 360


# ---------------------------------------------------------------- talking to the dispenser
def ask_dock(state, extra=""):
    url = "http://%s/api/robot?state=%s%s" % (cfg.DOCK_IP, state, extra)
    try:
        with urllib.request.urlopen(url, timeout=2) as f:
            return json.loads(f.read().decode())
    except Exception as e:
        log("Dispenser not reachable:", e)
        return None


def tell_dock(state, extra=""):
    for _ in range(3):
        if ask_dock(state, extra) is not None:
            return
        time.sleep(0.3)


# ---------------------------------------------------------------- CareBot
class CareBot:
    def __init__(self):
        self.r = Robot()
        self.points = None
        try:
            with open(POINTS_FILE) as f:
                self.points = json.load(f)
        except (OSError, ValueError):
            log("No dock_points.json yet - run setup_dock.py first.")
        self.tag = uwb.RobotTag(cfg.ANCHORS, cfg.TAG_Z, cfg.RANGE_OFFSET, cfg.UWB_PORT)
        log("UWB robot tag on", self.tag.port)
        self.patient = uwb.PatientTag(cfg.ANCHORS, cfg.PATIENT_TAG_Z, cfg.RANGE_OFFSET, cfg.UDP_PORT)
        self.lidar = None
        if cfg.USE_LIDAR:
            port = cfg.LIDAR_PORT
            if not port:
                others = [p for p in uwb.usb_ports() if p != self.tag.port]
                port = others[0] if others else None
            if port:
                log("Lidar on", port)
                self.lidar = Lidar(port)
            else:
                log("Lidar not found - only the distance sensor will stop me.")
        self.heading = Heading(self.r, self.points.get("offset") if self.points else None)

    # --- small helpers ---
    def obstacle_mm(self):
        """Nearest thing in front from the lidar and the distance sensor, mm."""
        d = self.r.front_mm()
        if self.lidar:
            f = self.lidar.front()
            if f is not None:
                d = min(d, f)
        return d

    def blocked(self):
        return self.obstacle_mm() < cfg.OBSTACLE_MM

    def where(self):
        p = self.tag.measure(0.6)
        if p is None:
            p = self.tag.measure(1.5)
        return p

    def docked(self):
        """In the dock = the distance sensor sees the dock's back wall close up
        (and, if UWB works, we are near the saved HOME spot)."""
        if self.r.front_mm() >= cfg.DOCKED_MM:
            return False
        if self.points:
            p = self.tag.position()
            if p and uwb.dist(p, self.points["HOME"]) > 0.8:
                return False
        return True

    def save_offset(self):
        if self.points and self.heading.offset is not None:
            self.points["offset"] = round(self.heading.offset, 1)
            try:
                with open(POINTS_FILE, "w") as f:
                    json.dump(self.points, f)
            except OSError:
                pass

    # --- driving by UWB ---
    def drive_to(self, target_fn, arrive_m, name, near_ok_m=0):
        """Drive in straight legs: drive LEG_CM, stop, measure, turn to the target ...
        target_fn() is asked again every leg, so the target may move.
        Returns "arrived", "lost", "stuck", "blocked" or "timeout"."""
        p = self.where()
        if p is None:
            log("UWB: no position for the robot (are both anchors on?)")
            return "lost"
        stuck = bumps = 0
        start = time.monotonic()
        while time.monotonic() - start < cfg.MAX_DRIVE_S:
            target = target_fn()
            if target is None:
                log("UWB: can't see the", name)
                return "lost"
            far = uwb.dist(p, target)
            log("UWB: robot x %.2f y %.2f, %s %.2f m away" % (p[0], p[1], name, far))
            if far < arrive_m:
                return "arrived"
            want = math.degrees(math.atan2(target[1] - p[1], target[0] - p[0]))
            self.heading.turn_to(want)               # first time without the IMU: just go straight
            speed = cfg.SLOW if far < cfg.SLOW_NEAR_M else cfg.SPEED
            leg = min(cfg.LEG_CM, max(10, (far - arrive_m) * 100 + 5))
            if self.blocked():
                moved = 0
            else:
                self.heading.leg_start()
                moved = self.r.go(leg, speed, self.blocked)
            hit = moved < leg - 1                     # stopped early: something in front
            if hit:
                if far < near_ok_m:
                    log("Something just in front and the %s is close: here." % name)
                    return "arrived"
                bumps += 1
                if bumps > 6:
                    log("Keep finding things in the way, giving up")
                    return "blocked"
                log("Something in the way, going round it")
                self.r.go(-10, cfg.SLOW)
                self.r.turn(-90)
                self.heading.turned(-90)
                self.r.go(cfg.LEG_CM, cfg.SPEED, self.blocked)
            q = self.where()
            if q is None:
                log("UWB: lost the robot's position")
                return "lost"
            if not hit and uwb.dist(p, q) >= cfg.MIN_MOVE_M:
                self.heading.learn(math.degrees(math.atan2(q[1] - p[1], q[0] - p[0])))
                stuck = 0
            elif not hit:
                stuck += 1
                if stuck >= 4:
                    log("Not moving, giving up")
                    return "stuck"
            p = q
        log("Took too long")
        return "timeout"

    def go_home(self):
        """UWB to the approach spot, face the dock, creep in. True if docked."""
        if not self.points:
            return False
        log("Going home")
        res = self.drive_to(lambda: self.points["APPROACH"], cfg.ARRIVE_M, "approach spot")
        if res != "arrived":
            return False
        self.save_offset()
        # face the dock
        if self.r.imu:
            target = self.points["dock_compass"]
            for _ in range(3):
                err = angle_diff(target, self.r.compass())   # clockwise turn needed
                if abs(err) < 3:
                    break
                self.r.turn(err)
        else:
            p = self.where()
            if p is None:
                return False
            h = self.points["HOME"]
            self.heading.turn_to(math.degrees(math.atan2(h[1] - p[1], h[0] - p[0])))
        # creep in, straight, until the distance sensor sees the back wall close up
        log("Creeping into the dock")
        gone = 0
        while gone < cfg.DOCK_MAX_CM:
            if self.r.front_mm() <= cfg.DOCK_STOP_MM:
                break
            if self.r.imu:
                err = angle_diff(self.points["dock_compass"], self.r.compass())
                if abs(err) > 3:
                    self.r.turn(err)
            gone += self.r.go(5, cfg.SLOW, lambda: self.r.front_mm() <= cfg.DOCK_STOP_MM)
        time.sleep(0.3)
        ok = self.r.front_mm() < cfg.DOCKED_MM
        log("Docked" if ok else "Could not get into the dock")
        return ok

    # --- the trip ---
    def wait_for_patient(self):
        end = time.monotonic() + cfg.TAKE_WAIT_S
        n = 0
        while time.monotonic() < end:
            if self.r.pressed():
                self.r.eyes((0, 255, 0))
                while self.r.pressed():
                    time.sleep(0.02)
                return True
            self.r.eyes((255, 160, 0) if n % 2 else None)
            if n % 4 == 0:
                self.r.beep()
            n += 1
            time.sleep(0.5)
        return False

    def help_needed(self, why):
        self.r.stop()
        log("HELP:", why)
        tell_dock("lost", "&why=" + why)
        n = 0
        # flash red until someone puts us back in the dock (docked for 2 s)
        since = None
        while True:
            self.r.eyes((255, 0, 0) if n % 2 else None)
            if n % 10 == 0:
                self.r.beep()
            n += 1
            time.sleep(0.5)
            if self.docked():
                since = since or time.monotonic()
                if time.monotonic() - since > 2:
                    break
            else:
                since = None
        log("Back in the dock")

    def trip(self, patient_no):
        log("Taking the dose to the patient")
        tell_dock("delivering", "&to=%d" % patient_no)
        self.r.eyes((0, 0, 255))
        if not self.points:
            return self.help_needed("no_dock_points")
        if self.patient.where() is None:
            return self.help_needed("patient_tag_not_heard")
        # 1. back out and turn round
        self.r.go(-cfg.BACK_OUT_CM, cfg.SLOW)
        self.r.turn(180)
        self.heading.turned(180)
        # 2. to the patient
        res = self.drive_to(self.patient.where, cfg.PATIENT_STOP_M, "patient", cfg.PATIENT_NEAR_M)
        if res != "arrived":
            return self.help_needed("uwb_%s_going_out" % res)
        # 3. wait for TAKEN
        taken = self.wait_for_patient()
        log("Taken" if taken else "Not taken, going home anyway")
        tell_dock("returning", "&taken=%d" % taken)
        self.r.eyes((0, 0, 255))
        self.r.go(-15, cfg.SLOW)              # a little room before turning
        # 4. home
        if self.go_home():
            self.r.eyes((0, 255, 0))
        else:
            self.help_needed("could_not_get_home")

    # --- main loop ---
    def run(self):
        log("CareBot (GoPiGo3) starting. Battery %.1f V" % self.r.gpg.volt())
        if not self.docked():
            log("Not in the dock. Put me in it, or hold TAKEN for 2 s to drive home by UWB.")
            while not self.docked():
                if self.r.pressed() and self.r.held(2):
                    time.sleep(1)
                    if not self.go_home():
                        log("Homing test failed, see the messages above")
                self.r.eyes((255, 160, 0))
                time.sleep(0.3)
        self.r.eyes((0, 255, 0))
        self.r.beep()
        p = self.tag.measure(1)
        log("In the dock. UWB:", "x %.2f y %.2f" % p if p else "no position")
        pp = self.patient.measure(1.5)
        log("Patient tag:", "x %.2f y %.2f" % pp if pp else "not heard")
        log("Ready. Hold TAKEN for 2 s to test-drive to the patient.")
        last_poll = 0
        while True:
            if self.r.pressed() and self.r.held(2):
                while self.r.pressed():
                    time.sleep(0.02)
                self.trip(1)
                last_poll = 0
            if time.monotonic() - last_poll >= 1:
                last_poll = time.monotonic()
                answer = ask_dock("docked" if self.docked() else "undocked")
                go = answer.get("go", 0) if answer else 0
                if go:
                    self.trip(go)
                    last_poll = 0
            time.sleep(0.05)


def make_beep():
    """Write a short beep sound file for aplay."""
    rate = 16000
    with wave.open(BEEP_FILE, "w") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        frames = b"".join(struct.pack("<h", int(12000 * math.sin(2 * math.pi * 1500 * i / rate)))
                          for i in range(rate // 5))
        w.writeframes(frames)


if __name__ == "__main__":
    make_beep()
    bot = CareBot()

    def shutdown():
        bot.r.stop()
        bot.r.eyes(None)
        if bot.lidar:
            bot.lidar.running = False
            bot.lidar.close()
    atexit.register(shutdown)
    try:
        bot.run()
    except KeyboardInterrupt:
        pass
