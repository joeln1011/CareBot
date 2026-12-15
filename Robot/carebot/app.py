#!/usr/bin/env python3
"""CareBot navigation: sensors -> planner -> motors, with a live dashboard.

    python3 app.py        # dashboard at http://<robot-ip>:8000

Motors stay off until "Motors" is switched on in the dashboard AND Start is
pressed.  Lifting the robot (tilt) stops it, as does the Stop button."""

import csv
import math
import os
import signal
import subprocess
import sys
import threading
import time
import traceback
from collections import deque

import cv2
from flask import Flask, Response, jsonify, request, send_from_directory

BASE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BASE)

import annotate                                         # noqa: E402
import config as C                                      # noqa: E402
from drive import Drive, Pose, traction_fault           # noqa: E402
from planner import Inputs, Planner, Target, WHEEL_CIRC_MM, wheel_dps, wrap180  # noqa: E402
from sensors import DistanceReader, ImuReader, LidarReader, now, open_camera  # noqa: E402
import lidar as L                                       # noqa: E402
from dialog import Talk                                 # noqa: E402
from voice import Voice                                 # noqa: E402
import uwb                                              # noqa: E402
import dispenser                                        # noqa: E402
import markers                                          # noqa: E402
import scene                                            # noqa: E402

LOG_FIELDS = ["t", "state", "phase", "tof_mm", "x", "y", "yaw", "yaw_src", "v", "w", "left_dps", "right_dps",
              "target_bearing", "target_conf", "target_dist", "goal_rel", "goal_dist", "tilt", "lin_acc",
              "battery", "reason", "lidar_front", "goal_src", "sensor_covered"]


class App(object):
    def __init__(self):
        import easygopigo3
        self.t0 = now()
        self.errors = {}
        self.gpg = easygopigo3.EasyGoPiGo3(use_mutex=True)
        self.drive = Drive(self.gpg, C.MAX_WHEEL_DPS, C.WATCHDOG_S)
        self.cam = open_camera(C)
        if C.CAMERA_FOV:                    # the lens fitted now, measured (tools/camera_fov.py)
            C.CAMERA_HFOV, C.CAMERA_VFOV = C.CAMERA_FOV
        elif self.cam.fov:                  # known camera model with its standard lens
            C.CAMERA_HFOV, C.CAMERA_VFOV = self.cam.fov
        self.cam.start()
        self.tof = self._start("distance", lambda: DistanceReader(self.gpg, C.DISTANCE_PORT, C.TOF_MAX_MM))
        self.imu = self._start("imu", lambda: ImuReader(C.IMU_PORT, C.BUMP_MS2))
        self.det = self._start("detector", self._make_detector)
        self.pose = Pose()
        # 360-degree lidar (optional): the robot runs without it on the distance sensor alone
        self.lidar_mount_file = os.path.join(BASE, "lidar_mount.json")
        self.lidar = self._start("lidar", lambda: LidarReader(
            C, L.load_mount(C, self.lidar_mount_file), self.pose.at)) if C.LIDAR_ENABLED else None
        self.calib = None                   # lidar.MountCalibrator while the mount is being measured
        self.calib_note, self._calib_n, self._calib_busy = "", -1, False
        self._still_since = now()
        self._lidar_view = (-1, [])
        self.aim = L.SensorAim(C.SENSOR_AHEAD_MM)   # does the distance sensor still look straight ahead?
        self._aim_n = -1
        self.planner = Planner(C)
        self.running = False
        self.motors_enabled = False
        self.manual = None                  # (v, w, until) from the dashboard drive pad
        self.visual = []                    # labelled obstacles (lo, hi, label, t), kept 3 s
        self._last_vis_n = -1
        self.objects, self._objects_t = [], -1e9   # what the camera recognised, placed in the room (3-D map)
        self.poll_t = -1e9                  # last time a dashboard asked for the state
        self.snap = {"planner": {"state": "IDLE"}}
        self.battery, self._bat_t = 0.0, -1e9
        self.temp_c = 0.0
        self.undervolt = False
        self.loop_hz = 0.0
        self.jpeg, self.jpeg_n, self.viewer_t = None, 0, -1e9
        # the patient's Galaxy Watch (CareBot watch app on the robot's Wi-Fi)
        self.watch = {"t": -1e9, "rssi": None, "hist": deque(maxlen=90), "calls": deque(maxlen=8)}
        self.mission = {"n": 0, "source": None, "t": -1e9}   # every call/Start = new mission
        self._log_f = self._log_w = None
        self._log_n = 0
        self._last_enc, self._enc_change_t = None, 0.0
        self._cmd_since = None
        self._trac, self._trac_bad_t = deque(), None   # (t, enc L, enc R, IMU yaw) of the last 1.5 s
        self.voice = self._start("voice", lambda: Voice(BASE, C.VOICE_DEVICE, C.VOICE_VOLUME_PCT, C.VOICE_ENABLED))
        self.talk = Talk(C, self.voice)     # what the robot says and how it answers the patient
        self.uwb = None                     # patient's UWB tag: position from 3 room anchors
        self.uwb_file = os.path.join(BASE, "uwb_anchors.json")
        self.uwb_home, self.uwb_source = tuple(C.UWB_HOME), "none"
        self.uwb_robot_placed = True        # False: the anchors are known only among themselves, not from the robot
        self.survey = None                 # uwb.Survey while the anchors are being found
        self.survey_last, self._survey_seen = None, None
        self.person_finder = None           # lidar.StandingPerson: where the patient stands, during the survey
        if C.UWB_ENABLED:
            self.uwb = uwb.Tracker({}, C.UWB_TAG_Z)
            self._uwb_anchors()
            self._start("uwb", lambda: uwb.Receiver(self.uwb, C.UWB_PORT, now))
        # the pill dispenser on the Wi-Fi: "docked" / "delivering" / ... and its "go" (a dose is in the cup)
        self.taken = False
        self.dispenser = None
        if getattr(C, "DISPENSER_IP", ""):
            self.dispenser = dispenser.Link(
                C.DISPENSER_IP,
                lambda: (self.running, self.planner.state, bool(self.planner.returning),
                         math.hypot(self.pose.x, self.pose.y), self.taken),
                lambda: self.new_mission("dispenser"),
                getattr(C, "DISPENSER_HOME_MM", 250))
            self.dispenser.start()
        threading.Thread(target=self._control_loop, daemon=True).start()
        threading.Thread(target=self._annotate_loop, daemon=True).start()
        self.marker = None                      # the dispenser's printed marker, last sighting
        if markers.available():
            threading.Thread(target=self._marker_loop, daemon=True).start()

    def _uwb_anchors(self):
        """Where the anchors are: from the last walk-around survey (already in the
        robot's own map, start mark = 0, 0), else as measured by tape in config.py."""
        saved = uwb.load_anchors(self.uwb_file)
        if saved:
            self.uwb.set_anchors(saved["anchors"], saved["tag_z"], saved.get("bias"))
            self.uwb_home, self.uwb_source = saved["home"], saved.get("source") or "survey"
            self.uwb_robot_placed = bool(saved.get("robot_placed", True))
        else:
            self.uwb.set_anchors(C.UWB_ANCHORS, C.UWB_TAG_Z, getattr(C, "UWB_BIAS", None))
            self.uwb_home, self.uwb_source = tuple(C.UWB_HOME), "tape" if C.UWB_ANCHORS else "none"
            self.uwb_robot_placed = True

    def _uwb_fix(self, t):
        """The tag's position in the robot's own map: (x, y, time), or None."""
        u = self.uwb
        if u is None or self.survey is not None or u.xy is None or t - u.t > C.UWB_FRESH_S:
            return None
        if not self.uwb_robot_placed:                    # a place among the anchors is no direction to drive in
            return None
        x, y = uwb.room_to_robot(self.uwb_home, u.xy[0], u.xy[1])
        return (x, y, u.t)

    def _survey_step(self, t):
        """While the anchors are being found: the robot stands still, so whatever the
        lidar finds newly standing in the room is the patient.  Each revolution that
        shows them standing still goes to the survey, with the tag's distances at
        that moment.  (The camera is not used: its direction is too rough to pick the
        right lidar return off to the side.)"""
        s = self.survey
        if s is None:
            return
        if self.running:
            self.survey, self.survey_last = None, dict(s.status(), active=False, note="cancelled: a run was started")
            return
        scan = self.lidar.scan if (self.lidar and self.lidar.ok and self.lidar.mount.known) else None
        if scan is None:
            s.note = "the lidar is not running - it is what finds you"
            return
        if scan.n == self._survey_seen:
            return                                        # no new revolution yet
        self._survey_seen = scan.n
        if t - self._still_since < 1.0:                   # the robot itself must stand still
            self.person_finder.reset()
            return
        xy = self.person_finder.update(scan)
        if xy is None:
            if s.status()["holding"] == 0 and "measured" not in s.note:
                s.note = self.person_finder.note
            return
        # the lidar measures the front of the legs; the tag is on the body a little behind that
        dx, dy = xy[0] - self.pose.x, xy[1] - self.pose.y
        k = 1.0 + C.UWB_TAG_BEHIND_MM / (math.hypot(dx, dy) or 1.0)
        what = s.sighting(t, (self.pose.x + dx * k, self.pose.y + dy * k), self.uwb.raw(t))
        if what == "spot":
            self.talk.say(t, "survey_spot")
        elif what == "done":
            # the survey's answer is in the robot's own map: the start mark is (0, 0), facing 0 deg
            self.uwb.set_anchors(s.result["anchors"], s.result["tag_z"], s.result.get("bias"))
            self.uwb_home, self.uwb_source, self.uwb_robot_placed = (0.0, 0.0, 0.0), "survey", True
            try:
                uwb.save_anchors(self.uwb_file, s.result, self.uwb_home)
                self.errors.pop("uwb_save", None)
            except (IOError, OSError) as e:
                self.errors["uwb_save"] = "could not save the anchors: %s" % e
            self.talk.say(t, "survey_done")
        elif what == "failed":
            self.talk.say(t, "survey_failed")
        if s.done:
            self.survey, self.survey_last = None, dict(s.status(), result=s.result)

    def _uwb_snapshot(self, t, inp):
        """For the dashboard: the tag's distances and position - always, also while the
        camera has the patient - and how far the two disagree."""
        if self.uwb is None:
            return {"enabled": False}
        u, p = self.uwb, self.planner
        s = dict(u.snapshot(t), enabled=True, home=list(self.uwb_home), source=self.uwb_source,
                 survey=self.survey.status() if self.survey else self.survey_last)
        f = self.person_finder
        if self.survey is not None and f is not None and s["survey"]:
            # what the lidar makes of the room right now: [x, y, seconds it has stood there]
            s["survey"]["moved"] = [[int(v[0]), int(v[1]), round(v[3] - v[2], 1)] for v in f.things]
        s["robot_placed"] = self.uwb_robot_placed
        if not self.uwb_robot_placed:
            # the anchors are known only among themselves: the tag's place is shown from
            # the first anchor (x towards the second); nothing is drawn in the robot's map
            if u.xy is not None and t - u.t <= C.UWB_FRESH_S:
                s["room_xy"] = [int(u.xy[0]), int(u.xy[1])]
            s["anchors_map"] = {}
            return s
        if u.xy is not None and t - u.t <= C.UWB_FRESH_S:
            x, y = uwb.room_to_robot(self.uwb_home, u.xy[0], u.xy[1])
            h = math.radians(inp.yaw)
            dx, dy = x - inp.x, y - inp.y
            s["map_xy"] = [int(x), int(y)]                # in the robot's map: from the start mark
            s["rel"] = [int(dx * math.cos(h) + dy * math.sin(h)), int(-dx * math.sin(h) + dy * math.cos(h))]
            if p.person_xy is not None and p.goal_src in ("lidar", "sensor", "camera") and t - p.goal_t <= 2.0:
                s["camera_xy"] = [int(p.person_xy[0]), int(p.person_xy[1])]
                s["camera_src"] = p.goal_src
                s["camera_diff"] = int(math.hypot(p.person_xy[0] - x, p.person_xy[1] - y))
        # the anchors, in the robot's map (for the drawing)
        s["anchors_map"] = {k: [int(v) for v in uwb.room_to_robot(self.uwb_home, a[0], a[1])]
                            for k, a in u.anchors.items()}
        return s

    def uwb_packet(self, data):
        """Distances posted over HTTP instead of UDP (testing)."""
        ranges = uwb.parse(data)
        if self.uwb is None or not ranges:
            return {"ok": False, "error": "UWB is off (UWB_ENABLED in config.py)" if self.uwb is None else "bad packet"}
        self.uwb.update(now(), ranges)
        return {"ok": True, "xy": self.uwb.snapshot(now())["xy"]}

    def _make_detector(self):
        from perception import Detector
        det = Detector(self.cam, C, BASE)
        det.enabled = os.environ.get("DETECTOR", "on") != "off"   # toggle later from the dashboard
        if not det.backend_name.startswith("tflite"):  # slow detector: give sightings more time
            C.TARGET_FRESH_S, C.SEARCH_LOOK_MAX_S = 5.0, 7.0
        return det

    def _start(self, name, factory, tries=3):
        """Start one sensor thread.  A sensor that does not answer at once (the IMU's
        bus sometimes times out while everything else is starting) gets two more goes."""
        for k in range(tries):
            try:
                th = factory()
                th.start()
                self.errors.pop(name, None)
                return th
            except Exception as e:
                self.errors[name] = "%s: %s" % (type(e).__name__, e)
                if k + 1 < tries:
                    time.sleep(1.0)
        return None

    # ------------------------------------------------------------------ control
    def _control_loop(self):
        period = 1.0 / C.CONTROL_HZ
        n, tc = 0, now()
        while True:
            start = now()
            try:
                self._step(start)
                self.errors.pop("control", None)
            except Exception:
                self.drive.stop()
                self.errors["control"] = traceback.format_exc(limit=4)[-600:]
            n += 1
            t = now()
            if t - tc >= 1.0:
                self.loop_hz, n, tc = n / (t - tc), 0, t
            time.sleep(max(0.0, period - (now() - start)))

    def _imu_ok(self):
        return bool(self.imu and self.imu.ready and self.imu.ok)

    def _step(self, t):
        enc = self.drive.encoders()
        if enc != self._last_enc:
            self._last_enc, self._enc_change_t = enc, t
        if self.imu:                        # lets the IMU re-learn its gyro offset while still
            self.imu.stationary = (self.drive.left == 0 and self.drive.right == 0
                                   and t - self._enc_change_t > 0.5)
            self.imu.relevel = not self.running       # idle: a wrong 'level' reference may be re-measured
        imu_ok = self._imu_ok()
        self.pose.update(t, enc, self.imu.yaw if imu_ok else 0.0, imu_ok)
        if t - self._bat_t > 1.0:
            self.battery, self._bat_t = self.drive.battery(), t
            try:
                with open("/sys/class/thermal/thermal_zone0/temp") as f:
                    self.temp_c = int(f.read()) / 1000.0
            except Exception:
                pass
            try:                            # bit 0 = Pi supply below 4.63 V right now
                out = subprocess.check_output(["vcgencmd", "get_throttled"], timeout=2).decode()
                self.undervolt = bool(int(out.strip().split("=")[1], 16) & 0x1)
            except Exception:
                self.undervolt = False
        self._check_wheels(t)
        self._check_traction(t, enc, imu_ok)
        if self.det:                        # detection rate: driving / idle, slower when hot
            watched = t - self.poll_t < 3.0 and self.temp_c < C.HOT_C - 6.0   # only while the Pi is cool
            # (finding the anchors is done by the lidar alone: no extra pictures, no extra heat)
            fps = C.DETECTOR_FPS_ACTIVE if self.running else C.DETECTOR_FPS_WATCHED if watched else C.DETECTOR_FPS_IDLE
            self.det.max_fps = min(fps, 1.0) if self.temp_c >= C.HOT_C else fps

        res = self.det.result if self.det else None
        target = None
        if res is not None:
            yaw_c = self.pose.yaw_at(res.frame_t)
            d = res.target
            if d is not None:
                target = Target(res.frame_t, d.bearing, wrap180(yaw_c + d.bearing), d.conf, d.dist_mm, d.truncated)
            if res.frame_n != self._last_vis_n:
                self._last_vis_n = res.frame_n
                for o in res.dets:
                    if o.role == "obstacle":
                        self.visual.append((wrap180(yaw_c + o.bearing_r), wrap180(yaw_c + o.bearing_l), o.label, t))
                try:                        # for the map: direction from the camera, distance from the lidar
                    seen = self.lidar.scan if (self.lidar and self.lidar.ok and self.lidar.mount.known) else None
                    self.objects = scene.camera_objects(res.dets, res.size, self.pose.at(res.frame_t), seen, C)
                    self._objects_t = t
                    self.errors.pop("scene", None)
                except Exception:
                    self.objects = []
                    self.errors["scene"] = traceback.format_exc(limit=3)[-400:]
        self.visual = [v for v in self.visual if t - v[3] < 3.0]
        if t - self._objects_t > 5.0:
            self.objects = []

        tof_mm = self.tof.mm if self.tof else None
        tof_age = self.tof.age() if self.tof else 1e9
        scan = self.lidar.scan if (self.lidar and self.lidar.ok) else None
        self._calibrate(t, scan, tof_mm, tof_age)
        self._watch_aim(t, scan, tof_mm, tof_age)
        # the lidar steers only once its direction on the robot is known
        steer = scan is not None and C.LIDAR_NAV and self.lidar.mount.known
        inp = Inputs(t=t, running=self.running, tof_mm=tof_mm, tof_age=tof_age,
                     lidar=scan if steer else None, lidar_age=self.lidar.age() if steer else 0.0,
                     x=self.pose.x, y=self.pose.y, yaw=self.pose.yaw,
                     tilt=self.imu.tilt if imu_ok else 0.0, bump=self.imu.bump() if imu_ok else 0.0,
                     odo_mm=self.pose.odo, target=target, det_frame_t=res.frame_t if res else 0.0,
                     visual_obstacles=[v[:3] for v in self.visual], battery=self.battery,
                     undervolt=self.undervolt, motors_on=self.motors_enabled, uwb=self._uwb_fix(t))
        l, r = self.planner.step(inp)
        self._survey_step(t)
        if self.planner.halt_request and self.running:
            self.running = False
            self._close_log()
        if self.planner.done_request and self.running:    # back at the dispenser: the run is over
            self.running = False
            self.planner.clear_goal()
            self._close_log()
        if not self.running and self.manual and t < self.manual[2]:
            v, w = self.manual[0], self.manual[1]
            if v > 0 and (tof_mm is None or tof_mm < C.STOP_MM):
                v = 0.0                                   # the drive pad cannot hit things either
            front = self.planner.lidar_front              # ...nor things only the lidar sees
            if v > 0 and front is not None and front < C.STOP_MM:
                v = 0.0
            if v < 0 and steer and scan.free_along(inp.x, inp.y, wrap180(inp.yaw + 180.0),
                                                   C.ROBOT_HALF_WIDTH_MM + C.LIDAR_SIDE_MM,
                                                   C.LIDAR_REAR_STOP_MM) is not None:
                v = 0.0
            too_low = C.LOW_BATTERY_PAUSE and self.battery < C.BATTERY_MIN_V
            if too_low or self.battery > C.BATTERY_MAX_V or (self.undervolt and C.STOP_ON_UNDERVOLT):
                v = w = 0.0                               # same power rules as autonomous driving
            l, r = wheel_dps(v, w)
        self.drive.command(l, r)
        self.drive.eyes(self.planner.state if self.running else "IDLE")
        for act in self.talk.step(t, self.running, self._spoken_state(), self.mission["n"], self._test_mode()):
            if act == "stop":                # the patient said "stop"
                self.control({"action": "stop"})
            elif act == "call":              # "CareBot, come here" = same as the watch's CALL
                self.new_mission("voice")
            elif act == "home":              # delivery confirmed, or "CareBot, go back"
                self.go_home("patient")
        self._log(t, inp, target, l, r)
        self.snap = self._snapshot(t, inp, res, enc, target)

    # ------------------------------------------------------------------ lidar mount
    def _calibrate(self, t, scan, tof_mm, tof_age):
        """While the dashboard's lidar calibration runs: each time the robot has
        been turned to a new heading and stands still, keep one pair of lidar scan
        and distance-sensor reading; with enough headings, work out the mount."""
        moving = (self.drive.left != 0 or self.drive.right != 0 or t - self._enc_change_t < 0.2
                  or (self.imu is not None and abs(self.imu.rate) > 3.0))
        if moving:
            self._still_since = t
        cal = self.calib
        if cal is None or scan is None or scan.n == self._calib_n:
            return
        self._calib_n = scan.n
        if self.running:
            self.calib, self.calib_note = None, "cancelled: a run was started"
            return
        if t - self._still_since < 1.0 or tof_mm is None or tof_age > C.TOF_STALE_S:
            return                                        # still moving, or no distance reading
        if cal.add(scan.profile, tof_mm, self.pose.yaw):
            n = len(cal.samples)
            self.calib_note = "%d of %d headings measured - turn the robot a little further" % (n, cal.MIN_SAMPLES)
            if n >= cal.MIN_SAMPLES and not self._calib_busy:
                self._calib_busy = True
                threading.Thread(target=self._calib_solve, args=(cal,), daemon=True).start()
        elif not cal.wanted(self.pose.yaw):
            self.calib_note = self.calib_note.split(" (")[0] + " (this heading is done)"
        else:
            self.calib_note = self.calib_note.split(" (")[0] + \
                " (here the distance sensor reads %d mm: needs something 0.1-1.4 m in front)" % tof_mm

    def _calib_solve(self, cal):
        """(own thread: the fit takes a moment on the Pi)"""
        try:
            res = cal.solve()
            if self.calib is not cal or res is None:
                return
            if res["ok"]:
                self.lidar.set_mount(res["mount"])
                self.aim.reset()
                L.save_mount(self.lidar_mount_file, res["mount"], error_mm=res["error_mm"], headings=res["n"])
                self.calib = None
                self.calib_note = ("done: the lidar's %.0f deg mark faces the front, %d mm %s the axle "
                                   "(fit error %.0f mm over %d headings)"
                                   % (res["front_deg"], abs(res["mount"].x),
                                      "ahead of" if res["mount"].x >= 0 else "behind", res["error_mm"], res["n"]))
            else:
                self.calib_note = ("%d headings measured, not conclusive yet (best fit %.0f mm, next best %.0f mm) "
                                   "- keep turning the robot to new headings" % (res["n"], res["error_mm"], res["rival_mm"]))
        except Exception as e:
            self.calib_note = "calibration failed: %s" % e
        finally:
            self._calib_busy = False

    def _watch_aim(self, t, scan, tof_mm, tof_age):
        """Once per lidar revolution: one more pair for lidar.SensorAim, which works
        out from many places where the distance sensor really looks."""
        if scan is None or scan.n == self._aim_n or not getattr(C, "SENSOR_AIM_CHECK", True):
            return
        self._aim_n = scan.n
        if not self.lidar.mount.known or self.calib is not None or self.planner.covered:
            return
        if tof_mm is None or tof_age > C.TOF_STALE_S or self.lidar.age() > 0.5:
            return
        if self.imu is not None and abs(self.imu.rate) > C.SENSOR_AIM_MAX_TURN:
            return
        try:
            if self.aim.add(scan, tof_mm, self.pose.x, self.pose.y, self.pose.yaw, t):
                self.aim.solve()
            self.errors.pop("sensor_aim", None)
        except Exception:
            self.errors["sensor_aim"] = traceback.format_exc(limit=3)[-400:]

    def _aim_snapshot(self):
        v = self.aim.verdict
        d = {"n": len(self.aim.samples), "need": self.aim.MIN_SAMPLES, "known": v is not None}
        if v is not None:
            d.update(deg=v["deg"], off=v["off"], fit_mm=v["fit_mm"], ahead_fit_mm=v["ahead_fit_mm"])
        return d

    def _lidar_snapshot(self, t, inp):
        lid = self.lidar
        if lid is None:
            return {"present": False, "error": self.errors.get("lidar", "" if C.LIDAR_ENABLED else "switched off in config.py")}
        scan = lid.scan
        if scan is not None and scan.n != self._lidar_view[0]:      # robot-frame points, once per revolution
            h = math.radians(inp.yaw)
            c, s = math.cos(h), math.sin(h)
            self._lidar_view = (scan.n, [[int((px - inp.x) * c + (py - inp.y) * s),
                                          int(-(px - inp.x) * s + (py - inp.y) * c)] for px, py in scan.pts])
        info = lid.info
        return {"present": True, "ok": lid.ok, "error": lid.error, "hz": round(lid.hz, 1),
                "age": round(min(lid.age(), 99), 2), "points": self._lidar_view[1] if lid.ok else [],
                "samples": scan.samples if scan is not None else 0, "restarts": lid.restarts, "port": lid.port,
                "model": ("RPLIDAR A%d, firmware %s" % (info["model"] >> 4, info["firmware"])) if info else "",
                "health": lid.health, "mount": lid.mount.as_dict(),
                "steering": bool(lid.ok and C.LIDAR_NAV and lid.mount.known),
                "front": self.planner.lidar_front if self.planner.lidar_front is None else int(self.planner.lidar_front),
                "calibrating": self.calib is not None, "calib_note": self.calib_note,
                "calib_n": len(self.calib.samples) if self.calib else 0}

    def _objects_snapshot(self, inp):
        """What the camera recognised, in the robot frame (x forward, y left, mm):
        [label, role, confidence, x, y, width, height, where the distance is from]."""
        h = math.radians(inp.yaw)
        c, s = math.cos(h), math.sin(h)
        p, out = self.planner, []
        for o in self.objects:
            ox, oy, src = o["x"], o["y"], o["src"]
            if o["role"] == "patient" and p.person_xy is not None and p.test_goal is None:
                ox, oy, src = p.person_xy[0], p.person_xy[1], p.goal_src     # where the robot is heading
            dx, dy = ox - inp.x, oy - inp.y
            out.append([o["label"], o["role"], o["conf"], int(dx * c + dy * s), int(-dx * s + dy * c),
                        int(o["w"]), int(o["h"]), src])
        return out

    def _check_traction(self, t, enc, imu_ok):
        """A wheel that turns without moving the robot makes every manoeuvre come out
        wrong (the robot curves away from where it steers).  Compare what the wheel
        encoders say with what the IMU measured over the last ~1.5 s; if one wheel is
        idle for 1.5 s on end, say which one and end the run."""
        h = self._trac
        if not imu_ok:
            h.clear()
            return
        h.append((t, enc[0], enc[1], self.imu.yaw))
        while len(h) > 1 and t - h[1][0] >= 1.5:
            h.popleft()
        old = h[0]
        if not 1.2 <= t - old[0] <= 2.5:                 # window not full yet, or the loop stalled
            return
        k = WHEEL_CIRC_MM / 360.0
        dl, dr = (enc[0] - old[1]) * k, (enc[1] - old[2]) * k
        side = traction_fault(dl, dr, wrap180(self.imu.yaw - old[3]))
        if side is None:
            if max(abs(dl), abs(dr)) >= 60.0:            # moved, and the wheels explain it: all well
                self._trac_bad_t = None
                self.errors.pop("traction", None)
            return
        if self._trac_bad_t is None:
            self._trac_bad_t = t
        if t - self._trac_bad_t >= 1.5:
            self.errors["traction"] = ("The %s wheel is turning but not moving the robot. Check that it is pushed "
                                       "fully onto its axle, touches the floor, and is not on a cable." % side.upper())
            if self.running:
                self.running, self.manual = False, None
                self.planner.clear_goal()
                self.drive.stop()
                self._close_log()

    def _check_wheels(self, t):
        """Report missing encoder motion without guessing the hardware fault."""
        commanded = self.drive.enabled and (abs(self.drive.left) > 20 or abs(self.drive.right) > 20)
        if not commanded:
            self._cmd_since = None
            self.errors.pop("wheels", None)
            return
        if self._cmd_since is None:
            self._cmd_since = t
        if t - self._cmd_since > C.WHEELS_DEAD_S and t - self._enc_change_t > C.WHEELS_DEAD_S:
            self.errors["wheels"] = ("Wheels commanded but no encoder movement for %.0f s; "
                                     "motor supply %.1f V. Stop and check motor power, "
                                     "blocked wheels, and encoder connections."
                                     % (C.WHEELS_DEAD_S, self.battery))
        else:
            self.errors.pop("wheels", None)

    # ------------------------------------------------------------------ logging
    def _open_log(self):
        os.makedirs(os.path.join(BASE, "logs"), exist_ok=True)
        fn = os.path.join(BASE, "logs", "run-%s.csv" % time.strftime("%Y%m%d-%H%M%S"))
        self._log_f = open(fn, "w", newline="")
        self._log_w = csv.writer(self._log_f)
        self._log_w.writerow(LOG_FIELDS)
        self.snap["log_file"] = os.path.basename(fn)

    def _close_log(self):
        if self._log_f:
            self._log_f.close()
            self._log_f = self._log_w = None

    def _log(self, t, inp, target, l, r):
        if not (self.running and self._log_w):
            return
        p = self.planner
        self._log_w.writerow([
            round(t - self.t0, 3), p.state, p.phase, inp.tof_mm, round(inp.x), round(inp.y), round(inp.yaw, 1),
            self.pose.source, round(p.v), round(p.w, 1), round(l), round(r),
            None if target is None else round(target.bearing, 1), None if target is None else round(target.conf, 2),
            None if target is None or target.dist_mm is None else int(target.dist_mm),
            None if p.goal is None else round(wrap180(p.goal - inp.yaw), 1),
            None if p.goal_dist is None else int(p.goal_dist),
            round(inp.tilt, 1), round(self.imu.lin_acc, 2) if self.imu else None, round(self.battery, 2), p.reason,
            None if p.lidar_front is None else int(p.lidar_front), p.goal_src, int(p.covered)])
        self._log_n += 1
        if self._log_n % 15 == 0:
            self._log_f.flush()

    # ------------------------------------------------------------------ dashboard data
    def _snapshot(self, t, inp, res, enc, target):
        imu_ok = self._imu_ok()
        ps = self.planner.snapshot(inp)
        tof_ok = inp.tof_mm is not None and inp.tof_age <= C.TOF_STALE_S
        snap = {
            "t": t, "uptime": round(t - self.t0), "running": self.running,
            "motors_enabled": self.motors_enabled, "loop_hz": round(self.loop_hz, 1),
            "battery": round(self.battery, 2), "temp_c": round(self.temp_c, 1), "undervolt": self.undervolt,
            "test_mode": self._test_mode(), "returning": self.planner.returning,
            "mission": {"n": self.mission["n"], "source": self.mission["source"],
                        "age": round(min(t - self.mission["t"], 99999), 1)},
            "tof": {"mm": int(inp.tof_mm) if inp.tof_mm is not None else None, "ok": tof_ok,
                    "age": round(min(inp.tof_age, 99), 2),
                    "rate": round(self.tof.rate, 1) if self.tof else 0, "errors": self.tof.errors if self.tof else 0,
                    "error": self.tof.error if self.tof else self.errors.get("distance", ""),
                    "aim": self._aim_snapshot(),
                    "history": [[round(ht - t, 2), mm] for ht, mm in list(self.tof.history)[-90:]] if self.tof else []},
            "imu": {"ok": imu_ok, "ready": bool(self.imu and self.imu.ready)},
            "pose": {"x": round(self.pose.x), "y": round(self.pose.y), "yaw": round(self.pose.yaw, 1),
                     "odo": round(self.pose.odo), "source": self.pose.source, "sign_note": self.pose.sign_note,
                     "trail": [[round(x), round(y)] for x, y in list(self.pose.trail)[::2]]},
            "enc": list(enc), "cmd": [round(self.drive.left), round(self.drive.right)],
            "camera": {"ok": self.cam.ok, "fps": round(self.cam.fps, 1), "error": self.cam.error,
                       "size": list(self.cam.size), "source": self.cam.source, "note": self.cam.note,
                       "hfov": C.CAMERA_HFOV},
            "marker": self._marker_snapshot(t),
            "detector": {"ok": self.det is not None, "fps": round(self.det.fps, 2) if self.det else 0,
                         "error": self.det.error if self.det else self.errors.get("detector", ""),
                         "enabled": bool(self.det and self.det.enabled),
                         "backend": self.det.backend_name if self.det else "",
                         "note": self.det.note if self.det else ""},
            "visual": [[round(wrap180(lo - inp.yaw), 1), round(wrap180(hi - inp.yaw), 1), lab]
                       for lo, hi, lab, _ in self.visual],
            "objects": self._objects_snapshot(inp),
            "planner": ps, "errors": dict(self.errors), "log_file": self.snap.get("log_file"),
            "lidar": self._lidar_snapshot(t, inp),
            "watch": self._watch_snapshot(t),
            "voice": self.voice.snapshot(t) if self.voice else {"ok": False, "error": self.errors.get("voice", "")},
            "dialog": self.talk.snapshot(t),
            "uwb": self._uwb_snapshot(t, inp),
            "cfg": {k: getattr(C, k) for k in ("STOP_MM", "SLOW_MM", "CLEAR_MM", "ARRIVE_MM", "TOF_MAX_MM",
                                                 "TOF_HALF_FOV", "CAMERA_HFOV", "BUMP_MS2", "TILT_STOP_DEG",
                                                 "BATTERY_MIN_V", "BATTERY_WARN_V", "BATTERY_MAX_V", "LOW_BATTERY_PAUSE",
                                                 "PERSON_CONF", "TEST_GOAL_MM", "MOTOR_POWER_MIN_V", "STOP_ON_UNDERVOLT",
                                                 "CAMERA_HEIGHT_MM", "LIDAR_HEIGHT_MM", "RETURN_HOME")},
        }
        if self.imu:
            i = self.imu
            snap["imu"].update({"yaw": round(i.yaw, 1), "rate": round(i.rate, 1), "tilt": round(i.tilt, 1),
                                "lin_acc": round(i.lin_acc, 2), "bump_age": round(min(t - i.bump_t, 999), 1),
                                "bump_mag": round(i.bump_mag, 1), "calib": list(i.calib), "hz": round(i.hz, 1),
                                "bias": round(i.bias, 3), "error": i.error})
        else:
            snap["imu"]["error"] = self.errors.get("imu", "")
        if res is not None:
            snap["detector"].update({"infer_ms": int(res.infer_s * 1000), "age": round(t - res.frame_t, 2),
                                     "dets": [d.as_dict() for d in res.dets], "size": list(res.size)})
        return snap

    def _marker_snapshot(self, t):
        m = self.marker
        if not markers.available():
            return {"ok": False, "error": "this OpenCV has no ArUco markers"}
        if m is None:
            return {"ok": True, "seen": False}
        age = round(min(t - m["t"], 9999), 1)
        return {"ok": True, "seen": age < 1.5, "age": age, "bearing": m["bearing"], "dist_mm": m["dist_mm"],
                "corners": m["corners"], "size": m["size"], "map_xy": m["map_xy"]}

    def _marker_loop(self):
        """About 3 times a second: look for the marker on the dispenser."""
        last_n = -1
        while True:
            time.sleep(0.3)
            try:
                img, ft, fn = self.cam.frame()
                if img is None or fn == last_n:
                    continue
                last_n = fn
                m = markers.find(img, C)
                if m is None:
                    continue
                d = m["dist_mm"] + getattr(C, "CAMERA_AHEAD_MM", 100)
                a = math.radians(self.pose.yaw + m["bearing"])
                mx, my = self.pose.x + d * math.cos(a), self.pose.y + d * math.sin(a)
                m.update(t=now(), map_xy=[int(mx), int(my)])
                self.marker = m
                if m["dist_mm"] < 2500:
                    self.planner.dispenser_seen(mx, my, now(), getattr(C, "DISPENSER_DOCK_OFFSET_MM", 230))
                self.errors.pop("marker", None)
            except Exception:
                self.errors["marker"] = traceback.format_exc(limit=3)[-400:]

    def _annotate_loop(self):
        last_n = -1
        while True:
            if now() - self.viewer_t > 3.0:            # nobody watching: save the CPU
                time.sleep(0.2)
                continue
            img, ft, fn = self.cam.frame()
            if img is None or fn == last_n:
                time.sleep(0.03)
                continue
            last_n = fn
            try:
                out = annotate.draw(img, self.det.result if self.det else None, self.snap, C)
                ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    self.jpeg, self.jpeg_n = buf.tobytes(), self.jpeg_n + 1
                self.errors.pop("annotate", None)
            except Exception:
                self.errors["annotate"] = traceback.format_exc(limit=3)[-400:]
            # ~8 pictures a second while driving; 3 while standing (nothing moves, and
            # drawing the picture is the app's largest load on the Pi: heat)
            time.sleep(0.1 if self.running else 0.3)

    # ------------------------------------------------------------------ commands
    def control(self, cmd):
        a = cmd.get("action")
        if a == "start":
            self.new_mission("dashboard")
        elif a == "test_goal":                  # obstacle test: drive to a point ahead, no person
            if not self.running:
                dist = float(cmd.get("dist_mm", C.TEST_GOAL_MM))
                self.planner.set_test_goal(self.pose.x, self.pose.y, self.pose.yaw, dist)
                self.running = True
                self._open_log()
        elif a == "home":                       # drive back to the dispenser (where the map starts)
            self.go_home("dashboard")
        elif a == "stop":
            self.running, self.manual = False, None
            self.planner.clear_goal()
            self.drive.stop()
            self._close_log()
        elif a == "motors":
            self.motors_enabled = bool(cmd.get("on"))
            self.drive.enabled = self.motors_enabled
            if not self.motors_enabled:
                self.drive.stop()
        elif a == "manual":
            if not self.running:
                self.manual = (float(cmd.get("v", 0)), float(cmd.get("w", 0)), now() + 0.6)
        elif a == "lidar_calibrate":            # measure how the lidar is mounted (robot stays put)
            if cmd.get("cancel"):
                self.calib, self.calib_note = None, "cancelled"
            elif self.lidar and self.lidar.ok and self.tof and not self.running:
                self.calib = L.MountCalibrator(C.SENSOR_AHEAD_MM, self.lidar.mount.clockwise)
                self.calib_note = "0 of %d headings measured - turn the robot by hand, a little at a time" \
                    % self.calib.MIN_SAMPLES
            else:
                self.calib_note = "cannot calibrate: needs the lidar and the distance sensor working, and no run active"
        elif a == "lidar_mount" and self.lidar and "yaw" in cmd:   # the mount, measured some other way
            m = L.Mount(float(cmd.get("x", 0.0)), float(cmd.get("y", 0.0)), float(cmd["yaw"]),
                        self.lidar.mount.clockwise, True, "set by hand")
            self.lidar.set_mount(m)
            self.aim.reset()
            L.save_mount(self.lidar_mount_file, m)
            self.calib, self.calib_note = None, "direction set by hand: 0 deg mark at %+.1f deg" % m.yaw
        elif a == "aim_reset":                  # the distance sensor was straightened: measure its direction afresh
            self.aim.reset()
        elif a == "uwb_survey" and self.uwb is not None:   # find the anchors: the patient stands at a few spots
            if cmd.get("cancel"):
                if self.survey is not None:
                    self.survey, self.survey_last = None, dict(self.survey.status(), active=False, note="cancelled")
            elif not self.running:
                self.pose.reset()               # where the robot stands now becomes the start mark
                self.planner = Planner(C)
                self.survey = uwb.Survey(C.UWB_TAG_Z, C.UWB_SURVEY_SPOTS)
                self.person_finder = L.StandingPerson()
                self._survey_seen = None
                self.talk.say(now(), "survey_start")
        elif a == "uwb_reload" and self.uwb is not None and self.survey is None:   # uwb_anchors.json was replaced
            self._uwb_anchors()
        elif a == "uwb_forget" and self.uwb is not None and self.survey is None:   # back to config.py's anchors
            try:
                os.remove(self.uwb_file)
            except OSError:
                pass
            self.survey_last = None
            self._uwb_anchors()
        elif a == "reset":
            if not self.running:
                self.pose.reset()
                self.planner = Planner(C)
        elif a == "detector" and self.det:
            self.det.enabled = bool(cmd.get("on"))
        elif a == "say" and self.voice:          # dashboard: test a phrase on the speaker
            self.voice.say(str(cmd.get("key", "hello")), urgent=True)
        elif a == "hear":                        # a sentence from the patient (text box, watch, microphone)
            self.talk.hear(cmd.get("text", ""), cmd.get("source", "dashboard"))
        elif a == "ack_alert":                   # caregiver has seen the alert
            self.talk.ack(cmd.get("id"))
        elif a == "voice" and self.voice:        # dashboard: mute / unmute
            self.voice.enabled = bool(cmd.get("on"))
            if not self.voice.enabled:
                self.voice.hush()
        return {"ok": True, "running": self.running, "motors_enabled": self.motors_enabled}

    # ------------------------------------------------------------------ patient's watch
    WATCH_MESSAGES = {
        "IDLE": "Ready. Tap CALL if you need CareBot.", "SEARCH": "Looking for you...",
        "APPROACH": "On the way...", "AVOID": "Going around an obstacle...",
        "ARRIVED": "Arrived! Your medication is here.", "LOST": "Can't see you - please wave.",
        "STUCK": "CareBot is stuck. A caregiver will help.", "HALTED": "CareBot stopped for safety.",
        "RETURN": "Going back to the dispenser.", "HOME": "Back at the dispenser.",
    }

    def watch_seen(self, rssi):
        t = now()
        self.watch["t"] = t
        try:
            r = int(float(rssi))
        except (TypeError, ValueError):
            return
        if -120 < r < 0:                              # dBm of the robot's Wi-Fi at the watch
            self.watch["rssi"] = r
            self.watch["hist"].append((t, r))

    def new_mission(self, source):
        """Every call (watch CALL or dashboard Start) re-targets the delivery: the obstacle
        map and trail are kept, the robot looks for the caller again and the path is
        re-planned to where they are now - also in the middle of a run."""
        t = now()
        if self.det:
            self.det._prev_box = None              # pick the patient afresh
        self.mission = {"n": self.mission["n"] + 1, "source": source, "t": t}
        self.planner.new_mission(t, "Call #%d from the %s -> looking for the patient again to update the path"
                                 % (self.mission["n"], source))
        if not self.running:
            self.running = True
            self._open_log()

    def go_home(self, source):
        """The delivery is over (the patient confirmed it or said "go back", or the
        caregiver pressed the button): drive back to the dispenser - the place the
        robot started from - and stop there, facing the room again."""
        t = now()
        why = {"patient": "The patient has the medicine", "dashboard": "Sent back from the dashboard"}.get(source, source)
        self.manual = None
        self.taken = (source == "patient")      # told to the dispenser on the way back
        self.planner.go_home(t, why + " -> driving back to the dispenser (the start mark)")
        self.talk.leave()
        self.talk.say(t, "going_back")
        if not self.running:
            self.running = True
            self._open_log()

    def _test_mode(self):
        """The obstacle test (a fixed point, nobody to talk to) - not the drive home."""
        return self.planner.test_goal is not None and not self.planner.returning

    def _spoken_state(self):
        """The planner's state as the voice and the watch should treat it: driving back
        to the dispenser uses the approach manoeuvres but is not an approach to the patient."""
        p = self.planner
        return "RETURN" if (p.returning and p.state in ("APPROACH", "AVOID", "SEARCH", "LOST")) else p.state

    def watch_call(self):
        t = now()
        self.new_mission("watch")
        if not self.motors_enabled:              # dry run: plans and draws, wheels stay still
            self.watch["calls"].append((t, "call #%d: planning only (motors off)" % self.mission["n"]))
            return {"ok": True, "message": "Planning your path (motors are off)."}
        self.watch["calls"].append((t, "call #%d: delivery started" % self.mission["n"]))
        return {"ok": True, "message": "CareBot is coming!"}

    def watch_status(self):
        p = self.planner
        state = self._spoken_state() if self.running or p.state == "HALTED" else "IDLE"
        return {"state": state, "message": self.WATCH_MESSAGES.get(state, state),
                "dist_mm": None if p.goal_dist is None or not self.running or p.returning else int(p.goal_dist),
                "running": self.running, "armed": self.motors_enabled, "rssi": self.watch["rssi"]}

    @staticmethod
    def rssi_to_m(rssi):
        """Very rough distance from Wi-Fi signal strength (indoor path-loss model);
        walls and bodies easily change it by 2x - proximity only, never direction."""
        if rssi is None:
            return None
        return round(10 ** ((-45.0 - rssi) / (10 * 2.7)), 1)

    def _watch_snapshot(self, t):
        w = self.watch
        recent = [r for ht, r in w["hist"] if t - ht < 6.0]
        rssi = int(sorted(recent)[len(recent) // 2]) if recent else w["rssi"]
        return {"age": round(min(t - w["t"], 9999), 1), "rssi": rssi, "est_m": self.rssi_to_m(rssi),
                "hist": [[round(ht - t, 1), r] for ht, r in w["hist"]],
                "calls": [[round(ct - t), what] for ct, what in w["calls"]]}

    def shutdown(self, *sig):
        try:
            sys.stderr.write("stopping: signal %s\n" % (sig[0] if sig else "?"))   # (so the log says why it ended)
            sys.stderr.flush()
            self.drive.enabled = False
            self.drive.stop()
            self.gpg.close_eyes()
        finally:
            os._exit(0)


bot = App()
web = Flask(__name__, static_folder=os.path.join(BASE, "static"))


@web.route("/")
def index():
    return send_from_directory(os.path.join(BASE, "static"), "dashboard.html")


@web.route("/api/state")
def state():
    bot.poll_t = now()
    return jsonify(bot.snap)


@web.route("/api/control", methods=["POST"])
def control():
    return jsonify(bot.control(request.get_json(silent=True) or {}))


@web.route("/api/watch")
def watch_status():
    bot.watch_seen(request.args.get("rssi"))
    return jsonify(bot.watch_status())


@web.route("/api/uwb", methods=["POST"])
def uwb_packet():
    return jsonify(bot.uwb_packet(request.get_data()))


@web.route("/api/call", methods=["POST"])
def watch_call():
    data = request.get_json(silent=True) or {}
    bot.watch_seen(data.get("rssi"))
    return jsonify(bot.watch_call())


@web.route("/video")
def video():
    def gen():
        last = -1
        while True:
            bot.viewer_t = now()
            if bot.jpeg is not None and bot.jpeg_n != last:
                last, jpg = bot.jpeg_n, bot.jpeg
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " +
                       str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
            else:
                time.sleep(0.03)
    return Response(gen(), mimetype="multipart/x-mixed-replace; boundary=frame")


@web.route("/frame.jpg")
def raw_frame():
    """The camera picture exactly as the detector gets it, without the drawings
    (used to measure the lens: tools/camera_fov.py)."""
    img = bot.cam.frame()[0]
    if img is None:
        return Response(b"", status=503)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])
    return Response(buf.tobytes() if ok else b"", mimetype="image/jpeg")


@web.route("/snapshot.jpg")
def snapshot():
    bot.viewer_t = now()
    for _ in range(40):
        if bot.jpeg is not None:
            break
        time.sleep(0.05)
    return Response(bot.jpeg or b"", mimetype="image/jpeg")


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, bot.shutdown)
    signal.signal(signal.SIGINT, bot.shutdown)
    web.run(host="0.0.0.0", port=C.DASHBOARD_PORT, threaded=True, use_reloader=False, debug=False)
