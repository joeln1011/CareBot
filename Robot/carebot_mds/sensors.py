"""Sensor threads: camera frames, distance sensor, IMU, lidar.

All timestamps use time.monotonic() (the robot has no real-time clock, and a
clock correction mid-run must not break timing)."""

import glob
import math
import subprocess
import threading
import time
import urllib.request
from collections import deque

import cv2
import numpy as np

import lidar as L


def now():
    return time.monotonic()


def camera_detected():
    """What the Pi firmware found on its camera connector at boot: True, False,
    or None when it cannot be asked (not running on a Pi)."""
    try:
        out = subprocess.check_output(["vcgencmd", "get_camera"], timeout=3).decode()
    except Exception:
        return None
    return "detected=1" in out


def open_camera(cfg):
    """The Pi camera directly if it is free (DexterOS's `motion` service did not
    get it), otherwise motion's MJPEG stream."""
    rotation = getattr(cfg, "CAMERA_ROTATION", 0)
    try:
        cam = PiCameraSource(cfg.CAMERA_FPS, cfg.CAMERA_LATENCY_S, rotation=rotation)
        if getattr(cfg, "CAMERA_COLOR_FIX", False):
            cam.balance = ColorBalance()
        return cam
    except Exception as e:
        cam = CameraStream(cfg.CAMERA_URL, cfg.CAMERA_LATENCY_S, rotation=rotation)
        cam.note = "picamera unavailable (%s) - using motion stream" % str(e)[:80]
        if camera_detected() is False:
            # motion has no camera either: its stream is a grey "unable to open
            # video device" picture, which must not count as a working camera
            cam.fault = ("No camera detected by the Raspberry Pi. Shut down, re-seat the ribbon "
                         "cable at both ends (the Pi's CAMERA connector), then power on.")
        return cam


class ColorBalance(object):
    """Takes a colour cast out of the picture: blue and red are scaled until the
    picture's average is grey.  A lens without an infrared filter gives a
    strongly red picture that the camera's own white balance leaves in, and on
    such a picture the detector takes any pale surface for a person.  The gains
    follow the scene slowly and are limited, so one coloured object in view
    cannot swing them far."""

    def __init__(self, limit=2.0, rate=0.15, every=5):
        self.limit, self.rate, self.every = limit, rate, every
        self.gains = None                   # (blue, red); green stays 1
        self._n, self._lut = 0, None

    def apply(self, img):
        if self.gains is None or self._n % self.every == 0:
            b, g, r = cv2.mean(img[::4, ::4])[:3]
            if g > 8.0:                     # not a black frame
                want = tuple(min(self.limit, max(1.0 / self.limit, g / max(c, 1.0))) for c in (b, r))
                old = self.gains or want
                self.gains = tuple(o + self.rate * (w - o) for o, w in zip(old, want)) if self.gains else want
                ramp = np.arange(256, dtype=np.float32)
                lut = np.empty((256, 1, 3), np.uint8)
                for ch, k in ((0, self.gains[0]), (1, 1.0), (2, self.gains[1])):
                    lut[:, 0, ch] = np.clip(ramp * k, 0, 255)
                self._lut = lut
        self._n += 1
        return cv2.LUT(img, self._lut) if self._lut is not None else img


class PiCameraSource(threading.Thread):
    """320x240 BGR frames from the Pi camera.  Sensor mode 4 is the full field of
    view on both camera versions (the GPU scales it down)."""
    FOV = {"ov5647": (53.5, 41.4), "imx219": (62.2, 48.8)}   # v1, v2: (horizontal, vertical)

    def __init__(self, fps, latency_s, size=(320, 240), rotation=0):
        super(PiCameraSource, self).__init__(daemon=True)
        import picamera
        self.cam = picamera.PiCamera(sensor_mode=4, resolution=size, framerate=fps)
        self.cam.rotation = rotation        # 180 = the camera board is mounted upside down
        self.model = self.cam.revision
        self.fov = self.FOV.get(self.model)
        self.size, self.latency = size, latency_s
        self.lock = threading.Lock()
        self.img, self.t, self.count = None, 0.0, 0
        self.fps, self.ok, self.error = 0.0, False, ""
        self.source = "picamera %s" % self.model
        self.note = ""
        self.balance = None                 # ColorBalance, when the picture has a colour cast

    def run(self):
        w, h = self.size
        buf = np.empty((h * w * 3,), dtype=np.uint8)
        n0, t0 = 0, now()
        while True:
            try:
                for _ in self.cam.capture_continuous(buf, format="bgr", use_video_port=True):
                    img = buf.reshape((h, w, 3)).copy()
                    if self.balance:
                        img = self.balance.apply(img)
                    with self.lock:
                        self.img, self.t, self.count = img, now() - self.latency, self.count + 1
                    self.ok, self.error = True, ""
                    t = now()
                    if t - t0 >= 1.0:
                        self.fps, n0, t0 = (self.count - n0) / (t - t0), self.count, t
            except Exception as e:
                self.ok, self.error = False, str(e)[:120]
                time.sleep(1.0)

    def frame(self):
        with self.lock:
            return self.img, self.t, self.count


class CameraStream(threading.Thread):
    """Newest JPEG from DexterOS's `motion` MJPEG stream (used when motion owns
    the camera)."""

    def __init__(self, url, latency_s, rotation=0):
        super(CameraStream, self).__init__(daemon=True)
        self.url, self.latency, self.rotation = url, latency_s, rotation
        self.source, self.note, self.fov = "motion stream", "", None
        self.fault = ""                     # set when the Pi reports no camera at all
        self.lock = threading.Lock()
        self.jpeg, self.t, self.count = None, 0.0, 0
        self._decoded = (None, -1)
        self.fps, self.ok, self.error = 0.0, False, ""
        self.size = (0, 0)

    def run(self):
        while True:
            try:
                s = urllib.request.urlopen(self.url, timeout=5)
                n0, t0 = self.count, now()
                while True:
                    # motion sends: --Boundary / Content-type / Content-Length: N / blank / N bytes
                    line = s.readline()
                    if not line:
                        raise IOError("stream closed")
                    if not line.lower().startswith(b"content-length"):
                        continue
                    n = int(line.split(b":")[1].strip())
                    while s.readline().strip():
                        pass
                    data = s.read(n)
                    with self.lock:
                        self.jpeg, self.t, self.count = data, now() - self.latency, self.count + 1
                    self.ok, self.error = not self.fault, self.fault
                    t = now()
                    if t - t0 >= 1.0:
                        self.fps = (self.count - n0) / (t - t0)
                        n0, t0 = self.count, t
            except Exception as e:                     # motion restarting, etc.
                self.ok, self.error, self.fps = False, self.fault or str(e)[:120], 0.0
                time.sleep(1.0)

    def frame(self):
        """(BGR image, capture time, frame number) of the newest frame."""
        with self.lock:
            jpg, t, n = self.jpeg, self.t, self.count
        if jpg is None:
            return None, 0.0, 0
        img, dn = self._decoded
        if dn != n:
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                return None, 0.0, 0
            if self.rotation == 180:
                img = cv2.rotate(img, cv2.ROTATE_180)
            self._decoded = (img, n)
            self.size = (img.shape[1], img.shape[0])
        return img, t, n


class DistanceReader(threading.Thread):
    """Dexter laser distance sensor (VL53L0X) in continuous mode, median of the
    last 3 readings.  (The library's read_mm() starts a fresh measurement and
    busy-waits ~35 ms each time, plus retries: ~6 readings/s for a whole CPU
    core.  In continuous mode the sensor measures every period_ms on its own and
    we only read the finished result.)"""

    def __init__(self, gpg, port, max_mm, period_ms=40):
        super(DistanceReader, self).__init__(daemon=True)
        self.sensor = gpg.init_distance_sensor(port)
        self.period = period_ms / 1000.0
        self.sensor.start_continuous(period_ms)
        self.max_mm = max_mm
        self.mm, self.raw, self.t = None, None, 0.0
        self.hist = deque(maxlen=3)
        self.history = deque(maxlen=120)               # (t, mm) for the dashboard chart
        self.rate, self.errors, self.error = 0.0, 0, ""

    def run(self):
        n, t0, last = 0, now(), now()
        while True:
            time.sleep(max(0.0, self.period - (now() - last)))   # result is ready by then
            last = now()
            try:
                mm = self.sensor.read_range_continuous()
                if mm is None or mm <= 5:
                    raise ValueError("bad reading %r" % (mm,))
                mm = min(float(mm), float(self.max_mm))  # 8190 = nothing in range
                self.raw = mm
                self.hist.append(mm)
                self.mm = sorted(self.hist)[len(self.hist) // 2]
                self.t = now()
                self.history.append((round(self.t, 2), int(self.mm)))
                self.error = ""
                n += 1
            except Exception as e:
                self.errors += 1
                self.error = str(e)[:120]
                time.sleep(0.05)
                try:
                    self.sensor.start_continuous(int(self.period * 1000))
                except Exception:
                    pass
            t = now()
            if t - t0 >= 1.0:
                self.rate, n, t0 = n / (t - t0), 0, t

    def age(self):
        return now() - self.t if self.t else 1e9


class ImuReader(threading.Thread):
    """Dexter IMU (BNO055).  The sensor is mounted at an angle, so heading is
    integrated from the gyro component along the measured 'up' (gravity)
    direction, which works for any mounting.  Also: tilt from level (picked up /
    tipping) and collision bumps from linear acceleration.

    'Level' is the attitude measured when the program starts.  If the robot was
    being carried or turned at that moment the reference is wrong, so while no
    run is active and the robot has been motionless for RELEVEL_S it is measured
    again (otherwise Start would halt at once with a false 'robot lifted')."""
    QUIET_DPS = 2.0          # whole-gyro rate below this = the robot itself is not rotating
    RELEVEL_S = 3.0          # idle and motionless this long -> the present attitude is level
    RELEVEL_MIN_DEG = 10.0   # smaller differences are followed continuously anyway

    def __init__(self, port, bump_ms2, hz=50, imu=None):
        super(ImuReader, self).__init__(daemon=True)
        if imu is None:
            from di_sensors.easy_inertial_measurement_unit import EasyIMUSensor
            imu = EasyIMUSensor(port=port, use_mutex=True)
        self.imu = imu
        self.bump_ms2, self.period = bump_ms2, 1.0 / hz
        self.yaw, self.rate, self.bias = 0.0, 0.0, 0.0
        self.up = self.up0 = None
        self.tilt, self.lin_acc = 0.0, 0.0
        self.bump_t, self.bump_mag = -1e9, 0.0
        self.calib = (0, 0, 0, 0)
        self.ok, self.t, self.errors, self.error = False, 0.0, 0, ""
        self.hz = 0.0
        self.ready = False
        self.stationary = False     # set by the app when the wheels are not moving
        self.relevel = False        # set by the app while no run is active
        self.relevels = 0
        self._gyro = deque(maxlen=50)                # last second of raw gyro vectors
        self._still_t, self._still_up = None, None

    @staticmethod
    def _unit(v):
        n = math.sqrt(sum(x * x for x in v)) or 1.0
        return tuple(x / n for x in v)

    @staticmethod
    def _angle(a, b):
        return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))))

    def _relevel(self, t, up, still):
        """Take `up` as the new level reference once the robot has been idle and
        motionless at one attitude for RELEVEL_S.  True when it did."""
        if not still:
            self._still_t = None
            return False
        if self._still_t is None or self._angle(up, self._still_up) > 3.0:
            self._still_t, self._still_up = t, up      # (re)start the quiet period here
            return False
        if t - self._still_t < self.RELEVEL_S or self._angle(up, self.up0) < self.RELEVEL_MIN_DEG:
            return False
        self.up0 = self.up = up
        if self._gyro:                                 # gyro offset around the new 'up'
            s = sorted(sum(a * b for a, b in zip(w, up)) for w in self._gyro)
            self.bias = s[len(s) // 2]
        self.tilt, self._still_t = 0.0, None
        self.relevels += 1
        return True

    def _calibrate(self):
        """Robot must be still: measure 'up' and the gyro bias around it."""
        self.up0 = self.up = self._unit(self.imu.read_gravity())
        s = []
        for _ in range(40):
            w = self.imu.read_gyroscope()
            s.append(sum(a * b for a, b in zip(w, self.up)))
            time.sleep(0.02)
        s.sort()
        self.bias = s[len(s) // 2]
        self.ready = True

    def run(self):
        while not self.ready:
            try:
                self._calibrate()
            except Exception as e:
                self.error = "calibration: %s" % e
                time.sleep(0.5)
        last, k, consec = now(), 0, 0
        n, t0 = 0, now()
        while True:
            start = now()
            try:
                w = self.imu.read_gyroscope()                      # deg/s
                t = now()
                dt, last = t - last, t
                self._gyro.append(w)
                raw = sum(a * b for a, b in zip(w, self.up))
                rate = raw - self.bias
                quiet = math.sqrt(sum(x * x for x in w)) < self.QUIET_DPS
                still = self.stationary and self.relevel and quiet
                if not still:
                    self._still_t = None
                if self.stationary and (abs(rate) < 1.0 or quiet):
                    # wheels still and no real turning: re-learn the gyro offset
                    # (time constant ~1 s) instead of integrating drift.  'quiet'
                    # also recovers an offset learned while the robot was being moved.
                    self.bias += 0.02 * (raw - self.bias)
                    rate = 0.0
                elif dt < 0.25:
                    self.yaw = (self.yaw + rate * dt + 180.0) % 360.0 - 180.0
                self.rate = rate
                k += 1
                if k % 2 == 0:
                    la = self.imu.read_linear_acceleration()       # m/s^2, gravity removed
                    self.lin_acc = math.sqrt(sum(x * x for x in la))
                    if self.lin_acc > self.bump_ms2:
                        self.bump_t, self.bump_mag = t, self.lin_acc
                if k % 10 == 0:
                    up = self._unit(self.imu.read_gravity())
                    dot = max(-1.0, min(1.0, sum(a * b for a, b in zip(up, self.up0))))
                    self.tilt = math.degrees(math.acos(dot))
                    if self.tilt < 10:
                        self.up = up                               # follow small mounting changes
                    self._relevel(t, up, still)
                if k % 250 == 0:
                    self.calib = tuple(self.imu.BNO055.get_calibration_status())
                self.ok, self.t, consec, self.error = True, t, 0, ""
                n += 1
            except Exception as e:
                consec += 1
                self.errors += 1
                self.error = str(e)[:120]
                if consec > 10:
                    self.ok = False
            t = now()
            if t - t0 >= 1.0:
                self.hz, n, t0 = n / (t - t0), 0, t
            time.sleep(max(0.0, self.period - (t - start)))

    def bump(self, window=0.3):
        return self.bump_mag if now() - self.bump_t < window else 0.0


class LidarReader(threading.Thread):
    """Slamtec RPLIDAR A1 on its USB adapter: one lidar.Scan per revolution
    (about 5 a second), already in room coordinates.

    Each batch of samples is placed with the robot's pose at the moment it was
    measured (pose_at), so a scan taken while turning is not smeared.  The
    motor spins whenever the adapter's DTR line is off, which is also its state
    while the port is closed.  Any failure (unplugged, garbled data, the lidar
    reporting an error) closes the port and starts over after RETRY_S."""
    RETRY_S = 2.0
    SPINUP_S = 6.0           # after starting a scan, wait this long for the first samples
    POLL_S = 0.02            # read the port this often: ~30 samples a time
    MIN_SAMPLES = 120        # fewer in a revolution = a partial first turn, dropped

    def __init__(self, cfg, mount, pose_at, opener=None):
        super(LidarReader, self).__init__(daemon=True)
        self.cfg, self.pose_at, self._opener = cfg, pose_at, opener
        self.builder = L.ScanBuilder(mount, cfg.LIDAR_BIN_DEG, cfg.LIDAR_MIN_MM, cfg.LIDAR_MAX_MM, cfg.LIDAR_BODY)
        self.scan, self.t, self.count = None, 0.0, 0
        self.hz, self.ok, self.error = 0.0, False, ""
        self.port, self.info, self.health = "", {}, ""
        self.resync, self.restarts = 0, 0
        self._closing = False

    @property
    def mount(self):
        return self.builder.mount

    def set_mount(self, mount):
        self.builder.mount = mount

    def age(self):
        return now() - self.t if self.t else 1e9

    def close(self):
        self._closing = True

    def _open(self):
        if self._opener:
            return self._opener()
        import serial
        port = self.cfg.LIDAR_PORT
        if port == "auto":
            # the RPLidar adapter is a CP2102; the CareBot robot UWB tag (CP2104) must not be taken
            found = (sorted(glob.glob("/dev/serial/by-id/*CP2102*")) or
                     [p for p in sorted(glob.glob("/dev/serial/by-id/*CP210*")) if "CP2104" not in p] or
                     sorted(glob.glob("/dev/ttyUSB*")))
            if not found:
                raise IOError("no USB serial adapter found - is the lidar plugged in with a data cable?")
            port = found[0]
        self.port = port
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.2
        s.dtr = False                                  # DTR on would stop the motor
        s.open()
        s.dtr = False
        return s

    @staticmethod
    def _ask(s, cmd, size, wait=1.0):
        s.reset_input_buffer()
        s.write(L.request(cmd))
        buf, end = bytearray(), now() + wait
        while now() < end:
            buf += s.read(7 + size - len(buf) if len(buf) < 7 + size else 1)
            data = L.parse_reply(buf, size)
            if data is not None:
                return data
        raise IOError("no answer to command 0x%02X - is this the lidar?" % cmd)

    def _session(self, s):
        time.sleep(0.1)
        s.write(L.request(L.CMD_STOP))                 # in case a scan is still running
        time.sleep(0.05)
        self.info = L.parse_info(self._ask(s, L.CMD_INFO, 20))
        status, code = L.parse_health(self._ask(s, L.CMD_HEALTH, 3))
        self.health = L.HEALTH[min(status, 2)]
        if status >= 2:
            s.write(L.request(L.CMD_RESET))
            raise IOError("the lidar reports a hardware error (code %d) - reset sent" % code)
        s.reset_input_buffer()
        s.write(L.request(L.CMD_SCAN))
        head, end = bytearray(), now() + 1.0
        while len(head) < 7 and now() < end:
            head += s.read(7 - len(head))
        if bytes(head) != L.SCAN_DESCRIPTOR:
            raise IOError("unexpected start of scan data: %s" % head.hex())

        buf, b = bytearray(), self.builder
        b.reset()
        t_prev = last_data = t0 = now()
        n0, started = self.count, False
        while not self._closing:
            time.sleep(self.POLL_S)
            t, waiting = now(), s.in_waiting
            if t - t0 >= 1.0:
                self.hz, n0, t0 = (self.count - n0) / (t - t0), self.count, t
            if not waiting:
                # (opening the port blips DTR, which stops the motor for a moment: the
                # first samples only come once it is back up to speed)
                if t - last_data > (1.0 if started else self.SPINUP_S):
                    raise IOError("no data from the lidar for %.0f s" % (t - last_data))
                continue
            buf += s.read(waiting)
            last_data, started = t, True
            samples, skipped = L.parse_samples(buf)
            self.resync += skipped
            if not samples:
                continue
            x0, y0, yaw0 = self.pose_at(t_prev)
            x1, y1, yaw1 = self.pose_at(t)
            dyaw = (yaw1 - yaw0 + 180.0) % 360.0 - 180.0
            ox, oy = b.origin(x1, y1, yaw1)
            k = 1.0 / len(samples)
            for j, (new_turn, ang, mm) in enumerate(samples):
                f = (j + 1) * k
                if new_turn:
                    if b.count >= self.MIN_SAMPLES:
                        ts = t_prev + f * (t - t_prev)
                        self.scan, self.t = b.finish(ts, ox, oy, self.count + 1), ts
                        self.count += 1
                        self.ok, self.error = True, ""
                    else:
                        b.reset()
                b.add(ang, mm, ox, oy, yaw0 + f * dyaw)
            t_prev = t

    def run(self):
        while not self._closing:
            s = None
            try:
                s = self._open()
                self._session(s)
            except Exception as e:
                self.ok, self.hz = False, 0.0
                self.error = "%s: %s" % (type(e).__name__, str(e)[:140])
                self.restarts += 1
            finally:
                try:
                    if s is not None:
                        s.write(L.request(L.CMD_STOP))
                        s.close()
                except Exception:
                    pass
            if not self._closing:
                time.sleep(self.RETRY_S)
