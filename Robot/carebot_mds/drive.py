"""Motors (with a watchdog), eye LEDs, battery, and odometry (encoders + IMU)."""

import math
import threading
import time
from collections import deque

from planner import WHEEL_BASE_MM, WHEEL_CIRC_MM, wrap180

STATE_COLORS = {                     # eye LED colour per planner state
    "IDLE": (0, 0, 0), "SEARCH": (0, 0, 255), "APPROACH": (0, 255, 0),
    "AVOID": (255, 120, 0), "ARRIVED": (255, 255, 255), "LOST": (120, 0, 255),
    "STUCK": (255, 0, 0), "HALTED": (255, 0, 0),
}


class Drive(object):
    def __init__(self, gpg, max_dps, watchdog_s):
        self.gpg, self.max_dps, self.watchdog_s = gpg, max_dps, watchdog_s
        self.enabled = False                         # dashboard "motors on" switch
        self.left = self.right = 0.0
        self.last_cmd = time.monotonic()
        self.lock = threading.Lock()
        self._sent = None
        self._eyes = None
        self.stop()
        threading.Thread(target=self._watchdog, daemon=True).start()

    def command(self, left_dps, right_dps):
        if not self.enabled:
            left_dps = right_dps = 0.0
        m = self.max_dps
        l = max(-m, min(m, left_dps))
        r = max(-m, min(m, right_dps))
        with self.lock:
            self.left, self.right, self.last_cmd = l, r, time.monotonic()
            cmd = (int(round(l)), int(round(r)))
            if cmd != self._sent:
                self.gpg.set_motor_dps(self.gpg.MOTOR_LEFT, cmd[0])
                self.gpg.set_motor_dps(self.gpg.MOTOR_RIGHT, cmd[1])
                self._sent = cmd

    def stop(self):
        with self.lock:
            self.left = self.right = 0.0
            self.gpg.set_motor_dps(self.gpg.MOTOR_LEFT + self.gpg.MOTOR_RIGHT, 0)
            self._sent = (0, 0)

    def _watchdog(self):
        """If the control loop stalls, the wheels must not keep turning."""
        while True:
            time.sleep(0.1)
            if self._sent not in (None, (0, 0)) and time.monotonic() - self.last_cmd > self.watchdog_s:
                self.stop()

    def encoders(self):
        return (self.gpg.get_motor_encoder(self.gpg.MOTOR_LEFT),
                self.gpg.get_motor_encoder(self.gpg.MOTOR_RIGHT))

    def battery(self):
        return self.gpg.volt()

    def eyes(self, state):
        color = STATE_COLORS.get(state, (0, 0, 0))
        if color == self._eyes:
            return
        self._eyes = color
        try:
            if color == (0, 0, 0):
                self.gpg.close_eyes()
            else:
                self.gpg.set_eye_color(color)
                self.gpg.open_eyes()
        except Exception:
            pass


def traction_fault(dl_mm, dr_mm, imu_dyaw):
    """A wheel that turns without moving the robot (loose on its axle, off the
    floor, on a cable): "left", "right" or None.

    dl_mm / dr_mm: how far each wheel rolled according to its encoder;
    imu_dyaw: how far the robot really turned (deg, + = left).  With both
    wheels gripping the robot turns by (dr - dl) / wheel base.  With one wheel
    idle it pivots around that wheel on the other one alone."""
    if max(abs(dl_mm), abs(dr_mm)) < 60.0:
        return None                                  # hardly moved: nothing to judge
    both = math.degrees((dr_mm - dl_mm) / WHEEL_BASE_MM)
    off = abs(wrap180(imu_dyaw - both))
    if off < 25.0 or off < 0.5 * abs(both):
        return None                                  # the wheels explain the turn
    idle = {"left": math.degrees(dr_mm / WHEEL_BASE_MM), "right": math.degrees(-dl_mm / WHEEL_BASE_MM)}
    side = min(idle, key=lambda k: abs(imu_dyaw - idle[k]))
    miss = abs(imu_dyaw - idle[side])
    return side if miss < 15.0 and miss < 0.4 * off else None


class Pose(object):
    """Position from wheel encoders, heading from the IMU (encoders if the IMU
    fails).  The IMU's turning direction follows from physics (gyro measured
    against gravity) and is never corrected from the wheels: when the two
    disagree it is a wheel that is slipping, and "fixing" the IMU would mirror
    the robot's whole sense of direction.  The first 45 deg of turning only
    notes whether they agreed."""

    def __init__(self):
        self.x = self.y = self.yaw = 0.0
        self.odo = 0.0                               # signed distance driven (mm)
        self.source = "imu"
        self.imu_sign = 1.0
        self.sign_checked = False
        self.sign_note = ""
        self._enc = None
        self._imu = None
        self._acc_enc = self._acc_imu = 0.0
        self.hist = deque(maxlen=200)                # (t, yaw, x, y) for camera / lidar time lookups
        self.trail = deque(maxlen=600)               # (x, y) for the dashboard map

    def update(self, t, enc, imu_yaw, imu_ok):
        if self._enc is None:
            self._enc, self._imu = enc, imu_yaw
            self.hist.append((t, self.yaw, self.x, self.y))
            return
        k = WHEEL_CIRC_MM / 360.0
        dl, dr = (enc[0] - self._enc[0]) * k, (enc[1] - self._enc[1]) * k
        self._enc = enc
        d = (dl + dr) / 2.0
        enc_dyaw = math.degrees((dr - dl) / WHEEL_BASE_MM)
        if imu_ok and self._imu is not None:
            imu_d = wrap180(imu_yaw - self._imu)
            if not self.sign_checked:
                self._acc_enc += enc_dyaw
                self._acc_imu += imu_d
                if abs(self._acc_enc) >= 45:
                    if abs(self._acc_imu) > 15 and (self._acc_enc > 0) != (self._acc_imu > 0):
                        self.sign_note = ("IMU and wheels disagreed about the first turn - "
                                          "a wheel is slipping or loose (the IMU is trusted)")
                    else:
                        self.sign_note = "IMU direction confirmed by wheel encoders"
                    self.sign_checked = True
            dyaw = imu_d * self.imu_sign
            self.source = "imu"
        else:
            dyaw = enc_dyaw
            self.source = "encoders"
        self._imu = imu_yaw if imu_ok else None
        mid = math.radians(self.yaw + dyaw / 2.0)
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.yaw = wrap180(self.yaw + dyaw)
        self.odo += d
        self.hist.append((t, self.yaw, self.x, self.y))
        if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 20:
            self.trail.append((self.x, self.y))

    def yaw_at(self, ts):
        """Heading at time ts (for camera frames, which arrive late)."""
        best = None
        for h in self.hist:
            if h[0] <= ts:
                best = h[1]
            else:
                break
        return self.yaw if best is None else best

    def at(self, ts):
        """(x, y, yaw) at time ts, for lidar samples: interpolated between the two
        control steps around ts, and carried on at the last turn rate for a
        moment past the newest one (the lidar is read between control steps).
        Safe to call from another thread."""
        hist = list(self.hist)                       # one atomic copy: update() may be appending
        if not hist:
            return self.x, self.y, self.yaw
        k = len(hist) - 1
        while k > 0 and hist[k][0] > ts:
            k -= 1
        a = hist[k]
        b = hist[k + 1] if k + 1 < len(hist) else None
        if b is None:                                # newer than the newest step
            if k == 0 or ts - a[0] > 0.3 or a[0] - hist[k - 1][0] <= 0:
                return a[2], a[3], a[1]
            rate = wrap180(a[1] - hist[k - 1][1]) / (a[0] - hist[k - 1][0])
            return a[2], a[3], wrap180(a[1] + rate * (ts - a[0]))
        if ts <= a[0] or b[0] <= a[0]:
            return a[2], a[3], a[1]
        f = (ts - a[0]) / (b[0] - a[0])
        return a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3]), wrap180(a[1] + f * wrap180(b[1] - a[1]))

    def reset(self):
        self.x = self.y = self.yaw = self.odo = 0.0
        self.trail.clear()
        self.hist.clear()
