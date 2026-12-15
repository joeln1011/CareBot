"""RPLIDAR A1 (360-degree laser scanner) support without hardware: packet
parsing, one-revolution scans in room coordinates, and finding out how the
lidar is mounted on the robot.

Pure Python (no serial port, no numpy): sensors.LidarReader feeds it bytes on
the robot and tools/sim.py builds the same Scan objects from ray casts, so the
planner sees identical data in both."""

import json
import math
import os

# ---- Slamtec protocol: request = A5 + command; reply = A5 5A + 5 descriptor bytes + data
CMD_STOP, CMD_RESET, CMD_SCAN, CMD_INFO, CMD_HEALTH = 0x25, 0x40, 0x20, 0x50, 0x52
SCAN_DESCRIPTOR = bytes((0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81))
HEALTH = ("good", "warning", "error")


def request(cmd):
    return bytes((0xA5, cmd))


def parse_reply(buf, size):
    """Data of a single-answer reply (descriptor + `size` bytes), None if incomplete."""
    i = buf.find(b"\xa5\x5a")
    if i < 0 or len(buf) < i + 7 + size:
        return None
    return bytes(buf[i + 7:i + 7 + size])


def parse_info(data):
    return {"model": data[0], "firmware": "%d.%02d" % (data[2], data[1]), "hardware": data[3],
            "serial": "".join("%02x" % b for b in data[4:20])}


def parse_health(data):
    """(status 0 good / 1 warning / 2 error, error code)."""
    return data[0], data[1] | (data[2] << 8)


def parse_samples(buf):
    """Decode standard-scan samples from `buf` (a bytearray; what was decoded is
    removed, an incomplete sample stays for the next call).  Each sample is 5
    bytes with check bits in the first two; on a mismatch one byte is skipped
    until the stream lines up again.
    Returns ([(new_turn, angle_deg, mm), ...], bytes skipped); mm = 0 means the
    lidar got no return in that direction."""
    out, i, n, skipped = [], 0, len(buf), 0
    while i + 5 <= n:
        b0, b1 = buf[i], buf[i + 1]
        if (b0 & 1) == ((b0 >> 1) & 1) or not (b1 & 1):
            i += 1
            skipped += 1
            continue
        out.append((b0 & 1, ((b1 >> 1) | (buf[i + 2] << 7)) / 64.0, (buf[i + 3] | (buf[i + 4] << 8)) / 4.0))
        i += 5
    del buf[:i]
    return out, skipped


class Mount(object):
    """Where the lidar sits on the robot: its centre (x forward, y left of the
    wheel-axle centre, mm) and `yaw`, the direction its 0-degree mark points to
    in the robot frame (deg, counter-clockwise +).  The A1 counts its own angles
    clockwise seen from above."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, clockwise=True, known=True, source="config"):
        self.x, self.y, self.yaw, self.clockwise = float(x), float(y), float(yaw), bool(clockwise)
        self.known = known              # False: the direction has not been measured yet
        self.source = source

    def bearing(self, lidar_deg):
        """Robot-frame bearing (deg, CCW +) of one of the lidar's own angles."""
        return self.yaw - lidar_deg if self.clockwise else self.yaw + lidar_deg

    def as_dict(self):
        return {"x": round(self.x), "y": round(self.y), "yaw": round(self.yaw, 1),
                "clockwise": self.clockwise, "known": self.known, "source": self.source}


def load_mount(cfg, path=None):
    """The mount measured by the dashboard's calibration (saved in `path`) if there
    is one, otherwise the one written in config.py.  LIDAR_YAW_DEG = None in the
    config means "not measured": the lidar is then shown but not used to steer."""
    if path and os.path.exists(path):
        try:
            with open(path) as f:
                d = json.load(f)
            return Mount(d["x"], d.get("y", 0.0), d["yaw"], d.get("clockwise", True), True, "calibration")
        except Exception:
            pass                        # unreadable file: fall back to the config
    yaw = getattr(cfg, "LIDAR_YAW_DEG", None)
    return Mount(getattr(cfg, "LIDAR_X_MM", 0.0), getattr(cfg, "LIDAR_Y_MM", 0.0), yaw or 0.0,
                 getattr(cfg, "LIDAR_CLOCKWISE", True), yaw is not None, "config")


def save_mount(path, mount, **extra):
    d = {"x": round(mount.x, 1), "y": round(mount.y, 1), "yaw": round(mount.yaw, 2), "clockwise": mount.clockwise}
    d.update(extra)
    with open(path, "w") as f:
        json.dump(d, f, indent=1)


class Scan(object):
    """One revolution.  `pts` are the returns in room coordinates (mm), at most
    one per bin_deg of bearing (the nearest), so about 100-180 points.  `bins`
    holds that nearest range for every bearing bin around the lidar (0 = no
    return, nothing known); `profile` is the same per degree of the lidar's own
    angle, before any mounting correction."""
    __slots__ = ("t", "n", "ox", "oy", "pts", "bins", "profile", "samples")

    def __init__(self, t, n, ox, oy, pts, bins, profile, samples):
        self.t, self.n, self.ox, self.oy = t, n, ox, oy
        self.pts, self.bins, self.profile, self.samples = pts, bins, profile, samples

    def free_along(self, x, y, heading, half_w, length):
        """Distance from (x, y) along `heading` to the first return inside a
        corridor half_w wide and `length` long; None when the corridor is clear."""
        h = math.radians(heading)
        c, s = math.cos(h), math.sin(h)
        best = None
        for px, py in self.pts:
            dx, dy = px - x, py - y
            along = dx * c + dy * s
            if 0.0 < along <= length and abs(dy * c - dx * s) < half_w:
                if best is None or along < best:
                    best = along
        return best

    def nearest(self, x, y, heading, half_deg, lo, hi):
        """Nearest return seen from (x, y) within half_deg of `heading` and
        lo..hi mm away: (distance, px, py), or None."""
        best = None
        for px, py in self.pts:
            dx, dy = px - x, py - y
            d = math.hypot(dx, dy)
            if lo <= d <= hi and (best is None or d < best[0]):
                off = (math.degrees(math.atan2(dy, dx)) - heading + 180.0) % 360.0 - 180.0
                if abs(off) <= half_deg:
                    best = (d, px, py)
        return best


class ScanBuilder(object):
    """Collects the samples of one revolution into a Scan.  Every sample is
    placed with the robot's heading at the moment it was measured, so a scan
    taken while the robot turns is not smeared.  Returns inside `body` (the
    robot's own outline: rear x, front x, half width, mm) are the robot itself
    - a mast, a cable - and are dropped."""

    def __init__(self, mount, bin_deg=2.0, min_mm=150.0, max_mm=3500.0, body=(-130.0, 140.0, 110.0)):
        self.mount, self.bin_deg, self.min_mm, self.max_mm, self.body = mount, bin_deg, min_mm, max_mm, body
        self.nbins = int(round(360.0 / bin_deg))
        self.reset()

    def reset(self):
        self._near = {}                 # bearing bin -> (mm, room x, room y) of the nearest return
        self._profile = [0.0] * 360
        self.count = 0

    def origin(self, x, y, yaw):
        """Room position of the lidar's centre with the robot at (x, y, yaw)."""
        h, m = math.radians(yaw), self.mount
        return x + m.x * math.cos(h) - m.y * math.sin(h), y + m.x * math.sin(h) + m.y * math.cos(h)

    def add(self, lidar_deg, mm, ox, oy, yaw):
        """One sample, measured with the lidar at room position (ox, oy) and the
        robot heading `yaw`."""
        self.count += 1
        if mm < self.min_mm:            # 0 = no return; closer than the lidar can measure
            return
        k = int(lidar_deg) % 360
        if self._profile[k] == 0.0 or mm < self._profile[k]:
            self._profile[k] = mm
        m = self.mount
        b = m.yaw - lidar_deg if m.clockwise else m.yaw + lidar_deg
        x0, x1, hw = self.body
        if mm < x1 - x0 + hw:           # near enough to be part of the robot: check
            rb = math.radians(b)
            lx, ly = m.x + mm * math.cos(rb), m.y + mm * math.sin(rb)
            if x0 < lx < x1 and abs(ly) < hw:
                return
        a = yaw + b
        key = int((a % 360.0) / self.bin_deg) % self.nbins
        old = self._near.get(key)
        if old is None or mm < old[0]:
            a = math.radians(a)
            self._near[key] = (mm, ox + mm * math.cos(a), oy + mm * math.sin(a))

    def finish(self, t, ox, oy, n=0):
        """The finished revolution as a Scan (and start collecting the next)."""
        bins, pts = [0.0] * self.nbins, []
        for key, (mm, px, py) in self._near.items():
            bins[key] = mm
            if mm <= self.max_mm:
                pts.append((px, py))
        scan = Scan(t, n, ox, oy, pts, bins, self._profile, self.count)
        self.reset()
        return scan


class StandingPerson(object):
    """Finds a person who has walked into view of a lidar that itself stands still.

    Nothing from the camera is used.  A direction that was clear out to some
    distance at some time, and now shows a steady nearer return, has something
    new standing in it.  "Steady" means the last few revolutions agree - so
    someone still walking, and the flicker at the edge of a table leg (which was
    never clear behind it for a whole second), are not taken.

        p = StandingPerson()
        xy = p.update(scan)     # (x, y) room mm of whoever stands there now, else None
        p.note                  # what it is waiting for

    Whoever is in view when it starts is part of the room until they step away.
    If several things have moved (a chair was pulled out), the newest is the person.
    """

    FAR = 99999.0                   # no return: nothing within the lidar's reach

    def __init__(self, steady=5, nearer_mm=250.0, min_mm=350.0, max_mm=4000.0, join_mm=450.0, min_bins=2,
                 max_width_mm=1000.0, jitter_mm=150.0, same_mm=350.0, forget_s=1.5):
        self.steady, self.nearer, self.min_mm, self.max_mm = steady, nearer_mm, min_mm, max_mm
        self.join, self.min_bins, self.max_width, self.jitter = join_mm, min_bins, max_width_mm, jitter_mm
        self.same, self.forget = same_mm, forget_s
        self.reset()

    def reset(self):
        self.hist = None            # per direction: the last `steady` distances
        self.far = None             # per direction: how far it has been clear for `steady` revolutions (the empty room)
        self.things = []            # [x, y, first seen, last seen] of what stands in view now
        self.n = None
        self.note = "looking at the room..."

    def update(self, scan):
        if scan is None or scan.n == self.n:
            return None
        self.n = scan.n
        bins = scan.bins
        nb = len(bins)
        if self.hist is None or len(self.hist) != nb:
            self.hist = [[] for _ in range(nb)]
            self.far = [0.0] * nb
        step = 2.0 * math.pi / nb
        new = []
        for k in range(nb):
            h = self.hist[k]
            h.append(bins[k] or self.FAR)
            if len(h) > self.steady:
                del h[0]
            if len(h) < self.steady:
                continue
            near = min(h)
            if near > self.far[k]:
                self.far[k] = near                    # nothing nearer than this for a whole second: clear that far
            elif max(h) - near <= self.jitter and near < self.far[k] - self.nearer:
                mid = sorted(h)[len(h) // 2]
                if self.min_mm <= mid <= self.max_mm:
                    a = (k + 0.5) * step
                    new.append((scan.ox + mid * math.cos(a), scan.oy + mid * math.sin(a)))
        # ---- neighbouring points are one thing (two legs, a skirt)
        groups = []
        for p in new:
            mine = [g for g in groups if any(math.hypot(p[0] - q[0], p[1] - q[1]) < self.join for q in g)]
            if mine:
                for g in mine[1:]:
                    mine[0].extend(g)
                groups = [g for g in groups if not any(g is m for m in mine[1:])]
                mine[0].append(p)
            else:
                groups.append([p])
        found = []
        for g in groups:
            xs, ys = [p[0] for p in g], [p[1] for p in g]
            if len(g) >= self.min_bins and math.hypot(max(xs) - min(xs), max(ys) - min(ys)) <= self.max_width:
                found.append((sum(xs) / len(g), sum(ys) / len(g)))
        # ---- which of them is the person: the one that arrived last
        t, here = scan.t, []
        for x, y in found:
            old = [th for th in self.things if math.hypot(x - th[0], y - th[1]) < self.same]
            if old:
                old[0][0], old[0][1], old[0][3] = x, y, t
                here.append(old[0])
            else:
                self.things.append([x, y, t, t])
                here.append(self.things[-1])
        self.things = [th for th in self.things if t - th[3] <= self.forget]
        if not here:
            self.note = "walk to a spot in clear view of the robot, and hold still"
            return None
        who = max(here, key=lambda th: th[2])
        self.note = "holding still" if len(here) == 1 else "more than one thing has moved - taking the newest"
        return who[0], who[1]


class MountCalibrator(object):
    """Finds which of the lidar's angles faces the robot's front, without
    turning a wheel, by comparing the lidar with the front distance sensor.

    A sample is a pair taken while the robot stands still: the lidar's ranges
    in its own frame, and the distance sensor's reading.  That sensor reports
    the nearest thing inside its ~25 deg beam.  For the lidar angle that really
    faces forward, the lidar's nearest return in the same window is the same
    distance plus the fixed gap between the two sensors - whichever way the
    robot is facing.  With the robot turned to several headings (by hand is
    fine) only one angle fits all the pairs."""
    HEADING_STEP = 15.0          # one sample per this much heading
    MIN_SAMPLES = 8
    TOF_MM = (100.0, 1400.0)     # distance-sensor readings worth comparing
    WINDOW_DEG = 10              # half-width of the distance sensor's beam, as the lidar sees it
    GAP_MM = (-80.0, 260.0)      # plausible lidar-to-sensor gaps along the robot's axis
    GOOD_MM = 45.0               # the fit must be this close...
    CLEAR_RATIO = 1.5            # ...and this much better than any other direction

    def __init__(self, sensor_ahead_mm, clockwise=True):
        self.sensor_ahead, self.clockwise = sensor_ahead_mm, clockwise
        self.samples = {}        # heading bucket -> (window minimum per lidar degree, tof_mm)
        self.result = None

    def wanted(self, heading):
        return int((heading % 360.0) / self.HEADING_STEP) not in self.samples

    def add(self, profile, tof_mm, heading):
        """Store one pair; False if it is not usable or this heading is covered."""
        if tof_mm is None or not (self.TOF_MM[0] <= tof_mm <= self.TOF_MM[1]) or not self.wanted(heading):
            return False
        if sum(1 for r in profile if r > 0) < 120:
            return False                               # too sparse a scan to compare
        w, win = self.WINDOW_DEG, []
        for a in range(360):
            near = [profile[(a + d) % 360] for d in range(-w, w + 1)]
            near = [r for r in near if r > 0]
            win.append(min(near) if len(near) > w else 0.0)
        self.samples[int((heading % 360.0) / self.HEADING_STEP)] = (win, float(tof_mm))
        return True

    def _fit(self, a):
        """How well lidar angle `a` explains the pairs: (mean error mm, gap mm) or None."""
        diffs = sorted(win[a] - tof for win, tof in self.samples.values() if win[a] > 0)
        if len(diffs) < max(self.MIN_SAMPLES - 2, 0.75 * len(self.samples)):
            return None
        gap = min(max(diffs[len(diffs) // 2], self.GAP_MM[0]), self.GAP_MM[1])
        errs = sorted(abs(d - gap) for d in diffs)
        errs = errs[:max(1, int(len(errs) * 0.8))]      # objects only one sensor sees: drop the worst fifth
        return sum(errs) / len(errs), gap

    def solve(self):
        """Fit all pairs.  Returns a dict (also kept in .result) with `ok`; when ok,
        `mount` is the Mount to use.  None until there are enough headings."""
        if len(self.samples) < self.MIN_SAMPLES:
            return None
        fits = [self._fit(a) for a in range(360)]
        cands = [(f[0], a) for a, f in enumerate(fits) if f is not None]
        if not cands:
            return None
        cost, a = min(cands)
        others = [c for c, b in cands if min((b - a) % 360, (a - b) % 360) > 30]
        rival = min(others) if others else 1e9
        # sub-degree angle: bottom of a parabola through the best fit and its neighbours
        fine = float(a)
        lo, hi = fits[(a - 1) % 360], fits[(a + 1) % 360]
        if lo is not None and hi is not None:
            den = lo[0] - 2.0 * cost + hi[0]
            if den > 1e-6:
                fine = a + max(-0.5, min(0.5, 0.5 * (lo[0] - hi[0]) / den))
        gap = fits[a][1]
        ok = cost <= self.GOOD_MM and rival >= self.CLEAR_RATIO * cost + 10.0
        yaw = fine if self.clockwise else -fine
        self.result = {"ok": ok, "n": len(self.samples), "error_mm": round(cost, 1),
                       "rival_mm": round(min(rival, 9999.0), 1), "front_deg": round(fine, 1), "gap_mm": round(gap),
                       "mount": Mount(self.sensor_ahead - gap, 0.0, (yaw + 180.0) % 360.0 - 180.0,
                                      self.clockwise, True, "calibration")}
        return self.result


class SensorAim(object):
    """Watches, while the robot is in use, that the front distance sensor still
    looks straight ahead.  The sensor sits on a small bracket that is easily
    pushed aside; turned 20 degrees it reports things beside the path as "ahead"
    and misses a low obstacle that is really in the way.

    Each pair is one lidar revolution and the sensor's reading at the same
    moment.  For every direction the sensor might be looking (SPAN either side
    of straight ahead, + = left) the lidar tells what stands that way; only the
    true direction fits the readings from many different places and headings.
    Things the lidar cannot see (lower than its plane) fit no direction and are
    left out."""
    SPAN, STEP = 40.0, 2.0       # directions tried
    WINDOW_DEG = 10.0            # half-width of the sensor's beam, as the lidar sees it
    TOF_MM = (120.0, 1300.0)     # readings worth comparing
    CAP_MM = 400.0               # a miss counts as this much at most
    FIT_MM = 150.0               # a pair must fit some direction this well, and...
    CONTRAST_MM = 200.0          # ...tell directions apart by this much
    PLACE_MM, HEADING_STEP = 150.0, 10.0     # one pair per place and heading...
    REFRESH_S = 30.0             # ...replaced when the robot is there again this much later
    MIN_SAMPLES, MIN_HEADINGS, MAX_SAMPLES = 24, 6, 160
    RECENT, MOVED_DEG = 30, 10.0 # the newest pairs alone say this much else: the sensor has been moved
    GAP_MM = 60.0                # a fixed disagreement between the two sensors up to this much is allowed for
    GOOD_MM = 70.0               # the best direction must fit this well...
    CLEAR_RATIO, CLEAR_DEG = 1.4, 20.0   # ...and this much better than any direction this far from it
    OFF_DEG = 10.0               # farther than this from straight ahead = report it

    def __init__(self, sensor_ahead_mm):
        self.ahead = sensor_ahead_mm
        self.dirs = [-self.SPAN + k * self.STEP for k in range(int(round(2 * self.SPAN / self.STEP)) + 1)]
        self.samples = {}        # (place, heading) -> (serial, tof_mm, lidar range along each direction; 0 = nothing, t)
        self._serial = 0
        self._useless = {}       # (place, heading) -> when a pair from there last told nothing
        self.result = None       # the last fit
        self.verdict = None      # the last fit that was conclusive

    def reset(self):
        self.samples, self._useless, self.result, self.verdict = {}, {}, None, None

    def add(self, scan, tof_mm, x, y, yaw, t=0.0):
        """One pair, taken at time t with the robot at (x, y, yaw); False when it is
        not usable or this place and heading are covered already."""
        if tof_mm is None or not (self.TOF_MM[0] <= tof_mm <= self.TOF_MM[1]):
            return False
        key = (int(round(x / self.PLACE_MM)), int(round(y / self.PLACE_MM)), int((yaw % 360.0) / self.HEADING_STEP))
        been = self.samples.get(key)
        if (been is not None and t - been[3] < self.REFRESH_S) or t - self._useless.get(key, -1e9) < self.REFRESH_S:
            return False
        h = math.radians(yaw)
        sx, sy = x + self.ahead * math.cos(h), y + self.ahead * math.sin(h)
        n, w = len(self.dirs), self.WINDOW_DEG
        near = [0.0] * n
        for px, py in scan.pts:
            dx, dy = px - sx, py - sy
            d = math.hypot(dx, dy)
            if d < 40.0:
                continue
            off = (math.degrees(math.atan2(dy, dx)) - yaw + 180.0) % 360.0 - 180.0
            if abs(off) > self.SPAN + w:
                continue
            lo = max(0, int(math.ceil((off - w + self.SPAN) / self.STEP)))
            hi = min(n - 1, int(math.floor((off + w + self.SPAN) / self.STEP)))
            for k in range(lo, hi + 1):
                if near[k] == 0.0 or d < near[k]:
                    near[k] = d
        errs = [min(abs(r - tof_mm), self.CAP_MM) if r > 0 else self.CAP_MM for r in near]
        if min(errs) > self.FIT_MM or max(errs) - min(errs) < self.CONTRAST_MM:
            if len(self._useless) > 400:
                self._useless = {}
            self._useless[key] = t
            return False                    # the lidar does not see it at all / the same whichever way it looks
        self._serial += 1
        self.samples[key] = (self._serial, float(tof_mm), near, t)
        if len(self.samples) > self.MAX_SAMPLES:
            del self.samples[min(self.samples, key=lambda q: self.samples[q][0])]
        return True

    def solve(self):
        """Where the sensor looks: a dict (also kept in .result, and in .verdict
        when it is conclusive) with `known`; when known, `deg` from straight ahead
        (+ = left) and `off` = it should be straightened.  None until there are
        enough pairs."""
        res = self._fit(self.samples)
        if res is not None and len(self.samples) >= self.RECENT + 10:
            keys = sorted(self.samples, key=lambda q: self.samples[q][0])[-self.RECENT:]
            new = self._fit({q: self.samples[q] for q in keys})
            if new is not None and new["known"] and (not res["known"] or abs(new["deg"] - res["deg"]) >= self.MOVED_DEG):
                # somebody turned the sensor (to straighten it, with luck): what was
                # measured before says nothing about where it looks now
                self.samples, res = {q: self.samples[q] for q in keys}, new
        self.result = res
        if res is not None and res["known"]:
            self.verdict = res
        return res

    def _fit(self, samples):
        if len(samples) < self.MIN_SAMPLES or len(set(k[2] for k in samples)) < self.MIN_HEADINGS:
            return None
        rows = [(tof, near) for _, tof, near, _ in samples.values()]
        keep = max(1, int(len(rows) * 0.75))            # things only one sensor sees: drop the worst quarter
        cost = []
        for k in range(len(self.dirs)):
            # the two sensors may disagree by a fixed amount (where exactly the sensor sits, its zero point)
            diffs = sorted(near[k] - tof for tof, near in rows if near[k] > 0)
            gap = max(-self.GAP_MM, min(self.GAP_MM, diffs[len(diffs) // 2])) if len(diffs) >= keep else 0.0
            errs = sorted(min(abs(near[k] - tof - gap), self.CAP_MM) if near[k] > 0 else self.CAP_MM
                          for tof, near in rows)
            cost.append(sum(errs[:keep]) / keep)
        k = min(range(len(cost)), key=lambda q: cost[q])
        # the beam is wide, so a range of directions fits about equally well: take the
        # middle of that range (where the fit rises past `level` on either side)
        level = cost[k] + max(15.0, 0.5 * cost[k])
        edge = []
        for step in (-1, 1):
            q = k
            while 0 <= q + step < len(cost) and cost[q + step] <= level:
                q += step
            at = self.dirs[q]
            if 0 <= q + step < len(cost):
                at += step * self.STEP * (level - cost[q]) / (cost[q + step] - cost[q])
            edge.append(at)
        fine = 0.5 * (edge[0] + edge[1])
        k = min(range(len(cost)), key=lambda q: abs(self.dirs[q] - fine))
        others = [c for q, c in enumerate(cost) if abs(self.dirs[q] - self.dirs[k]) >= self.CLEAR_DEG]
        rival = min(others) if others else 1e9
        ahead = min(c for q, c in enumerate(cost) if abs(self.dirs[q]) <= 4.0)
        known = cost[k] <= self.GOOD_MM and rival >= self.CLEAR_RATIO * cost[k] + 15.0 and 0 < k < len(cost) - 1
        return {"known": known, "deg": round(fine, 1), "n": len(rows), "fit_mm": round(cost[k]),
                "ahead_fit_mm": round(ahead), "off": bool(known and abs(fine) >= self.OFF_DEG)}
