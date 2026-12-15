"""CareBot navigation planner: find the patient (a person) and drive to them
while avoiding obstacles.

Pure Python (no hardware, no numpy) so the exact same code runs on the robot
and in tools/sim.py.  Every decision is written to `reason` / `events` so the
dashboard can show *why* the robot does what it does.

How it finds a path
  * The camera gives the patient's bearing (+ a rough distance from the box
    height).  Combined with the IMU heading and wheel odometry this becomes an
    estimated patient position in room coordinates, so the robot keeps going
    the right way while the camera looks elsewhere (scanning, detouring).
  * Every distance-sensor reading becomes a point in a short-term obstacle
    memory (LocalMap).  Each step the robot picks the corridor closest to the
    patient's direction that has no remembered obstacle in it, so it curves
    around things instead of stopping at every one.
  * If something still ends up close in front (or every corridor is blocked),
    it stops, scans the sensor across +/-90 deg and drives through the best gap.
  * With a lidar (Inputs.lidar) the same machinery gets better data: every
    revolution goes into the obstacle memory (all around, not just one beam),
    "how far is it clear ahead" is the nearer of the distance sensor and the
    lidar across the robot's full width, the patient's distance is measured by
    the lidar along the camera's bearing, and the gap is picked from the scan
    at once instead of turning to look.  The distance sensor keeps the last
    word on low things the lidar's plane passes over.  Without a lidar (or when
    it stops answering) everything works as before.

States
  IDLE      waiting for Start
  SEARCH    rotate in 40-degree steps, holding still at each step so the
            camera gets a sharp frame
  APPROACH  drive toward the patient along the best free corridor
  AVOID     back up if needed -> scan +/-90 deg -> pick a gap -> detour
  ARRIVED   patient within ARRIVE_MM straight ahead; follow if they walk off
  LOST      full turn without seeing anyone; wait, then search again
  STUCK     no free gap anywhere; wait, then rescan
  HALTED    safety stop (lifted/tipped, low battery); needs Stop -> Start
  HOME      back at the dispenser after a delivery: turn to face the room, done

Going back to the dispenser (go_home)
  The dispenser is where the map starts: the spot and direction the robot had
  when it was switched on (or "Reset map" was pressed).  The drive back uses the
  same APPROACH / AVOID machinery with that fixed point as the goal instead of
  a person, so everything on the way - people too - is driven around.  The
  robot knows the way only from its wheels and IMU, so it ends up 10-30 cm
  from the mark.
"""

import heapq
import math
from collections import deque

WHEEL_DIAMETER_MM = 66.5
WHEEL_BASE_MM = 117.0
WHEEL_CIRC_MM = math.pi * WHEEL_DIAMETER_MM


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def sign(x):
    return (x > 0) - (x < 0)


def wheel_dps(v_mm_s, w_deg_s):
    """Forward speed + turn rate (CCW +) -> (left, right) wheel speeds in deg/s."""
    half = math.radians(w_deg_s) * WHEEL_BASE_MM / 2.0
    k = 360.0 / WHEEL_CIRC_MM
    return (v_mm_s - half) * k, (v_mm_s + half) * k


class Target(object):
    """One sighting of the patient by the camera."""
    __slots__ = ("seen_t", "bearing", "world_heading", "conf", "dist_mm", "truncated")

    def __init__(self, seen_t, bearing, world_heading, conf, dist_mm=None, truncated=False):
        self.seen_t = seen_t                # capture time of the frame
        self.bearing = bearing              # deg, + = left of image centre
        self.world_heading = world_heading  # robot heading at capture + bearing
        self.conf = conf
        self.dist_mm = dist_mm              # camera-to-person estimate (None = unknown)
        self.truncated = truncated          # box cut off by the image edge


class Inputs(object):
    """Snapshot of everything the planner may use for one step."""

    def __init__(self, **kw):
        self.t = 0.0
        self.running = False
        self.tof_mm = None          # distance reading (mm), None if sensor failed
        self.tof_age = 0.0          # seconds since the last good reading
        self.lidar = None           # newest lidar.Scan (room coordinates); None = no usable lidar
        self.lidar_age = 0.0        # seconds since that scan was finished
        self.x = 0.0                # odometry position (mm)
        self.y = 0.0
        self.yaw = 0.0              # heading, deg CCW+
        self.tilt = 0.0             # deg from level
        self.bump = 0.0             # m/s^2 of a collision spike just felt (0 = none)
        self.odo_mm = 0.0           # signed distance driven (encoders)
        self.target = None          # latest Target (may be old)
        self.uwb = None             # (x, y, t): the patient's UWB tag in the robot's map, None = no tag
        self.det_frame_t = 0.0      # capture time of the newest frame the detector finished
        self.visual_obstacles = []  # [(heading_lo, heading_hi, label)] seen by the camera
        self.battery = 12.0
        self.undervolt = False      # the Pi reports its supply dipping right now
        self.motors_on = True       # False = dry run: plan and explain, wheels never turn
        self.__dict__.update(kw)


class LocalMap(object):
    """Short-term memory of obstacle points (room mm) seen by the distance sensor
    and the lidar.  Points expire after keep_s and are erased when the sensor
    that saw them later sees past them (the obstacle moved away).  The two
    sensors look at different heights, so each clears only its own points."""
    TOF, LIDAR = 0, 1

    def __init__(self, keep_s=60.0, max_pts=900, merge_mm=40.0):
        self.keep_s, self.max_pts, self.merge_mm = keep_s, max_pts, merge_mm
        self.pts = []                       # [x, y, t, source]
        self._cell = {}                     # (cell x, cell y, source) -> its point, for merging

    def _key(self, x, y, src):
        return int(x // self.merge_mm), int(y // self.merge_mm), src

    def _keep(self, keep):
        if len(keep) != len(self.pts):
            self.pts = keep
            self._cell = dict((self._key(p[0], p[1], p[3]), p) for p in keep)

    def update(self, t, sx, sy, heading, r_mm, max_mm, add=True, spread_deg=9.0, depth_mm=200.0):
        """Fold in one reading r_mm from the sensor at (sx, sy) facing heading.
        The beam is ~25 deg wide and reports the nearest thing anywhere in it,
        so a close reading is stored as an arc across the beam, plus a "shadow"
        depth_mm behind it (obstacles have depth; the forward-only beam never
        sees their sides).  Shadow points are erased if the beam later sees
        through them."""
        if r_mm is None:
            return
        r_mm = min(r_mm, max_mm)
        keep = []
        for p in self.pts:
            if t - p[2] > self.keep_s:
                continue
            if p[3] == self.TOF:
                dx, dy = p[0] - sx, p[1] - sy
                d = math.hypot(dx, dy)
                if 1.0 < d < r_mm - 120.0 and abs(wrap180(math.degrees(math.atan2(dy, dx)) - heading)) < 8.0:
                    continue                # the beam sees past it: obstacle is gone
            keep.append(p)
        self._keep(keep)
        if add and r_mm < max_mm:
            close = r_mm < 1200
            for off in ((-spread_deg, 0.0, spread_deg) if close else (0.0,)):
                h = math.radians(heading + off)
                for d in ((r_mm, r_mm + depth_mm) if close else (r_mm,)):
                    self._add(sx + d * math.cos(h), sy + d * math.sin(h), t)

    def add_scan(self, t, scan, skip=None, skip_r=0.0):
        """Fold in one lidar revolution.  Its returns are remembered; remembered
        lidar points that this scan sees past are dropped.  Where the lidar got
        no return it knows nothing, so points there stay until they expire.
        Nothing is kept within skip_r of `skip` (the patient is not an obstacle)."""
        ox, oy, bins = scan.ox, scan.oy, scan.bins
        nb = len(bins)
        k = nb / 360.0
        keep = []
        for p in self.pts:
            if t - p[2] > self.keep_s:
                continue
            if p[3] == self.LIDAR:
                if skip is not None and math.hypot(p[0] - skip[0], p[1] - skip[1]) < skip_r:
                    continue
                dx, dy = p[0] - ox, p[1] - oy
                r = bins[int((math.degrees(math.atan2(dy, dx)) % 360.0) * k) % nb]
                if r > 150.0 and math.hypot(dx, dy) < r - 150.0:
                    continue                # the lidar sees past it: obstacle is gone
            keep.append(p)
        self._keep(keep)
        for x, y in scan.pts:
            if skip is None or math.hypot(x - skip[0], y - skip[1]) >= skip_r:
                self._add(x, y, t, self.LIDAR)

    def _add(self, x, y, t, src=0):
        key = self._key(x, y, src)
        p = self._cell.get(key)
        if p is not None:
            p[0], p[1], p[2] = (p[0] + x) / 2.0, (p[1] + y) / 2.0, t
            return
        p = [x, y, t, src]
        self.pts.append(p)
        self._cell[key] = p
        if len(self.pts) > self.max_pts:
            old = self.pts.pop(0)
            self._cell.pop(self._key(old[0], old[1], old[3]), None)

    def forget_near(self, x, y, radius, src=None):
        """Drop the points within radius of (x, y); with src, only that sensor's."""
        self._keep([p for p in self.pts if math.hypot(p[0] - x, p[1] - y) > radius
                    or (src is not None and p[3] != src)])

    def near(self, x, y, radius):
        """The points within `radius` of (x, y) (a square, for speed): corridor
        checks only need these, not every wall the lidar has seen."""
        return [p for p in self.pts if abs(p[0] - x) < radius and abs(p[1] - y) < radius]

    def first_hit(self, x, y, heading, length, half_w, pts=None):
        """Distance along a corridor (from x,y toward heading) to the nearest
        remembered point inside it, or None if the corridor is clear."""
        h = math.radians(heading)
        c, s = math.cos(h), math.sin(h)
        best = None
        for p in (self.pts if pts is None else pts):
            dx, dy = p[0] - x, p[1] - y
            along = dx * c + dy * s
            if 0.0 < along <= length and abs(-dx * s + dy * c) < half_w:
                if best is None or along < best:
                    best = along
        return best


def astar_path(pts, start, goal, inflate, cell=100.0, margin=1500.0, max_cells=90, stop_mm=0.0):
    """Shortest path from start to goal (room mm) on an occupancy grid made from
    obstacle points, each inflated by `inflate` (robot half-width + margin), with
    a soft cost band around them so the path keeps some distance.  Unseen space
    counts as free.  Returns a list of (x, y) waypoints, or None if no path."""
    x0 = min(start[0], goal[0]) - margin
    y0 = min(start[1], goal[1]) - margin
    nx = min(max_cells, int((max(start[0], goal[0]) + margin - x0) / cell) + 1)
    ny = min(max_cells, int((max(start[1], goal[1]) + margin - y0) / cell) + 1)

    def to_cell(p):
        return (clamp(int((p[0] - x0) / cell), 0, nx - 1), clamp(int((p[1] - y0) / cell), 0, ny - 1))

    hard = int(math.ceil(inflate / cell))
    soft = hard + 2
    stencil_hard, stencil_soft = [], []
    for dx in range(-soft, soft + 1):
        for dy in range(-soft, soft + 1):
            d = math.hypot(dx, dy) * cell
            if d <= inflate:
                stencil_hard.append((dx, dy))
            elif d <= inflate + 2 * cell:
                stencil_soft.append((dx, dy))
    occupied = set()
    for px, py in pts:
        cx, cy = int(math.floor((px - x0) / cell)), int(math.floor((py - y0) / cell))
        if -soft <= cx < nx + soft and -soft <= cy < ny + soft:
            occupied.add((cx, cy))
    cost = {}
    for cx, cy in occupied:                             # keep-away band first...
        for dx, dy in stencil_soft:
            cost[(cx + dx, cy + dy)] = 3.0
    for cx, cy in occupied:                             # ...then blocked cells on top
        for dx, dy in stencil_hard:
            cost[(cx + dx, cy + dy)] = None
    s, g = to_cell(start), to_cell(goal)
    for dx in (-1, 0, 1):                               # never trapped in our own cell
        for dy in (-1, 0, 1):
            cost.pop((s[0] + dx, s[1] + dy), None)
    stop_cells = stop_mm / cell
    openq = [(0.0, 0.0, s)]
    came, gbest = {s: None}, {s: 0.0}
    found = None
    while openq:
        _, gc, cur = heapq.heappop(openq)
        if gc > gbest.get(cur, 1e18):
            continue
        if math.hypot(cur[0] - g[0], cur[1] - g[1]) <= max(1.0, stop_cells):
            found = cur
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            n = (cur[0] + dx, cur[1] + dy)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny):
                continue
            extra = cost.get(n, 0.0)
            if extra is None:
                continue
            ng = gc + (1.4142 if dx and dy else 1.0) + extra
            if ng < gbest.get(n, 1e18):
                gbest[n], came[n] = ng, cur
                h = math.hypot(n[0] - g[0], n[1] - g[1])
                heapq.heappush(openq, (ng + h, ng, n))
    if found is None:
        return None
    path = []
    while found is not None:
        path.append((x0 + (found[0] + 0.5) * cell, y0 + (found[1] + 0.5) * cell))
        found = came[found]
    path.reverse()
    return path


class Planner(object):
    def __init__(self, cfg):
        self.c = cfg
        self.state, self.phase = "IDLE", ""
        self.reason = "Press Start"
        self.events = deque(maxlen=80)     # (t, state, phase, reason)
        self.map = LocalMap(cfg.MAP_KEEP_S)
        self.goal = None                   # current heading toward the patient (deg)
        self.goal_dist = None              # sensor-to-patient distance estimate (mm)
        self.goal_t = -1e9                 # capture time of the last sighting
        self.goal_seen_heading = None
        self.goal_truncated = False
        self.person_xy = None              # estimated patient position (room mm)
        self.test_goal = None              # obstacle test: fixed point to reach (room mm), no person
        self.home = (0.0, 0.0, 0.0)        # the dispenser: where the map starts (x, y mm, heading deg)
        self.returning = False             # driving back to the dispenser (test_goal = that point)
        self.done_request = False          # back at the dispenser: app should switch "running" off
        self._patient_was = None           # (position, heading) of the patient when the robot left them
        self.corridor = None               # (heading, length) the robot is following
        self.path = None                   # A* waypoints to the patient (room mm)
        self._path_t = -1e9
        self.scan = None                   # last gap scan, for the dashboard radar
        self.prefer_side = 0
        self.prefer_until = 0.0
        self.avoid_count = 0
        self.trial_t0 = None
        self.trials = []                   # {"time_s", "success", "dist_mm"}
        self.halt_request = False          # app should switch "running" off
        self.power_paused = False          # low battery / Pi power dip: motors paused, run continues
        self._power_pause_t = None
        self._power_ok_t = None
        self.v, self.w = 0.0, 0.0          # last command (mm/s, deg/s)
        self.person_ahead = False
        self.note = ""
        self._p = {}                       # scratch for the current state
        self._odo_hist = deque(maxlen=200)
        self._pose_hist = deque(maxlen=400)  # (t, x, y, yaw)
        self._visual = []
        self._lid = None                   # this step's lidar scan (None = none usable)
        self._lidar_n = -1                 # number of the last scan put into the map
        self.lidar_front = None            # how far the lidar finds the way ahead clear (mm)
        self.goal_src = None               # where the patient's distance comes from: "camera" / "lidar" / "sensor" / "uwb"
        self._lidar_fix_t = -1e9           # camera frame time of the last sighting the lidar measured
        self.uwb_t = -1e9                  # time of the last usable UWB position
        self._raw_ok, self._raw = False, 0.0   # the distance sensor on its own
        self.covered = False               # the distance sensor reads something the robot carries along
        self._cover_t = self._cover_seen_t = -1e9
        self._probe, self._probe_last = [], None   # a reading only the distance sensor has, followed as the robot moves
        self._proven = False               # ...and seen to stand still in the room
        self._probe_open = False           # ...it did not recede, but the lidar has not confirmed the move yet
        self._unproven = False             # ...near, and not (yet) seen to stand still in the room
        self._near = None                  # remembered points near the robot (this step)
        self._snap_map = (-1e9, [])

    # ----------------------------------------------------------------- helpers
    def _text(self, reason):
        """On the way back the same manoeuvres head for the dispenser, not the patient."""
        if self.returning:
            for a, b in (("the patient", "the dispenser"), ("Patient", "Dispenser"), ("patient", "dispenser")):
                reason = reason.replace(a, b)
        return reason

    def _go(self, state, phase, reason, t):
        if state != self.state:
            self._p = {}
        reason = self._text(reason)
        self.state, self.phase, self.reason = state, phase, reason
        self.events.append((round(t, 2), state, phase, reason))

    def _say(self, reason):
        self.reason = self._text(reason)

    def _turn_to(self, heading, yaw):
        """In-place turn toward heading. Returns (w, done)."""
        err = wrap180(heading - yaw)
        if abs(err) <= self.c.HEADING_TOL:
            return 0.0, True
        w = clamp(self.c.K_TURN * err, -self.c.TURN_MAX_DEG_S, self.c.TURN_MAX_DEG_S)
        if abs(w) < self.c.TURN_MIN_DEG_S:
            w = math.copysign(self.c.TURN_MIN_DEG_S, err)
        return w, False

    def _speed_for_clearance(self, tof_ok, tof):
        c = self.c
        if not tof_ok:
            return 0.0
        f = clamp((tof - c.STOP_MM) / float(c.SLOW_MM - c.STOP_MM), 0.0, 1.0)
        return c.MIN_MM_S + (c.CRUISE_MM_S - c.MIN_MM_S) * f

    def _half_width(self):
        return self.c.ROBOT_HALF_WIDTH_MM + self.c.SIDE_MARGIN_MM

    def _pose_at(self, ts):
        best = None
        for h in self._pose_hist:
            if h[0] <= ts:
                best = h
            else:
                break
        return best

    def _turn_rate_at(self, ts, half=0.25):
        """Turn rate (deg/s) around time ts; sightings taken mid-spin are blurry
        and their heading is uncertain, so they are ignored."""
        a = b = None
        for h in self._pose_hist:
            if h[0] <= ts - half:
                a = h
            if b is None and h[0] >= ts + half:
                b = h
        if a is None or b is None or b[0] <= a[0]:
            return 0.0
        return wrap180(b[3] - a[3]) / (b[0] - a[0])

    def _sensor_xy(self, x, y, yaw):
        h = math.radians(yaw)
        return x + self.c.SENSOR_AHEAD_MM * math.cos(h), y + self.c.SENSOR_AHEAD_MM * math.sin(h)

    def _hit(self, x, y, heading, length, half_w):
        """LocalMap.first_hit over the points near the robot only (all a corridor
        from the robot can reach), so the lidar's far walls cost nothing here."""
        return self.map.first_hit(x, y, heading, length, half_w, self._near)

    # ----------------------------------------------------------------- lidar
    def _lidar_clear(self, i, heading, half_w):
        """How far the lidar finds the way clear from the robot's front toward
        `heading`, across a corridor half_w wide, in the distance sensor's terms
        (mm from where the sensor is once the robot faces that way, capped at
        TOF_MAX_MM)."""
        c = self.c
        sx, sy = self._sensor_xy(i.x, i.y, heading)
        hit = self._lid.free_along(sx, sy, heading, half_w, c.TOF_MAX_MM)
        return float(c.TOF_MAX_MM) if hit is None else hit

    def _lidar_person(self, sx, sy, tg):
        """The camera gives the patient's direction well but their distance only
        roughly (from the height of the box).  The lidar measures along that
        direction to a few cm: take its nearest return there, as long as it
        agrees with the camera (same test as _person_is_ahead: a return much
        nearer than the camera's estimate is something standing in between)."""
        c = self.c
        if self._lid is None or not tg.dist_mm or self.test_goal is not None:
            return None
        # (the camera's distance is the nearer of two estimates, so it errs on the
        # near side: what the lidar finds clearly nearer still is in front of them)
        ratio, half = 0.75, c.LIDAR_PERSON_HALF_DEG
        if self._visual_cost(tg.world_heading) > 0:
            ratio = 0.85
        elif tg.truncated:
            # The picture ends at the patient's waist or knees: they are near, and a
            # box of their legs alone says no more than "nearer than this".  Legs
            # that near are also wider than the usual window, with a gap between them.
            seen = self._lidar_track(sx, sy, tg)
            if seen is not None:
                return seen
            ratio, half = 0.25, 2.0 * c.LIDAR_PERSON_HALF_DEG
        seen = self._lid.nearest(sx, sy, tg.world_heading, half,
                                 max(200.0, ratio * tg.dist_mm - 100.0), 1.35 * tg.dist_mm + 250.0)
        return seen if seen is not None else self._lidar_track(sx, sy, tg)

    def _lidar_track(self, sx, sy, tg):
        """Close up the camera sees less and less of the patient and its distance
        gets worse - but a moment ago the lidar (or the distance sensor) placed
        them.  If the camera still sees them that way, they are what the lidar
        finds nearest to that spot now: people do not jump."""
        c = self.c
        if (self.goal_src not in ("lidar", "sensor") or self.person_xy is None
                or tg.seen_t - self._lidar_fix_t > c.TARGET_FRESH_S):
            return None
        px, py = self.person_xy
        if abs(wrap180(math.degrees(math.atan2(py - sy, px - sx)) - tg.world_heading)) > 15.0:
            return None                          # the camera's person is somewhere else
        best = None
        for qx, qy in self._lid.pts:
            d = math.hypot(qx - px, qy - py)
            if d <= 350.0 and (best is None or d < best[0]):
                best = (d, qx, qy)
        return None if best is None else (math.hypot(best[1] - sx, best[2] - sy), best[1], best[2])

    def _lidar_sees_patient_spot(self):
        """Close up the camera often loses the patient (it sees shins).  Is something
        still standing where the lidar or the distance sensor last measured them?"""
        if (self._lid is None or self.person_xy is None or self.test_goal is not None
                or self.goal_src not in ("lidar", "sensor")):
            return False
        px, py = self.person_xy
        return any(math.hypot(qx - px, qy - py) <= 300.0 for qx, qy in self._lid.pts)

    def _lidar_bins(self, i, center, tof):
        """A gap scan without turning: for every scan direction, how far the lidar
        finds a robot-wide corridor clear.  Straight ahead the distance sensor's
        (fused) reading counts too - it sees low things the lidar passes over."""
        c, bins = self.c, {}
        for a in range(-c.SCAN_SPAN_DEG, c.SCAN_SPAN_DEG + 1, c.SCAN_BIN_DEG):
            h = wrap180(center + a)
            free = self._lidar_clear(i, h, self._half_width() + c.LIDAR_GAP_EXTRA_MM)
            if abs(wrap180(h - i.yaw)) <= c.SCAN_BIN_DEG / 2.0:
                free = min(free, tof)
            bins[a] = free
        return bins

    # ----------------------------------------------------------------- a covered distance sensor
    @staticmethod
    def _lidar_shift(old, new, yaw):
        """How far the robot really moved along its heading between two lidar
        scans (mm, forward +), from how the ranges to the room changed.  The
        wheels can spin without moving the robot; the room does not move.
        None when too few directions can be compared."""
        if old is None or new is None or old is new or len(old.bins) != len(new.bins):
            return None
        k = 360.0 / len(new.bins)
        num = den = 0.0
        n = 0
        for b in range(len(new.bins)):
            r0, r1 = old.bins[b], new.bins[b]
            if r0 <= 0.0 or r1 <= 0.0 or abs(r1 - r0) > 250.0:
                continue                         # no return, or something else is seen there now
            cs = math.cos(math.radians((b + 0.5) * k - yaw))
            num -= (r1 - r0) * cs
            den += cs * cs
            n += 1
        return num / den if n >= 12 and den > 3.0 else None

    @staticmethod
    def _recede_rate(samples):
        """How much nearer the reading came per mm the robot drove toward it: 1
        for a thing in the room, 0 for one that travels with the robot.  The
        median over all pairs of samples at least 25 mm of travel apart, so a
        few odd readings do not change it; None when there are too few."""
        rates = []
        for j in range(len(samples)):
            for k in range(j + 1, len(samples)):
                d = samples[k][0] - samples[j][0]
                if abs(d) >= 25.0:
                    rates.append((samples[j][1] - samples[k][1]) / d)
        if len(rates) < 6:
            return None
        rates.sort()
        return rates[len(rates) // 2]

    def _sensor_covered(self, i, t, lid, raw_ok, raw, remembered):
        """Is the distance sensor looking at something the robot carries along
        (its own cable hanging in front of it)?

        A thing standing in the room comes nearer by what the robot drives
        toward it and recedes by what the robot backs away.  A reading that
        stays put while the robot moves - the lidar confirming that it did
        move - belongs to the robot.  Such a reading is not an obstacle: the
        sensor is left out (the lidar carries on alone, slowly, as when the
        sensor fails) until it reads clear again, or shows something that does
        stand in the room.  Only for readings the lidar does not share: what
        both see is in the room."""
        c = self.c
        near, probe_mm = getattr(c, "COVER_NEAR_MM", 400), getattr(c, "COVER_PROBE_MM", 60)
        last, self._probe_last = self._probe_last, None
        self._probe_open = self._unproven = False
        if not i.running or not getattr(c, "COVER_CHECK", True):
            self.covered, self._probe = False, []
            return False
        s = self._probe                          # [odometer, reading, lidar scan, heading] while it lasts, oldest first
        lone = raw_ok and lid is not None and raw < near and self.lidar_front > raw + 150.0
        if not lone:
            s = self._probe = []
        else:
            self._probe_last = (i.odo_mm, raw)
            # a jump in the reading is another thing than before; so is what the beam
            # shows after a turn; and what lies far back along the way says little now
            if last is not None and abs((raw - last[1]) + (i.odo_mm - last[0])) > 100.0:
                s = self._probe = []
            while s and (abs(wrap180(i.yaw - s[0][3])) > 15.0 or
                         (len(s) > 2 and abs(i.odo_mm - s[0][0]) > 160.0)):
                s.pop(0)
            if not s:
                self._proven = False
            if s and abs(i.odo_mm - s[-1][0]) < 3.0:
                s[-1] = [i.odo_mm, raw, lid, i.yaw]      # standing: only the newest reading counts
            else:
                s.append([i.odo_mm, raw, lid, i.yaw])
        rate = None
        if s and max(q[0] for q in s) - min(q[0] for q in s) >= probe_mm:
            rate = self._recede_rate(s)
        if rate is not None and rate >= 0.6:
            self._proven = True                  # it stands in the room
        if self.covered:
            if lone:
                self._cover_seen_t = t
            if t - self._cover_seen_t > 1.0 or (lone and self._proven):
                self.covered = False
                self.events.append((round(t, 2), self.state, "SENSOR",
                                    "Distance sensor: what it sees now comes nearer as the robot drives -> that "
                                    "stands in the room -> using the sensor again" if lone else
                                    "Distance sensor reads clear again -> using it"))
            return self.covered
        if not lone:
            return False
        self._unproven = not self._proven
        if rate is None or rate > 0.3:
            return False
        moved = s[-1][0] - s[0][0]
        real = self._lidar_shift(s[0][2], lid, i.yaw) if abs(moved) >= 40.0 else None
        if real is None or sign(moved) * real < 0.35 * abs(moved):
            # Did the robot move at all (wheels slipping)?  No verdict yet - the lidar's
            # picture is a moment old, the next one may tell.
            self._probe_open = True
            return False
        self.covered, self._cover_t, self._cover_seen_t, self._probe = True, t, t, []
        sx, sy = self._sensor_xy(i.x, i.y, i.yaw)
        self.map.forget_near(sx, sy, near + 250.0, LocalMap.TOF)   # what it "saw" around here was the same thing
        self._path_t = -1e9
        why = ("Distance sensor still reads %d mm after the robot %s %d mm, and the lidar sees nothing there "
               "-> the robot carries it along (a cable in front of the sensor?) -> not an obstacle, driving on "
               "the lidar" % (raw, "backed" if moved < 0 else "drove", abs(moved)))
        if self.state == "AVOID" and self._p.get("low"):
            self._carry_on(t, remembered, why)
        else:
            self.events.append((round(t, 2), self.state, "SENSOR", why))
        return True

    def _carry_on(self, t, remembered, why):
        """What stopped the robot turned out not to be in the way: no manoeuvre."""
        self.avoid_count = max(0, self.avoid_count - 1)
        self._go("APPROACH" if remembered else "SEARCH", "", why, t)

    def new_mission(self, t, reason):
        """A new call: keep the obstacle memory and the last path, but treat the
        patient's position as out of date (they may have moved) - the robot looks for
        them again, starting toward where they were, and the path is re-planned to
        their new position as soon as it sees them (also in the middle of a run)."""
        self.clear_goal()                        # (a call on the way back: the patient comes first)
        self.goal_t = -1e9                       # last sighting is stale -> search again
        self.corridor = self.scan = None
        self._path_t = -1e9                      # re-plan right away
        self.prefer_side, self.prefer_until, self.avoid_count = 0, 0.0, 0
        self.power_paused, self._power_ok_t = False, None
        self._power_pause_t = None
        self._odo_hist.clear()
        self.trial_t0 = t
        if self.state not in ("IDLE", "HALTED"):
            self.state = "NEW"                   # force fresh scratch in _go
            self._go("SEARCH", "", reason, t)
        else:
            self.events.append((round(t, 2), "CALL", "", reason))

    def set_test_goal(self, x, y, yaw, dist_mm):
        """Obstacle test: the 'patient' is a fixed point dist_mm straight ahead."""
        h = math.radians(yaw)
        self.clear_goal()
        self.test_goal = (x + dist_mm * math.cos(h), y + dist_mm * math.sin(h))
        self.goal_dist = None

    def dispenser_seen(self, mx, my, t, dock_offset_mm=230.0):
        """The camera saw the marker on the dispenser at map point (mx, my).  On the way
        back this fixes where the dock really is (the wheels' count drifts): the robot
        stops dock_offset_mm short of the marker, along the dock's heading."""
        h = math.radians(self.home[2])
        hx, hy = mx - dock_offset_mm * math.cos(h), my - dock_offset_mm * math.sin(h)
        shift = math.hypot(hx - self.home[0], hy - self.home[1])
        if shift > 1500:                         # far from where the dock should be: a wrong sighting
            return False
        self.home = (hx, hy, self.home[2])
        if self.returning:
            self.test_goal = (hx, hy)
            if shift > 80 and t - getattr(self, "_marker_note_t", -1e9) > 5.0:
                self._marker_note_t = t
                self.events.append((round(t, 2), self.state, self.phase,
                                    "Camera sees the dispenser marker: dock is %d mm from where the wheels "
                                    "put it -> heading for the marker" % shift))
        return True

    def go_home(self, t, reason):
        """Delivery done: drive back to the dispenser (where the map starts) and face
        the way the robot started.  The fixed-point driving of the obstacle test does
        the work: whatever is on the way, people included, is an obstacle."""
        if not self.returning:                   # where the patient was: the next call starts looking there
            self._patient_was = (self.person_xy, self.goal_seen_heading) if self.test_goal is None else None
        self.returning, self.done_request = True, False
        self.test_goal = (self.home[0], self.home[1])
        self.goal_dist = None
        self.corridor = self.scan = None
        self._path_t = -1e9
        self.prefer_side, self.prefer_until, self.avoid_count = 0, 0.0, 0
        self._odo_hist.clear()
        self.trial_t0 = None                     # not a delivery: no trial is timed
        self._p = {}                             # (not through _go: the reason is about the patient)
        self.state, self.phase, self.reason = "APPROACH", "", reason
        self.events.append((round(t, 2), "APPROACH", "", reason))

    def clear_goal(self):
        """End the obstacle test or the drive back to the dispenser (Stop, a new call,
        or it is done)."""
        if self.returning:
            # the point the robot was heading for was the dispenser, not the patient:
            # put back where the patient was when it left them (out of date, so it
            # will look for them again)
            self.person_xy, self.goal_seen_heading = self._patient_was or (None, None)
            self.goal = self.goal_dist = self.goal_src = None
            self.goal_t, self.path, self._path_t = -1e9, None, -1e9
        self.test_goal, self.returning, self._patient_was = None, False, None

    def _update_goal(self, i, t):
        """Fold a new camera sighting into the estimated patient position."""
        c, tg = self.c, i.target
        if self.test_goal is not None:          # obstacle test: always "seen", never a person
            self.person_xy, self.goal_t, self.goal_truncated = self.test_goal, t, False
            self.goal = math.degrees(math.atan2(self.test_goal[1] - i.y, self.test_goal[0] - i.x))
            self.goal_dist = math.hypot(self.test_goal[0] - i.x, self.test_goal[1] - i.y)
            return
        if tg is not None and tg.conf >= c.PERSON_CONF and tg.seen_t > self.goal_t \
                and abs(self._turn_rate_at(tg.seen_t)) <= c.MAX_SIGHTING_TURN_DEG_S:
            self.goal_t = tg.seen_t
            self.goal_seen_heading = tg.world_heading
            self.goal_truncated = tg.truncated
            pose = self._pose_at(tg.seen_t) or (t, i.x, i.y, i.yaw)
            if tg.dist_mm:
                sx, sy = self._sensor_xy(pose[1], pose[2], pose[3])
                h = math.radians(tg.world_heading)
                nx, ny = sx + tg.dist_mm * math.cos(h), sy + tg.dist_mm * math.sin(h)
                seen = self._lidar_person(sx, sy, tg)
                if seen is not None:                             # measured, not estimated: no smoothing
                    nx, ny, self.goal_src = seen[1], seen[2], "lidar"
                    self._lidar_fix_t = tg.seen_t
                    # what was remembered right there before is the patient, not an obstacle
                    self.map.forget_near(nx, ny, c.PERSON_CLEAR_MM)
                elif self.person_xy and math.hypot(nx - self.person_xy[0], ny - self.person_xy[1]) < 800:
                    nx = (nx + self.person_xy[0]) / 2.0          # smooth small jumps
                    ny = (ny + self.person_xy[1]) / 2.0
                    self.goal_src = "camera"
                else:
                    self.goal_src = "camera"
                # (the box-height distance is too rough to erase remembered
                # obstacles around this spot; that happens only once the
                # distance sensor confirms the patient, in step())
                self.person_xy = (nx, ny)
            else:
                self.person_xy = None
        u = i.uwb
        if u is not None and t - u[2] <= c.UWB_FRESH_S:
            # The tag says where the patient is, also behind furniture and among other
            # people.  A camera/lidar sighting is more exact (the tag is good to ~30 cm),
            # so it is kept while it is recent AND is the person wearing the tag.
            self.uwb_t = u[2]
            # (right beside the robot the tag's half metre of error is no direction at all:
            # there a measured position is kept for as long as the tag does not contradict it)
            near = math.hypot(u[0] - i.x, u[1] - i.y) <= c.UWB_NEAR_MM
            seen_them = (self.person_xy is not None and self.goal_src != "uwb" and
                         (near or t - self.goal_t <= c.UWB_CAMERA_HOLD_S) and
                         math.hypot(self.person_xy[0] - u[0], self.person_xy[1] - u[1]) <= c.UWB_MATCH_MM)
            if not seen_them:
                self.person_xy, self.goal_src, self.goal_truncated = (u[0], u[1]), "uwb", False
        if self.person_xy is not None:
            sx, sy = self._sensor_xy(i.x, i.y, i.yaw)
            self.goal = math.degrees(math.atan2(self.person_xy[1] - i.y, self.person_xy[0] - i.x))
            self.goal_dist = math.hypot(self.person_xy[0] - sx, self.person_xy[1] - sy)
        elif self.goal_seen_heading is not None:
            self.goal, self.goal_dist = self.goal_seen_heading, None

    def _person_is_ahead(self, i, tof_ok, tof, fresh, remembered):
        """Is the thing the distance sensor sees the patient (not an obstacle)?"""
        c = self.c
        if self.test_goal is not None:          # obstacle test: everything ahead is an obstacle
            return False
        if not (tof_ok and self.goal is not None):
            return False
        by_tag = fresh and self.goal_src == "uwb" and self.goal_dist is not None
        off = c.TOF_HALF_FOV + 6
        if by_tag:
            # The tag is good to about half a metre (and is worn on the body, well above
            # the robot): close up that is a wide angle.  Whoever stands in the beam
            # within the tag's error of where the tag is, is the patient - not an
            # obstacle to drive around.
            off = max(off, min(60.0, math.degrees(math.atan2(c.UWB_SLACK_MM, max(self.goal_dist, 1.0)))))
        if abs(wrap180(self.goal - i.yaw)) > off:
            return False
        if by_tag:
            return tof >= self.goal_dist - c.UWB_SLACK_MM
        if fresh:
            if self.goal_dist is None:
                return tof < 1500
            # an obstacle *between* robot and patient reads much shorter than the
            # camera's estimate (+/-20 %); a cut-off box overestimates the distance.
            # If the camera sees a labelled obstacle (chair...) in the beam's
            # direction, demand a much closer match.
            ratio = 0.4 if self.goal_truncated else 0.75     # (0.75 as in _lidar_person)
            if self._visual_cost(i.yaw) > 0:
                ratio = 0.85
            return tof >= ratio * self.goal_dist - 100
        # close up the camera often sees only legs: if the sensor finds something
        # right where the patient was last placed, it is still them
        return (remembered and self.goal_dist is not None and i.t - self.goal_t < 8.0
                and abs(tof - self.goal_dist) < 350)

    def _visual_cost(self, heading):
        for lo, hi, _label in self._visual:
            if wrap180(heading - lo) >= 0 and wrap180(hi - heading) >= 0:
                return self.c.VISUAL_OBSTACLE_COST
        return 0.0

    def _record_trial(self, t, tof):
        if self.trial_t0 is not None:
            el = t - self.trial_t0
            self.trials.append({"time_s": round(el, 1), "success": el <= 120.0, "dist_mm": int(tof)})
            self.trial_t0 = None

    # ----------------------------------------------------------------- main step
    def step(self, i):
        """Returns (left_dps, right_dps)."""
        c, t = self.c, i.t
        self.note = ""
        self._visual = i.visual_obstacles or []
        self._pose_hist.append((t, i.x, i.y, i.yaw))
        lid = self._lid = i.lidar if (i.lidar is not None and i.lidar_age <= c.LIDAR_STALE_S) else None
        self._update_goal(i, t)
        located_t = max(self.goal_t, self.uwb_t)      # camera sighting or UWB tag, whichever is newer
        fresh = (t - located_t) <= c.TARGET_FRESH_S
        remembered = self.goal is not None and (t - located_t) <= c.TARGET_MEMORY_S
        raw_ok = self._raw_ok = i.tof_mm is not None and i.tof_age <= c.TOF_STALE_S
        raw = self._raw = min(i.tof_mm, c.TOF_MAX_MM) if raw_ok else 0.0
        # "tof" from here on is how far the way ahead is clear: the distance sensor's
        # narrow beam, and with a lidar also everything across the robot's width at
        # the lidar's height - whichever is nearer.  Either sensor alone is enough.
        self.lidar_front = None if lid is None else \
            self._lidar_clear(i, i.yaw, c.ROBOT_HALF_WIDTH_MM + c.LIDAR_SIDE_MM)
        if self._sensor_covered(i, t, lid, raw_ok, raw, remembered):
            raw_ok = self._raw_ok = False        # as if it had failed: the lidar carries on alone
        tof_ok = raw_ok or lid is not None
        tof = raw if lid is None else min(raw, self.lidar_front) if raw_ok else self.lidar_front
        self.person_ahead = self._person_is_ahead(i, tof_ok, tof, fresh, remembered)
        sx, sy = self._sensor_xy(i.x, i.y, i.yaw)
        if self.person_ahead and fresh and tof < c.TOF_MAX_MM:
            # the camera sees the patient in the beam: the sensor's distance is far
            # better than the box-height estimate
            h = math.radians(i.yaw)
            px, py = sx + tof * math.cos(h), sy + tof * math.sin(h)
            if self.person_xy:
                px, py = (px + self.person_xy[0]) / 2.0, (py + self.person_xy[1]) / 2.0
            self.person_xy = (px, py)
            self.goal_dist = math.hypot(px - sx, py - sy)
            self.goal_src = "sensor"
            self._lidar_fix_t = max(self._lidar_fix_t, self.goal_t)
            self.map.forget_near(px, py, 250.0)      # the patient is not an obstacle
        if (remembered and not fresh and not self.person_ahead and self.goal_dist is not None
                and self.goal_dist < c.LOST_AT_SPOT_MM
                and t - self.goal_t > (8.0 if self._lidar_sees_patient_spot() else 3.0)):
            self.goal_t = -1e9                 # reached where they were; they are not there
            self.person_xy, remembered = None, False
            self.note = "patient not where last seen"
        # (A near reading only the distance sensor has is remembered once it has been
        # seen to stand in the room - or while the sensor is swept to look for a gap.
        # Until then it may be the robot's own cable, and a cable remembered at every
        # heading the robot faced would wall it in.)
        self.map.update(t, sx, sy, i.yaw, raw if raw_ok else None, c.TOF_MAX_MM,
                        add=not self.person_ahead and not (self._unproven and self.state != "AVOID"))
        if lid is not None and lid.n != self._lidar_n:
            self._lidar_n = lid.n
            person = self.person_xy if (remembered and self.test_goal is None) else None
            self.map.add_scan(t, lid, person, c.PERSON_CLEAR_MM)
        self._near = self.map.near(i.x, i.y, c.LOOKAHEAD_MM + self._half_width() + 100.0)
        self._update_path(i, t)                  # plan in every state: the dashboard always shows it

        if not i.running:
            if self.state != "IDLE":
                self._go("IDLE", "", self.reason if self.state in ("HALTED", "HOME") else "Stopped", t)
            self.halt_request = self.done_request = False
            self.power_paused, self._power_ok_t = False, None
            self._power_pause_t = None
            self.covered, self._probe = False, []
            return self._out(0.0, 0.0)
        if self.state == "HALTED":               # stays halted until Stop -> Start
            self.halt_request = True
            return self._out(0.0, 0.0)
        if self.state == "IDLE":
            self.trial_t0 = t
            self.avoid_count = 0
            self._odo_hist.clear()
            self._go("SEARCH", "", "Started: looking for the patient", t)

        # ---- safety checks that override everything
        if i.tilt > c.TILT_STOP_DEG:
            return self._halt(t, "Robot lifted or tipping (tilt %.0f deg > %d) -> motors off"
                              % (i.tilt, c.TILT_STOP_DEG))
        if i.battery > getattr(c, "BATTERY_MAX_V", 99) and i.motors_on:
            return self._halt(t, "Power input %.1f V is above %.1f V (laptop charger?) -> motors off; "
                                 "the GoPiGo3 is rated 7-12 V" % (i.battery, c.BATTERY_MAX_V))
        # low battery / Pi power dip: pause (motors off at once), carry on when power recovers
        # (only with the motors on: in a dry run nothing moves, so planning never pauses)
        low = i.motors_on and getattr(c, "LOW_BATTERY_PAUSE", True) and \
            i.battery < (c.BATTERY_RESUME_V if self.power_paused else c.BATTERY_MIN_V)
        dip = i.motors_on and i.undervolt and getattr(c, "STOP_ON_UNDERVOLT", True)
        if low or dip:
            self._power_ok_t = None
            if not self.power_paused:
                self._power_pause_t = t
                self.events.append((round(t, 2), self.state, "PAUSED",
                                    "Pi power dipping" if dip else "Battery %.2f V < %.1f V" % (i.battery, c.BATTERY_MIN_V)))
            self.power_paused = True
            self._odo_hist.append((t, i.odo_mm, 0.0))   # paused = not driving (no false "stuck")
            self.note = ("Pi power is dipping -> motors paused to protect the SD card" if dip else
                         "battery %.2f V is too low -> paused until it recovers above %.1f V"
                         % (i.battery, c.BATTERY_RESUME_V))
            return self._out(0.0, 0.0)
        if self.power_paused:                    # power looks fine again: wait a moment, then go on
            if self._power_ok_t is None:
                self._power_ok_t = t
            if t - self._power_ok_t < c.POWER_RESUME_S:
                self._odo_hist.append((t, i.odo_mm, 0.0))
                self.note = "power recovered (%.2f V) -> resuming in a moment" % i.battery
                return self._out(0.0, 0.0)
            self.power_paused = False
            # A safety pause is not time spent attempting the manoeuvre.
            paused_s = t - self._power_pause_t
            for key in ("t0", "look_t", "turn_t", "goto_t", "scan_t", "detour_t", "away_t"):
                if key in self._p:
                    self._p[key] += paused_s
            self._power_pause_t = None
            self.events.append((round(t, 2), self.state, "RESUMED", "Power recovered (%.2f V)" % i.battery))

        self.corridor = None
        handler = getattr(self, "_s_" + self.state.lower())
        v, w = handler(i, t, tof_ok, tof, fresh, remembered)

        # ---- guards applied to every state's command
        if v > 0 and not tof_ok:
            v = 0.0
            self.note = "distance sensor not responding -> no forward driving"
        if v > 0 and tof_ok and not raw_ok:      # lidar only: it misses low things, so go slowly
            v = min(v, c.MIN_MM_S * 1.5)
            self.note = "distance sensor not responding -> creeping on the lidar alone"
        if self.covered:
            self.note = ("distance sensor reads %d mm wherever the robot goes (a cable in front of it?) "
                         "-> not used, driving slowly on the lidar alone" % raw)
        if v > 0 and tof_ok and tof < c.STOP_MM and not self.person_ahead:
            v = 0.0
        if v < 0 and lid is not None:            # the lidar also looks behind: never back into things
            behind = lid.free_along(i.x, i.y, wrap180(i.yaw + 180.0),
                                    c.ROBOT_HALF_WIDTH_MM + c.LIDAR_SIDE_MM, c.LIDAR_REAR_STOP_MM)
            if behind is not None:
                v = 0.0
                self.note = "lidar: something %d mm behind -> not reversing" % behind
        # (with the motors switched off nothing is driven: those steps must not look like
        # "driving without moving" the moment the motors are switched on)
        self._odo_hist.append((t, i.odo_mm, v if i.motors_on else 0.0))
        driving = self.state == "APPROACH" or (self.state == "AVOID" and self.phase == "DETOUR")
        if driving and v > 0 and i.bump > 0:
            self._enter_avoid(i, t, tof_ok, tof, remembered,
                              "IMU felt a bump (%.1f m/s^2) -> backing up" % i.bump, backup=True, unseen=True)
            v, w = 0.0, 0.0
        elif driving and v > 0 and i.motors_on and self._wheels_stalled(t):   # (a dry run never "stalls")
            self._enter_avoid(i, t, tof_ok, tof, remembered,
                              "Driving but wheels moved < %d mm in %.0f s -> blocked, backing up"
                              % (c.STUCK_MM, c.STUCK_S), backup=True, unseen=True)
            v, w = 0.0, 0.0
        return self._out(v, w)

    def _out(self, v, w):
        self.v, self.w = v, w
        l, r = wheel_dps(v, w)
        m = self.c.MAX_WHEEL_DPS
        return clamp(l, -m, m), clamp(r, -m, m)

    def _halt(self, t, reason):
        if self.state != "HALTED":
            self._go("HALTED", "", reason, t)
        self.halt_request = True
        return self._out(0.0, 0.0)

    def _wheels_stalled(self, t):
        c = self.c
        old = [h for h in self._odo_hist if t - h[0] >= c.STUCK_S]
        if not old:
            return False
        recent = [h for h in self._odo_hist if t - h[0] <= c.STUCK_S]
        if any(h[2] <= 0 for h in recent):      # was not driving forward the whole time
            return False
        return abs(self._odo_hist[-1][1] - old[-1][1]) < c.STUCK_MM

    # ----------------------------------------------------------------- SEARCH / LOST
    def _s_search(self, i, t, tof_ok, tof, fresh, remembered):
        c, p = self.c, self._p
        if fresh:
            self._go("APPROACH", "", "Patient seen (bearing %+.0f deg) -> approaching"
                     % wrap180(self.goal - i.yaw), t)
            return self._s_approach(i, t, tof_ok, tof, fresh, remembered)
        if not p:
            p["turned"] = 0.0
            p["dir"] = (sign(wrap180(self.goal - i.yaw)) if self.goal is not None else 1) or 1
            p["look_t"], p["frames"] = t, 0
            self._go("SEARCH", "LOOK", "Holding still so the camera gets a sharp frame", t)
        if self.phase == "LOOK":
            # turn away only after the camera has really not seen the patient: one
            # frame can miss a person who is in plain view
            if i.det_frame_t > p["look_t"] + 0.3 and i.det_frame_t != p.get("frame_t"):
                p["frame_t"], p["frames"] = i.det_frame_t, p.get("frames", 0) + 1
            if p.get("frames", 0) >= c.SEARCH_LOOK_FRAMES or t - p["look_t"] > c.SEARCH_LOOK_MAX_S:
                if p["turned"] >= 360:
                    self._go("LOST", "", "Turned a full circle and saw nobody -> waiting %.0f s"
                             % c.LOST_WAIT_S, t)
                    return 0.0, 0.0
                p["to"] = wrap180(i.yaw + p["dir"] * c.SEARCH_STEP_DEG)
                p["turn_t"] = t
                self._go("SEARCH", "TURN", "No person in view -> turning %d deg to look further (%.0f/360 done)"
                         % (c.SEARCH_STEP_DEG, p["turned"]), t)
            return 0.0, 0.0
        w, done = self._turn_to(p["to"], i.yaw)
        if done or t - p["turn_t"] > 4.0:
            p["turned"] += c.SEARCH_STEP_DEG
            p["look_t"], p["frames"] = t, 0
            self._go("SEARCH", "LOOK", "Holding still so the camera gets a sharp frame", t)
            return 0.0, 0.0
        return 0.0, w

    def _s_lost(self, i, t, tof_ok, tof, fresh, remembered):
        if fresh:
            self._go("APPROACH", "", "Patient seen again -> approaching", t)
            return self._s_approach(i, t, tof_ok, tof, fresh, remembered)
        p = self._p
        p.setdefault("t0", t)
        if t - p["t0"] > self.c.LOST_WAIT_S:
            self._go("SEARCH", "", "Searching again", t)
        return 0.0, 0.0

    # ----------------------------------------------------------------- APPROACH
    def _update_path(self, i, t):
        """Re-plan the A* path to the (estimated) patient every PLAN_PERIOD_S, in every
        state, so the dashboard always shows the current plan."""
        c = self.c
        if self.person_xy is None:
            self.path = None
            return
        if t - self._path_t >= c.PLAN_PERIOD_S:
            self._path_t = t
            self.path = astar_path([(p[0], p[1]) for p in self.map.pts], (i.x, i.y), self.person_xy,
                                   self._half_width(), stop_mm=c.PERSON_CLEAR_MM)

    def _plan_path(self, i, t):
        """Heading to the A* path's look-ahead point, for steering (None = don't use it)."""
        c = self.c
        if not self.path:
            return None
        # inside an obstacle's safety margin the robot backs up / scans first instead
        # of steering along the plan (the plan is still shown on the dashboard)
        margin = self._half_width() + 50.0
        h = math.radians(i.yaw)
        ch, sh = math.cos(h), math.sin(h)
        for p in (self.map.pts if self._near is None else self._near):
            dx, dy = p[0] - i.x, p[1] - i.y
            if math.hypot(dx, dy) < margin and (p[3] == LocalMap.TOF or dx * ch + dy * sh > 0.0):
                return None                      # (the lidar also sees what the robot is passing
                                                 # beside or has left behind: that is no reason)
        look = self.path[-1]
        for p in self.path:
            if math.hypot(p[0] - i.x, p[1] - i.y) >= c.PATH_LOOKAHEAD_MM:
                look = p
                break
        if math.hypot(look[0] - i.x, look[1] - i.y) < 60:
            return None
        return math.degrees(math.atan2(look[1] - i.y, look[0] - i.x))

    def _choose_corridor(self, i, t, desired):
        """Best heading near `desired` (the A* path direction, or straight at the
        patient) through the obstacle memory.  Each candidate (+/- up to
        STEER_MAX_DEG) is scored by how far it bends away and how much of the
        look-ahead is blocked; short corridors are allowed so the robot can
        weave through clutter one hop at a time (it re-plans every step).
        Returns (heading, offset, free_length) or (None, None, 0)."""
        c = self.c
        L = c.LOOKAHEAD_MM if self.goal_dist is None else \
            clamp(self.goal_dist - c.PERSON_CLEAR_MM, 250.0, c.LOOKAHEAD_MM)
        side = self.prefer_side if (t < self.prefer_until and self.prefer_side) else 0
        best, best_cost = (None, None, 0.0), 1e9
        for k in range(0, c.STEER_MAX_DEG + 1, 10):
            for off in ((0,) if k == 0 else (k, -k)):
                h = wrap180(desired + off)
                hit = self._hit(i.x, i.y, h, L, self._half_width())
                free_len = L if hit is None else hit
                if free_len < min(L, c.MIN_CORRIDOR_MM):
                    continue
                cost = abs(off) + (L - free_len) * 0.05     # 100 mm shorter ~ 5 deg more bend
                if side and off and sign(off) != side:
                    cost += c.SIDE_PREF_COST                   # no zig-zagging
                cost += self._visual_cost(h) * 0.5
                if cost < best_cost:
                    best, best_cost = (h, off, free_len), cost
        return best

    def _s_approach(self, i, t, tof_ok, tof, fresh, remembered):
        c, p = self.c, self._p
        if not remembered:
            self._go("SEARCH", "", "Lost the patient (%s) -> searching"
                     % (self.note or "not seen for %.0f s" % c.TARGET_MEMORY_S), t)
            return 0.0, 0.0
        p.setdefault("t0", t)
        if t - p["t0"] > 10.0:
            self.avoid_count = 0                 # making progress: forget old avoids
        if self.person_ahead and tof <= c.ARRIVE_MM:
            self._record_trial(t, tof)
            self.avoid_count = 0
            self._go("ARRIVED", "", "Arrived: patient straight ahead at %d mm (<= %d) -> stopped for delivery"
                     % (tof, c.ARRIVE_MM), t)
            return 0.0, 0.0
        # On the way back: the mark is reached - or the robot is close to it and the way
        # on is blocked.  That is normal: the dispenser itself stands right behind the
        # mark, so the robot stops in front of it instead of trying to get around it.
        near_home = (self.returning and self.goal_dist is not None
                     and self.goal_dist <= getattr(c, "HOME_NEAR_MM", 600))
        if self.returning and self.goal_dist is not None and self.goal_dist <= getattr(c, "HOME_ARRIVE_MM", 150):
            return self._home_reached(t, "")
        if self.test_goal is not None and not self.returning and self.goal_dist is not None \
                and self.goal_dist <= c.TEST_ARRIVE_MM:
            self._record_trial(t, tof)
            self._go("ARRIVED", "", "Obstacle test done: reached the test point (%d mm away)" % self.goal_dist, t)
            return 0.0, 0.0
        if near_home and tof_ok and tof < c.STOP_MM and abs(wrap180(self.goal - i.yaw)) <= c.TURN_IN_PLACE_DEG:
            return self._home_reached(t, "something %d mm ahead (the dispenser?) is in the way of the last bit" % tof)
        if tof_ok and tof < c.BACKUP_TRIGGER_MM and not self.person_ahead:
            # too close to plan or even turn safely: back up and scan first
            self._enter_avoid(i, t, tof_ok, tof, remembered,
                              "Something only %d mm ahead (< %d) -> backing up before planning"
                              % (tof, c.BACKUP_TRIGGER_MM), backup=True)
            return 0.0, 0.0
        if (self.test_goal is None and self.goal_dist is not None and self.goal_dist <= c.ARRIVE_MM
                and self.goal_src in ("lidar", "sensor")
                and abs(wrap180(self.goal - i.yaw)) > c.TOF_HALF_FOV):
            # measured to be within reach already, but off to one side: there is
            # nowhere to drive to - turn to face them (arriving is "straight ahead")
            w, _ = self._turn_to(self.goal, i.yaw)
            self._say("Patient is %.1f m away, %+.0f deg to the side -> turning to face them"
                      % (self.goal_dist / 1000.0, wrap180(self.goal - i.yaw)))
            return 0.0, w
        path_heading = self._plan_path(i, t)
        desired = self.goal if path_heading is None else path_heading
        bend = wrap180(desired - self.goal)
        heading, off, free_len = self._choose_corridor(i, t, desired)
        if heading is None and near_home:
            return self._home_reached(t, "no free way for the last bit")
        if heading is None:
            self._enter_avoid(i, t, tof_ok, tof, remembered,
                              "Obstacle memory: no corridor >= %d mm near the path to the patient -> scanning"
                              % c.MIN_CORRIDOR_MM)
            return 0.0, 0.0
        if off:
            self.prefer_side, self.prefer_until = sign(off), t + c.SIDE_PREF_S
        self.corridor = (heading, free_len)
        off = int(round(wrap180(heading - self.goal)))   # total bend away from the patient
        err = wrap180(heading - i.yaw)
        goal_err = wrap180(self.goal - i.yaw)
        if abs(err) > c.TURN_IN_PLACE_DEG:      # turning in place is safe near obstacles
            w, _ = self._turn_to(heading, i.yaw)
            self._say("Patient is %+.0f deg off%s -> turning in place"
                      % (goal_err, (", path bends %+d deg around obstacles" % off) if abs(off) >= 10 else ""))
            return 0.0, w
        if tof_ok and tof < c.STOP_MM and not self.person_ahead:
            self._enter_avoid(i, t, tof_ok, tof, remembered,
                              "Obstacle at %d mm (< %d) and it is not the patient -> avoiding"
                              % (tof, c.STOP_MM))
            return 0.0, 0.0
        w = clamp(c.K_HEADING * err, -c.TURN_MAX_DEG_S, c.TURN_MAX_DEG_S)
        v = self._speed_for_clearance(tof_ok, tof) * max(0.35, math.cos(math.radians(err)))
        why = []
        if abs(off) >= 10:
            why.append("%s bends %+d deg around remembered obstacles"
                       % ("A* path" if path_heading is not None and abs(bend) >= 10 else "path", off))
        if self.goal_dist is not None:
            near = clamp((self.goal_dist - c.ARRIVE_MM) / 900.0, 0.4, 1.0)
            if near < 1.0:
                why.append("near patient")
            v *= near
        if not fresh:
            v *= 0.7
            why.append("last sighting %.1f s ago" % (t - self.goal_t))
        near_obs = self._hit(i.x, i.y, i.yaw, 600.0, self._half_width() + 100.0)
        if near_obs is not None and not self.person_ahead:
            v *= clamp((near_obs - 150.0) / 450.0, 0.35, 1.0)
            why.append("passing a remembered obstacle %d mm ahead" % near_obs)
        if tof_ok and tof < c.SLOW_MM:
            why.append("%s at %d mm" % ("patient" if self.person_ahead else "something", tof))
        ahead = [lab for lo, hi, lab in self._visual
                 if wrap180(i.yaw - lo) >= 0 and wrap180(hi - i.yaw) >= 0]
        if ahead:
            v = min(v, c.MIN_MM_S * 1.3)
            why.append("camera sees %s ahead" % ahead[0])
        v = max(v, c.MIN_MM_S) if tof_ok else 0.0
        self._say("Driving to patient (%+.0f deg off, ~%s away): %d mm/s%s"
                  % (goal_err, ("%.1f m" % (self.goal_dist / 1000.0)) if self.goal_dist else "?",
                     v, (" - " + "; ".join(why)) if why else ""))
        return v, w

    # ----------------------------------------------------------------- AVOID
    def _enter_avoid(self, i, t, tof_ok, tof, remembered, reason, backup=False, unseen=False):
        """unseen: the obstacle was felt (bump, stalled wheels), not seen by any sensor."""
        c = self.c
        self.avoid_count += 1
        if self.avoid_count > c.MAX_AVOIDS:
            self._go("STUCK", "", "%d avoid manoeuvres in a row -> stuck, waiting %.0f s"
                     % (c.MAX_AVOIDS, c.STUCK_WAIT_S), t)
            return
        # Seen only by the distance sensor: lower than the lidar's plane - or not in the
        # room at all (the robot's own cable swinging in front of the sensor).  Backing
        # away tells the two apart: a thing in the room recedes, see _sensor_covered.
        low = not unseen and self._raw_ok and self._raw < c.STOP_MM and self.lidar_front is not None \
            and self.lidar_front > self._raw + 150.0
        backup = backup or (tof_ok and tof < c.BACKUP_TRIGGER_MM) or (low and getattr(c, "COVER_CHECK", True))
        if backup and self._hit(i.x, i.y, wrap180(i.yaw + 180), c.BACKUP_MM + 150,
                                         self._half_width()) is not None:
            backup = False                       # something remembered behind us
        self.state = "AVOID-new"                 # force fresh scratch in _go
        self._go("AVOID", "BACKUP" if backup else "SCAN_GOTO", reason, t)
        p = self._p
        p["center"] = self.goal if (remembered and self.goal is not None) else i.yaw
        p["odo0"], p["t0"] = i.odo_mm, t
        # The lidar can pick the gap at once, without turning to look - unless what
        # blocks the way is something it cannot see: felt but not seen, or seen only
        # by the distance sensor.  Then the sensor has to be swept across it as
        # before, to find out how wide it is.
        p["low"] = low
        p["lidar_gap"] = self._lid is not None and not unseen and not low

    @staticmethod
    def _no_turn_why(i):
        return "wheels weak or blocked?" if i.motors_on else "Motors are switched off"

    def _s_avoid(self, i, t, tof_ok, tof, fresh, remembered):
        c, p = self.c, self._p
        if self.phase == "BACKUP":
            if i.odo_mm - p["odo0"] <= -c.BACKUP_MM or t - p["t0"] > 2.5:
                if p.get("low") and self._probe_open and t - p.setdefault("wait_t", t) < 0.8:
                    self._say("Backed up, the reading did not recede -> waiting for the lidar to show "
                              "whether the robot really moved")
                    return 0.0, 0.0
                if p.get("low") and self._raw_ok and self._raw >= c.CLEAR_MM and tof >= c.CLEAR_MM:
                    # a thing in the room would still be there, 10 cm farther off
                    sx, sy = self._sensor_xy(i.x, i.y, i.yaw)
                    self.map.forget_near(sx, sy, c.STOP_MM + c.BACKUP_MM + 300.0, LocalMap.TOF)
                    self._path_t = -1e9
                    self._carry_on(t, remembered, "Backed up and the way ahead is clear (%d mm): what the distance "
                                   "sensor saw was not standing there (a cable?) -> carrying on" % tof)
                    return 0.0, 0.0
                self._go("AVOID", "SCAN_GOTO", "Backed up -> scanning for a gap", t)
            return -c.BACK_MM_S, 0.0

        span = c.SCAN_SPAN_DEG
        if self.phase == "SCAN_GOTO":
            if "dir" not in p and p.get("lidar_gap") and self._lid is not None:
                p["dir"], p["bins"], p["by_lidar"] = 1, self._lidar_bins(i, p["center"], tof if tof_ok else 0.0), True
                return self._decide(i, t, remembered)
            if "dir" not in p:
                # sweep from the nearer end; the ends are 180 deg apart, so the
                # sweep is tracked by angle relative to the centre
                to_neg = abs(wrap180(i.yaw - (p["center"] - span)))
                to_pos = abs(wrap180(i.yaw - (p["center"] + span)))
                p["dir"] = 1 if to_neg <= to_pos else -1
                p["bins"] = {}
                p["goto_t"] = t
            w, done = self._turn_to(wrap180(p["center"] - p["dir"] * span), i.yaw)
            if not done and t - p["goto_t"] > c.TURN_TIMEOUT_S:
                # could not turn (weak/no motor power, or blocked): scan from here
                p["scan_t"] = t
                self._go("AVOID", "SCAN", "Couldn't turn to the scan start in %.0f s (%s) -> scanning from here"
                         % (c.TURN_TIMEOUT_S, self._no_turn_why(i)), t)
                return 0.0, 0.0
            if done:
                p["scan_t"] = t
                self._go("AVOID", "SCAN", "Scanning the distance sensor across +/-%d deg" % span, t)
                return 0.0, 0.0
            return 0.0, w

        if self.phase == "SCAN":
            rel = wrap180(i.yaw - p["center"])
            b = int(round(rel / c.SCAN_BIN_DEG)) * c.SCAN_BIN_DEG
            if abs(b) <= span:
                p["bins"][b] = min(p["bins"].get(b, 1e9), tof if tof_ok else 0.0)
            if p["dir"] * rel >= span - c.HEADING_TOL or t - p["scan_t"] > 3.0 * 2 * span / c.SCAN_DEG_S:
                return self._decide(i, t, remembered)
            return 0.0, p["dir"] * c.SCAN_DEG_S

        if self.phase == "TURN":
            p.setdefault("turn_t", t)
            w, done = self._turn_to(p["heading"], i.yaw)
            if not done and t - p["turn_t"] > c.TURN_TIMEOUT_S:
                self._go("STUCK", "", "Couldn't turn into the gap in %.0f s (%s) -> waiting, then rescanning"
                         % (c.TURN_TIMEOUT_S, self._no_turn_why(i)), t)
                return 0.0, 0.0
            if done:
                p["odo0"], p["detour_t"] = i.odo_mm, t
                self._go("AVOID", "DETOUR", "Driving %d mm through the gap at %+.0f deg"
                         % (c.DETOUR_MM, p["rel"]), t)
                return 0.0, 0.0
            return 0.0, w

        if self.phase == "DETOUR":
            self.corridor = (p["heading"], c.DETOUR_MM - (i.odo_mm - p["odo0"]))
            if tof_ok and tof < c.STOP_MM:
                self._enter_avoid(i, t, tof_ok, tof, remembered,
                                  "Blocked again during detour (%d mm) -> new scan" % tof)
                return 0.0, 0.0
            if i.odo_mm - p["odo0"] >= c.DETOUR_MM or t - p["detour_t"] > 10.0:
                if remembered:
                    self._go("APPROACH", "", "Detour done -> heading for the patient again", t)
                else:
                    self._go("SEARCH", "", "Detour done, patient not seen recently -> searching", t)
                return 0.0, 0.0
            err = wrap180(p["heading"] - i.yaw)
            w = clamp(c.K_HEADING * err, -c.TURN_MAX_DEG_S, c.TURN_MAX_DEG_S)
            return self._speed_for_clearance(tof_ok, tof), w
        return 0.0, 0.0

    def _decide(self, i, t, remembered):
        c, p = self.c, self._p
        span, step = c.SCAN_SPAN_DEG, c.SCAN_BIN_DEG
        angles = list(range(-span, span + 1, step))
        bins = p["bins"]
        filled = {}
        for a in angles:                         # fill unsampled bins conservatively
            if a in bins:
                filled[a] = bins[a]
            else:
                near = [bins[b] for b in (a - step, a + step) if b in bins]
                filled[a] = min(near) if near else 0.0

        best, best_cost = None, 1e9
        for a in angles:
            # the beam itself is ~25 deg wide, so one bin reading covers the
            # robot's width at this range; side clearance comes from the
            # corridor check against the obstacle memory below
            if filled[a] < c.CLEAR_MM:
                continue
            h = wrap180(p["center"] + a)
            if self._hit(i.x, i.y, h, c.DETOUR_MM + 100, self._half_width()) is not None:
                continue                         # corridor clips a remembered obstacle
            cost = abs(a)
            if t < self.prefer_until and self.prefer_side and a and sign(a) != self.prefer_side:
                cost += c.SIDE_PREF_COST
            cost += self._visual_cost(h)
            if cost < best_cost:
                best, best_cost = a, cost
        by_lidar = bool(p.get("by_lidar"))
        self.scan = {"t": round(t, 2), "center": p["center"], "by": "lidar" if by_lidar else "sensor",
                     "bins": [[a, int(filled[a])] for a in angles], "chosen": best}
        if best is None:
            if not p.get("turned_around"):
                p["center"] = wrap180(p["center"] + 180.0)
                p["turned_around"] = True
                p.pop("dir", None)
                self._go("AVOID", "SCAN_GOTO", "No gap >= %d mm toward the patient -> %s"
                         % (c.CLEAR_MM, "checking behind (lidar)" if by_lidar else "scanning behind"), t)
                return 0.0, 0.0
            self._go("STUCK", "", "No gap >= %d mm in any direction -> waiting %.0f s, then rescanning"
                     % (c.CLEAR_MM, c.STUCK_WAIT_S), t)
            return 0.0, 0.0
        # (a gap picked from the lidar without turning is always turned into and
        # driven: the robot is still facing whatever blocked it)
        if abs(best) <= step and not p.get("turned_around") and remembered and not by_lidar:
            self._go("APPROACH", "", "Direction of the patient is clear now (%d mm) -> approaching"
                     % filled[best], t)
            return 0.0, 0.0
        p["rel"], p["heading"] = best, wrap180(p["center"] + best)
        self.prefer_side, self.prefer_until = sign(best), t + c.SIDE_PREF_S
        self._go("AVOID", "TURN", "%s at %+d deg (%d mm free, cost %.0f) -> turning into it"
                 % ("Lidar shows a gap" if by_lidar else "Gap", best, filled[best], best_cost), t)
        return 0.0, 0.0

    # ----------------------------------------------------------------- ARRIVED / STUCK / idle
    def _s_arrived(self, i, t, tof_ok, tof, fresh, remembered):
        p = self._p
        if self.test_goal is not None:          # obstacle test: stay put until Stop
            return 0.0, 0.0
        # The patient has gone when the place in front of the robot is empty (below) -
        # or, with a sofa or a wall right behind where they stood, when the camera
        # sees them somewhere else, out of reach, three pictures in a row (one could
        # be a face on the television).  A distance the camera only estimated has to
        # be clearer than one the lidar measured.
        reach = self.c.REAPPROACH_MM * (1.0 if self.goal_src in ("lidar", "sensor", "uwb") else 1.25)
        by_tag = self.goal_src == "uwb"
        if by_tag:
            # the tag alone is good to about half a metre: someone standing right here can
            # read as a metre away.  It has to say "clearly gone", and for a while.
            reach += self.c.UWB_SLACK_MM
        seen = max(self.goal_t, self.uwb_t)
        if fresh and not self.person_ahead and self.goal_dist is not None and self.goal_dist > reach:
            if seen != p.get("moved_seen"):
                p["moved_seen"], p["moved_n"] = seen, p.get("moved_n", 0) + 1
            p.setdefault("moved_t0", t)
            if p["moved_n"] >= 3 and (not by_tag or t - p["moved_t0"] >= self.c.UWB_MOVED_S):
                self.trial_t0 = t
                self._go("APPROACH", "", "Patient moved: now %.1f m away, %+.0f deg to the side -> following"
                         % (self.goal_dist / 1000.0, wrap180(self.goal - i.yaw)), t)
                return 0.0, 0.0
        elif seen != p.get("moved_seen"):       # seen again, and within reach
            p["moved_seen"], p["moved_n"] = seen, 0
            p.pop("moved_t0", None)
        if tof_ok and tof > self.c.REAPPROACH_MM:
            p.setdefault("away_t", t)
            if t - p["away_t"] > 3.0:
                self.trial_t0 = t
                self._go("APPROACH" if remembered else "SEARCH", "",
                         "Patient moved away (%d mm) -> following" % tof, t)
        else:
            p.pop("away_t", None)
        return 0.0, 0.0

    def _home_reached(self, t, short_why):
        """short_why: why the robot stops before the mark itself ("" = it is on it)."""
        d = self.goal_dist or 0.0
        if short_why:
            why = "Back at the dispenser, %d mm short of the start mark: %s" % (d, short_why)
        else:
            why = "Back at the dispenser (%d mm from the start mark by the wheels' count)" % d
        self._go("HOME", "TURN", why + " -> turning to face the way it started", t)
        return 0.0, 0.0

    def _s_home(self, i, t, tof_ok, tof, fresh, remembered):
        """Back at the dispenser: face the way the robot started, then end the run."""
        p = self._p
        if self.phase == "TURN":
            p.setdefault("turn_t", t)
            w, done = self._turn_to(self.home[2], i.yaw)
            if not done and t - p["turn_t"] <= self.c.TURN_TIMEOUT_S + 4.0:   # (up to half a turn)
                return 0.0, w
            self._go("HOME", "", "Back at the dispenser, ready for the next delivery" if done else
                     "Back at the dispenser, but could not finish turning to the start direction (%s)"
                     % self._no_turn_why(i), t)
        self.done_request = True
        return 0.0, 0.0

    def _s_stuck(self, i, t, tof_ok, tof, fresh, remembered):
        p = self._p
        p.setdefault("t0", t)
        if t - p["t0"] > self.c.STUCK_WAIT_S:
            self.avoid_count = 0
            self._enter_avoid(i, t, tof_ok, tof, remembered, "Rescanning after waiting")
        return 0.0, 0.0

    def _s_halted(self, i, t, tof_ok, tof, fresh, remembered):
        return 0.0, 0.0

    def _s_idle(self, i, t, tof_ok, tof, fresh, remembered):
        return 0.0, 0.0

    # ----------------------------------------------------------------- dashboard
    def snapshot(self, i, radius=3600.0):
        """Planner state for the dashboard, obstacle points in the robot frame
        (x forward, y left, mm) with the sensor that saw them (0 = distance
        sensor, 1 = lidar)."""
        h = math.radians(i.yaw)
        c, s = math.cos(h), math.sin(h)

        def rel(px, py):
            dx, dy = px - i.x, py - i.y
            return [int(dx * c + dy * s), int(-dx * s + dy * c)]

        # with a lidar the memory holds hundreds of points: redraw them 5 times a
        # second, not every control step (a small map is redrawn every step as before)
        if len(self.map.pts) < 150 or not 0.0 <= i.t - self._snap_map[0] < 0.2:
            self._snap_map = (i.t, [rel(p[0], p[1]) + [p[3]] for p in self.map.pts
                                    if abs(p[0] - i.x) < radius and abs(p[1] - i.y) < radius])
        pts = self._snap_map[1]
        return {
            "state": self.state, "phase": self.phase, "reason": self.reason, "note": self.note,
            "v": round(self.v), "w": round(self.w, 1),
            "goal_rel": None if self.goal is None else round(wrap180(self.goal - i.yaw), 1),
            "goal_dist": None if self.goal_dist is None else int(self.goal_dist),
            "goal_age": round(i.t - self.goal_t, 1) if self.goal_t > -1e8 else None,
            "person_rel": rel(*self.person_xy) if self.person_xy else None,
            "returning": self.returning,
            "home_rel": rel(self.home[0], self.home[1]),
            "path": [rel(p[0], p[1]) for p in self.path[::2]] if self.path else None,
            "corridor": None if self.corridor is None else
            [round(wrap180(self.corridor[0] - i.yaw), 1), int(self.corridor[1])],
            "half_width": self._half_width(),
            "person_ahead": self.person_ahead,
            "goal_src": self.goal_src,
            "lidar_front": None if self.lidar_front is None else int(self.lidar_front),
            "lidar_used": self._lid is not None,
            "map": pts,
            "scan": None if self.scan is None else dict(self.scan, center_rel=round(wrap180(self.scan["center"] - i.yaw), 1)),
            "events": [list(e) for e in list(self.events)[-25:]],
            "trials": self.trials[-10:],
            "trial_elapsed": None if self.trial_t0 is None else round(i.t - self.trial_t0, 1),
            "avoid_count": self.avoid_count,
            "sensor_covered": self.covered,
            "power_paused": self.power_paused,
        }
