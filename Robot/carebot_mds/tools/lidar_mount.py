"""Measure how the lidar is mounted by letting the robot move: which way its
0-degree mark points, and where its centre sits relative to the wheel axle.
Run on the laptop, robot on the floor with half a metre of free floor around it:

    python tools/lidar_mount.py --robot 192.168.137.142
    python tools/lidar_mount.py --robot 192.168.137.142 --back     # straight move in reverse

How: the robot stands still and a scan is kept; it drives a short way straight
and a second scan is kept.  Laying the second scan over the first shows how the
lidar moved between them - and the direction it moved in is the robot's front,
whichever way the lidar is turned on its mount.  Then the robot turns on one
wheel while the other stands still, once for each wheel.  The lidar swings
round the standing wheel, so the scans show where that wheel is; the middle
between the two wheels is the axle's centre.

Nothing is taken from the wheel encoders except "this wheel stood still", so a
slipping wheel does not spoil the result.  The dashboard's own calibration
(lidar against the distance sensor) needs something 0.1-1.4 m in front at eight
headings; this one works in an open room as long as the lidar sees walls or
furniture within 3.5 m.

The result is sent to the robot (saved there as lidar_mount.json) unless --dry
is given.  On the way each wheel's grip is measured (how much of its rotation
really moved the robot), forwards and backwards.  The motors are switched off
again at the end."""
import argparse
import json
import math
import sys
import time
import urllib.request

import cv2
import numpy as np

NEAR_MM = 300.0          # nearer returns are the robot's own parts (mast, cables): not used
CLEAR_MM = 250.0         # free floor wanted beyond the robot's own movement
FIT_MM = 40.0            # two scans of the same room fit to 10-20 mm; worse = the move is not used
WHEEL_BASE_MM = 117.0    # between the wheels (planner.WHEEL_BASE_MM)
WHEEL_MM_PER_DEG = math.pi * 66.5 / 360.0


# ---------------------------------------------------------------- scans (pure, tested)
def rot(deg):
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    return np.array([[c, -s], [s, c]])


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def lidar_frame(points, mount):
    """The dashboard's points (robot frame, drawn with the mount the app assumes
    now) back in the lidar's own frame: x along its 0-degree mark, y to its left."""
    p = np.array(points, float).reshape(-1, 2) - (mount.get("x", 0.0), mount.get("y", 0.0))
    return p.dot(rot(mount.get("yaw", 0.0)))         # row vectors: p . R = R^-1 p


def merge(scans, bin_deg=2.0, near_mm=NEAR_MM):
    """Several revolutions taken standing still -> one clean scan (N x 2, mm):
    per direction the middle one of the measured ranges; directions seen in fewer
    than a third of the revolutions (flicker) and the robot's own parts are left out."""
    n = int(round(360.0 / bin_deg))
    hits = [[] for _ in range(n)]
    for pts in scans:
        for x, y in pts:
            r = math.hypot(x, y)
            if r >= near_mm:
                a = math.degrees(math.atan2(y, x)) % 360.0
                hits[int(a / bin_deg) % n].append((r, a))
    need = max(1, (len(scans) + 2) // 3)
    out = []
    for h in hits:
        if len(h) >= need:
            h.sort()
            r, a = h[len(h) // 2]
            out.append((r * math.cos(math.radians(a)), r * math.sin(math.radians(a))))
    return np.array(out, float).reshape(-1, 2)


def segments(pts):
    """Pieces of wall: neighbouring points joined when they are near enough to be
    the same surface.  A point with no such neighbour is a piece of length 0."""
    ang = np.arctan2(pts[:, 1], pts[:, 0])
    p = pts[np.argsort(ang)]
    q = np.roll(p, -1, axis=0)
    r = np.hypot(p[:, 0], p[:, 1])
    gap = np.hypot(q[:, 0] - p[:, 0], q[:, 1] - p[:, 1])
    step = np.abs((np.arctan2(q[:, 1], q[:, 0]) - np.arctan2(p[:, 1], p[:, 0]) + math.pi) % (2 * math.pi) - math.pi)
    joined = (gap < np.maximum(120.0, 0.12 * r)) & (step < math.radians(7.0))
    return p, np.where(joined[:, None], q, p)


class DistMap(object):
    """Distance to the nearest piece of wall of a scan, for every 10 mm cell
    around the lidar (looked up thousands of times while two scans are fitted)."""
    RES, HALF = 10.0, 4300.0         # cell size; half the map's width (scans reach 3.5 m)

    def __init__(self, pts):
        n = int(2 * self.HALF / self.RES)
        img = np.full((n, n), 255, np.uint8)
        a, b = segments(pts)
        ia, ib = self._cell(a).astype(int), self._cell(b).astype(int)
        for (x1, y1), (x2, y2) in zip(ia, ib):
            cv2.line(img, (int(x1), int(y1)), (int(x2), int(y2)), 0, 1)
        self.d = cv2.distanceTransform(img, cv2.DIST_L2, 5) * self.RES
        self.n = n

    def _cell(self, pts):
        return (pts + self.HALF) / self.RES

    def at(self, pts, cap):
        """Distance (mm, at most cap) from each point to the scan."""
        c = self._cell(pts)
        i = np.floor(c).astype(int)
        ok = (i[:, 0] >= 0) & (i[:, 1] >= 0) & (i[:, 0] < self.n - 1) & (i[:, 1] < self.n - 1)
        out = np.full(len(pts), float(cap))
        x, y = i[ok, 0], i[ok, 1]
        fx, fy = c[ok, 0] - x, c[ok, 1] - y
        d = self.d
        out[ok] = np.minimum(cap, (d[y, x] * (1 - fx) + d[y, x + 1] * fx) * (1 - fy)
                             + (d[y + 1, x] * (1 - fx) + d[y + 1, x + 1] * fx) * fy)
        return out


class _Pair(object):
    """Two scans and how badly they fit for a given move of the lidar."""

    def __init__(self, a, b):
        self.a, self.b, self.ma, self.mb = a, b, DistMap(a), DistMap(b)

    def cost(self, theta, tx, ty, cap):
        """Mean distance (mm, at most `cap` per point: things only one scan sees)
        between the scans when the lidar turned by theta and moved by (tx, ty)."""
        r = rot(theta)
        d1 = self.ma.at(self.b.dot(r.T) + (tx, ty), cap)
        d2 = self.mb.at((self.a - (tx, ty)).dot(r), cap)
        return 0.5 * (d1.mean() + d2.mean())


def match(a, b, theta0, max_shift=500.0):
    """Lay scan `b` over scan `a` (both in the lidar's frame, the lidar having
    turned by about theta0 degrees in between, which the IMU knows).
    Returns {"theta", "t": (x, y), "cost", "sharp"}: the lidar's turn and its
    move as seen in the frame of `a`; `cost` is the mean misfit in mm, `sharp`
    how much worse the fit gets 30 mm away in the least certain direction."""
    if len(a) < 25 or len(b) < 25:
        return None
    pair = _Pair(a, b)
    best = (1e18, theta0, 0.0, 0.0)
    grid = np.arange(-max_shift, max_shift + 1.0, 50.0)
    for th in (theta0 - 2.0, theta0, theta0 + 2.0):
        for tx in grid:
            for ty in grid:
                if tx * tx + ty * ty <= max_shift * max_shift:
                    best = min(best, (pair.cost(th, tx, ty, 200.0), th, tx, ty))
    # finer and finer around the best so far: (angle step, shift step, angle steps, cap)
    for dth, dxy, nth, cap in ((1.0, 15.0, 4, 120.0), (0.25, 4.0, 4, 80.0), (0.125, 1.0, 2, 80.0)):
        _, th0, x0, y0 = best
        best = (1e18, th0, x0, y0)
        for i in range(-nth, nth + 1):
            for j in range(-4, 5):
                for k in range(-4, 5):
                    th, tx, ty = th0 + i * dth, x0 + j * dxy, y0 + k * dxy
                    best = min(best, (pair.cost(th, tx, ty, cap), th, tx, ty))
    cost, th, tx, ty = best
    ring = min(pair.cost(th, tx + 30.0 * math.cos(math.radians(d)), ty + 30.0 * math.sin(math.radians(d)), 80.0)
               for d in range(0, 360, 20))
    return {"theta": float(th), "t": (float(tx), float(ty)), "cost": float(cost), "sharp": float(ring - cost)}


# ---------------------------------------------------------------- mount from the moves (pure, tested)
def turn_centre(theta, t):
    """The point the lidar swung round (in its own frame at the start) when it
    turned by theta degrees and moved by t."""
    return np.linalg.solve(np.eye(2) - rot(theta), np.array(t, float))


def usable(g):
    """A move whose two scans fit each other (a robot held back by a cable, or a
    room that changed in between, gives scans that do not)."""
    return g.get("cost", 0.0) <= FIT_MM and g.get("sharp", 99.0) >= 4.0


def solve(legs, base=WHEEL_BASE_MM):
    """legs: one dict per move with "theta" (how far the robot turned, deg,
    counter-clockwise +), "t" (the lidar's move in its own frame at the start) and
        "kind": "drive" - straight: "sign" +1 forwards / -1 backwards, "heading" the
                          mean heading on the way, relative to the start (deg);
                "pivot" - a turn on one wheel: "wheel" = the one that stood still.
    A straight move shows the front: the lidar moves the way the robot faces.  A
    pivot shows where the standing wheel is: the lidar swings round it.
    Returns {"yaw", "x", "y", ...}; x, y are None without pivots; None when the
    direction cannot be told at all."""
    legs = [g for g in legs if usable(g)]
    drives = [g for g in legs if g["kind"] == "drive" and math.hypot(*g["t"]) > 60.0 and abs(g["theta"]) <= 12.0]
    centres = {"left": [], "right": []}                  # the standing wheel, in the lidar's frame
    for g in legs:
        if g["kind"] == "pivot" and abs(g["theta"]) > 30.0:
            centres[g["wheel"]].append(turn_centre(g["theta"], g["t"]))
    wheels = {k: np.mean(v, axis=0) for k, v in centres.items() if v}
    pivot_yaw = base_mm = None
    if len(wheels) == 2:                                 # from the right wheel to the left one = the robot's left
        across = wheels["left"] - wheels["right"]
        pivot_yaw = wrap(90.0 - math.degrees(math.atan2(across[1], across[0])))
        base_mm = float(np.hypot(*across))
    if not drives and pivot_yaw is None:
        return None
    where = {"left": np.array((0.0, base / 2.0)), "right": np.array((0.0, -base / 2.0))}
    m, yaw, yaws, ms = np.zeros(2), pivot_yaw or 0.0, [], []
    for _ in range(3):
        if drives:
            yaws, sx, sy = [], 0.0, 0.0
            for g in drives:
                h = math.radians(g["heading"])
                u = g["sign"] * np.array((math.cos(h), math.sin(h)))
                c = (rot(g["theta"]) - np.eye(2)).dot(m)             # swing of the lidar's offset on the way
                d = math.hypot(*g["t"])
                y = math.degrees(math.atan2(u[1], u[0]) - math.atan2(g["t"][1], g["t"][0])
                                 + math.asin(max(-1.0, min(1.0, (u[0] * c[1] - u[1] * c[0]) / d))))
                yaws.append(y)
                sx, sy = sx + d * math.cos(math.radians(y)), sy + d * math.sin(math.radians(y))
            yaw = math.degrees(math.atan2(sy, sx))
        ms = [where[k] - rot(yaw).dot(q) for k, v in centres.items() for q in v]
        if not ms:
            break
        m = np.mean(ms, axis=0)
    return {"yaw": wrap(yaw), "x": float(m[0]) if ms else None, "y": float(m[1]) if ms else None,
            "yaw_spread": max((abs(wrap(y - yaw)) for y in yaws), default=0.0),
            "xy_spread": max((float(np.hypot(*(k - m))) for k in ms), default=0.0),
            "pivot_yaw": pivot_yaw, "base_mm": base_mm, "drives": len(drives),
            "pivots": len(centres["left"]) + len(centres["right"])}


def verdict(res, legs, base=WHEEL_BASE_MM):
    """Reasons not to trust the result ([] = good)."""
    if res is None:
        return ["no move could be measured"]
    why = []
    if not res["drives"] and res["pivot_yaw"] is None:
        why.append("no move was measured well enough to tell the front")
    if any(g.get("sharp", 99.0) < 4.0 for g in legs) and res["drives"] + res["pivots"] < 2:
        why.append("too little around the robot to tell how far it moved (one long wall?)")
    if res["yaw_spread"] > 5.0:
        why.append("the straight moves disagree about the front by %.0f deg" % res["yaw_spread"])
    if res["base_mm"] is not None and abs(res["base_mm"] - base) > 30.0:
        why.append("the wheels came out %.0f mm apart, they are %.0f" % (res["base_mm"], base))
    if res["drives"] and res["pivot_yaw"] is not None and abs(wrap(res["pivot_yaw"] - res["yaw"])) > 10.0:
        why.append("the straight move and the pivots disagree about the front by %.0f deg"
                   % abs(wrap(res["pivot_yaw"] - res["yaw"])))
    if res["pivots"] and (res["xy_spread"] > 40.0 or math.hypot(res["x"], res["y"]) > 180.0):
        why.append("the pivots disagree about where the lidar sits (%.0f mm apart)" % res["xy_spread"])
    return why


def grip(travel_mm, theta, base=WHEEL_BASE_MM):
    """Share of a wheel's rotation that moved the robot in a pivot on the other
    wheel (1.0 = all of it), None when it hardly turned."""
    if abs(travel_mm) < 30.0:
        return None
    return base * abs(math.radians(theta)) / abs(travel_mm)


# ---------------------------------------------------------------- talking to the robot
class Robot(object):
    def __init__(self, host):
        self.base = "http://%s:8000" % host

    def state(self):
        with urllib.request.urlopen(self.base + "/api/state", timeout=4) as r:
            return json.loads(r.read().decode())

    def control(self, **cmd):
        req = urllib.request.Request(self.base + "/api/control", json.dumps(cmd).encode(),
                                     {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=4) as r:
            return json.loads(r.read().decode())


class MoveFailed(RuntimeError):
    """One move did not work out (a wheel without grip); the next one may."""


def check(s):
    """Give up when the robot is lifted, a run starts or the motors do not answer."""
    err = s.get("errors") or {}
    if s["imu"].get("tilt", 0) > 15:
        raise RuntimeError("stopped: the robot is tilted %.0f deg" % s["imu"]["tilt"])
    for k in ("wheels", "control"):
        if err.get(k):
            raise RuntimeError("stopped: %s" % err[k])
    if s.get("running"):
        raise RuntimeError("stopped: a run was started")


def wait_still(bot, seconds=1.0, timeout=8.0):
    t0 = still = time.time()
    while time.time() - t0 < timeout:
        s = bot.state()
        if abs(s["imu"].get("rate") or 0.0) > 1.0 or any(s.get("cmd") or [0, 0]):
            still = time.time()
        if time.time() - still >= seconds:
            return s
        time.sleep(0.12)
    return bot.state()


def capture(bot, revolutions=8):
    """Stand still and keep a clean scan with the heading it was taken at."""
    s = wait_still(bot)
    scans, last, t0, down = [], (s.get("lidar") or {}).get("points"), time.time(), None
    while len(scans) < revolutions and time.time() - t0 < 6.0:
        time.sleep(0.08)
        s = bot.state()
        lid = s.get("lidar") or {}
        if not lid.get("ok"):                            # it restarts by itself: wait for it, standing still
            if down is None:
                down = time.time()
                print("  (the lidar stopped sending - waiting for it: %s)" % lid.get("error"))
            if time.time() - down > 90.0:
                raise RuntimeError("the lidar stopped answering: %s" % lid.get("error"))
            scans, t0 = [], time.time()                  # start again once it is back
            time.sleep(1.0)
            continue
        pts = lid.get("points") or []
        if pts and pts != last:                          # a new revolution
            last = pts
            scans.append(lidar_frame(pts, lid.get("mount") or {}))
    if len(scans) < 3:
        raise RuntimeError("no fresh lidar scans")
    enc = s.get("enc") or [0, 0]
    return {"scan": merge(scans), "yaw": s["pose"]["yaw"], "tof": s["tof"].get("mm"),
            "mm": (enc[0] * WHEEL_MM_PER_DEG, enc[1] * WHEEL_MM_PER_DEG)}


def drive_by(bot, mm, speed=70.0):
    """Straight by about `mm` (negative = backwards) with the drive pad, holding
    the heading.  Returns the mean heading on the way, relative to the start.
    The pad stops by itself if this script dies."""
    s = bot.state()
    x0, y0, yaw0, t0 = s["pose"]["x"], s["pose"]["y"], s["pose"]["yaw"], time.time()
    sx = sy = 0.0
    try:
        while time.time() - t0 < 4.0 + 2.0 * abs(mm) / speed:
            s = bot.state()
            check(s)
            if math.hypot(s["pose"]["x"] - x0, s["pose"]["y"] - y0) >= abs(mm) - 8.0:
                break
            off = wrap(s["pose"]["yaw"] - yaw0)
            sx, sy = sx + math.cos(math.radians(off)), sy + math.sin(math.radians(off))
            if abs(off) > 20.0:
                raise MoveFailed("the robot turns (%+.0f deg) instead of driving straight %s - a wheel has no grip"
                                 % (off, "ahead" if mm > 0 else "back"))
            tof = s["tof"].get("mm")
            if mm > 0 and (tof is None or tof < 320):
                raise RuntimeError("something %s mm ahead - not driving on" % tof)
            bot.control(action="manual", v=math.copysign(speed, mm), w=max(-25.0, min(25.0, -2.0 * off)))
            time.sleep(0.1)
    finally:
        bot.control(action="manual", v=0, w=0)
    return math.degrees(math.atan2(sy, sx)) if (sx or sy) else 0.0


def pivot(bot, wheel, deg, speed=70.0):
    """Turn by `deg` (counter-clockwise +) on one wheel: `wheel` drives, the other
    one stands still.  The turn is counted up from the IMU heading, so it cannot
    run past its end, and it gives up when the robot stops turning (held by a
    cable, or the wheel has no grip)."""
    s = bot.state()
    last, done, t0 = s["pose"]["yaw"], 0.0, time.time()
    way = math.copysign(1.0, deg)
    side = way * (1.0 if wheel == "right" else -1.0)     # right wheel forwards = to the left
    moved_t, moved_at = t0, 0.0
    try:
        while time.time() - t0 < 4.0 + 2.0 * abs(deg) / math.degrees(speed / WHEEL_BASE_MM):
            s = bot.state()
            check(s)
            done += wrap(s["pose"]["yaw"] - last)
            last = s["pose"]["yaw"]
            left = abs(deg) - way * done
            if left <= 3.0:
                break
            if abs(done - moved_at) > 2.0:
                moved_t, moved_at = time.time(), done
            elif time.time() - moved_t > 2.0:            # the wheel turns, the robot does not
                break
            k = side * (speed if left > 20.0 else 0.5 * speed)
            l, r = (0.0, k) if wheel == "right" else (k, 0.0)
            bot.control(action="manual", v=(l + r) / 2.0, w=math.degrees((r - l) / WHEEL_BASE_MM))
            time.sleep(0.08)
    finally:
        bot.control(action="manual", v=0, w=0)
    if abs(done) < 30.0:
        raise MoveFailed("the %s wheel turned %s without moving the robot"
                         % (wheel.upper(), "forwards" if side > 0 else "backwards"))


def leg(kind, p, q, max_shift, **more):
    """One move, from capture p to capture q, as solve() wants it."""
    imu = wrap(q["yaw"] - p["yaw"])
    m = match(p["scan"], q["scan"], imu, max_shift)
    if m is None:
        return None
    # the turn is taken from the scans themselves (the IMU only says where to look)
    g = {"kind": kind, "theta": m["theta"], "imu_theta": imu, "t": m["t"], "cost": m["cost"], "sharp": m["sharp"],
         "wheels": (q["mm"][0] - p["mm"][0], q["mm"][1] - p["mm"][1])}
    g.update(more)
    return g


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", default="192.168.137.142")
    ap.add_argument("--dist", type=float, default=300.0, help="how far to drive straight, mm (0 = pivots only)")
    ap.add_argument("--back", action="store_true", help="drive the straight move backwards first, then return")
    ap.add_argument("--turn", type=float, default=80.0, help="how far to pivot on each wheel, deg (0 = no pivots)")
    ap.add_argument("--speed", type=float, default=70.0, help="wheel speed, mm/s")
    ap.add_argument("--dry", action="store_true", help="only print the result, do not send it to the robot")
    ap.add_argument("--log", default="", help="file to keep the measured moves in (json)")
    a = ap.parse_args()
    bot = Robot(a.robot)
    s = bot.state()
    lid = s.get("lidar") or {}
    if not lid.get("ok") or not s["imu"].get("ok"):
        sys.exit("lidar or IMU not working: %s / %s" % (lid.get("error"), s["imu"].get("error")))
    if s["running"]:
        sys.exit("a run is active - press STOP first")

    caps, legs, grips = [capture(bot)], [], {}
    start = caps[0]
    if len(start["scan"]) < 25:
        sys.exit("the lidar sees too little here (%d directions within 3.5 m): move the robot nearer to "
                 "walls or furniture" % len(start["scan"]))
    near = float(np.hypot(start["scan"][:, 0], start["scan"][:, 1]).min())
    dist = min(a.dist, near - CLEAR_MM - 50.0)           # (the front is not known yet: free all round)
    if near < 400.0 or (a.dist and dist < 120.0):
        sys.exit("something is %d mm from the lidar: give the robot half a metre of free floor all round" % near)
    first = -dist if a.back else dist
    if dist and not a.back and (start["tof"] is None or start["tof"] < dist + 350.0):
        sys.exit("the distance sensor reads %s mm: the robot needs %d mm of free floor in front (or use --back)"
                 % (start["tof"], dist + 350))
    print("lidar sees %d directions, nearest thing %d mm away%s"
          % (len(start["scan"]), near, "; driving %d mm %s" % (dist, "back" if a.back else "ahead") if dist else ""))

    def step(kind, move, max_shift, **more):
        try:
            got = move()
        except MoveFailed as e:
            print("  ! %s" % e)
            caps.append(capture(bot))                    # the next move starts from here
            if kind == "pivot":
                moved = caps[-1]["mm"][0 if more["wheel"] == "right" else 1] - caps[-2]["mm"][0 if more["wheel"] == "right" else 1]
                grips.setdefault(("left" if more["wheel"] == "right" else "right", moved > 0), []).append(
                    grip(moved, wrap(caps[-1]["yaw"] - caps[-2]["yaw"])) or 0.0)
            return
        caps.append(capture(bot))
        if kind == "drive":
            more["heading"] = got
        g = leg(kind, caps[-2], caps[-1], max_shift, **more)
        if g is None:
            raise RuntimeError("the lidar sees too little here to compare two scans")
        note = "" if usable(g) else " - NOT USED"
        if kind == "drive":
            print("  drove %s: lidar saw %4.0f mm, wheels L %+4.0f R %+4.0f mm, heading %+5.1f deg   (scans fit to %.0f mm%s)"
                  % ("ahead" if g["sign"] > 0 else "back ", math.hypot(*g["t"]), g["wheels"][0], g["wheels"][1],
                     g["theta"], g["cost"], note))
        else:
            stood, drove = (0, 1) if g["wheel"] == "left" else (1, 0)
            name = ("left", "right")[drove]
            gr = grip(g["wheels"][drove], g["theta"])
            if gr is not None:
                grips.setdefault((name, g["wheels"][drove] > 0), []).append(gr)
            print("  pivot on the %-5s wheel: lidar %+6.1f deg, IMU %+6.1f deg, %s wheel rolled %+4.0f mm = grip %s"
                  "   (scans fit to %.0f mm%s)" % (g["wheel"], g["theta"], g["imu_theta"], name, g["wheels"][drove],
                                                  "?" if gr is None else "%.0f %%" % (100 * gr), g["cost"], note))
            if abs(g["wheels"][stood]) > 8.0:
                print("  ! the %s wheel did not stand still (%+.0f mm) - this pivot is not used" % (g["wheel"], g["wheels"][stood]))
                return
        legs.append(g)

    try:
        bot.control(action="motors", on=True)
        if dist:
            step("drive", lambda: drive_by(bot, first, a.speed), dist + 200.0, sign=math.copysign(1.0, first))
            step("drive", lambda: drive_by(bot, -first, a.speed), dist + 200.0, sign=-math.copysign(1.0, first))
        # one wheel stands still while the other drives: to the left, and back by as much
        # as it really turned (so a cable is never wound up)
        for stands, drives in (("left", "right"), ("right", "left")) if a.turn else ():
            home = caps[-1]["yaw"]
            step("pivot", lambda: pivot(bot, drives, a.turn, a.speed), 400.0, wheel=stands)
            back = wrap(home - caps[-1]["yaw"])
            if abs(back) > 20.0:
                step("pivot", lambda: pivot(bot, drives, back, a.speed), 400.0, wheel=stands)
    except KeyboardInterrupt:
        print("stopped by you")
    except RuntimeError as e:
        print("! %s" % e)
    finally:
        bot.control(action="manual", v=0, w=0)
        bot.control(action="motors", on=False)

    print()
    for name in ("left", "right"):
        f, b = grips.get((name, True)), grips.get((name, False))
        if f or b:
            print("%-5s wheel grip: forwards %s, backwards %s" % (name, "not tried" if not f else "%.0f %%" % (100 * min(f)),
                                                                 "not tried" if not b else "%.0f %%" % (100 * min(b))))
    weak = sorted(set(n for (n, _), v in grips.items() if min(v) < 0.6))
    if weak:
        print("! the %s wheel turns without moving the robot: check that it is pushed fully onto its axle, touches "
              "the floor and is not on a cable" % " and the ".join(w.upper() for w in weak))
    if a.log:
        with open(a.log, "w") as f:
            json.dump(legs, f, indent=1)
    turns = [(g["theta"], g["imu_theta"]) for g in legs if usable(g) and abs(g["theta"]) > 30.0]
    if turns:
        k = sum(abs(i) for _, i in turns) / sum(abs(t) for t, _ in turns)
        if abs(k - 1.0) > 0.02:
            print("IMU: it counts %.1f %% %s turning than the scans show" % (abs(k - 1.0) * 100, "more" if k > 1 else "less"))
    res = solve(legs)
    why = verdict(res, legs)
    if res is None:
        print("lidar: not measured (%s)" % "; ".join(why))
        return None
    print("lidar: its 0-degree mark points %+.1f deg from the robot's front%s%s"
          % (res["yaw"], "" if res["drives"] < 2 else " (the straight moves agree to %.1f deg)" % res["yaw_spread"],
             "" if res["pivot_yaw"] is None else "; the pivots say %+.1f deg, wheels %.0f mm apart"
             % (res["pivot_yaw"], res["base_mm"])))
    if res["pivots"]:
        print("lidar: centre %d mm %s the wheel axle, %d mm to the %s (the pivots agree to %d mm)"
              % (abs(res["x"]), "ahead of" if res["x"] >= 0 else "behind", abs(res["y"]),
                 "left" if res["y"] >= 0 else "right", res["xy_spread"]))
    else:
        why.append("no pivot could be measured: where the lidar sits is not known")
    if why:
        print("! not trusted, nothing sent to the robot:\n    - " + "\n    - ".join(sorted(set(why))))
    elif a.dry:
        print("(--dry: not sent to the robot)")
    else:
        bot.control(action="lidar_mount", yaw=round(res["yaw"], 1), x=round(res["x"]), y=round(res["y"]))
        time.sleep(1.0)
        lid = bot.state().get("lidar") or {}
        print("sent to the robot: %s, steering with the lidar: %s" % (lid.get("mount"), lid.get("steering")))
    return res


if __name__ == "__main__":
    main()
