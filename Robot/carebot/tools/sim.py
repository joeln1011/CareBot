"""Offline test of planner.py in simulated rooms (runs on the laptop, no robot).

    python tools/sim.py            # run all scenarios, print a table
    python tools/sim.py --svg out  # also write one SVG path plot per scenario

Models the GoPiGo's kinematics, the narrow distance-sensor beam, a camera that
detects the person ~1 s late (with misses), wheel encoders and IMU heading -
and a 360-degree lidar (5 revolutions a second, 2 deg apart, range noise,
missing returns, a mount that is a few degrees off).  Every room is run twice:
with the distance sensor alone, and with the lidar as well.
"""
import argparse, math, os, random, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import config as C                                   # noqa: E402
from planner import (Planner, Inputs, Target, wrap180, WHEEL_BASE_MM,  # noqa: E402
                     WHEEL_CIRC_MM)
from lidar import Mount, ScanBuilder                 # noqa: E402
from uwb import Tracker, room_to_robot               # noqa: E402

ROBOT_R = 110.0        # body radius for collisions (mm)
SENSOR_AHEAD = 90.0    # distance sensor sits this far in front of the centre
PERSON_R = 180.0
DT = 1.0 / C.CONTROL_HZ
DET_PERIOD, DET_LATENCY = 0.45, 0.4   # TFLite on the robot (~0.35 s/frame); --slow-detector = opencv
LIDAR_PERIOD = 0.2     # one revolution
LIDAR_AT = (-20.0, 0.0)  # where the lidar really sits (mm from the axle centre)


class World(object):
    def __init__(self, person, rects=(), circles=(), walls=(), room=(-3000, -2500, 4500, 2500), low=(), cable=None):
        # rects/circles: low obstacles (block the robot and the distance sensor,
        # but the camera sees a standing person over them); walls also hide the person;
        # low: so low that the lidar's plane passes over them (the distance sensor sees them);
        # cable: (heading, half width, mm) - the robot's own power cable: facing within
        # `half width` degrees of `heading` it hangs in front of the distance sensor, which
        # then reads `mm` wherever the robot stands
        self.person, self.circles, self.room, self.cable = person, list(circles), room, cable
        self.walls = list(walls)
        self.tall = list(rects) + self.walls
        self.rects = self.tall + list(low)

    def ray(self, x, y, ang, maxd=3000.0, with_person=True, walls_only=False, lidar=False):
        dx, dy = math.cos(ang), math.sin(ang)
        best = maxd
        x0, y0, x1, y1 = self.room
        for t in self._ray_rect(x, y, dx, dy, (x0, y0, x1, y1), inside=True):
            best = min(best, t)
        for r in (self.walls if walls_only else self.tall if lidar else self.rects):
            for t in self._ray_rect(x, y, dx, dy, r):
                best = min(best, t)
        circ = [] if walls_only else list(self.circles)
        circ += [(self.person[0], self.person[1], PERSON_R)] if with_person else []
        for cx, cy, cr in circ:
            fx, fy = x - cx, y - cy
            b = fx * dx + fy * dy
            cc = fx * fx + fy * fy - cr * cr
            disc = b * b - cc
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if t > 0:
                    best = min(best, t)
        return best

    @staticmethod
    def _ray_rect(x, y, dx, dy, r, inside=False):
        x0, y0, x1, y1 = r
        out = []
        for (px, ex, lo, hi, oy, ey) in ((x0, dx, y0, y1, y, dy), (x1, dx, y0, y1, y, dy)):
            if abs(ex) > 1e-9:
                t = (px - x) / ex
                if t > 0 and lo <= oy + t * ey <= hi:
                    out.append(t)
        for (py, ey, lo, hi, ox, ex) in ((y0, dy, x0, x1, x, dx), (y1, dy, x0, x1, x, dx)):
            if abs(ey) > 1e-9:
                t = (py - y) / ey
                if t > 0 and lo <= ox + t * ex <= hi:
                    out.append(t)
        return out

    def clearance(self, x, y):
        """Distance from robot centre to the nearest obstacle surface."""
        d = 1e9
        x0, y0, x1, y1 = self.room
        d = min(d, x - x0, x1 - x, y - y0, y1 - y)
        for rx0, ry0, rx1, ry1 in self.rects:
            ddx = max(rx0 - x, 0, x - rx1)
            ddy = max(ry0 - y, 0, y - ry1)
            d = min(d, math.hypot(ddx, ddy))
        for cx, cy, cr in self.circles:
            d = min(d, math.hypot(x - cx, y - cy) - cr)
        return d


def lidar_scan(world, builder, true_pose, est_pose, t, n, rnd, mount_error=0.0):
    """One revolution: rays from where the lidar really is, turned into a Scan
    with the pose the robot believes it has (as on the robot)."""
    x, y, yaw = true_pose
    ex, ey, eyaw = est_pose
    h = math.radians(yaw)
    lx = x + LIDAR_AT[0] * math.cos(h) - LIDAR_AT[1] * math.sin(h)
    ly = y + LIDAR_AT[0] * math.sin(h) + LIDAR_AT[1] * math.cos(h)
    ox, oy = builder.origin(ex, ey, eyaw)
    for k in range(180):
        a = k * 2.0 + rnd.uniform(0.0, 1.9)             # the lidar's own angle
        r = world.ray(lx, ly, math.radians(yaw + builder.mount.bearing(a) + mount_error), maxd=12000.0, lidar=True)
        if r >= 12000.0 or rnd.random() < 0.04:
            r = 0.0                                     # no return
        else:
            r += rnd.gauss(0.0, 6.0)
        builder.add(a, r, ox, oy, eyaw)
    return builder.finish(t, ox, oy, n)


def with_dispenser(world, box=(-480.0, -300.0, -180.0, 300.0)):
    """The same room with the dispenser (a cabinet) standing right behind the start mark."""
    import copy
    w = copy.copy(world)
    w.tall, w.rects = world.tall + [box], world.rects + [box]
    return w


def run(name, world, start=(0.0, 0.0, 0.0), seed=1, max_s=150.0, svg_dir=None, lidar=False, mount_error=3.0,
        uwb=False, tof_skew=0.0, go_home=False):
    # tof_skew: the distance sensor has been pushed aside and looks this many degrees to the left
    # go_home: 3 s after arriving, drive back to the start mark (the dispenser) as after a delivery
    rnd = random.Random(seed)
    # UWB: three anchors in room corners, a tag on the patient.  Each distance is off by a
    # fixed error per anchor plus noise, and now and then far too long (signal through a body).
    rx0, ry0, rx1, ry1 = world.room
    anchors = {"81": (rx0, ry0, 1800.0), "82": (rx1, ry0, 1800.0), "83": (rx0, ry1, 1800.0)}
    tracker = Tracker(anchors, tag_z=1000.0) if uwb else None
    uwb_bias = {k: rnd.uniform(-100.0, 100.0) for k in anchors}
    next_uwb, uwb_fix = 0.3, None
    x, y, yaw = start
    pl = Planner(C)
    pl.home = (start[0], start[1], start[2])
    arrive, limit = None, max_s        # arrive: (time, distance to the patient, collisions, closest pass) on arrival
    builder = ScanBuilder(Mount(LIDAR_AT[0], LIDAR_AT[1], 0.0), C.LIDAR_BIN_DEG, C.LIDAR_MIN_MM, C.LIDAR_MAX_MM,
                          C.LIDAR_BODY)
    scan, next_scan = None, 0.0
    odo, t = 0.0, 0.0
    hist_yaw = []                      # (t, imu yaw)
    target, det_frame_t, next_det = None, 0.0, 0.5
    visual = []
    path, collisions, min_clear, avoids = [], 0, 1e9, 0
    coll_log = []
    bump = 0.0
    states = []
    drift = rnd.uniform(-0.3, 0.3)     # IMU drift deg/s
    imu_off = 0.0
    ex, ey = x, y                      # odometry estimate of the position
    while t < limit:
        imu_yaw = wrap180(yaw + imu_off)
        hist_yaw.append((t, imu_yaw, x, y, yaw))   # imu yaw + true pose
        # ---- distance sensor: 5 rays across the beam, from the sensor position
        sx, sy = x + SENSOR_AHEAD * math.cos(math.radians(yaw)), y + SENSOR_AHEAD * math.sin(math.radians(yaw))
        d = min(world.ray(sx, sy, math.radians(yaw + tof_skew + a)) for a in (-12, -6, 0, 6, 12))
        tof = d + rnd.gauss(0, 10) if d < C.TOF_MAX_MM else 8190.0
        if world.cable is not None and abs(wrap180(yaw - world.cable[0])) <= world.cable[1]:
            tof = min(tof, world.cable[2] + rnd.gauss(0, 12))
        # ---- camera detection (finishes DET_LATENCY after capture)
        if t >= next_det:
            next_det += DET_PERIOD
            tc = t - DET_LATENCY
            past = [h for h in hist_yaw if h[0] <= tc]
            if past:
                _, yaw_c, cx, cy, cyaw = past[-1]      # what the camera saw at capture time
                px, py = world.person
                rng = math.hypot(px - cx, py - cy)
                bearing = wrap180(math.degrees(math.atan2(py - cy, px - cx)) - cyaw)
                occluded = world.ray(cx, cy, math.atan2(py - cy, px - cx), with_person=False, walls_only=True) < rng - PERSON_R
                det_frame_t = tc
                # chairs (circles) are labelled obstacles for the detector, like on the robot
                vis = []
                for ox, oy, orad in world.circles:
                    od = math.hypot(ox - cx, oy - cy)
                    ob = wrap180(math.degrees(math.atan2(oy - cy, ox - cx)) - cyaw)
                    if od < 2500 and abs(ob) < C.CAMERA_HFOV / 2 and rnd.random() > 0.2:
                        half = math.degrees(math.asin(min(1.0, orad / od)))
                        vis.append((wrap180(yaw_c + ob - half), wrap180(yaw_c + ob + half), "chair", t))
                # keep each labelled obstacle 3 s after it was last seen (detections flicker)
                visual = [v for v in visual if t - v[3] < 3.0] + vis
                if abs(bearing) < C.CAMERA_HFOV / 2 and not occluded and rnd.random() > 0.1:
                    b = bearing + rnd.gauss(0, 2.0)
                    cam_d = (rng - PERSON_R - SENSOR_AHEAD) * rnd.uniform(0.8, 1.2)  # box-height estimate
                    target = Target(tc, b, wrap180(yaw_c + b), 0.85, cam_d)
        if lidar and t >= next_scan:
            next_scan += LIDAR_PERIOD
            scan = lidar_scan(world, builder, (x, y, yaw), (ex, ey, imu_yaw), t,
                              0 if scan is None else scan.n + 1, rnd, mount_error)
        if tracker is not None and t >= next_uwb:
            next_uwb += 0.2
            ranges = {}
            for k, (ax, ay, az) in anchors.items():
                d = math.sqrt((world.person[0] - ax) ** 2 + (world.person[1] - ay) ** 2 + (az - 1000.0) ** 2)
                ranges[k] = d + uwb_bias[k] + rnd.gauss(0.0, 80.0) + (rnd.uniform(400.0, 1200.0) if rnd.random() < 0.05 else 0.0)
            if tracker.update(t, ranges) is not None:
                mx, my = room_to_robot((start[0], start[1], start[2]), tracker.xy[0], tracker.xy[1])
                uwb_fix = (mx, my, t)
        inp = Inputs(t=t, running=True, tof_mm=tof, tof_age=0.0, x=ex, y=ey, yaw=imu_yaw, tilt=0.0,
                     uwb=uwb_fix,
                     bump=bump, odo_mm=odo, target=target, det_frame_t=det_frame_t, battery=9.0,
                     visual_obstacles=[v[:3] for v in visual if t - v[3] < 3.0],
                     lidar=scan, lidar_age=0.0 if scan is None else t - scan.t)
        bump = 0.0
        l, r = pl.step(inp)
        if not states or states[-1] != (pl.state, pl.phase):
            states.append((pl.state, pl.phase))
            if pl.state == "AVOID" and pl.phase in ("BACKUP", "SCAN_GOTO") and \
                    (len(states) < 2 or states[-2][0] != "AVOID" or states[-2][1] == "DETOUR"):
                avoids += 1
        if pl.state == "ARRIVED" and arrive is None:
            arrive = (t, math.hypot(x - world.person[0], y - world.person[1]) - PERSON_R - SENSOR_AHEAD,
                      collisions, min_clear)
            if not go_home:
                break
            limit, min_clear = t + 3.0 + max_s, 1e9
        if arrive is not None:
            if pl.done_request:                     # back at the dispenser
                break
            if not pl.returning and t - arrive[0] >= 3.0:
                pl.go_home(t, "The patient has the medicine -> driving back to the dispenser (the start mark)")
        # ---- kinematics (with 5 % wheel noise)
        vl = l / 360.0 * WHEEL_CIRC_MM * rnd.uniform(0.95, 1.05)
        vr = r / 360.0 * WHEEL_CIRC_MM * rnd.uniform(0.95, 1.05)
        v, w = (vl + vr) / 2.0, math.degrees((vr - vl) / WHEEL_BASE_MM)
        nyaw = yaw + w * DT
        nx = x + v * DT * math.cos(math.radians((yaw + nyaw) / 2))
        ny = y + v * DT * math.sin(math.radians((yaw + nyaw) / 2))
        if world.clearance(nx, ny) < ROBOT_R or math.hypot(nx - world.person[0], ny - world.person[1]) < ROBOT_R + PERSON_R:
            collisions += 1
            bump = 6.0
            coll_log.append((round(t, 1), pl.state, pl.phase, int(x), int(y), round(yaw), int(tof), round(pl.v), round(pl.w)))
        else:
            x, y = nx, ny
            odo += v * DT
            # odometry estimate: encoder distance along the (drifting) IMU heading
            ex += v * DT * math.cos(math.radians(imu_yaw))
            ey += v * DT * math.sin(math.radians(imu_yaw))
        yaw = wrap180(nyaw)
        imu_off += drift * DT
        min_clear = min(min_clear, world.clearance(x, y) - ROBOT_R)
        path.append((x, y, pl.state))
        t += DT
    dist = math.hypot(x - world.person[0], y - world.person[1]) - PERSON_R - SENSOR_AHEAD
    out = arrive or (t, dist, collisions, min_clear)    # the way to the patient
    res = {"name": name, "arrived": arrive is not None, "time_s": round(out[0], 1),
           "final_mm": int(out[1]), "collisions": out[2], "min_clear_mm": int(out[3]),
           "avoids": avoids, "end": pl.state + ("/" + pl.phase if pl.phase else ""),
           "reason": pl.reason, "coll_log": coll_log}
    if go_home and arrive is not None:                  # the way back, measured in the real room
        res.update(home=pl.state == "HOME", home_s=round(t - arrive[0] - 3.0, 1),
                   home_mm=int(math.hypot(x - start[0], y - start[1])),
                   believed_mm=int(math.hypot(ex - start[0], ey - start[1])),
                   home_deg=int(round(wrap180(yaw - start[2]))), home_coll=collisions - arrive[2],
                   home_clear_mm=int(min_clear))
    if svg_dir:
        write_svg(os.path.join(svg_dir, name + ".svg"), world, path, start, res)
    return res, pl


def write_svg(fn, world, path, start, res):
    x0, y0, x1, y1 = world.room
    s = 0.12
    W, H = (x1 - x0) * s, (y1 - y0) * s
    X = lambda v: (v - x0) * s
    Y = lambda v: (y1 - v) * s
    col = {"SEARCH": "#5b8def", "APPROACH": "#2fb36d", "AVOID": "#f0a030", "STUCK": "#e04848",
           "LOST": "#999", "ARRIVED": "#2fb36d", "HOME": "#2fb36d"}
    out = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="sans-serif" font-size="12">' % (W, H + 22),
           '<rect width="100%" height="100%" fill="#fff"/>',
           '<rect x="0" y="0" width="%d" height="%d" fill="none" stroke="#333" stroke-width="3"/>' % (W, H)]
    for rx0, ry0, rx1, ry1 in world.rects:
        out.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="#888"/>' % (X(rx0), Y(ry1), (rx1 - rx0) * s, (ry1 - ry0) * s))
    for cx, cy, cr in world.circles:
        out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#888"/>' % (X(cx), Y(cy), cr * s))
    px, py = world.person
    out.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#c33"/><text x="%.1f" y="%.1f">patient</text>' % (X(px), Y(py), PERSON_R * s, X(px) + 8, Y(py) - 8))
    for (ax, ay, st), (bx, by, _) in zip(path, path[1:]):
        out.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="2"/>' % (X(ax), Y(ay), X(bx), Y(by), col.get(st, "#000")))
    out.append('<circle cx="%.1f" cy="%.1f" r="5" fill="#000"/>' % (X(start[0]), Y(start[1])))
    out.append('<text x="4" y="%d">%s: %s in %.1fs, %d avoids, %d collisions</text>' % (H + 16, res["name"], "ARRIVED" if res["arrived"] else res["end"], res["time_s"], res["avoids"], res["collisions"]))
    out.append('</svg>')
    with open(fn, "w") as f:
        f.write("\n".join(out))


SCENARIOS = [
    ("open_room", World((2500, 800))),
    ("box_in_the_way", World((2600, 0), rects=[(1000, -350, 1400, 350)])),
    ("patient_behind", World((-2000, 600))),
    ("wall_with_door", World((2800, 150), walls=[(1300, -2500, 1450, -250), (1300, 450, 1450, 2500)])),
    # patient hidden behind the wall from the start: the camera cannot find
    # them (expected failure; this is what UWB fixes at Checkpoint 2)
    ("hidden_behind_wall", World((2600, 900), walls=[(1300, -2500, 1450, -350), (1300, 350, 1450, 2500)])),
    ("chairs", World((3000, 300), circles=[(1000, 100, 220), (1700, -400, 220), (1900, 600, 220), (2400, 0, 200)])),
    ("box_patient_left", World((2200, 1300), rects=[(700, 200, 1100, 900)])),
    # starts with a basket 11 cm in front of the distance sensor (seen on the real robot)
    ("basket_close_start", World((2600, 300), rects=[(200, -250, 500, 250)])),
    # a box lower than the lidar's plane: only the distance sensor can see it
    ("low_box", World((2600, 0), low=[(1000, -300, 1300, 300)])),
    # furniture across the room with one opening off to the side
    ("side_opening", World((2600, 1200), rects=[(900, -1200, 1300, 450), (900, 1100, 1300, 2500)])),
    # the robot's own power cable hangs in front of the distance sensor whenever it faces
    # the patient's way (seen on the real robot); a box stands in the way as well
    ("own_cable", World((2600, 0), rects=[(1200, -300, 1500, 300)], cable=(0.0, 60.0, 150.0))),
]

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--svg", help="directory for SVG path plots")
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--slow-detector", action="store_true", help="opencv timing: 2.7 s per frame")
    ap.add_argument("--lidar", choices=("off", "on", "both"), default="both",
                    help="distance sensor only, with the lidar, or one table for each (default)")
    ap.add_argument("--uwb", action="store_true",
                    help="the patient wears a UWB tag (3 anchors in the room corners)")
    ap.add_argument("--mount-error", type=float, default=3.0,
                    help="degrees the lidar's real direction differs from what the robot believes")
    ap.add_argument("--return", dest="go_home", action="store_true",
                    help="after arriving, drive back to the start mark (the dispenser); every room is run "
                         "as it is and with a cabinet standing right behind the mark")
    a = ap.parse_args()
    if a.slow_detector:
        DET_PERIOD, DET_LATENCY = 2.7, 2.6
        C.TARGET_FRESH_S, C.SEARCH_LOOK_MAX_S = 5.0, 7.0
    if a.svg:
        os.makedirs(a.svg, exist_ok=True)
    if a.go_home:
        for with_lidar in {"off": (False,), "on": (True,), "both": (False, True)}[a.lidar]:
            ok = total = 0
            off, turn = [], []
            print("\n=== back to the dispenser: %s ===" % ("distance sensor + lidar" if with_lidar else "distance sensor only"))
            print("%-28s %4s %6s %7s %8s %9s %6s %5s  %s" % ("scenario", "seed", "home", "time_s", "real_mm", "believed", "deg", "coll", "end / reason"))
            for name, w in SCENARIOS:
                if (name.startswith("hidden") and not a.uwb) or (name == "own_cable" and not with_lidar):
                    continue                        # rooms where the robot does not reach the patient at all
                for label, world in ((name, w), (name + "+cabinet", with_dispenser(w))):
                    for seed in range(1, a.seeds + 1):
                        svg = a.svg if seed == 1 else None
                        if svg:
                            svg = os.path.join(svg, "return_lidar" if with_lidar else "return")
                            os.makedirs(svg, exist_ok=True)
                        res, pl = run(label, world, seed=seed, svg_dir=svg, lidar=with_lidar, mount_error=a.mount_error,
                                      uwb=a.uwb, go_home=True)
                        if not res["arrived"]:
                            print("%-28s %4d  (did not reach the patient: %s)" % (label, seed, res["reason"][:60]))
                            continue
                        total += 1
                        good = res["home"] and res["home_mm"] <= 500 and abs(res["home_deg"]) <= 25 and res["home_coll"] == 0
                        ok += good
                        if good:
                            off.append(res["home_mm"])
                            turn.append(abs(res["home_deg"]))
                        print("%-28s %4d %6s %7.1f %8d %9d %6d %5d  %s" % (
                            label, seed, res["home"], res["home_s"], res["home_mm"], res["believed_mm"], res["home_deg"],
                            res["home_coll"], "" if good else res["end"] + ": " + res["reason"][:70]))
                        if a.verbose and not good:
                            for e in list(pl.events)[-12:]:
                                print("      ", e)
            print("\n%d/%d runs came back to within 0.5 m of the start mark (measured in the room), facing the "
                  "start direction within 25 deg, without collisions" % (ok, total))
            if off:
                print("distance from the mark: %d mm on average, %d mm at worst; direction off by %d deg on average, %d at worst"
                      % (sum(off) / len(off), max(off), sum(turn) / len(turn), max(turn)))
        sys.exit(0)
    for with_lidar in {"off": (False,), "on": (True,), "both": (False, True)}[a.lidar]:
        ok = total = 0
        times, clears = [], []
        print("\n=== %s ===" % ("distance sensor + lidar" if with_lidar else "distance sensor only"))
        print("%-18s %4s %8s %8s %6s %6s %6s  %s" % ("scenario", "seed", "arrived", "time_s", "final", "coll", "avoid", "end / reason"))
        for name, w in SCENARIOS:
            for seed in range(1, a.seeds + 1):
                svg = a.svg if seed == 1 else None
                if svg and with_lidar:
                    svg = os.path.join(svg, "lidar")
                    os.makedirs(svg, exist_ok=True)
                res, pl = run(name, w, seed=seed, svg_dir=svg, lidar=with_lidar, mount_error=a.mount_error, uwb=a.uwb)
                hidden = name.startswith("hidden") and not a.uwb     # with a tag, walls do not hide the patient
                if name == "own_cable" and not with_lidar:
                    print("%-18s %4d %8s %8.1f  (expected: only the lidar can show that the cable is not in the room)"
                          % (name, seed, res["arrived"], res["time_s"]))
                    continue
                total += 0 if hidden else 1
                good = (res["arrived"] and res["final_mm"] <= 700 and res["collisions"] == 0
                        and res["time_s"] <= 120)
                if hidden:
                    print("%-18s %4d %8s %8.1f  (expected: camera cannot see through walls)" % (name, seed, res["arrived"], res["time_s"]))
                    continue
                ok += good
                if good:
                    times.append(res["time_s"])
                    clears.append(res["min_clear_mm"])
                print("%-18s %4d %8s %8.1f %6d %6d %6d  %s" % (name, seed, res["arrived"], res["time_s"], res["final_mm"],
                                                             res["collisions"], res["avoids"],
                                                             "" if good else res["end"] + ": " + res["reason"][:70]))
                if a.verbose and not good:
                    for e in list(pl.events)[-12:]:
                        print("      ", e)
        print("\n%d/%d runs truly reached the patient (<= 0.7 m, measured) within 120 s without collisions" % (ok, total))
        if times:
            print("mean time %.1f s; closest pass to an obstacle: %d mm on average, %d mm at worst"
                  % (sum(times) / len(times), sum(clears) / len(clears), min(clears)))
