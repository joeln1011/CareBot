"""Measure the camera lens (field of view) and, in the same turn, let the app
measure how the lidar is mounted.  Run on the laptop, robot on the floor:

    python tools/camera_fov.py --robot 192.168.137.142            # you turn the robot by hand
    python tools/camera_fov.py --robot 192.168.137.142 --spin     # the robot turns itself

How: the robot is turned in small steps.  At every stop the IMU heading and a
camera picture are kept.  Between two stops everything in the picture moves
sideways by exactly the angle the robot turned, so the pixel shift of matched
picture details gives pixels-per-degree across the picture, i.e. the lens.
Two lens models are fitted: "pinhole" (normal lens) and "fisheye" (wide-angle
lens, equal pixels per degree); the better one is reported with the lines to
put in config.py.

With --spin the robot turns left ~165 degrees, back, right ~165 degrees and back
(never a full circle, so a cable is not wound up).  It needs free space around
it (the turn is refused if the lidar sees something within 25 cm) and the
motors are switched off again at the end.  With a lidar whose direction is not
known yet, the app's own lidar calibration runs during the same turn."""
import argparse
import json
import math
import sys
import time
import urllib.request

import cv2
import numpy as np

STEP_DEG = 12.0          # turn this much between pictures
PAIR_DEG = (5.0, 22.0)   # picture pairs this far apart are compared
STILL_S = 0.9            # stand still this long before a picture


# ---------------------------------------------------------------- lens fit (pure, tested)
def bearing(model, f, x, width):
    """Bearing (deg, + = left) of picture column x for a lens with focal length f (pixels)."""
    u = (width / 2.0 - x) / f
    return math.degrees(math.atan(u)) if model == "pinhole" else math.degrees(u)


def focal(model, hfov, width):
    half = math.radians(hfov / 2.0)
    return (width / 2.0) / (math.tan(half) if model == "pinhole" else half)


def _cost(model, hfov, pairs, width, sign):
    f = focal(model, hfov, width)
    res = []
    for dyaw, matches in pairs:
        for x1, x2 in matches:
            # robot turned left by dyaw -> everything moved dyaw to the right
            res.append(abs(bearing(model, f, x2, width) - bearing(model, f, x1, width) + sign * dyaw))
    res.sort()
    keep = res[:max(1, int(len(res) * 0.7))]          # wrong matches: drop the worst 30 %
    return sum(keep) / len(keep)


def fit_lens(pairs, width, height):
    """pairs: [(heading change deg, [(x_before, x_after), ...]), ...].
    Returns the best lens: {"model", "hfov", "vfov", "error_deg", "matches", "mirrored", "other"}."""
    n = sum(len(m) for _, m in pairs)
    if n < 30:
        return None
    best = {}
    for model in ("pinhole", "fisheye"):
        top = 150.0 if model == "pinhole" else 200.0
        for sign in (1.0, -1.0):
            c, h = min((_cost(model, h, pairs, width, sign), h) for h in np.arange(30.0, top, 1.0))
            c, h = min((_cost(model, x, pairs, width, sign), x) for x in np.arange(h - 1.0, h + 1.0, 0.1))
            if model not in best or c < best[model][0]:
                best[model] = (c, h, sign)
    model = min(best, key=lambda m: best[m][0])
    c, h, sign = best[model]
    f = focal(model, h, width)
    v = 2.0 * (math.degrees(math.atan((height / 2.0) / f)) if model == "pinhole" else math.degrees((height / 2.0) / f))
    other = [m for m in best if m != model][0]
    return {"model": model, "hfov": round(float(h), 1), "vfov": round(float(v), 1), "error_deg": round(float(c), 2),
            "matches": n, "mirrored": sign < 0,
            "other": {"model": other, "hfov": round(float(best[other][1]), 1),
                      "error_deg": round(float(best[other][0]), 2)}}


def match(a, b):
    """Details found in both pictures: [(x in a, x in b), ...]."""
    orb = cv2.ORB_create(nfeatures=1200, scaleFactor=1.2, nlevels=6, edgeThreshold=8, fastThreshold=7)
    ga, gb = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY), cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)
    ka, da = orb.detectAndCompute(ga, None)
    kb, db = orb.detectAndCompute(gb, None)
    if da is None or db is None or len(ka) < 10 or len(kb) < 10:
        return []
    out = []
    for m in cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da, db, k=2):
        if len(m) < 2 or m[0].distance > 0.75 * m[1].distance:
            continue
        (x1, y1), (x2, y2) = ka[m[0].queryIdx].pt, kb[m[0].trainIdx].pt
        h = a.shape[0]
        # a turn in place moves things sideways only; and only near the horizon is
        # that sideways move the same angle as the turn
        if abs(y2 - y1) < 0.12 * h and abs(y1 - h / 2.0) < 0.3 * h:
            out.append((x1, x2))
    return out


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

    def frame(self):
        with urllib.request.urlopen(self.base + "/frame.jpg", timeout=4) as r:
            return cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_COLOR)


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def lidar_clear(s, limit=250.0):
    pts = (s.get("lidar") or {}).get("points") or []
    near = min((math.hypot(x, y) for x, y in pts), default=None)
    return near is None or near > limit, near


def wait_still(bot, seconds=STILL_S, timeout=8.0):
    t0 = still = time.time()
    while time.time() - t0 < timeout:
        s = bot.state()
        if abs(s["imu"].get("rate") or 0.0) > 1.0 or any(s.get("cmd") or [0, 0]):
            still = time.time()
        if time.time() - still >= seconds:
            return s
        time.sleep(0.15)
    return bot.state()


def turn_by(bot, deg, rate=38.0, near=250.0):
    """Turn in place by about `deg` with the drive pad (stops by itself if this script dies)."""
    s = bot.state()
    start, t0 = s["pose"]["yaw"], time.time()
    while time.time() - t0 < 4.0 + abs(deg) / 10.0:
        s = bot.state()
        ok, seen = lidar_clear(s, near)
        if not ok:
            raise RuntimeError("something is %d mm from the lidar - not turning" % seen)
        if s["imu"].get("tilt", 0) > 15 or (s.get("errors") or {}).get("wheels"):
            raise RuntimeError("stopped: tilt %.0f deg / %s" % (s["imu"].get("tilt", 0), (s.get("errors") or {}).get("wheels")))
        done = wrap(s["pose"]["yaw"] - start)
        left = abs(deg) - abs(done)
        if left <= (1.5 if rate > 30 else 4.0):          # (a slow turn still coasts a few degrees)
            break
        bot.control(action="manual", v=0, w=math.copysign(rate if left > 8 else min(rate, 24.0), deg))
        time.sleep(0.12)
    bot.control(action="manual", v=0, w=0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--robot", default="192.168.137.142")
    ap.add_argument("--spin", action="store_true", help="the robot turns itself (needs free floor around it)")
    ap.add_argument("--span", type=float, default=165.0, help="how far to turn each way with --spin")
    ap.add_argument("--step", type=float, default=STEP_DEG, help="degrees between pictures with --spin")
    ap.add_argument("--rate", type=float, default=38.0, help="turning speed with --spin, deg/s")
    ap.add_argument("--near", type=float, default=250.0,
                    help="refuse to turn with anything this close to the lidar, mm (a wall you put it at: 150)")
    ap.add_argument("--save", default="", help="folder to keep the pictures in")
    a = ap.parse_args()
    bot = Robot(a.robot)
    s = bot.state()
    if not s["camera"]["ok"] or not s["imu"].get("ok"):
        sys.exit("camera or IMU not working: %s / %s" % (s["camera"].get("error"), s["imu"].get("error")))
    if s["running"]:
        sys.exit("a run is active - press STOP first")
    lid = s.get("lidar") or {}
    want_lidar = bool(lid.get("ok")) and not lid.get("mount", {}).get("known")
    tof = s["tof"].get("mm")
    if want_lidar:
        if tof is not None and tof < 100:
            print("! distance sensor reads %d mm (covered?) - the lidar direction cannot be measured now" % tof)
            want_lidar = False
        else:
            bot.control(action="lidar_calibrate")
            print("lidar: measuring its direction during the same turn")

    shots = []                                           # (heading, picture)

    def shoot():
        st = wait_still(bot)
        img = bot.frame()
        if img is not None:
            shots.append((st["pose"]["yaw"], img))
            note = (st.get("lidar") or {}).get("calib_note", "") if want_lidar else ""
            print("  picture %2d at heading %+6.1f deg   %s" % (len(shots), st["pose"]["yaw"], note))
            if a.save:
                cv2.imwrite("%s/fov_%02d_%+04d.jpg" % (a.save, len(shots), round(st["pose"]["yaw"])), img)

    try:
        if a.spin:
            ok, seen = lidar_clear(s, a.near)
            if not ok:
                sys.exit("something is %d mm from the lidar: give the robot 30 cm of free floor all round" % seen)
            bot.control(action="motors", on=True)
            shoot()
            for direction in (1.0, -1.0):
                for _ in range(int(a.span / a.step)):
                    turn_by(bot, direction * a.step, a.rate, a.near)
                    shoot()
                home = wrap(shots[0][0] - bot.state()["pose"]["yaw"])
                turn_by(bot, home, 45.0, a.near)         # back to the start, in one go
                shoot()
        else:
            print("Turn the robot by hand, about a hand's width at the front each time, then let go.\n"
                  "Ctrl+C when you have gone round about half a circle.")
            last = None
            while len(shots) < 40:
                st = wait_still(bot, timeout=3600)
                if last is None or abs(wrap(st["pose"]["yaw"] - last)) >= PAIR_DEG[0]:
                    shoot()
                    last = shots[-1][0]
                time.sleep(0.3)
    except KeyboardInterrupt:
        print("stopped by you")
    except RuntimeError as e:
        print("! %s" % e)
    finally:
        if a.spin:
            bot.control(action="manual", v=0, w=0)
            bot.control(action="motors", on=False)

    pairs = []
    for (y1, i1), (y2, i2) in zip(shots, shots[1:]):
        d = wrap(y2 - y1)
        if PAIR_DEG[0] <= abs(d) <= PAIR_DEG[1]:
            m = match(i1, i2)
            if len(m) >= 8:
                pairs.append((d, m))
    h, w = (shots[0][1].shape[:2] if shots else (240, 320))
    res = fit_lens(pairs, w, h)
    print()
    if res is None:
        print("camera: not enough matching detail between the pictures (%d usable pairs) - try again in a "
              "room with more to look at, in good light" % len(pairs))
    else:
        o = res["other"]
        print("camera: %s lens, %.1f deg wide, %.1f deg high   (fit error %.2f deg over %d matches in %d pairs;"
              " as a %s lens: %.1f deg, error %.2f)" % (res["model"], res["hfov"], res["vfov"], res["error_deg"],
                                                       res["matches"], len(pairs), o["model"], o["hfov"], o["error_deg"]))
        if res["mirrored"]:
            print("! the picture moves the WRONG way when the robot turns: it is mirrored or upside down - "
                  "check CAMERA_ROTATION in config.py")
        print("config.py:\n    CAMERA_FOV = (%.1f, %.1f)\n    CAMERA_FISHEYE = %s" % (res["hfov"], res["vfov"], res["model"] == "fisheye"))
    if want_lidar:
        time.sleep(1.5)
        print("lidar: %s" % (bot.state().get("lidar") or {}).get("calib_note", ""))
    return res


if __name__ == "__main__":
    main()
