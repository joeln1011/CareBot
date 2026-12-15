"""Place the UWB anchors with the tag alone: no tape measure, no walking survey.

Run on the laptop, with the robot switched on, its app running and the tag sending.

  1. Record while you hold the tag against each anchor in turn (about 15 s each,
     touching it; keep your body out of the line to the other two anchors):
         python tools/uwb_place.py record --robot 10.10.10.10 ranges.csv
     Ctrl+C when all three are done.
  2. Work out the triangle of anchors from that recording:
         python tools/uwb_place.py anchors ranges.csv uwb_anchors.json
  3. Robot on its start mark, facing its usual way.  Place the robot among the anchors:
         python tools/uwb_place.py robot --robot 10.10.10.10 uwb_anchors.json
     It asks you to lay the tag on the robot, then 1.5 m straight in front of it,
     then 1 m to its left (the last one tells left from right).
  4. Upload the file and load it (no restart needed):
         node ../robot.mjs put uwb_anchors.json carebot/uwb_anchors.json
         curl -X POST http://10.10.10.10:8000/api/control -H "Content-Type: application/json" -d "{\\"action\\": \\"uwb_reload\\"}"

Why it works: with the tag beside one anchor, its distances to the other two are
the distances between the anchors.  Three such distances fix the triangle.  The
tag's reading of the anchor it lies beside is useless (a board touching the tag
reads -0.5 to -1 m), so only the other two are used.

When the robot's start mark moves, only step 3 is needed again.
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import uwb  # noqa: E402

IDS = ("81", "82", "83")
BESIDE_MM = 300.0          # a reading under this (often below zero) means the tag touches that anchor
FAR_MM = 700.0             # readings of the other anchors under this are not used
MIN_READINGS = 5           # readings needed beside each anchor
DISAGREE_MM = 300.0        # the two ways of measuring one side differ more than this: warn


def state(robot):
    url = "http://%s/api/state" % (robot if ":" in robot else robot + ":8000")
    with urllib.request.urlopen(url, timeout=4) as r:
        return json.loads(r.read().decode("utf-8"))


def ranges_now(robot):
    """The tag's latest distance to each anchor, {id: mm}, as the robot hears them."""
    return {k: float(v) for k, v in ((state(robot).get("uwb") or {}).get("ranges") or {}).items()}


def low(v, q=0.3):
    """A low quantile: a link through a person reads up to 1 m long, never short."""
    v = sorted(v)
    return v[int(q * (len(v) - 1))]


def median(v):
    return low(v, 0.5)


def anchor_sides(rows, bias=None):
    """rows [{id: mm}] recorded while the tag lay beside each anchor in turn ->
    ({(a, b): mm between anchors a and b}, {id: readings beside it},
     {(a, b): (from a's visit, from b's visit)} for sides measured both ways).
    Each side is measured twice (tag at a, tag at b).  A signal that passes through
    a person or a wall reads long, never short, so the shorter one is kept."""
    bias = bias or {}
    seen, sides = {}, {}
    for k in IDS:
        near = [r for r in rows if k in r and r[k] < BESIDE_MM]
        seen[k] = len(near)
        if len(near) < MIN_READINGS:
            continue
        for o in IDS:
            if o != k:
                v = [r[o] - bias.get(o, 0.0) for r in near if o in r and r[o] >= FAR_MM]
                if len(v) >= MIN_READINGS:
                    sides[(k, o)] = low(v)
    out, both_ways = {}, {}
    for a, b in (("81", "82"), ("81", "83"), ("82", "83")):
        got = [sides[p] for p in ((a, b), (b, a)) if p in sides]
        if got:
            out[(a, b)] = min(got)
        if len(got) == 2:
            both_ways[(a, b)] = tuple(got)
    return out, seen, both_ways


def triangle(sides):
    """Anchor positions from the three distances: 81 at (0, 0), 82 along +x, 83 on the +y side."""
    d12, d13, d23 = sides[("81", "82")], sides[("81", "83")], sides[("82", "83")]
    x3 = (d13 * d13 - d23 * d23 + d12 * d12) / (2.0 * d12)
    y3 = math.sqrt(max(d13 * d13 - x3 * x3, 0.0))
    return {"81": (0.0, 0.0), "82": (d12, 0.0), "83": (x3, y3)}


def place_robot(on, ahead, left=None):
    """The tag's room position lying on the robot, straight in front of it and (optional)
    to its left -> ((x, y, heading deg) of the robot, mirrored).  mirrored = True when
    the left point came out on the right: the anchor triangle is the wrong way round,
    flip every y (anchors and points) and call again."""
    ax, ay = ahead[0] - on[0], ahead[1] - on[1]
    heading = math.degrees(math.atan2(ay, ax))
    mirrored = False
    if left is not None:
        lx, ly = left[0] - on[0], left[1] - on[1]
        mirrored = ax * ly - ay * lx < 0.0           # counter-clockwise from "ahead" = left
    return (on[0], on[1], heading), mirrored


def cmd_record(a):
    print("Recording to %s.  Hold the tag against anchor 81, then 82, then 83 (15 s each). Ctrl+C to finish." % a.out)
    n = 0
    with open(a.out, "a") as f:
        try:
            while True:
                try:
                    r = ranges_now(a.robot)
                    f.write("%.2f,%s\n" % (time.time(), ",".join(str(int(r[k])) if k in r else "" for k in IDS)))
                    f.flush()
                    n += 1
                    beside = [k for k in IDS if k in r and r[k] < BESIDE_MM]
                    print("\r%5d readings   %s   %-30s" % (n, "  ".join("%s %5s" % (k, int(r[k]) if k in r else "-") for k in IDS),
                                                        "beside %s" % beside[0] if beside else ""), end="", flush=True)
                except Exception as e:
                    print("\rrobot not answering (%s)" % type(e).__name__, end="", flush=True)
                time.sleep(0.3)
        except KeyboardInterrupt:
            print("\nsaved %d readings" % n)


def read_rows(path):
    rows = []
    for line in open(path):
        p = line.strip().split(",")
        r = {}
        for k, v in zip(IDS, p[1:4]):
            try:
                r[k] = float(v)
            except ValueError:
                pass
        if r:
            rows.append(r)
    return rows


def parse_bias(items):
    return {k: float(v) for k, v in (s.split("=") for s in items or [])}


def cmd_anchors(a):
    bias = parse_bias(a.bias)
    sides, seen, both_ways = anchor_sides(read_rows(a.csv), bias)
    for k in IDS:
        print("tag beside %s: %d readings%s" % (k, seen[k], "" if seen[k] >= MIN_READINGS else "  <- NOT ENOUGH, record it again"))
    for (p, q), d in sorted(sides.items()):
        two = both_ways.get((p, q))
        note = ""
        if two is None:
            note = "  (measured one way only)"
        elif abs(two[0] - two[1]) > DISAGREE_MM:
            note = "  (%.2f m one way, %.2f m the other: the shorter is kept; check it by pacing)" % (two[0] / 1000.0, two[1] / 1000.0)
        print("anchor %s - anchor %s: %.2f m%s" % (p, q, d / 1000.0, note))
    if len(sides) < 3:
        sys.exit("not all three distances between the anchors were found")
    tri = triangle(sides)
    z = a.z
    out = {"anchors": {k: [round(x), round(y), z] for k, (x, y) in tri.items()}, "tag_z": z, "bias": bias,
           "home": [0.0, 0.0, 0.0], "robot_placed": False, "fit_mm": {}, "spots": [], "source": "tag"}
    with open(a.out, "w", newline="\n") as f:
        json.dump(out, f, indent=1, sort_keys=True)
    print("anchors: %s\nwritten %s - now place the robot (step 3)" % (out["anchors"], a.out))


def average_position(robot, anchors, tag_z, bias, seconds):
    got = {}
    t0 = time.time()
    while time.time() - t0 < seconds:
        try:
            for k, v in ranges_now(robot).items():
                got.setdefault(k, []).append(v)
        except Exception:
            pass
        time.sleep(0.25)
    now = uwb.unbias({k: median(v) for k, v in got.items() if k in anchors}, bias)
    if any(v < FAR_MM for v in now.values()):
        print("  (the tag is very near an anchor; that reading is unreliable)")
    fix = uwb.locate(anchors, now, tag_z) if len(now) >= 3 else None
    if fix is None:
        print("  only these anchors were heard: %s" % sorted(now))
        return None
    print("  tag at x %.2f m, y %.2f m (fit +-%d mm)" % (fix[0] / 1000.0, fix[1] / 1000.0, fix[2]))
    return fix[0], fix[1]


def cmd_robot(a):
    d = json.load(open(a.json))
    anchors = {k: tuple(v) for k, v in d["anchors"].items()}
    tag_z, bias = float(d.get("tag_z", 1000.0)), {k: float(v) for k, v in (d.get("bias") or {}).items()}
    steps = (("on", "Lay the tag ON the robot, between the wheels"),
             ("ahead", "Put the tag on the floor 1.5 m STRAIGHT IN FRONT of the robot"),
             ("left", "Put the tag on the floor 1 m to the robot's LEFT (type s to skip)"))
    pts = {}
    for key, ask in steps:
        while key not in pts:
            answer = input("%s, step back, then press Enter... " % ask).strip().lower()
            if key == "left" and answer == "s":
                break
            p = average_position(a.robot, anchors, tag_z, bias, a.seconds)
            if p is not None:
                pts[key] = p
    home, mirrored = place_robot(pts["on"], pts["ahead"], pts.get("left"))
    if mirrored:
        print("The left spot came out on the right: flipping the anchor triangle.")
        anchors = {k: (v[0], -v[1], v[2]) for k, v in anchors.items()}
        flip = {k: (p[0], -p[1]) for k, p in pts.items()}
        home, _ = place_robot(flip["on"], flip["ahead"], flip.get("left"))
        d["anchors"] = {k: [round(v[0]), round(v[1]), v[2]] for k, v in anchors.items()}
    apart = math.hypot(pts["ahead"][0] - pts["on"][0], pts["ahead"][1] - pts["on"][1])
    print("on-robot to in-front: %.2f m (should be about 1.5)" % (apart / 1000.0))
    if "left" not in pts:
        print("Left/right NOT checked: if the robot turns away from the tag, run this again with the left step.")
    d["home"], d["robot_placed"] = [round(home[0]), round(home[1]), round(home[2], 1)], True
    with open(a.json, "w", newline="\n") as f:
        json.dump(d, f, indent=1, sort_keys=True)
    print("robot at x %.2f m, y %.2f m, facing %.0f deg - written %s; upload it (step 4)" % (
        home[0] / 1000.0, home[1] / 1000.0, home[2], a.json))


def main():
    ap = argparse.ArgumentParser(description="Place the UWB anchors and the robot with the tag alone.")
    sub = ap.add_subparsers(dest="cmd")
    r = sub.add_parser("record", help="record the tag's distances while it lies beside each anchor")
    r.add_argument("out")
    r.add_argument("--robot", default=os.environ.get("ROBOT_HOST", "10.10.10.10"))
    n = sub.add_parser("anchors", help="work out the anchor triangle from a recording")
    n.add_argument("csv")
    n.add_argument("out")
    n.add_argument("--z", type=float, default=1000.0, help="anchor and tag height, mm (equal heights = flat)")
    n.add_argument("--bias", nargs="*", help="a board's fixed error, e.g. 83=-120 (mm it reads too long)")
    p = sub.add_parser("robot", help="place the robot (its start mark) among the anchors")
    p.add_argument("json")
    p.add_argument("--robot", default=os.environ.get("ROBOT_HOST", "10.10.10.10"))
    p.add_argument("--seconds", type=float, default=5.0, help="how long to average each tag position")
    a = ap.parse_args()
    {"record": cmd_record, "anchors": cmd_anchors, "robot": cmd_robot}.get(a.cmd, lambda _: ap.print_help())(a)


if __name__ == "__main__":
    main()
