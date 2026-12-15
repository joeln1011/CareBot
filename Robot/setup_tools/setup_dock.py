#!/usr/bin/env python3
# setup_dock.py - teach the robot where the dock is. Run once (and again if
# you move the dock or an anchor):   python3 setup_dock.py
#
# 1. You put the robot in the dock, facing in, and press TAKEN (or Enter).
# 2. It measures HOME (UWB, 3 s) and which way the dock faces (IMU compass).
# 3. It backs straight out 1 m by itself and measures the APPROACH spot there.
# Saves dock_points.json next to carebot.py.
import json
import math
import time

import carebot_config as cfg
import uwb_pi as uwb
from carebot import Robot, POINTS_FILE, circ_mean, log

r = Robot()
tag = uwb.RobotTag(cfg.ANCHORS, cfg.TAG_Z, cfg.RANGE_OFFSET, cfg.UWB_PORT)
log("UWB robot tag on", tag.port)


def average(seconds=3):
    xs, ys = [], []
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        p = tag.measure(0.3)
        if p:
            xs.append(p[0])
            ys.append(p[1])
    if len(xs) < 3:
        return None
    xs.sort()
    ys.sort()
    return [round(xs[len(xs) // 2], 3), round(ys[len(ys) // 2], 3)]


print()
print("Put the robot in the dock, facing in, as far in as it should go.")
print("Distance sensor now reads %d mm (DOCKED_MM is %d)." % (r.front_mm(), cfg.DOCKED_MM))
if r.button is None:
    input("Take your hands away and press Enter here ... ")
else:
    print("Take your hands away and press TAKEN.")
    while not r.pressed():
        time.sleep(0.02)
    while r.pressed():
        time.sleep(0.02)
time.sleep(0.5)

home = average(3)
if not home:
    raise SystemExit("No UWB position. Run test_sensors.py and check both anchors are heard.")
c_home = r.compass() if r.imu else None
log("HOME = x %.2f  y %.2f" % tuple(home))

log("Backing out 1 m ...")
r.go(-100, cfg.SLOW)
time.sleep(0.5)
approach = average(3)
if not approach:
    raise SystemExit("No UWB position at the approach spot. Is an anchor blocked there?")
log("APPROACH = x %.2f  y %.2f, %.2f m from HOME" % (approach[0], approach[1], uwb.dist(home, approach)))

points = {"HOME": home, "APPROACH": approach}
if r.imu:
    c_appr = r.compass()
    dock_compass = circ_mean(c_home, c_appr)
    points["dock_compass"] = round(dock_compass, 1)
    # the way into the dock on the UWB map, to line the compass up with the map
    into = math.degrees(math.atan2(home[1] - approach[1], home[0] - approach[0]))
    points["offset"] = round((into + dock_compass) % 360, 1)
    log("Compass facing the dock: %.0f degrees (at HOME %.0f, here %.0f)" % (dock_compass, c_home, c_appr))
    if abs(((c_home - c_appr + 180) % 360) - 180) > 15:
        log("Those two differ a lot: the compass is disturbed near the dock (metal? cables?).")

with open(POINTS_FILE, "w") as f:
    json.dump(points, f)
log("Saved", POINTS_FILE)
print("Done. Next: python3 carebot.py, then test homing (see the README).")
