#!/usr/bin/env python3
# test_sensors.py - check everything the CareBot GoPiGo uses, without driving.
#     python3 test_sensors.py          (Ctrl+C to stop)
# Prints twice a second: robot and patient UWB positions, IMU compass,
# distance sensor, TAKEN button, and what the lidar sees.
# Lidar tip: hold your hand 30 cm in front of the robot. "nearest at N deg"
# shows the lidar angle of your hand: put that N into LIDAR_FRONT_DEG.
import threading
import time

import carebot_config as cfg
import uwb_pi as uwb
from carebot import Robot

r = Robot()
try:
    tag = uwb.RobotTag(cfg.ANCHORS, cfg.TAG_Z, cfg.RANGE_OFFSET, cfg.UWB_PORT)
    print("UWB robot tag on", tag.port)
except Exception as e:
    tag = None
    print("UWB robot tag: not found (%s)" % e)
patient = uwb.PatientTag(cfg.ANCHORS, cfg.PATIENT_TAG_Z, cfg.RANGE_OFFSET, cfg.UDP_PORT)

nearest = {"deg": None, "mm": None}


def lidar_loop(port):
    try:
        from rplidar import RPLidar
    except ImportError:
        print("rplidar library missing: pip3 install rplidar-roboticia")
        return
    while True:
        lidar = None
        try:
            lidar = RPLidar(port)
            lidar.clean_input()
            for scan in lidar.iter_scans():
                pts = [(mm, a) for _q, a, mm in scan if mm >= cfg.LIDAR_MIN_MM]
                if pts:
                    mm, a = min(pts)
                    nearest["deg"], nearest["mm"] = a, mm
        except Exception as e:              # bad start bytes, buffer full ...
            nearest["mm"] = None
            print("Lidar problem (retrying):", e, flush=True)
            time.sleep(2)
        finally:
            if lidar:
                try:
                    lidar.stop()
                    lidar.stop_motor()
                    lidar.disconnect()
                except Exception:
                    pass


if cfg.USE_LIDAR:
    others = [p for p in uwb.usb_ports() if not tag or p != tag.port]
    port = cfg.LIDAR_PORT or (others[0] if others else None)
    if port:
        print("Lidar on", port)
        threading.Thread(target=lidar_loop, args=(port,), daemon=True).start()
    else:
        print("No lidar found on USB")


def show(tagobj):
    if tagobj is None:
        return "not connected"
    rg = tagobj.ranges()
    parts = ["A%d %5.2f" % (a, rg[a]) if a in rg else "A%d  --- " % a for a in sorted(cfg.ANCHORS)]
    p = tagobj.position()
    return " ".join(parts) + (" -> x %5.2f y %5.2f" % p if p else " -> no position")


try:
    while True:
        line = "ROBOT %s | PATIENT %s" % (show(tag), show(patient))
        line += " | compass %s" % ("%3.0f" % r.compass() if r.imu else "none")
        line += " | dist %4d mm" % r.front_mm()
        line += " | TAKEN %s" % ("YES" if r.pressed() else "no ")
        if nearest["mm"]:
            line += " | lidar nearest %4.0f mm at %3.0f deg" % (nearest["mm"], nearest["deg"])
        elif cfg.USE_LIDAR:
            line += " | lidar starting..."
        print(line, flush=True)
        time.sleep(0.5)
except KeyboardInterrupt:
    pass
