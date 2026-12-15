#!/usr/bin/env python3
# calibrate_uwb.py - measure the UWB distance error of each anchor and save it.
#
#   1. Put the robot so its UWB antenna is exactly the same distance from every
#      anchor, e.g. in the middle between A1 and A2 (1.00 m from each).
#   2. python3 calibrate_uwb.py 1.00      (the real distance in metres)
#   3. It listens for 10 s, prints the correction per anchor and writes
#      RANGE_OFFSET into carebot_config.py.
import re
import sys
import time

import carebot_config as cfg
import uwb_pi as uwb

real = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
tag = uwb.RobotTag(cfg.ANCHORS, cfg.TAG_Z, 0.0, cfg.UWB_PORT)   # raw, no correction
print("UWB robot tag on", tag.port, "- listening 10 s, keep everything still ...")

raw = {}
end = time.monotonic() + 10
while time.monotonic() < end:
    tag.poll()
    for aid, h in tag.hist.items():
        for t, m in h:
            raw.setdefault(aid, {})[t] = m
    time.sleep(0.05)

offsets = {}
for aid in sorted(cfg.ANCHORS):
    vals = sorted(raw.get(aid, {}).values())
    if len(vals) < 5:
        print("A%d: too few readings (%d) - is it powered and in range?" % (aid, len(vals)))
        continue
    mid = vals[len(vals) // 2]
    offsets[aid] = round(real - mid, 2)
    print("A%d: reads %.2f m (from %d readings) for a real %.2f m -> correction %+.2f"
          % (aid, mid, len(vals), real, offsets[aid]))

if len(offsets) != len(cfg.ANCHORS):
    print("Not saved: every anchor needs readings.")
    sys.exit(1)

text = open("carebot_config.py").read()
line = "RANGE_OFFSET = %s" % offsets
text = re.sub(r"^RANGE_OFFSET\s*=.*$", line, text, flags=re.M)
open("carebot_config.py", "w").write(text)
print("Saved in carebot_config.py:", line)
