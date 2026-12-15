# UWB setup: finding the patient with radio distances

With the four Makerfabs ESP32 UWB (DW1000) boards the robot knows where the patient
is without seeing them: behind furniture, in the dark, and the right person when
several people are in the room.

| Board | How many | Where | Needs |
|---|---|---|---|
| Anchor | 3 | fixed in the room, at positions you measure | power only (USB charger or power bank) |
| Tag | 1 | worn by the patient | a small power bank or LiPo |
| on the robot | 0 | | |

The tag measures its distance to each anchor five times a second, joins the robot's
**GoPiGo** Wi-Fi and sends the three distances to the robot (UDP port 8001). The
robot works out the position (`carebot/uwb.py`) and drives there with its normal
navigation. The camera, distance sensor and lidar still do the last metre.

The robot has no board of its own, so it knows its own place only from its wheels
and IMU, counted from where it was switched on. That starting spot must be marked
on the floor (step 3).

Without the tag, or with an anchor unpowered, nothing breaks: the robot looks for
the patient with the camera and lidar as it did before.

## 1. Flash the boards

Arduino IDE → Boards Manager → install **esp32 by Espressif** (2.0.x). Download
`mf_DW1000.zip` from <https://github.com/Makerfabs/Makerfabs-ESP32-UWB> and add it
with *Sketch → Include Library → Add .ZIP Library*. Board: **ESP32 Dev Module**.

| Sketch | Flash to | Change before flashing |
|---|---|---|
| `firmware/uwb_tag` | the tag | nothing |
| `firmware/uwb_calibrate` | each anchor board, once (step 2) | `KNOWN_DISTANCE_M` if not 2 m |
| `firmware/uwb_anchor` | the three anchors | `ANCHOR_ID` (0x81, 0x82, 0x83) and that board's `ANTENNA_DELAY` |

On a "UWB Pro with Display" board set `PIN_SS = 21` in all three sketches.
Write the id and the antenna delay on each board.

Every sketch prints `DW1000 chip: DECA - model: 1, ...` when it starts (serial
monitor, 115200). `FFFF` or `0000` there means the wrong `PIN_SS` for that board.

The boards so far:

| Role | Board (MAC) | Antenna delay |
|---|---|---|
| Tag | 34:98:7a:73:99:94 | 16384 (default) |
| Anchor 0x81 | 34:98:7a:73:97:7c | 16711 |
| Anchor 0x82 | 34:98:7a:72:8c:80 | 16658 |
| Anchor 0x83 | c4:de:e2:b5:91:64 | 16600 (not calibrated; reads 12 cm short, corrected by `bias` in `uwb_anchors.json`) |

## 2. Calibrate each anchor board (once)

Uncalibrated boards measure 20–50 cm wrong. With the tag powered, put one anchor
board exactly 2.000 m from it (antenna to antenna, same height, clear view, away
from walls and metal), flash `uwb_calibrate` to that board and open the serial
monitor at 115200. After about half a minute it prints `RESULT: ANTENNA_DELAY = …`
and then keeps printing `check:` lines with the distance it now measures.
Put that number in `uwb_anchor.ino` when you flash the board as an anchor. Repeat
for the other two.

If it prints "ignoring readings around …" or "STOPPED", the two boards are not at
the known distance: measure again with a tape, antenna to antenna.

Check: with all three anchors flashed, the tag's serial monitor shows the distance
to each one. Compare a few with a tape measure; they should agree within about 10 cm.

An uncalibrated board still works: flash it as an anchor with a delay near 16600
and give its fixed error as `--bias` when placing the anchors with the tag
(e.g. `--bias 83=-120` for a board that reads 12 cm short). Calibrate every board
if you measure the room by tape.

## 3. Mount the anchors and tell the robot where they are

- Three corners of the room, **not in a straight line**, as far apart as the room allows.
- High (1.5–2 m) and all at about the same height, antenna clear of metal.
- Put tape on the floor where the robot will always start (at the dispenser), and
  note which way it faces there.

Start the robot on the mark, facing that way. "Reset map" on the dashboard must
also be pressed only there. A robot started somewhere else drives to the wrong place.

The same mark is where the robot drives back to after a delivery ("Going back to the
dispenser" in `carebot/README.md`). The anchor at the dispenser does not guide the
robot home: the robot carries no board, it counts its way back with its wheels and IMU.

### With the tag alone (what we use)

No tape measure, and nobody has to walk around in front of the robot. Hold the tag
against one anchor: its distances to the other two are the distances between the
anchors. Three anchors give three distances, and those fix the triangle. Then the
tag laid on the robot, and in front of it, shows where the robot stands and which
way it faces. Takes about 5 minutes. Run from the laptop, with the robot switched
on and the tag sending (`--robot 10.10.10.10` on the GoPiGo Wi-Fi, or the robot's
Ethernet address):

```
cd carebot
python tools/uwb_place.py record ranges.csv --robot 10.10.10.10
```

1. Hold the tag **touching** anchor 81 for 15 s, then 82, then 83. Keep your body
   out of the line from the tag to the other two anchors. The screen shows
   "beside 81" and so on while it sees the tag there. Ctrl+C when done.

```
python tools/uwb_place.py anchors ranges.csv uwb_anchors.json
```

2. It prints the three distances between the anchors. Check them roughly by pacing.
   "measured one way only" or "the shorter is kept" is fine. If a distance is clearly
   wrong, record that anchor again.

```
python tools/uwb_place.py robot uwb_anchors.json --robot 10.10.10.10
```

3. Robot on its start mark, facing its usual way. The program asks you to lay the
   tag **on the robot**, then on the floor **1.5 m straight in front** of it, then
   **1 m to its left**. Step back each time and press Enter; it averages 5 seconds.
   The left spot tells left from right. Without it the map can come out mirrored,
   and the robot then turns to the wrong side.

```
node ../robot.mjs put uwb_anchors.json carebot/uwb_anchors.json
curl -X POST http://10.10.10.10:8000/api/control -H "Content-Type: application/json" -d "{\"action\": \"uwb_reload\"}"
```

4. Upload the file and load it (or restart the app). The dashboard's UWB card then
   says "measured with the tag held at each anchor". Walk around with the tag. The
   yellow dot should follow you, and the "patient" arrow on the camera picture
   should point at you.

When only the start mark moves, step 3 alone is needed. When an anchor moves, do it all.

**What the tag reads near an anchor.** A tag touching an anchor reads −0.5 to −1 m
(the receiver is overloaded). That is how the tool knows the tag is there. It also
means a reading under about 0.7 m is unreliable: the position is off when the patient
stands right next to an anchor.

**After carrying the robot.** The robot counts its place from where the app started
(or Reset map was pressed). Lifted and put down somewhere else, it still believes it
is where it was, so the tag's direction comes out wrong. Put it back on the tape mark,
facing the same way, and press **Reset map**. Turning it on the spot by hand is fine,
and so is letting it drive.

Our room (13 Dec 2026): 81 at (0, 0), 82 at (3.68, 0), 83 at (1.14, 2.02) m; board
83 reads 12 cm short (`bias`); the robot's mark at (−0.51, 1.13) m. This was set from
the tag on the robot and 1.5 m in front only, without the left spot, so left/right
was not measured. If the robot turns away from the tag, redo step 3 with the left spot.

### "Find the anchors" (walking survey; needs an uncluttered room)

This did not work in a furnished home: the lidar mistook chair and stool legs for the
person. It may work in an empty room.

The robot stays on its mark and does not move. It sees the patient with the camera,
measures them with the lidar, and at the same moment the tag reports its distance to
each anchor. From eight such spots it works out where each anchor must be.

1. Robot on its start mark, facing its usual way. Tag powered and worn as the
   patient will wear it. All anchors powered.
2. Dashboard → **Patient's UWB tag** → **Find the anchors**. The robot says
   "Let's find the anchors".
3. Stand in front of the robot, 1 to 3.5 m away, facing it, and hold still until it
   says "Got it" (about two seconds). The dashboard counts "spot 3 of 8".
4. Move at least half a metre and stand still again. Use the whole area in front of
   the robot: left, right, near and far. Spots in one straight line do not count;
   the robot then asks for two more.
5. After the eighth spot it says "All done". The anchors appear on the map and the
   card shows how well the spots fit (under 150 mm is good).

The answer is kept in `carebot/uwb_anchors.json` and is used again after a restart.
Do it again when an anchor or the start mark is moved. If it says "That didn't work",
the card says why: usually an anchor was not heard at some spots, or the spots were
too close together.

If the card says "the camera sees you, but the lidar cannot measure you there", you
are too close, too far or off to the side: stand 1 to 3.5 m in front of the robot.

### By tape measure instead

Pick one corner of the room as (0, 0). x runs along one wall, y along the wall at
a right angle to it. Measure each anchor's x, y and height in millimetres, and the
start mark in the same coordinates: x, y of the point between the wheels, and the
direction the robot faces (0° = along +x, 90° = along +y). Enter them in
`carebot/config.py`:

```python
UWB_ANCHORS = {"81": (0, 0, 1800), "82": (4000, 0, 1800), "83": (0, 3000, 1800)}
UWB_HOME = (500, 500, 0)
UWB_TAG_Z = 1000          # height the patient wears the tag at
```

A saved `carebot/uwb_anchors.json` (from the tag or the walk-around) wins over these:
delete it (or send the control action `uwb_forget`) to use the tape measurements.

## 4. Check on the dashboard

Power the tag. The **Patient's UWB tag** card shows, all the time and also while
the camera sees the patient:

| Row | Shows |
|---|---|
| tag | whether the tag is sending, and how long ago |
| distances | the tag's distance to every anchor it hears |
| tag position | x, y in metres from the start mark, and distance and direction from the robot |
| camera + lidar | where the camera and lidar put the patient, and how far that is from the tag |
| anchors | where each anchor is, and where that came from (the tag held at each anchor, the walk-around, or `config.py`) |

The tag is also drawn on the radar and the map (yellow ring). Walk around with it:
the position should follow you and stay within about 30 cm of the camera + lidar
position. Then Start: the robot turns straight toward the tag, without first
looking around, and drives there even when the camera cannot see you.

| The card says | Meaning |
|---|---|
| nothing received yet | the tag is not on the GoPiGo Wi-Fi, or `UWB_PORT` differs |
| anchors not placed yet | place them with the tag (step 3), or enter them in `config.py` |
| the robot's own place among the anchors is not set yet | run `uwb_place.py robot` (step 3, part 3) |
| only 2 of 3 anchors heard | an anchor is unpowered, out of range or blocked |
| unknown anchors: … | an anchor's id is not among the placed anchors |
| distances disagree by … mm | wrong anchor positions, uncalibrated boards, or a blocked signal |

## Test without the boards

```
python tools/sim.py --uwb          # simulated tag: the patient hidden behind a wall is reached
python -m unittest discover -s tests
```

A packet can also be sent by hand: `POST /api/uwb` with
`{"tag":"7D","r":{"81":2.31,"82":3.07,"83":1.88}}` (metres).

## Limits

- Position is good to roughly 20–50 cm. The patient's body blocks the signal on one
  side, so the reading wanders (a signal through a person reads up to 1 m long); the
  robot averages it. Next to an anchor (under about 0.7 m) the reading is unreliable.
- An anchor sometimes stops answering until it is switched off and on again.
- Three anchors is the minimum. If one is blocked there is no position until it is heard again.
- It works only in the room with the anchors.
- The robot's own position drifts as it drives (no board on it). A fifth board on
  the robot would remove the need for the starting mark.
- DW1000 boards do not talk to DW3000 boards, or to phones and watches.
