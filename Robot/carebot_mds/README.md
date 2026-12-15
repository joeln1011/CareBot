# CareBot navigation (Checkpoint 1)

The GoPiGo3 finds the patient (any person, for now) with the camera and drives to
within 0.4 m while avoiding obstacles. A live dashboard shows what the robot sees
and why it makes each decision.

## How it decides

| Sensor | Used for |
|---|---|
| Pi camera + MobileNet-SSD | patient's direction and rough distance; labels chairs, sofas, tables… |
| Laser distance sensor (front) | stop/slow distances, gap scans, obstacle memory, the final stop |
| Lidar (RPLIDAR A1, 360°), optional | obstacles all around, clearance across the robot's full width, the patient's exact distance, gaps without turning to look |
| IMU (BNO055) | heading (works at any mounting angle), tilt = picked-up stop, bump detection |
| Wheel encoders | distance driven, position (odometry), stall detection, IMU sanity check |

1. **SEARCH**: turn 40°, hold still, look (sharp frames), repeat.
2. **APPROACH**: the sighting becomes an estimated patient position in room
   coordinates (IMU heading + odometry), so the robot keeps going while the camera
   looks elsewhere. **A\*** plans a path through the obstacle memory (every distance
   reading is remembered as a point; points vanish when the beam later sees past them).
3. **AVOID**: if something is still < 26 cm ahead (or no path), back up if needed,
   scan ±90°, drive through the best gap.
4. **ARRIVED**: the patient is ≤ 0.4 m straight ahead (`ARRIVE_MM`; the success criterion is
   0.6 m). If they then go somewhere else, the robot follows: when the place in front of
   it is empty, or when the camera and the lidar see them more than 0.8 m away
   (`REAPPROACH_MM`) three pictures in a row.

Safety: motors are off until switched on in the dashboard; the Stop button / space
bar; lifting the robot (tilt > 25°) halts it; a watchdog stops the wheels if the
control loop stalls; no forward driving without a distance reading; motors stay off
above 14.5 V (laptop charger); motors pause ~1 s when the Pi's 5 V supply dips; a low
battery (< 7.8 V) is a dashboard warning only (`LOW_BATTERY_PAUSE` in `config.py`).

## Lidar

An RPLIDAR A1 on the Pi's USB port (a **data** cable: with a charge-only cable the
motor spins but the Pi sees nothing) is used together with the other sensors:

- every revolution goes into the obstacle memory, so A\* plans around things beside
  and behind the robot, not only what the front beam happened to hit;
- "clear ahead" is the nearer of the distance sensor and the lidar across the robot's
  whole width, so a table leg beside the narrow beam still stops the robot;
- the camera gives the patient's direction, the lidar measures the distance along it;
- a gap is picked from the scan at once instead of sweeping ±90° to look, and the
  robot never reverses into something behind it.

The lidar sees one horizontal plane, at its own height. Lower things are seen only by the
distance sensor, which therefore keeps the last word straight ahead; if only it sees
the obstacle, the robot sweeps as before. If the lidar stops answering, the robot
carries on with the distance sensor alone; if the distance sensor fails, it creeps on
the lidar alone.

**A cable in front of the sensor.** Run on its power cable, the robot can drag the
cable in front of its own distance sensor, which then reports an "obstacle" a few
centimetres ahead wherever the robot turns. So a near reading that only the distance
sensor has is checked first: the robot backs up 10 cm. A thing standing in the room is
then 10 cm farther off, and is avoided as before. A reading that stays the same, while
the lidar confirms that the robot really moved, travels with the robot: it is not an
obstacle. The sensor is left out and the robot drives on, slowly, on the lidar alone,
until the sensor reads clear again or shows something that does stand in the room.
While it is left out, things lower than the lidar are not seen: the robot would bump
into them, back up and go round. Needs the lidar; `COVER_*` in `config.py`
(`COVER_CHECK = False` switches it off).

**Where the distance sensor looks.** The sensor sits on a small bracket that is easily
pushed aside. Turned 20°, it reports things beside the path as "ahead" and the robot
steers round a low obstacle on the wrong side. So the app keeps comparing it with the
lidar: at every new place and heading it notes which directions would explain the
sensor's reading, and after a few dozen places only the true one fits them all. The
Distance sensor card shows the result; more than 10° off gives a warning. Turn the
sensor straight (this camera has no infrared filter, so the sensor's glow shows in the
picture: it belongs between the two yellow lines) and press *Check again*.
`SENSOR_AIM_CHECK` in `config.py`.

**Calibrate once after mounting** (dashboard, Lidar card, *Calibrate direction*): put
the robot where things stand 0.2–1.4 m around it, press the button, then turn the
robot by hand a little at a time through a full circle, letting it rest a second at
each step. The app compares lidar and distance sensor at each heading, works out
which way the lidar faces and saves `lidar_mount.json` on the robot. Until then the
lidar is drawn on the map but not used for driving. Settings: `LIDAR_*` in `config.py`.
This method takes the distance sensor's direction as "front", so the sensor must look
straight ahead; the driving method below does not depend on it.

In an open room, where the distance sensor finds nothing that near, let the robot
measure it by moving instead (from the laptop, robot on the floor on battery, half a
metre of free floor around it):

```
python tools/lidar_mount.py --robot <robot-ip>
```

It drives 30 cm ahead and back, then turns on each wheel in turn, lays the lidar scans
from before and after over each other and works out the lidar's direction and position
from how they shifted. It also prints each wheel's grip (how much of its rotation moved
the robot). A cable that pulls on the robot shows up as a wheel without grip: keep
power and network cables slack and behind the robot, or run it without them.

## Voice

With a USB speaker plugged into the robot, CareBot speaks: "I'm on my way" when
called, a greeting when it arrives with the medicine (once per delivery), "I see you've
moved. I'm coming to you." when it follows a patient who went somewhere else, and short
notices when it is blocked, cannot see the patient, or has stopped for safety. The
obstacle test stays silent.

- Sentences are in `PHRASES` in `voice.py`; each has a pre-recorded natural-voice
  clip in `voice/`, so the robot speaks without internet. `espeak` is the fallback.
- To add or change a sentence: edit `PHRASES`, run `python tools/make_voice.py` on a
  laptop (needs `pip install edge-tts` and internet), then deploy.
- The dashboard's **Voice** card shows what was last said, plays any sentence, and
  mutes the robot. Settings: `VOICE_ENABLED`, `VOICE_VOLUME_PCT`, `VOICE_DEVICE` in `config.py`.
- Without a speaker the robot runs as before, silently.

### Conversation

`dialog.py` decides what the robot answers. It works on text, so a sentence can come
from a microphone with speech recognition, the watch, or the **Conversation** card on
the dashboard (type what the patient says; quick buttons for the common replies).

| The patient says | The robot |
|---|---|
| "CareBot, come here" | starts a delivery (same as the watch's CALL) |
| "thank you" / "I took it" | confirms the delivery, then drives back to the dispenser (below) |
| "go back" / "you can go" | drives back to the dispenser now; without a "thank you" the caregiver is alerted that the medicine was not confirmed |
| "yes" / "okay" | "Here it is. Take your time." and keeps waiting |
| "later" / "not now" / "no" | reminds after `VOICE_REMIND_S`; alerts the caregiver after `VOICE_MAX_REMINDERS` |
| "what is it?" | says the `medicine_info` sentence |
| "repeat" / "what?" | repeats its last sentence |
| "help" / "I don't feel well" | "I'm calling your caregiver now" + a red alert on the dashboard |
| "stop" | stops the robot |
| nothing | asks "Are you there?" once, then alerts the caregiver |

### Going back to the dispenser

The dispenser is where the robot's map starts: the spot it stood on, and the way it
faced, when it was switched on or **Reset map** was pressed. So start the robot at the
dispenser, facing the room.

| What happens | The robot |
|---|---|
| the patient confirms ("thank you"), then `RETURN_DELAY_S` of quiet | says "I'm going back to my station now", drives back, turns to face the room, ends the run |
| the patient says "CareBot, go back" | the same, at once |
| **Return to dispenser** on the dashboard | the same, from wherever it is |
| a new CALL / Start on the way back | turns round and goes to the patient again |
| STOP | stops where it is |

The way back uses the same driving as the way out (obstacle memory, A* path, lidar),
with the start mark as the goal instead of a person, so it goes around whatever is in
the way, people included. Something standing right behind the mark (the dispenser
itself) is expected: within `HOME_NEAR_MM` of the mark the robot stops in front of it
instead of trying to get around.

The robot finds the mark only by counting wheel turns and IMU heading. In the simulator
(with the lidar, 95 deliveries of about 3 m) it always got back without touching
anything, ending 30 cm from the mark on average (75 cm at worst) and about 15 degrees
off the start direction; on the real floor it depends on wheel slip and IMU drift. For
the next delivery from the exact spot, put it back on the mark and press **Reset map**. `RETURN_HOME = False` in
`config.py` switches the automatic return off (the button still works).

```
python tools/sim.py --return        # every room: deliver, then drive back; also with a cabinet behind the mark
```

### Listening

The robot has no microphone yet, and the offline speech recogniser (Vosk) does not run
on its old system software. Until it has its own, a laptop listens for it:

```
pip install vosk sounddevice
python tools/laptop_ears.py --robot <robot-ip>     # 10.10.10.10 on the robot's Wi-Fi
```

The laptop microphone hears the sentence, recognises it offline against a small fixed
vocabulary, and sends the text to the robot (`source: "mic"`). Only the text is sent;
no audio is stored. The microphone is ignored while the robot is speaking. Background
talk that is not addressed to the robot is dropped without a reply.

When a sentence is not picked up, watch what `laptop_ears.py` prints: it shows what it
heard, how sure it was, and whether it sent or ignored it.

- The robot should react to a **new sentence**: add it to `SENTENCES` in
  `tools/laptop_ears.py` (what the laptop can hear) and to the right line of `INTENTS`
  in `dialog.py` (what it means), then deploy `dialog.py` and restart the listener.
- The laptop **hears your sentence as something else**: add the wrong text and the
  right text to `MISHEARD` in `tools/laptop_ears.py` (a whole sentence), or to
  `MISHEARD_WORDS` (words inside a sentence, e.g. "are bot" for "care bot").
- A new **answer**: add it to `PHRASES` in `voice.py` and run `tools/make_voice.py`.
- `python -m unittest discover -s tests` checks that every sentence the laptop can hear
  has a meaning and every answer has a recorded clip.

"stop" and "help" always work. Everything else needs the wake word "CareBot" unless
the robot is already with the patient. Matching is by keywords (`INTENTS` in
`dialog.py`), offline; it is not open conversation.

## Run it

From the laptop (robot on the Ethernet cable, see `../robot.mjs`):

```
node ../robot.mjs push . carebot              # upload code (model files are uploaded once)
node ../robot.mjs run "carebot/start.sh"      # start;  carebot/stop.sh to stop
```

Dashboard: `http://<robot-ip>:8000` on the Ethernet cable (`192.168.137.x`, changes every boot) or `http://10.10.10.10:8000`
from a phone on the robot's **GoPiGo** Wi-Fi (works while the robot drives untethered).

Each run writes `logs/run-*.csv` (state, distances, heading, decisions) for trial statistics.

## Test without the robot

```
python -m unittest discover -s tests -v              # hardware-free regression tests
python tools/sim.py --seeds 10 --svg tools/sim_out   # planner in 10 simulated rooms, without and with the lidar
python tools/mock_dashboard.py chairs --autostart     # dashboard on a simulation: http://localhost:8765
```

Tunables (distances, speeds, thresholds) are in `config.py`.
