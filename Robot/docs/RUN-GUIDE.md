# CareBot run guide

How to operate the robot. It works with no internet.

## The short version

1. Robot on its tape mark, facing its usual way → battery connected → press the GoPiGo power button → wait **3 minutes**.
2. Phone or laptop: join Wi-Fi **GoPiGo** → open **http://10.10.10.10:8000**.
3. Optional: UWB tag on the patient and the three anchors powered (section 5a); laptop listening for voice commands (section 5b).
4. Robot on the floor → dashboard **Motors: ON** → stand 1.5–2 m away → tap **CALL** on the watch, press **Start**, or say "CareBot, come here".
5. Stop anytime: **STOP** button, space bar, say "stop", or lift the robot.
6. Finish: STOP → press the power button → wait until all lights are off → then switch the battery off.

## 0 · Four rules that protect the robot

1. **Never cut the power while it is on.** Don't switch the battery off or pull the plug. Always shut down with the power button and wait for the lights to go off. Cutting the power, especially in the first 2 minutes after switching on, damages the boot files on the SD card. The robot then starts without its board, sensors and camera (see [ROBOT-SETUP.md](ROBOT-SETUP.md#sd-card-recovery)).
2. **Never plug a USB stick into the robot.** DexterOS starts a "USB update" loop that keeps rewriting the boot files.
3. **Drive only on the battery pack, never on a laptop charger.** A laptop charger gives about 19 V, and the GoPiGo3 is rated 7–12 V.
4. **Let it cool** if the dashboard shows a CPU temperature above 80 °C.

## 1 · Power on

1. Connect the charged battery pack (charger unplugged).
2. Press the GoPiGo power button once.
3. Wait 3 minutes without touching it. The robot boots, creates its own Wi-Fi called **GoPiGo** and starts the CareBot program automatically. Motors stay OFF.

## 2 · Connect a phone or laptop

**Phone (easiest)**
- Wi-Fi → join **GoPiGo** (no password).
- If it says "no internet", choose *stay connected*. If a "sign in" page (mygopigo.com) pops up, close it.
- Browser → **http://10.10.10.10:8000** → CareBot dashboard.
- If the page won't load, turn mobile data off for a moment.

**Laptop**
- Wi-Fi → join **GoPiGo**. The laptop has no internet while connected, and that's fine.
- Browser → http://10.10.10.10:8000

Other addresses on the GoPiGo Wi-Fi:
- http://10.10.10.10 is the DexterOS page.
- http://10.10.10.10:8090 is JupyterLab (files, terminal, logs).

## 3 · Check the dashboard before driving

| Where | Good | If not |
|---|---|---|
| Top bar – battery | green, above 7.8 V | A weak battery reads ~7 V at rest but collapses below 6 V when turning. Use 8 fresh AA batteries. Above 14.5 V (a charger), the motors stay off. |
| System → Pi power | OK | "UNDER-VOLTAGE" pauses the motors to protect the SD card. Use a stronger power source. |
| Camera picture | live video with boxes and labels | "camera stream unavailable" → see Troubleshooting. |
| Distance sensor | ~25 readings/s, changes when you put your hand in front | "no reading" → clean restart. |
| IMU | ~50 Hz, heading steady while still | "NOT OK" → clean restart. |
| System → CPU temp | below 80 °C | Let it cool for a few minutes. |
| Camera detections | backend "tflite", objects listed | "opencv"/"caffe" is a slower fallback that still works. |

## 4 · Connect the watch

1. Do steps 1–3 first: the robot is on and the dashboard works.
2. On the watch: app list → open **CareBot**. Keep looking at the watch.
3. A **Connect to device** list appears → tap **GoPiGo** → Connect. Do *not* pick GoPiGo in the watch's Wi-Fi settings, because the watch refuses it there. The app connects by itself.
4. The app shows "Ready. Tap CALL if you need CareBot." The dashboard's *Patient's watch* card turns online and shows the signal strength.

"robot not armed" on the watch means Motors are still off in the dashboard (the safety lock).

**If the watch won't connect, try these in order:**
1. Check that the robot is ready. The Wi-Fi network GoPiGo must be visible and http://10.10.10.10:8000 must load on a phone or laptop. If not, the problem is the robot, not the watch.
2. Turn the watch Wi-Fi on: Settings → Connections → Wi-Fi → On.
3. Tap the status text on the CareBot screen (e.g. "Robot Wi-Fi lost") to reconnect immediately.
4. Close the app completely (side button → recent apps → swipe CareBot away), reopen it while looking at the watch, and tap GoPiGo in the prompt.
5. If no "Connect to device" list appears: Settings → Apps → CareBot → Permissions → Nearby devices → Allow.
6. If that still doesn't work, restart the watch.
7. If nothing works: press **Start** on the dashboard. The watch is only the "call" button, and the robot finds you the same way.

## 5 · Run a delivery

1. Put the robot on the floor with about 2 m of free space. Keep the dashboard open.
2. Dashboard → **Motors: ON** (the button turns green).
3. Stand 1.5–2 m from the robot, where the camera can see you.
4. Tap **CALL** on the watch, or press **Start** on the dashboard.

| State | Eyes | What it does |
|---|---|---|
| SEARCH | blue | turns 40°, holds still, looks for a person |
| APPROACH | green | drives toward you along the planned path |
| AVOID | orange | backs up / scans / drives around an obstacle |
| ARRIVED | white | stopped ~0.6 m in front of you; the watch vibrates |
| LOST / STUCK / HALTED | purple / red | can't see anyone / no free path / safety stop; the reason is on the dashboard |
| HOME | off | back at the dispenser after the delivery; the run has ended |

- After it arrives, it follows you again if you walk away (> 1 m). Press STOP to end the run.
- **Going back:** say "thank you" (or type it in the Conversation card). A few seconds later the robot says it is going back, drives to the spot it started from and turns to face the room. **Return to dispenser** on the dashboard does the same at any time. The starting spot is wherever the robot was switched on or **Reset map** was last pressed, so start it at the dispenser, facing the room. It usually gets back to within half a metre (it only counts its wheel turns); for an exact start, put it on the mark and press **Reset map**.
- Every CALL (or Start) updates the delivery, even in the middle of a run. The robot keeps its obstacle map, looks for you again and re-plans the path.
- **Motors OFF = planning only.** A CALL still finds you and draws the path, but the wheels never turn.
- **Obstacle test (no person needed):** put a box ~1 m in front of the robot, set Motors ON and press **Obstacle test (2 m)**. The robot drives to a point 2 m straight ahead and goes around the box. Aim it at open floor first.

The decision panel always says why the robot does what it does. On the local map, remembered obstacles are orange, the planned path is cyan, and the estimated patient position is pink.

## 5a · The patient's UWB tag

With the tag and the three anchors, the robot knows where the patient is even when the camera can't see them: behind it, behind furniture, or among other people. The anchors' places are already saved on the robot (`carebot/uwb_anchors.json`). Setting them up from scratch is described in [UWB-SETUP.md](UWB-SETUP.md).

1. Power the three anchors (81, 82, 83) and the tag (USB power banks). Leave the anchors where they are: moving one means placing them again.
2. Start the robot **on its tape mark, facing the same way as always**. Its idea of where it is starts from there.
3. Dashboard → **Patient's UWB tag** card. It should say *tag: sending* and show three distances and a *tag position*. The tag is the yellow dot on the radar and map, and on the camera picture a pink arrow ("patient +120 deg") points to it.
4. Walk around with the tag: the dot follows you within about half a metre.
5. **Start**: the robot turns straight to the tag, drives there, and uses the camera and lidar for the last metre. Someone the camera sees who is not near the tag is labelled "person – not the patient (no tag)".

- **The robot heads the wrong way:** it was probably carried. Put it back on the mark, facing the same way, and press **Reset map**. Turning it by hand on the spot is fine.
- **"only 2 of 3 anchors heard":** an anchor is off or stopped answering. Switch it off and on.
- Without the tag, or with an anchor off, the robot still works with the camera and lidar alone.

## 5b · Voice

The USB speaker on the robot speaks by itself (volume 55 %; the **Voice** card on the dashboard plays any sentence and has Mute). The robot has no microphone, so a laptop listens for it:

1. Laptop on the **GoPiGo** Wi-Fi (or on the Ethernet cable).
2. Once only: in the `gopigo` folder, `python -m venv .venv-ears`, then `.venv-ears\Scripts\pip install vosk sounddevice`. The first run downloads a 128 MB speech model, so do it while you still have internet.
3. Start it:
   ```
   cd gopigo
   .venv-ears\Scripts\python carebot\tools\laptop_ears.py --robot 10.10.10.10
   ```
   It prints `[robot] connected` and then every sentence it hears, with *sent* or *ignored*.
4. Speak clearly, about 1 m from the laptop:

| Say | The robot |
|---|---|
| "CareBot, come here" | "I'm on my way" and comes to you (Motors must be ON to drive) |
| "CareBot, hello" / "CareBot, who are you?" | greets you / introduces itself |
| "what is it?" (after it arrived) | tells you about the medicine |
| "later" / "not now" | reminds you later |
| "thank you" | "You're welcome", then a few seconds later goes back to its mark |
| "help" / "I don't feel well" | "I'm calling your caregiver now" + red alert on the dashboard |
| "stop" | stops at once |

- Without "CareBot" first it ignores you, except for "help" and "stop", and for replies right after it arrived.
- The dashboard's **Conversation** card shows what was heard and answered; typing a sentence there does the same as saying it.
- Run only **one** listener; two make every sentence count twice.
- A sentence keeps being missed? Look at what the listener printed and see [carebot/README.md → Listening](../carebot/README.md#listening).

## 6 · Stop and shut down

- **Stop instantly:** STOP button · space bar · lift the robot · Cancel on the watch.
- **After a tilt halt:** press STOP, then Start again.
- **Shut down:** dashboard STOP → press the GoPiGo power button → wait until all lights are off (~30 s) → only then switch off the battery.

## 7 · Troubleshooting

| Problem | Fix |
|---|---|
| No GoPiGo Wi-Fi | Wait the full 3 minutes. Still nothing → clean restart (power button off, lights off, power on). |
| Dashboard :8000 doesn't load | Wait 1 more minute (CareBot starts ~1 min after boot). Still not → http://10.10.10.10:8090 → File → New → Terminal → `carebot/start.sh` |
| "camera stream unavailable", board/SPI errors, or the robot shuts off by itself | The boot files were hit by a power cut. Do a clean restart, which usually fixes it. Otherwise see [SD card recovery](ROBOT-SETUP.md#sd-card-recovery). |
| Robot doesn't move / stops after a few seconds | Motors ON? On batteries, not the charger? The decision panel shows the reason. Stopping a few seconds into a turn means the battery is too weak. |
| Watch can't reach CareBot after the robot restarted | Close the app completely, reopen it while looking at the watch and tap GoPiGo in the prompt. |
| Start does nothing / stops at once | Look for the red "Driving locked" banner. It says why. |
| Watch CALL → "not ready (motors are off)" | Switch Motors: ON in the dashboard. |
| It never finds you | Stand 1–3 m away in the camera's view, in good light, with your whole body visible. |
| Dashboard and robot stop answering altogether (it got hot, above ~75 °C) | Press the power button and wait for the lights to go off, let it cool a few minutes, power on again. Keep the Pi in moving air. |
| It drives off in a wrong direction with the UWB tag | It was carried after it started. Put it back on its mark and press **Reset map** (section 5a). |
| "wheel has no grip" / slips while turning | A cable is pulling on it. Unplug the Ethernet and charger cables and drive on the battery. |
| Restart only the CareBot program | JupyterLab terminal (:8090): `carebot/stop.sh` then `carebot/start.sh` |
| Turn off automatic start | JupyterLab terminal: `crontab -r` (then start manually with `carebot/start.sh`). |

## 8 · Run logs

1. On the GoPiGo Wi-Fi, open http://10.10.10.10:8090 (JupyterLab).
2. File browser → `carebot` → `logs`.
3. Download a `run-YYYYMMDD-HHMMSS.csv`.

Each file has one row per control step: state, distance, heading, speed, patient bearing and the decision reason. The dashboard's trial chips show each arrival time (success = under 120 s).

## 9 · Known limits

- Without the UWB tag, the "patient" is any person the camera sees. The watch tells the robot who is calling and roughly how near (Wi-Fi signal strength), but not the direction. With the tag, the patient is whoever wears it.
- The camera can't see through walls, so a hidden patient isn't found by the camera and lidar alone. With the UWB tag and anchors set up (`docs/UWB-SETUP.md`) the robot turns straight toward the tag and finds them anyway; without them it works as described here.
- The front distance sensor is a single narrow beam. Low or thin things beside the robot are only known once it has seen them.
- A full real-robot run needs fresh batteries. A weak pack collapses under motor load.
