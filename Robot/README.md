# CareBot-MDS

**Team 10 – Logic Pulse · CSC 6120 Robotics, Fall 2026**

CareBot is a GoPiGo3 medication-delivery robot for dementia patients. The patient taps
**CALL** on a Galaxy Watch (or says "CareBot, come here"). The robot turns toward the
patient's UWB tag, finds the person with its camera and lidar, plans a path around
obstacles and drives to about 0.6 m in front of them. It talks through a USB speaker, and
after "thank you" it drives back to its station. A live web dashboard shows what the robot
sees and explains every decision it makes. It runs fully offline on the robot's own Wi-Fi.

## Got the robot? Start here

**Nothing to install.** The robot already has this code and starts CareBot automatically
when it is switched on. You only need **8 fresh AA batteries** and a **phone or laptop**.

1. Batteries in, then press the GoPiGo power button and wait **3 minutes**.
2. Join the Wi-Fi network **GoPiGo** (no password; stay connected if it says "no internet") and open **http://10.10.10.10:8000**.
3. Check the dashboard: battery above 7.8 V and a live camera picture.
4. Put the robot on the floor, press **Motors: ON**, stand 1.5–2 m in front of the camera and press **Start**. The robot finds you and stops about 0.6 m away.
5. To stop, press **STOP**, hit the space bar, or lift the robot.
6. To shut down, press STOP, then the power button, and wait until **all lights are off**. Only then switch the battery off.

> ⚠️ **Never cut the power while it is on** (it corrupts the SD card). **Never plug a USB stick into the robot. Never run it on a laptop charger.**

The CareBot watch app is only on the team's Galaxy Watch. Without that watch, the
dashboard's **Start** button does the same job. The UWB tag (the robot finds the patient
even out of the camera's view) and voice commands (a laptop listens for the robot) are
optional: see [docs/RUN-GUIDE.md](docs/RUN-GUIDE.md) sections 5a and 5b. Full instructions
and troubleshooting are there too. You only need the rest of this repo to change the code.

## Repository layout

```
carebot/            robot program (Python, runs on the GoPiGo's Raspberry Pi)
  app.py              main loop + Flask dashboard server (port 8000)
  planner.py          state machine (SEARCH / APPROACH / AVOID / ARRIVED), obstacle memory, A*
  drive.py            wheel control + odometry
  sensors.py          distance sensor, IMU, camera
  perception.py       person / object detection (TFLite, OpenCV fallback)
  tflite_worker.py    TFLite detector process (runs under the robot's Python 3.5)
  lidar.py            RPLIDAR A1: scans, obstacles all around, the patient's exact distance
  scene.py            where the things the camera recognises stand (camera + lidar), for the 3-D map
  annotate.py         draws boxes/labels on the camera stream
  uwb.py              patient position from the UWB tag's distances to 3 room anchors
  voice.py, dialog.py what the robot says and how it answers the patient
  voice/              the recorded sentences (mp3)
  config.py           all tunables: distances, speeds, thresholds
  static/dashboard.html  the live dashboard
  models/             detection model (SSD MobileNet COCO, quantized) + labels
  start.sh / stop.sh  start / stop the program on the robot
  tests/              hardware-free regression tests
  tools/sim.py        simulator: runs the planner in simulated rooms
  tools/mock_dashboard.py  the real dashboard driven by the simulator (no robot needed)
  tools/laptop_ears.py     the robot's ears: laptop microphone -> spoken commands
  tools/uwb_place.py       place the UWB anchors and the robot with the tag alone
  tools/lidar_mount.py, tools/camera_fov.py  measure where the lidar and camera point
  tools/make_voice.py      record the robot's sentences (needs internet once)
  dispenser.py        link to the pill dispenser: reports docked / delivering / returning, starts a delivery when a dose is in the cup
  markers.py          the dispenser marker (docs/dispenser-marker.pdf) for docking under the dispenser
  install_gopigo.sh, carebot.service, GOPIGO-SETUP.md  install as the carebot-mds service on Raspbian for Robots
watch-app/          Wear OS "CareBot" app (Android / Java): the patient's CALL button
firmware/           Arduino sketches for the UWB boards: uwb_anchor, uwb_tag, uwb_calibrate
uwb_firmware/       PlatformIO firmware for the UWB boards (anchor1, anchor2, tag_robot, tag_patient)
setup_tools/        calibrate_uwb.py, setup_dock.py, sensor tests, and the first GoPiGo delivery program
prototype_checkpoint1/  Checkpoint 1 software prototype (caregiver web app, simulator, voice)
robot.mjs           laptop tool: run commands on / upload code to the robot (via JupyterLab)
docs/
  RUN-GUIDE.md        how to operate the robot (power on, connect, run, stop, troubleshoot)
  ROBOT-SETUP.md      developer setup: deploy code, robot software, autostart, recovery
  UWB-SETUP.md        UWB boards: flash, calibrate, place the anchors, enter the room measurements
  sd-card-recovery/   known-good /boot config.txt and cmdline.txt
```

## Quick start

### 1. Run it on the robot (team robot is already set up)

1. Put 8 fresh AA batteries in, press the GoPiGo power button and wait **3 minutes**.
2. Join the Wi-Fi network **GoPiGo** from a phone or laptop (no password), then open **http://10.10.10.10:8000**.
3. Put the robot on the floor, set **Motors: ON** in the dashboard, stand 1.5–2 m away and press **Start** (or tap CALL on the watch).
4. To stop, press **STOP** or the space bar, or lift the robot. To shut down, press the power button and wait until all lights are off.

The full guide is [docs/RUN-GUIDE.md](docs/RUN-GUIDE.md). Read its *Four rules that protect the robot* first.

### 2. Try it without the robot (any PC)

Requirements: Python 3.8+ with `numpy` and `opencv-python`.

```sh
pip install numpy opencv-python
cd carebot
python -m unittest discover -s tests -v              # ~260 hardware-free tests
python tools/sim.py                                  # planner in simulated rooms, prints a results table
python tools/sim.py --svg tools/sim_out              # also save a path plot per room
python tools/mock_dashboard.py chairs --autostart    # real dashboard on a simulation
```

Then open http://localhost:8765 for the simulated dashboard. Other scenarios include
`open_room`, `box_in_the_way`, `wall_with_door` and `patient_behind`; the full list is in `tools/sim.py`.

### 3. Change the code and deploy it to the robot

Connect the laptop to the robot by Ethernet, find the robot's IP address and upload with
`robot.mjs` (needs Node.js 22+). The steps are in [docs/ROBOT-SETUP.md](docs/ROBOT-SETUP.md).

```sh
export ROBOT_HOST=192.168.137.x        # PowerShell: $env:ROBOT_HOST = "192.168.137.x"
node robot.mjs push carebot carebot    # upload code (model files are skipped)
node robot.mjs run "sh carebot/stop.sh; sh carebot/start.sh"
```

### 4. Watch app

Open `watch-app/` in **Android Studio** (it creates `local.properties` with your SDK path),
then build and install it on the watch over wireless ADB. Details are in
[docs/ROBOT-SETUP.md](docs/ROBOT-SETUP.md#watch-app).

## With the pill dispenser

The pill dispenser is in [`../PillDispenser`](../PillDispenser). The robot tells the dispenser once a second whether it is docked. When a dose is in the cup, the robot drives it to the patient. After "thank you", it drives back under the dispenser.

To install on the GoPiGo with Raspbian for Robots, follow [carebot/GOPIGO-SETUP.md](carebot/GOPIGO-SETUP.md):

1. Run `sh install_gopigo.sh`.
2. Start the program with `sudo systemctl start carebot-mds`.
3. Open the dashboard on port 8000.

Set `DISPENSER_IP` in `carebot/config.py`. Before the first run, use `setup_tools/calibrate_uwb.py` and `setup_tools/setup_dock.py` to measure the UWB corrections and the dock position.

## Safety

- Motors start **OFF** every time. They only turn when switched on in the dashboard.
- The robot halts on STOP, the space bar or a watch Cancel, when lifted (tilt > 25°), and when the control loop stalls. Motors stay off above 14.5 V (a charger), and they pause briefly whenever the Pi's 5 V supply dips.
- Never run it on a laptop charger. The GoPiGo3 is rated 7–12 V.
