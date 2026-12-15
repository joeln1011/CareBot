# CareBot caregiver web app

The caregiver app for CareBot-MDS (CSC 6120, Fall 2026, Team 10 Logic Pulse).
It runs on the robot's Raspberry Pi. Caregivers open it from any phone or laptop
on the home Wi-Fi to manage medications, fill the weekly carousel, send doses,
and review every dose with its safety checks.

## Try it now (simulator, any computer)

    pip install flask
    python app.py

Open http://localhost:5000. The simulator has a virtual robot, dock and patient.
To see a dose go through:

1. **Settings:** set the evening dose time to a few minutes from now.
2. **Medications:** add a medication.
3. **Weekly fill:** press **I filled every empty slot**.
4. **Today:** press **Deliver now**.

You'll see the dock fill the cup, the robot drive to the patient, the patient
take the pills and say "CareBot, I took my pills", and the robot come back. The yellow
simulator box lets you play the patient yourself or jam the dock.

## How a dose works

| Stage | What happens | Checks |
|---|---|---|
| 1 Plan | A dose opens (60 min before its time) | Not early, not given already, slot filled for today, cup empty, 4 h since the last dose |
| 2 Fill | Robot on the dock; the dock turns to the slot and opens the gate | Break-beam pill count, cup load-cell weight; then the cup locks |
| 3 Locate | UWB distance and direction to the wrist tag | Sonar stops it for obstacles; tag-lost and timeout stops |
| 4 Deliver | Stops 0.6 m away; screen + voice prompt; cup unlocks | |
| 5 Verify | Waits up to 5 min | Load cell sees the pills removed; Pi Camera looks for hand-to-mouth; patient says "CareBot, I took my pills" (no button) |
| 6 Return | Retraces its path and backs onto the dock rails | Dock switch confirms it's home |

Any failed check stops the motors, keeps the cup locked, and raises an alert.
If the pills come back in the cup, no new dose can start until a caregiver
presses **Cup emptied**.

## The weekly carousel

The dock has 14 slots: slot 1 = Monday morning, slot 2 = Monday evening …
slot 14 = Sunday evening. **Weekly fill** lists exactly which pills go in each
slot. When you mark a slot filled, it's tagged with the date it's for, and the
bottle count goes down. A Monday slot can't be given on a Tuesday.

## Screens in the app

- **Today:** each dose, its slot and pills, with buttons to deliver, approve a missed dose, record a dose you gave by hand, or skip.
- **Robot panel:** live stage, distance, checks as they pass, Stop, Come to patient, Return to dock, and a mirror of the robot's screen.
- **Dock panel:** the carousel (filled slots in green, gold = at the chute), the dock's screen, and the cup status.
- **History:** every dose with pill count, weight, cup emptied, camera result and who confirmed. **Download CSV** exports it for your testing log.
- **Settings:** dose times, windows, auto delivery, voice, and the camera rule.

## Running on the real robot

1. On the Pi:

       sudo apt install python3-gpiozero python3-lgpio python3-picamera2 espeak-ng libportaudio2
       python3 -m venv --system-site-packages venv
       venv/bin/pip install -r requirements.txt

2. Flash `dock_firmware/dock_firmware.ino` to the dock's ESP32 (Arduino IDE, board "ESP32 Dev Module").
   Set `WIFI_SSID`, `WIFI_PASS` and `DOCK_KEY` at the top first.
3. Calibrate the cup load cell: `venv/bin/python pi_drivers.py calibrate`.
4. Edit `carebot.service` (dock key, HX711 numbers, password), then:

       sudo cp carebot.service /etc/systemd/system/
       sudo systemctl enable --now carebot

5. Open `http://<pi-address>:5000`.

The course drive base: `CourseBase` in `pi_drivers.py` drives a TB6612FNG on
spare pins. If your course chassis uses another controller or library, change
only `CourseBase.drive()` and `CourseBase.stop()`.

### Environment variables

| Variable | Meaning |
|---|---|
| `CAREBOT_MODE` | `sim` (default) or `pi` |
| `CAREBOT_PASSWORD` | Caregiver password. **Set this before real use.** |
| `CAREBOT_DOCK_URL` | Dock address (default `http://carebot-dock.local`) |
| `CAREBOT_DOCK_KEY` | Shared key; must match `DOCK_KEY` in the firmware |
| `CAREBOT_UWB_PORT` | UWB serial port (default `/dev/ttyUSB0`) |
| `CAREBOT_HX_SCALE`, `CAREBOT_HX_OFFSET` | Load-cell calibration |
| `CAREBOT_VOICE_MODEL` | Unzipped Vosk model folder, turns on the microphone |
| `CAREBOT_DATA` | Data file (default `data/carebot.json`) |

## Files

| File | What it does |
|---|---|
| `app.py` | Flask server, caregiver login, REST API |
| `store.py` | Medications, 14-slot carousel, schedule, dose-safety rules, log, alerts |
| `robot.py` | Robot state machine (fill → locate → deliver → verify → return) and scheduler |
| `dock.py` | Talks to the dock ESP32 over Wi-Fi; `SimDock` for testing |
| `drivers.py` | Robot hardware interface and the simulator |
| `pi_drivers.py` | Pi hardware: HX711, sonar, cup servo, dock switch, ST7735, UWB, drive base |
| `vision.py` | Pi Camera swallow check (MediaPipe) |
| `voice.py` | Offline voice commands (Vosk) |
| `dock_firmware/dock_firmware.ino` | ESP32 dock: carousel stepper, gate servo, break-beam, LCD, HTTP API |
| `templates/` | The web app and sign-in page |
| `tests/test_rules.py` | Safety-rule tests: `python -m unittest discover -s tests` |

## Robot pins (BCM)

ST7735: SCL 11, SDA 10, CS 8, DC 24, RES 25 · HX711: DT 5, SCK 6 ·
HC-SR04: TRIG 22, ECHO 26 (1k/2k divider) · cup servo 18 · dock switch 17 ·
UWB on USB · camera on CSI.

## Dock pins (ESP32 DevKit V1)

ST7735: SDA 23, SCL 18, RES 17, DC 16, CS → GND · ULN2003: IN1 19, IN2 21, IN3 22, IN4 2 ·
gate servo 4 · break-beam 5 · home switch 15.

## Not done yet

- Returning to the dock retraces the path the robot drove. It works for one trip
  out and back. A second UWB tag on the dock would make it more reliable.
- Alerts appear in the app only. Email or text alerts aren't built.
