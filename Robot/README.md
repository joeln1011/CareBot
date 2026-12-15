# Robot: the CareBot-MDS delivery robot

The delivery robot is a **GoPiGo3 with a Raspberry Pi** running **CareBot-MDS** (Python). It waits in the dock under the pill station, carries one dose to the patient, waits for the patient to confirm by voice, and then drives back into the dock.

## Hardware

| Part | Connection | Used for |
|---|---|---|
| GoPiGo3 + Raspberry Pi (Raspbian for Robots) | – | Drive base, wheel encoders, LED eyes |
| RPLidar A1 | USB, using a data cable | 360° obstacles, clearance, docking |
| IMU (BNO055) | AD1 | Heading for turns and docking; tilt = stop |
| Distance sensor (ToF) | I2C | Front obstacle stop and the dock's back wall |
| Pi camera | CSI | Person detection (TFLite), dashboard view |
| UWB robot tag (Makerfabs ESP32 UWB Pro) | USB | Robot position from the 2 wall anchors |
| UWB patient tag | Wi-Fi (UDP port 4210) | Patient position |
| 2 × UWB wall anchors | Mains power | Fixed reference points |
| USB speaker | USB | Spoken prompts |
| Cup on an arm | – | Carries the dose from the station |

**Voice confirm:** the patient says "thank you" or "I took it" to confirm the dose; there is no button. Speech is recognised offline (Vosk) on a laptop's microphone by `carebot_mds/tools/laptop_ears.py`, which sends the recognised sentence to the robot.

## Folders

| Folder | What it is |
|---|---|
| `carebot_mds/` | The robot program. It contains:<ul><li>`app.py`: main loop, Flask dashboard and API</li><li>`planner.py`: delivery and docking state machine, A\* path planning</li><li>`uwb.py`: UWB positioning</li><li>`lidar.py`, `sensors.py`, `drive.py`: lidar, sensors and motors</li><li>`dialog.py`, `voice.py`: voice dialog</li><li>`dispenser.py`: link to the pill station</li><li>`perception.py`: camera person detection</li><li>`tests/`, `tools/`, `install_gopigo.sh`, `carebot.service`</li></ul> |
| `uwb_firmware/` | PlatformIO project for the 4 UWB boards: `anchor1`, `anchor2`, `tag_robot`, `tag_patient` |
| `setup_tools/` | `calibrate_uwb.py`, `setup_dock.py`, `test_sensors.py` and `test_drive.py`, plus the first GoPiGo3 delivery program (`carebot.py`), which CareBot-MDS replaced |
| `prototype_checkpoint1/` | Checkpoint 1 software prototype (Oct 19): caregiver web app, dose state machine, offline voice, simulator, safety-rule tests |

## Install and run

### 1. Flash the UWB boards (on a laptop, once)

1. Install PlatformIO.
2. Before flashing the patient tag, put your Wi-Fi name and password in `uwb_firmware/src/wifi_config.h`.
3. Flash each board with its role:

```
cd uwb_firmware
pio run -e anchor1     -t upload
pio run -e anchor2     -t upload
pio run -e tag_robot   -t upload
pio run -e tag_patient -t upload
```

Then mount the two anchors on one wall (default: 3 m apart, 1.8 m high) and plug the robot tag into the Pi.

### 2. Install CareBot-MDS on the robot (once, needs internet)

```
scp -r carebot_mds pi@dex.local:carebot
ssh pi@dex.local
cd ~/carebot && sh install_gopigo.sh
```

`install_gopigo.sh` installs the packages and the `carebot-mds` systemd service, which then starts at every power-on.

### 3. Calibrate and set up the dock (once)

Copy `setup_tools/` to the robot as `~/carebotdispenser`. CareBot-MDS reads the calibration and dock results from there. Stop the main program first, because the tools use the same sensors, and run:

```
scp -r setup_tools pi@dex.local:carebotdispenser    # from the laptop
sudo systemctl stop carebot-mds                     # on the robot
cd ~/carebotdispenser
python3 calibrate_uwb.py     # range correction for each UWB anchor
python3 setup_dock.py        # robot in the dock, facing in: records the dock and approach spots (dock_points.json)
```


### 4. Run

```
sudo systemctl start carebot-mds        # stop / restart / status work the same way
tail -f ~/carebot/logs/app.log
```

- **Dashboard:** http://dex.local:8000, or the robot's IP on port 8000. The motors stay off until you switch them on there.
- **Voice:** on a laptop, run the commands below. The robot answers on its USB speaker.

```
pip install vosk sounddevice
python carebot_mds/tools/laptop_ears.py --robot dex.local
```

- **Tests (any computer):** `cd carebot_mds && python -m unittest discover -s tests`. The camera and lidar tests need OpenCV.

## Settings

Edit these in `carebot_mds/config.py`:

| Setting | What |
|---|---|
| `DISPENSER_IP` | The pill station's address, shown on its screen. On the station's own "CareBot" Wi-Fi it is 192.168.4.1 |
| `UWB_ANCHORS`, `UWB_TAG_Z` | Anchor positions and the patient tag's height (mm) |
| `UWB_HOME` | The dock position. It is set automatically from `dock_points.json` |

The driving and safety limits are documented in the same file.

After a change, restart the program: `sudo systemctl restart carebot-mds`.

More detail is in `carebot_mds/GOPIGO-SETUP.md` and `carebot_mds/README.md`.
