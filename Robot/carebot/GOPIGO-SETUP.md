# CareBot-MDS on the CareBot GoPiGo (Raspbian for Robots)

This is the same CareBot-MDS program, set up for the GoPiGo that runs
**Raspbian for Robots** (user `pi`, home Wi-Fi, address `dex.local`) with:

- **2 UWB anchors** on one wall (not 3) and the patient tag from the CareBot
  GoPiGo firmware (text lines `R,<anchor>,<metres>,<dBm>` on UDP port 4210)
- the **pill dispenser** ESP32: the robot reports docked / delivering / returning
  and starts a delivery when a dose is in its cup
- the lidar at **170 deg** (its 0 mark points backwards)
- the measured UWB corrections and the dock position, read automatically from
  `~/carebotdispenser` (`calibrate_uwb.py`, `setup_dock.py`)

## Install (once)

On the Mac:
```
cd ~/Project/carebot-gopigo
scp carebot-mds.tar.gz pi@dex.local:
```
On the robot:
```
tar xzf carebot-mds.tar.gz        # makes ~/carebot
cd ~/carebot
sh install_gopigo.sh
sudo systemctl start carebot-mds
```
Dashboard: **http://dex.local:8000** (the old `live_cam` is switched off: the
camera and port 8000 now belong to CareBot).

## Settings in `carebot/config.py`

| Setting | What |
|---|---|
| `UWB_ANCHORS` | where A1 and A2 are, mm. Default: 3 m apart, 1.8 m up |
| `UWB_TAG_Z` | the patient tag's height, mm (900) |
| `DISPENSER_IP` | the dispenser's address from its screen, e.g. `"10.0.0.50"` |
| `UWB_HOME` | where the robot starts (the dock). Set automatically from `dock_points.json` |

After a change: `sudo systemctl restart carebot-mds`.

## Voice

- **Speaking:** plug a USB speaker into the robot. It is found automatically.
- **Listening:** the Mac's microphone is the robot's ears:
  ```
  pip3 install vosk sounddevice
  python3 tools/laptop_ears.py --robot dex.local
  ```
  Say "CareBot, come here", "thank you", "later", "help", "stop"...

## Where things run

| | |
|---|---|
| Robot program | `sudo systemctl start / stop / restart carebot-mds` |
| Its log | `tail -f ~/carebot/logs/app.log` |
| Old delivery program (`~/carebotdispenser`) | not used any more, except `calibrate_uwb.py`, `setup_dock.py` and `test_sensors.py` (stop carebot-mds first: they share the sensors) |
