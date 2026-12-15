# Developer setup

How to change the code, deploy it to the robot, and rebuild the robot software if needed.
To just operate the robot, see [RUN-GUIDE.md](RUN-GUIDE.md).

## The robot

| | |
|---|---|
| Hardware | GoPiGo3 on a Raspberry Pi 3 Model B, Pi Camera v2 (IMX219), laser distance sensor (I2C), BNO055 IMU (port AD1) |
| OS | DexterOS 2.4.3 (Raspbian 9 "stretch") |
| Main Python | `/opt/miniconda3/bin/python3` (3.6), runs `app.py` (Flask, easygopigo3, di_sensors, OpenCV, picamera) |
| Detector Python | system `python3.5`, runs `tflite_worker.py` (numpy 1.18.5 + tflite_runtime 2.5.0 in the `jupyter` user's `~/.local`) |
| Code location | `/home/jupyter/carebot` |
| Access | JupyterLab on port **8090** (no token) as user `jupyter` (no sudo) |
| Dashboard | port **8000** |
| Robot Wi-Fi | access point **GoPiGo**, robot at **10.10.10.10** (no internet) |

Quirks:
- The robot clock is wrong (it starts in 2019), so HTTPS downloads from the robot fail. Install packages offline (download on the laptop, upload with `robot.mjs put`).
- Shut down with the power button only (see the rules in the run guide).

## Connect the laptop to the robot

**Option A – Ethernet (laptop keeps its internet, recommended for development)**

1. Plug an Ethernet cable from the laptop to the robot.
2. Windows: *Control Panel → Network Connections → your Wi-Fi adapter → Properties → Sharing →* tick *Allow other network users to connect…* and choose the Ethernet adapter.
3. The robot gets an address `192.168.137.x`, which **changes on every boot**. To find it:
   ```powershell
   arp -a | findstr 192.168.137
   ```
   Open `http://<ip>:8090` in a browser to confirm it is the robot (JupyterLab).

**Option B – robot Wi-Fi.** Join **GoPiGo** and use `10.10.10.10`. The laptop has no internet while connected.

## `robot.mjs` – control the robot from the laptop

Requires Node.js 22 or newer. Run these from the repository root:

```sh
# bash
export ROBOT_HOST=192.168.137.x
# PowerShell
$env:ROBOT_HOST = "192.168.137.x"

node robot.mjs run "uptime"                         # run a shell command, print the output
node robot.mjs put <local-file> <remote-path>       # upload one file (path relative to /home/jupyter)
node robot.mjs get <remote-path> [local-file]       # download a file (e.g. carebot/logs/app.log)
node robot.mjs push carebot carebot                 # upload the code folder (skips models, logs, caches)
```

Tip: PowerShell mangles quotes and `$` inside `run "..."`. For anything non-trivial, write a
`.sh` file, `put` it, then `run "sh myscript.sh"`.

## Deploy a code change

1. Test locally first (no robot needed):
   ```sh
   cd carebot
   python -m unittest discover -s tests -v
   python tools/sim.py
   ```
2. Upload and restart:
   ```sh
   node robot.mjs push carebot carebot
   node robot.mjs run "sh carebot/stop.sh; sh carebot/start.sh"
   ```
3. Open `http://<ip>:8000` and confirm the dashboard shows your change. Check
   `carebot/logs/app.log` if it doesn't come up:
   ```sh
   node robot.mjs run "tail -50 carebot/logs/app.log"
   ```

The model files are skipped by `push`. Upload them once on a fresh robot:

```sh
node robot.mjs put carebot/models/detect.tflite carebot/models/detect.tflite
node robot.mjs put carebot/models/labelmap.txt  carebot/models/labelmap.txt
node robot.mjs put carebot/models/coco_labels.txt carebot/models/coco_labels.txt
```

`start.sh` options: `DETECTOR=off sh carebot/start.sh` runs without the neural-net detector (less CPU and power).

Tunables (arrival distance, speeds, obstacle distances, confidence thresholds, battery
limits) are in [`carebot/config.py`](../carebot/config.py). Each one has a comment.

## Autostart at boot

CareBot is started by the `jupyter` user's crontab. To install it on a fresh robot, open a
terminal in JupyterLab and run:

```sh
chmod +x ~/carebot/start.sh ~/carebot/stop.sh
(crontab -l 2>/dev/null; echo "@reboot sleep 40 && /home/jupyter/carebot/start.sh") | crontab -
crontab -l      # check
```

Remove it with `crontab -r`.

## Detector (TFLite) on a fresh SD card

`perception.py` runs the quantized SSD MobileNet COCO model (`models/detect.tflite`) in a
separate process under the system **Python 3.5**, because DexterOS's Python 3.6 can't load a
TFLite runtime built for this Raspbian.

- Needed for `python3.5` (user install, no sudo): **numpy 1.18.5** and **tflite_runtime 2.5.0** wheels built for `cp35` / `linux_armv7l`.
- The `cp36` wheels do **not** work, because they need glibc 2.27 and the robot has 2.24.
- Speed: ~0.35–0.4 s per frame. Detection is capped at 2 fps while driving and 0.5 fps when idle, because running flat out heats the Pi above 80 °C.
- If TFLite isn't available, set `DETECTOR_BACKEND = "caffe"` in `config.py`. That backend uses MobileNet-SSD VOC through OpenCV (~2.7 s per frame) and needs `models/deploy.prototxt` and `models/mobilenet_iter_73000.caffemodel`, which are **not** in this repo.

The dashboard's *Camera detections* card shows which backend is running.

## Watch app

`watch-app/` is a Wear OS app (Java, no external libraries) for the Galaxy Watch. It joins
the robot's **GoPiGo** Wi-Fi with `WifiNetworkSpecifier`, because Wear OS refuses that network
in its normal Wi-Fi settings. It then talks to `http://10.10.10.10:8000` (`/api/watch`).

Build: Android Studio with Android SDK 36 and JDK 17, compile SDK 36, min SDK 30 (Wear OS 3+).
Open the `watch-app` folder and let Android Studio create `local.properties` (the SDK path,
which is not committed).

Install on the watch with wireless ADB:

1. Watch: *Settings → About watch → Software → tap Software version 5×* to enable Developer options.
2. *Developer options → ADB debugging* on, then *Wireless debugging* on.
3. Put the laptop and the watch on the same Wi-Fi. A phone hotspot works well.
4. Pair and connect using the address and codes shown on the watch:
   ```sh
   adb pair <watch-ip>:<pair-port>      # enter the pairing code
   adb connect <watch-ip>:<port>
   ```
5. In Android Studio, select the watch and click **Run**. Alternatively:
   `adb install -r app/build/outputs/apk/debug/app-debug.apk`

On first launch, allow *Nearby devices*, then tap **GoPiGo** in the "Connect to device" prompt.

## SD card recovery

If the robot boots without SPI/I2C/camera (errors about the board, or no camera), first do
**one clean restart** with the power button. That usually fixes it.

If it doesn't, the `/boot` files on the SD card were corrupted, usually by a power cut or a
USB stick. Put the SD card in another computer (the `jupyter` user has no sudo, so this
can't be done from the robot) and compare it with the known-good files in
[`sd-card-recovery/`](sd-card-recovery/):

- `config.txt`: these lines must be in `/boot/config.txt` (SPI, I2C, UART, camera).
- `cmdline.txt`: a working `/boot/cmdline.txt`.
