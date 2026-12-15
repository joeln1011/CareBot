# CareBot-MDS: medication delivery for dementia care

CSC 4120 final project, Fall 2026. Team 10 (Logic Pulse): Jannatim Maisha, Akshit Calonia, Qasim Zia, Hung Nguyen.

CareBot-MDS has two parts that work together over Wi-Fi:

| Folder | What it is |
|---|---|
| [`PillDispenser/`](PillDispenser/) | The pill station: an ESP32 running MicroPython, with 3 stepper pill wheels, an IR break-beam pill counter, a TFT screen, a buzzer and a web console. It releases each scheduled dose into the robot's cup. |
| [`Robot/`](Robot/) | The delivery robot: a GoPiGo3 with a Raspberry Pi running CareBot-MDS (Python), with UWB positioning, an RPLidar, an IMU, a distance sensor, a camera and voice confirmation. It carries the dose to the patient and returns to the dock. |

## How the two parts talk

- The robot reports its state to the station once a second: `GET http://<station>/api/robot?state=docked|delivering|at_patient|returning|lost`.
- The station replies `{"go": 0 or 1, "ok": true}`. `go = 1` starts a delivery.
- The station only releases a dose when the robot has reported `docked` in the last few seconds.
- By default the station makes its own Wi-Fi network, **CareBot** (password `carebot123`), at `http://192.168.4.1`, and the robot finds the station by itself.

## Quick start

1. **Pill dispenser:** set Wi-Fi in `PillDispenser/config.py`, then upload with `mpremote` (see [`PillDispenser/README.md`](PillDispenser/README.md)).
2. **Robot:** install CareBot-MDS on the Pi and start the service (see [`Robot/README.md`](Robot/README.md)). The dashboard is at `http://<robot>:8000`.
3. Put the robot in the dock, open the station's web page and press **Give dose now**.

## Demo videos

- [Delivery demo #1](http://drive.google.com/file/d/1Fk7FtOerRvAs_F2l82Tx4uJvNfP1oZbm/view)
- [Delivery demo #2](http://drive.google.com/file/d/1RPwmqw8C9cQ9j_-f8XvzTcZ6wlMmXlmn/view)
- [Dispensing demo](http://drive.google.com/file/d/1kTr8S1gOd86Wki4OTDsPZ1268R9lAy1M/view)
