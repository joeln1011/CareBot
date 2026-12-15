# Robot setup tools

The robot program is CareBot-MDS (`../carebot_mds`). The scripts here are still used to set the robot up. Stop CareBot-MDS before running them, because they share the sensors:

    sudo systemctl stop carebot-mds

- `calibrate_uwb.py`: measures the range correction for each UWB anchor.
- `setup_dock.py`: records the dock and approach positions in `dock_points.json`.
- `test_sensors.py`: live readout of UWB, compass, distance sensor and lidar.
- `test_drive.py`: short drive test.

`carebot.py`, `carebot_config.py` and `carebot.service` are the first GoPiGo3 delivery program (Dec 13). It waits in the dock, drives to the patient's UWB tag, returns to the approach spot and docks using the IMU heading. `README.md` describes it. CareBot-MDS replaced it.
