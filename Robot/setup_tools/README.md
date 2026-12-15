# CareBot on a GoPiGo3: setup

This runs the CareBot delivery robot on a **GoPiGo3 with a Raspberry Pi**, in
place of the ESP32 robot. It doesn't need a tape line any more:

1. The dispenser drops a dose into the cup and says "go" over WiFi.
2. The robot backs out of the dock, turns round and **drives to the patient's
   UWB tag**, wherever it is right now. It stops about 0.7 m away.
3. Its eyes flash orange and it beeps until the patient presses **TAKEN**.
4. It **drives by UWB to the approach spot** 1 m in front of the dock.
5. It **turns to face the dock with the IMU compass** and creeps in straight,
   until the **distance sensor** sees the dock's back wall close up.

The **lidar** (and the distance sensor) stop it before it drives into
anything. It tries to go round an obstacle and gives up after 6 tries. If
anything goes wrong **on the way out**, it stops, flashes red and calls for help,
because the dose is still in the cup.

Nothing changes on the dispenser: it uses the same "docked / delivering /
returning / lost" messages as before. "Docked" now comes from the distance
sensor instead of the bumper.

**Not tested on a real GoPiGo yet.** In a simple simulation, with the IMU, it
reached the patient and docked in 99 of 100 runs. The one failure was the
patient sitting right on the approach spot.

## What goes where

| Part | Connect to | Notes |
|---|---|---|
| UWB **robot tag** (flashed with `tag_robot`) | any **USB** port on the Pi | The USB cable powers it and carries its distances. No other wires. |
| **RPLidar** | any **USB** port on the Pi | The program works out which USB port is which. |
| **IMU** (inertial measurement unit) | **AD1** | Not I2C. Dexter's IMU only works reliably on AD1/AD2. |
| **Distance sensor** | either **I2C** port | Must point straight ahead and see the dock's back wall. |
| **Grove button** (TAKEN) | **AD2** | Any Grove button module. Put it where the patient can reach it. |
| Camera | not used yet | Could later spot a marker on the dock for even better parking. |
| Speaker (optional) | Pi headphone socket or USB | For the beep. Without one, it only flashes its eyes. |

**Mounting:**
- **Lidar:** in the middle of the top plate, with a clear view all round. Then
  note which way its 0-degree mark points (step 3 shows you how).
- **UWB robot tag:** on a 10-15 cm post at the **back** of the robot, with the
  green antenna pointing up, above the lidar's scanning height so it doesn't
  block the lidar's view forwards. Measure the antenna's height above the floor
  and put it in `TAG_Z`.
- **Distance sensor:** low at the front, pointing straight ahead.
- **IMU:** flat, as far from the motors and batteries as you can (the compass
  doesn't like magnets and current). It must not move once it's fixed, because
  the docking direction is learned with it.
- **Power:** use fresh or charged batteries. The Pi, lidar and UWB tag all run
  off them, and the Pi restarts if the voltage dips. The program prints the
  battery voltage at start-up.

## The dock (no tape any more)

The robot finds the dock to within about 20-30 cm by UWB. The dock's shape
does the last bit:

```
        back wall  (distance sensor stops here; cup under the chute)
      |===========|
      |           |   <- robot width + 2 cm
       \         /
        \       /     <- two angled guides, about 40 cm long
         \     /
          \   /       mouth about 60 cm wide
     approach spot: 1 m straight out from here
```

- **Back wall:** a piece of wood or stiff card. The robot stops `DOCK_STOP_MM`
  (60 mm) from it. Move the dispenser or the cup so the cup sits under the chute
  at that point.
- **Guides:** wood strips or card in a V, so a robot coming in 20 cm off to
  the side still gets pushed into the middle. Make the ends round or smooth.
- **Keep the approach spot clear.** It's 1 m straight out from the dock, so
  don't put the patient's chair there.

## Step 1: Install on the Pi

GoPiGo OS / Raspbian for Robots already has the GoPiGo3 and DI-Sensors
libraries. Add the two others:

```
pip3 install pyserial rplidar-roboticia
```

Copy this folder (`robot/gopigo`) to the Pi as `~/carebotdispenser`: from the
Mac, `scp carebot-gopigo.zip pi@dex.local:` then on the Pi
`mkdir -p ~/carebotdispenser && cd ~/carebotdispenser && python3 -m zipfile -e ~/carebot-gopigo.zip .`
(The service file assumes Raspbian for Robots: user `pi`, folder `/home/pi/carebotdispenser`.)

Then edit `carebot_config.py` on the Pi:
- `DOCK_IP`: the dispenser's address, as before.
- `ANCHORS`, `TAG_Z`, `PATIENT_TAG_Z`: the same numbers as in the UWB README.
- The Pi must be on the **same WiFi** as the dispenser and the patient tag.
  Set it up in Raspberry Pi OS as usual.

## Step 2: Flash the UWB boards

As in `robot/uwb/README.md` step 1: `anchor1`, `anchor2`, `tag_robot`,
`tag_patient`. The robot tag needs nothing else: just plug it into the Pi.

## Step 3: Test the sensors (no driving)

```
cd ~/carebot
python3 test_sensors.py
```

Twice a second it prints a line like:

```
ROBOT A1  2.31 A2  2.95 -> x  1.42 y  1.65 | PATIENT A1  3.10 A2  1.88 -> x  3.05 y  1.20 | compass 212 | dist 3000 mm | TAKEN no  | lidar nearest  640 mm at 178 deg
```

Check each part:
- **ROBOT / PATIENT x, y** follow the tags when you carry them around (to within about 30 cm).
- **compass** changes as you turn the robot by hand, and comes back to the same number when you face the same way again.
- **dist** drops when you hold your hand in front of the distance sensor.
- **TAKEN** says YES when you press the button.
- **Lidar direction:** hold your hand about 30 cm in front of the robot. Read the
  `at ... deg` number and put it in `LIDAR_FRONT_DEG` in `carebot_config.py`.

**The compass is jumpy or wrong:** the IMU calibrates its compass by itself
when you move it. Pick the robot up and slowly wave it in a figure 8 for
20 seconds, then check again.

## Step 4: Teach it the dock

Put the robot in the dock, facing in, as far in as it should go. Then:

```
python3 setup_dock.py
```

Press TAKEN. It measures HOME for 3 s, **backs straight out 1 m by itself**,
measures the APPROACH spot, and saves `dock_points.json`, including which way
the dock faces on the compass. **Do this again if you move the dock or an
anchor.**

If it says the two compass readings "differ a lot", something near the dock
(metal, cables, a speaker) disturbs the compass. Move it or move the dock.

## Step 5: Test drives

```
python3 carebot.py
```

- **Homing:** put the robot 2-3 m from the dock, facing anywhere, start the
  program, hold TAKEN for 2 s and take your hand away. It should drive to the
  approach spot, turn to the dock and creep in.
- **Delivery:** with the robot in the dock (eyes green), hold TAKEN for 2 s. It
  should drive to the patient tag, flash orange and beep until you press TAKEN,
  then come home.
- **Real run:** press START on the dispenser. The web page shows the robot's
  state as before.

It prints what it's doing, for example:

```
UWB: robot x 1.42 y 1.65, patient 1.10 m away
Something in the way, going round it
Creeping into the dock
Docked
```

## Step 6: Start it when the Pi boots

```
sudo cp carebot.service /etc/systemd/system/
sudo systemctl enable --now carebot
journalctl -u carebot -f          # watch what it says
```

Stop it before running `test_sensors.py` or `setup_dock.py`
(`sudo systemctl stop carebot`), because only one program can use the UWB tag
at a time.

## Tuning (`carebot_config.py`)

| What you see | What to change |
|---|---|
| Stops too close to / too far from the patient | `PATIENT_STOP_M` (0.7) |
| Stops for things that aren't in the way, or too late | `OBSTACLE_MM` (350), `LIDAR_SIDE_DEG` (30) |
| Stops because it "sees" itself | Raise `LIDAR_MIN_MM` (120) |
| Too fast / too slow | `SPEED` (250), `SLOW` (120) |
| Never says it reached the approach spot | Raise `ARRIVE_M` (0.35) |
| Stops short of the dock / bumps the back wall | `DOCK_STOP_MM` (60) |
| "Could not get into the dock" although it's in | Raise `DOCKED_MM` (90) |
| Cup not under the chute | Move the cup on the robot, or change `DOCK_STOP_MM` |

## Problems

| What you see | What to try |
|---|---|
| `UWB robot tag not found on any USB port` | Is the tag plugged in and flashed with `tag_robot`? `ls /dev/ttyUSB*` should list two ports (tag and lidar). |
| `Lidar problem: ...` again and again | Unplug and replug the lidar. Check `LIDAR_PORT`. If the program picks the wrong port, set `UWB_PORT` and `LIDAR_PORT` by hand (`ls -l /dev/serial/by-id/` shows which is which). |
| `No IMU` | Is the IMU on AD1? Without it the robot still works, but docking is less accurate. |
| `HELP: patient_tag_not_heard` | Patient tag off, flat, or not on the WiFi. |
| `HELP: uwb_lost_going_out` | An anchor can't see the robot there (with 2 anchors both are needed). |
| `Keep finding things in the way` | Something blocks the way, or the patient is sitting on the approach spot. |
| Drives off in the wrong direction at first | Normal for the first metre after a restart, while it lines up its compass with the UWB map. It saves what it learns. |

The old ESP32 robot files (`robot/robot/`, `robot/uwb/robot/`) are still there
if you ever go back to that robot.
