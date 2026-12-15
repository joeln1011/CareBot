# carebot_config.py - settings for the CareBot GoPiGo3 robot. Edit this one.

# ---- the dispenser ----
# Its address, shown on the dispenser screen at start-up (e.g. "192.168.1.42").
# The Pi uses its own WiFi (set up in Raspberry Pi OS), on the same network.
DOCK_IP = "192.168.1.42"

# ---- UWB anchors (see robot/uwb/README.md, step 2) ----
# Both on one wall. A1 = (0, 0). A2 = (gap, 0). z = height of the antenna.
ANCHORS = {
    1: (0.0, 0.0, 1.8),
    2: (4.0, 0.0, 1.8),
}
TAG_Z = 0.30          # height of the robot tag's antenna above the floor (metres)
PATIENT_TAG_Z = 0.9   # height of the patient tag
RANGE_OFFSET = 0.0    # distance correction, see the README
UDP_PORT = 4210       # same as UDP_PORT in the firmware's wifi_config.h
UWB_PORT = None       # None = find the robot tag's USB port by itself

# ---- GoPiGo3 ports ----
IMU_PORT = "AD1"      # IMU (inertial measurement unit) must be on AD1 or AD2
BUTTON_PORT = "AD2"   # Grove button = the patient's TAKEN button (None = no button yet)
# Distance sensor: either I2C port (no setting needed)

# ---- RPLidar ----
USE_LIDAR = True
LIDAR_PORT = None     # None = the USB port that isn't the UWB tag
LIDAR_FRONT_DEG = 0   # the lidar angle that points to the robot's front (see the README)
LIDAR_SIDE_DEG = 30   # look this many degrees either side of the front
LIDAR_MIN_MM = 120    # ignore anything closer (parts of the robot itself)
OBSTACLE_MM = 350     # something closer than this in front = stop

# ---- driving ----
SPEED = 250           # wheel speed in degrees per second (GoPiGo default 300)
SLOW = 120            # near the patient and into the dock
LEG_CM = 30           # drive this far, then stop and measure again
ARRIVE_M = 0.35       # "at the approach spot" when closer than this
MIN_MOVE_M = 0.15     # must move this far to trust the direction UWB measured
SLOW_NEAR_M = 1.5     # go slow when closer than this to the target
PATIENT_STOP_M = 0.7  # stop this far from the patient tag
PATIENT_NEAR_M = 1.2  # an obstacle this close to the patient = we have arrived
MAX_DRIVE_S = 120     # give up driving to one spot after this long

# ---- docking ----
DOCK_STOP_MM = 60     # distance sensor: stop this close to the dock's back wall
DOCKED_MM = 90        # distance sensor reads less than this = we are in the dock
DOCK_MAX_CM = 160     # never drive further than this from the approach spot into the dock
BACK_OUT_CM = 25      # back out of the dock this far before turning round

# ---- patient ----
TAKE_WAIT_S = 120     # wait this long for TAKEN, then go home anyway
SOUND = True          # beep through the Pi's speaker/headphone socket (if one is plugged in)
