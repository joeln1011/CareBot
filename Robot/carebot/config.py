"""Tunable settings for CareBot navigation. Distances in mm, angles in degrees,
headings counter-clockwise positive (a left turn increases heading)."""

# ---------------------------------------------------------------- distances
STOP_MM = 260            # obstacle closer than this (and not the patient) -> avoid
SLOW_MM = 700            # start slowing down when something is this close
CLEAR_MM = 550           # during a scan, a direction is "free" beyond this
BACKUP_TRIGGER_MM = 150  # closer than this: back up before turning
BACKUP_MM = 100          # how far to back up
DETOUR_MM = 380          # how far to drive along a gap before turning back to the patient
ARRIVE_MM = 400          # stop this far from the patient: within arm's reach (the success criterion
                         # is <= 0.6 m).  Not below ~350: their feet reach farther forward than their shins
REAPPROACH_MM = 800      # after arriving, follow again if the patient goes farther away than this
TOF_MAX_MM = 2000        # distance-sensor readings beyond this mean "nothing in range"
TOF_HALF_FOV = 12.5      # half-width of the distance sensor's beam

# ---------------------------------------------------------------- speeds
CRUISE_MM_S = 120        # normal driving speed (~0.12 m/s)
MIN_MM_S = 45            # slowest forward speed while still driving
BACK_MM_S = 70           # reversing speed
TURN_MAX_DEG_S = 70      # fastest in-place turn
TURN_MIN_DEG_S = 22      # slowest in-place turn (below this the wheels stall)
SCAN_DEG_S = 45          # turn rate while scanning for gaps (slow = more samples)
K_HEADING = 1.6          # steering gain while driving (deg/s per deg of error)
K_TURN = 2.0             # gain for in-place turns
HEADING_TOL = 5.0        # a turn is "done" within this many degrees
TURN_IN_PLACE_DEG = 45   # heading error above this: stop and rotate first
MAX_WHEEL_DPS = 320      # hard cap on wheel speed

# ---------------------------------------------------------------- search
SEARCH_STEP_DEG = 40     # rotate this much, then hold still and look
SEARCH_LOOK_MAX_S = 3.5  # max time to hold still waiting for a detection (7.0 with opencv)
SEARCH_LOOK_FRAMES = 2   # camera frames without the patient before turning to look elsewhere
LOST_WAIT_S = 6.0        # after a full 360 with nobody found, wait this long

# ---------------------------------------------------------------- avoidance
SCAN_SPAN_DEG = 90       # scan +/- this much around the patient's direction
SCAN_BIN_DEG = 10
SIDE_PREF_S = 15.0       # keep detouring on the same side for this long (no zig-zag)
SIDE_PREF_COST = 25.0
VISUAL_OBSTACLE_COST = 40.0
COVER_CHECK = True       # a near reading only the distance sensor has: back up a little first.  A thing
                         # in the room recedes; a reading that stays put is the robot's own cable in
                         # front of the sensor -> not an obstacle (needs the lidar; False = old behaviour)
COVER_NEAR_MM = 400      # ...checked for readings nearer than this
COVER_PROBE_MM = 60      # ...after the robot has moved this far
MAX_AVOIDS = 8           # avoid manoeuvres in a row before declaring "stuck"
TURN_TIMEOUT_S = 8.0     # a turn that doesn't finish in this time gives up (weak motors, blocked)
WHEELS_DEAD_S = 3.0      # wheels commanded but encoders unchanged this long -> warn
MOTOR_POWER_MIN_V = 6.2  # diagnostic warning only; voltage cannot identify the connected source
STUCK_WAIT_S = 5.0

# ---------------------------------------------------------------- path through the obstacle memory
ROBOT_HALF_WIDTH_MM = 90 # GoPiGo3 body half-width
SIDE_MARGIN_MM = 60      # extra clearance on each side of the corridor
SENSOR_AHEAD_MM = 90     # distance sensor / camera sit this far in front of the wheel axle
SENSOR_AIM_CHECK = True  # keep comparing the distance sensor with the lidar and warn on the dashboard when
                         # it no longer looks straight ahead (its bracket is easily pushed aside)
SENSOR_AIM_MAX_TURN = 12.0  # deg/s: not compared while the robot turns faster (the two are read at different moments)
LOOKAHEAD_MM = 900       # corridor length checked against remembered obstacles
MIN_CORRIDOR_MM = 350    # shortest free corridor worth driving into (weaving through clutter)
PLAN_PERIOD_S = 0.7      # re-run A* path planning this often
PATH_LOOKAHEAD_MM = 450  # steer toward the A* path point this far ahead
STEER_MAX_DEG = 80       # bend the path at most this far from the patient's direction
MAP_KEEP_S = 60.0        # forget remembered obstacle points after this long
PERSON_CLEAR_MM = 400    # remembered points this close to the patient are ignored (it's them)
LOST_AT_SPOT_MM = 700    # reached the last-seen spot and they're not there -> search

# ---------------------------------------------------------------- patient (person) target
PERSON_CONF = 0.40       # minimum detector confidence for a person (the quantized TFLite
                         # model scores a backlit person at only 43-54 %)
OBSTACLE_CONF = 0.45     # minimum confidence for labelled obstacles (chair, sofa...)
OBSTACLE_MIN_BOTTOM = 0.6  # obstacle box must reach this far down the image (on the floor, near)
OBSTACLE_MAX_WIDTH = 0.7   # wider boxes are usually walls/windows mislabelled - ignored
TARGET_FRESH_S = 3.0     # a sighting younger than this is "fresh" (5.0 with the slow opencv detector)
TARGET_MEMORY_S = 30.0   # keep heading for the last estimated position this long
PERSON_HEIGHT_MM = 1650  # used to estimate distance from bounding-box height
PERSON_WIDTH_MM = 450    # ...and from its width, when the box shows only part of the person
MAX_SIGHTING_TURN_DEG_S = 40  # ignore sightings captured while turning faster than this

# ---------------------------------------------------------------- safety
TILT_STOP_DEG = 25       # picked up / tipping over -> motors off (physical E-stop)
BUMP_MS2 = 5.0           # IMU linear-acceleration spike that counts as a collision
LOW_BATTERY_PAUSE = False  # False: keep driving however low the battery gets (user's choice);
                           # True: pause below BATTERY_MIN_V and resume above BATTERY_RESUME_V
BATTERY_MIN_V = 5.0
BATTERY_RESUME_V = 5.3
POWER_RESUME_S = 1.0     # after a pause, power must look fine this long before driving again
BATTERY_WARN_V = 7.8
BATTERY_MAX_V = 14.5     # above this (e.g. a 19 V laptop charger) the motors stay off: GoPiGo3
                         # is rated 7-12 V, 14.5 V absolute maximum
STOP_ON_UNDERVOLT = True # the Pi's own 5 V supply dips -> motors pause ~1 s so the Pi doesn't
                         # reset mid-write (that corrupts the SD card); False = never pause
TEST_GOAL_MM = 2000      # "obstacle test": drive to a point this far ahead, no person needed
TEST_ARRIVE_MM = 200     # obstacle test is done within this distance of the point
# Going back to the dispenser after a delivery.  The dispenser is where the map starts:
# the spot and direction the robot had when it was switched on or "Reset map" was pressed.
RETURN_HOME = True       # once the patient confirms ("thank you"), drive back by itself
RETURN_DELAY_S = 4.0     # ...after the room has been quiet this long (the patient may still be speaking)
HOME_ARRIVE_MM = 150     # "back at the dispenser" within this distance of the start mark
HOME_NEAR_MM = 600       # ...or this close to it with the way on blocked (the dispenser itself is there)
TOF_STALE_S = 0.6        # distance reading older than this = sensor failed
STUCK_S = 2.0            # driving but wheels moved less than STUCK_MM in this time
STUCK_MM = 25
WATCHDOG_S = 0.6         # motors stop if the control loop stalls this long

# ---------------------------------------------------------------- camera / detector
CAMERA_URL = "http://127.0.0.1:8081/"   # DexterOS 'motion' MJPEG stream (fallback)
CAMERA_FPS = 15          # direct Pi camera frame rate
CAMERA_LATENCY_S = 0.1   # capture delay, used to look up the heading at capture time
CAMERA_ROTATION = 0      # 0, or 180 when the camera board is mounted upside down (an upside-down
                         # picture also swaps left and right, so the robot would steer away)
CAMERA_COLOR_FIX = True  # remove a colour cast (the replacement lens has no infrared filter: its
                         # picture is strongly red and the detector then sees "persons" everywhere)
CAMERA_HFOV = 53.5       # field of view; replaced automatically when the camera model is known
CAMERA_VFOV = 41.4
CAMERA_FOV = (125.0, 94.0)  # (horizontal, vertical) degrees of the lens fitted now, when it is not the
                         # camera's standard lens (an M12 board); measure it with tools/camera_fov.py
CAMERA_HEIGHT_MM = 100   # the lens above the floor
CAMERA_PITCH_DEG = 10.0  # the lens looks this far below (-) or above (+) level; measured from where
                         # the far end of the floor shows in the picture - change it when the camera is tilted
CAMERA_FISHEYE = True    # True for a wide-angle lens (equal pixels per degree across the picture)
DETECTOR_BACKEND = "tflite"  # "tflite" (~0.35 s/frame, COCO) or "caffe" (~2.7 s/frame, VOC)
DETECTOR_THREADS = 2     # threads for the neural net (2 was fastest on the Pi 3)
DETECTOR_FPS_ACTIVE = 2.0  # detections per second while driving (running flat out heats the Pi to 80+ C)
DETECTOR_FPS_IDLE = 0.5    # while stopped
DETECTOR_FPS_WATCHED = 1.0 # while stopped with the dashboard open and the Pi cool (the map follows the patient)
HOT_C = 78.0               # above this, detection drops to 1 frame/s to let the Pi cool
TFLITE_MODEL = "models/detect.tflite"
TFLITE_LABELS = "models/labelmap.txt"
TFLITE_PYTHON = "python3"    # Raspbian for Robots (CareBot GoPiGo): Python 3.7 with tflite_runtime.
                             # (DexterOS team robot: "python3.5")
MODEL_PROTO = "models/deploy.prototxt"
MODEL_WEIGHTS = "models/mobilenet_iter_73000.caffemodel"

# ---------------------------------------------------------------- voice (USB speaker)
VOICE_ENABLED = True     # speak on arrival, when blocked, when the patient is lost...
VOICE_DEVICE = "auto"    # "auto" = first USB sound card; or an ALSA name such as "plughw:1,0"
VOICE_VOLUME_PCT = 55    # speaker volume; loud playback draws more from the Pi's USB power
VOICE_REPLY_WAIT_S = 20.0  # silence after the robot speaks before it asks "Are you there?";
                           # the same again with no answer -> the caregiver is alerted
VOICE_REMIND_S = 300.0     # after "later": remind the patient this many seconds on
VOICE_MAX_REMINDERS = 2    # postponed more often than this -> the caregiver is alerted
VOICE_ATTENTION_S = 8.0    # after hearing "CareBot", listen this long without the wake word

# ---------------------------------------------------------------- lidar (RPLIDAR A1, 360 degrees)
LIDAR_ENABLED = True     # False: never open the lidar (the robot runs on the distance sensor alone)
LIDAR_NAV = True         # use the lidar for driving decisions; False = only draw it on the dashboard
LIDAR_PORT = "auto"      # "auto" = the CP210x USB adapter; or a device such as "/dev/ttyUSB0"
# How the lidar is mounted.  LIDAR_YAW_DEG is the direction its 0-degree mark points to
# (0 = robot's front, counter-clockwise +); None = not measured.  The dashboard's
# "Calibrate" button measures it and saves lidar_mount.json, which then replaces
# these four values.  Until the direction is known the lidar is shown but not used.
LIDAR_YAW_DEG = 170.0     # CareBot GoPiGo: a hand straight ahead read 170 deg (dashboard "Calibrate" refines it)
LIDAR_X_MM = 0.0         # lidar centre in front of (+) / behind (-) the wheel axle
LIDAR_Y_MM = 0.0         # ... and to the left (+) of the robot's centre line
LIDAR_HEIGHT_MM = 170    # height of the lidar's scanning plane above the floor (for the 3-D map)
LIDAR_CLOCKWISE = True   # the A1 counts its angles clockwise seen from above
LIDAR_MIN_MM = 150       # nearer returns are not reliable (and are often the robot itself)
LIDAR_MAX_MM = 3500      # farther returns are not put into the obstacle memory
LIDAR_BIN_DEG = 2.0      # one remembered point per this much bearing
LIDAR_BODY = (-130.0, 140.0, 110.0)  # robot outline (rear x, front x, half width): returns
                                     # inside it are the robot itself and are ignored
LIDAR_STALE_S = 0.8      # no new scan for this long = lidar failed (back to the distance sensor alone)
LIDAR_SIDE_MM = 30       # clearance wanted on each side when judging "is the way ahead free"
LIDAR_GAP_EXTRA_MM = 60  # a gap picked from the lidar must be this much wider on each side than
                         # a corridor (the lidar sees edges exactly; the wheels do not follow exactly)
LIDAR_REAR_STOP_MM = 260 # never reverse with something this close behind the axle
LIDAR_PERSON_HALF_DEG = 5.0  # the patient's lidar return is looked for this close to the camera's bearing

# ---------------------------------------------------------------- UWB (patient's tag + 3 room anchors)
UWB_ENABLED = True       # listen for the tag; without one (or with an anchor down) the camera and
                         # lidar find the patient as before
UWB_PORT = 4210          # the tag sends its distances here (UDP). CareBot GoPiGo firmware: 4210
                         # (firmware/uwb_tag in this repo: 8001)
# Where the anchors are.  The easy way: leave this empty and press "Find the anchors" on the
# dashboard (the patient stands at a few spots; the answer is kept in uwb_anchors.json and wins
# over what is written here).  By tape measure instead: anchor id -> (x, y, height) in room mm,
#   UWB_ANCHORS = {"81": (0, 0, 1800), "82": (4000, 0, 1800), "83": (0, 3000, 1800)}
# and UWB_HOME = where the robot starts, (x, y, heading deg), in the same room coordinates.
# CareBot GoPiGo: 2 anchors on one wall, 3 m apart, 1.8 m up (anchor 1 = left, facing the wall).
# The room is on the y > 0 side.  Measure yours and change the numbers (mm).
UWB_ANCHORS = {"1": (0, 0, 1800), "2": (3000, 0, 1800)}
# how much each anchor reads too long, mm (= -1000 x RANGE_OFFSET from calibrate_uwb.py);
# filled in automatically from ~/carebotdispenser/carebot_config.py when that file exists
UWB_BIAS = {}
UWB_HOME = (0, 0, 0)
UWB_TAG_Z = 900          # height the patient wears the tag at (wrist / chest), mm
UWB_SURVEY_SPOTS = 8     # "Find the anchors": spots the patient stands at
UWB_TAG_BEHIND_MM = 120  # ...the lidar measures the front of their legs; the tag is this much farther back
UWB_FRESH_S = 1.5        # a tag position older than this is not used
UWB_MATCH_MM = 900       # a camera sighting farther than this from the tag is somebody else
UWB_CAMERA_HOLD_S = 4.0  # keep the camera/lidar position this long after the last sighting (a hot Pi looks only every 2 s)
UWB_SLACK_MM = 700       # how far off the tag's position can be: within this of the tag, whoever stands in
                         # front of the robot is the patient; an arrived robot follows the tag only beyond
                         # REAPPROACH_MM + this
UWB_NEAR_MM = 700        # tag nearer the robot than this: its direction means nothing, a measured position is kept
UWB_MOVED_S = 2.0        # ...and the tag has to say "gone" for this long before an arrived robot follows it

# ---------------------------------------------------------------- hardware
IMU_PORT = "AD1"
DISTANCE_PORT = "I2C"
CONTROL_HZ = 15
DASHBOARD_PORT = 8000


# ---------------------------------------------------------------- pill dispenser (CareBot GoPiGo)
DISPENSER_IP = "10.0.0.205"  # the dispenser ESP32's address (its screen shows it), e.g. "10.0.0.50";
                         # "" = no dispenser: deliveries start from the watch, the voice or Start
DISPENSER_HOME_MM = 250  # within this of the start mark counts as "docked"


# ---------------------------------------------------------------- values measured on this robot
# (calibrate_uwb.py and setup_dock.py from the CareBot GoPiGo setup save them in ~/carebotdispenser)
def _gopigo_values():
    import json as _json
    import os as _os
    import re as _re
    base = _os.path.expanduser("~/carebotdispenser")
    try:
        text = open(_os.path.join(base, "carebot_config.py")).read()
        m = _re.search(r"^RANGE_OFFSET\s*=\s*(\{[^}]*\})", text, _re.M)
        if m and not UWB_BIAS:
            off = eval(m.group(1), {})
            UWB_BIAS.update({str(k): -1000.0 * float(v) for k, v in off.items()})
    except Exception:
        pass
    try:
        pts = _json.load(open(_os.path.join(base, "dock_points.json")))
        return pts
    except Exception:
        return None


GOPIGO_DOCK = _gopigo_values()
if GOPIGO_DOCK and "HOME" in GOPIGO_DOCK and "APPROACH" in GOPIGO_DOCK:
    # the robot starts in the dock: the start mark is the dock, facing into it
    import math as _math
    _h, _a = GOPIGO_DOCK["HOME"], GOPIGO_DOCK["APPROACH"]
    UWB_HOME = (_h[0] * 1000.0, _h[1] * 1000.0,
                _math.degrees(_math.atan2(_h[1] - _a[1], _h[0] - _a[0])))
