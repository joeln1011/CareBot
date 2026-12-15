# config.py - settings for the CareBot Pill Station.
# Put the name and password of your home WiFi between the quotes.
# The ESP32 only works with 2.4 GHz WiFi (not 5 GHz).
WIFI_SSID = "YourWiFiName"
WIFI_PASSWORD = "YourWiFiPassword"

# If the home WiFi can't be reached, CareBot makes its own WiFi network.
# Join it from your phone, then open http://192.168.4.1
AP_SSID = "CareBot"
AP_PASSWORD = "carebot123"   # at least 8 characters

# Password for the web page. Leave "" for no password (anyone on your WiFi can
# open it). With a password, the page asks for it once on each phone or PC.
WEB_PASSWORD = ""

# Medications, dose times and the patient's name are set on the web page now.

# How far a wheel turns for each dose.
# SLOTS = 1  -> one full 360 degree turn per dose (one hole that picks a pill each turn;
#               for 2 pills it keeps turning until the beam counts 2, up to 2 extra turns).
# SLOTS = 7  -> 1/7 of a turn per dose (a wheel with 7 pockets).
SLOTS = 1
# How many doses a full wheel/hopper holds (used for "doses left" and refill warnings).
CAPACITY = 30

# Pill check with ONE IR break-beam on the trail above the gate.
# ESP32 pin of the beam receiver's white wire (D2). Use None if no beam is fitted.
BEAM = 2
# How long a pill takes to slide from a wheel down to the beam (milliseconds).
# The program waits this long after each wheel. Raise it if pills arrive late.
TRAVEL_MS = 700
# Beam sensitivity: breaks closer together than this (ms) count as ONE pill.
# Raise it if one pill is counted twice; lower it if two pills in a row count as one.
BEAM_GAP_MS = 40
# True = stop auto mode when a check fails, so someone has to look first.
# False = keep giving doses but show CHECK PILLS on the screen and web page.
STOP_ON_MISSING = True

# Delivery robot (for later). Leave False until the robot is built.
# With True, a dose only drops when the robot says it is in the dock, and the
# robot is then sent to patient PATIENT. Nothing needs re-wiring: it uses WiFi.
ROBOT = False
PATIENT = 1

# Steps for one full turn of each wheel (wheel 1, wheel 2, wheel 3).
# If a wheel stops short or goes too far, change its number here.
STEPS_PER_REV = (4096, 4096, 4096)
# Time per step in microseconds. Bigger = slower but stronger (fewer skipped steps).
STEP_DELAY_US = 2000

# 360 mode: how many turns in a row with no pill before the dose shows FAIL.
MAX_TRIES = 3

# START/STOP button on D15 (blue/NO wire to D15, green/C wire to GND).
# False = button springs back (click = start, click again = stop).
# True  = button stays pushed in (pushed in = auto ON, out = auto OFF).
SWITCH_LATCH = False

# True = auto mode starts by itself every time the station is switched on.
AUTO_START = True

# Buzzer: + leg to D15, - leg to GND. Beeps at power-on, 2 beeps when a dose starts,
# 3 long beeps on FAIL (repeats every 30 s until you press "Checked it" on the web page).
# Use None if no buzzer is fitted.
BUZZER = 15
# D15 is used by the buzzer now, so there is no START/STOP switch. Use 15 if you fit the switch instead.
SWITCH = None

# Second break-beam (optional), on the trail just below the first one.
# White wire to D4 (right next to D2). The 10k resistor to 3V3 is optional on D4.
# Use None if there is no second beam.
BEAM2 = None

# Servo gate: None = no servo (pills drop straight out after the beams). 4 = servo on D4.
SERVO = None
