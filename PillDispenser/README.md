# CareBot Pill Station (web console version)

## Wiring
- Steppers (28BYJ-48 + ULN2003), IN1-IN4:
  - Wheel 1: D19, D5, D17, D16
  - Wheel 2: D32, D33, D25, D26
  - Wheel 3: D27, D14, D12, D13
  - Each driver board + to the 5V rail, - to the GND rail.
- Break-beam 1: white to D2 + 10k resistor D2 to 3V3. Red to 3V3, black to GND.
- Break-beam 2: not used (BEAM2 = None). One beam sits in the narrow neck of the new funnel.
- Buzzer: + leg to D15, - leg to GND.
- TFT: SCK D18, SDA D23, A0 D21, CS D22, RESET/LED/VCC to 3V3, GND to GND.
- Power button (latching):
  - Supply + to Green, Blue to the 5V rail, Red (LED +) to the 5V rail, Black to GND.
  - Supply - goes straight to the GND rail. Yellow is not used.
  - The 5V rail feeds ESP32 VIN and the stepper boards.
- No servo (SERVO = None).

## Settings in config.py
- WiFi:
  - WIFI_SSID / WIFI_PASSWORD: a 2.4 GHz network.
  - If it can't connect, the board makes the WiFi "CareBot" (password carebot123). The page is then at http://192.168.4.1
- WEB_PASSWORD: "" means no sign-in.
- SLOTS = 1: one full 360 degree turn per try.
- CAPACITY = 30: doses a full wheel holds.
- MAX_TRIES = 3: turns with no pill counted before FAIL.
- STEPS_PER_REV = (4096, 4096, 4096): steps per turn for each wheel.
- STEP_DELAY_US = 2000: raise it if a wheel skips.
- BEAM = 2, BEAM2 = None: one beam in the funnel neck.
- BUZZER = 15, SWITCH = None.
- AUTO_START = True: auto mode starts at power-on.

## Upload (USB plugged in, power button off)
```
cd ~/PillDispenser
mpremote connect /dev/cu.usbserial-0001 cp config.py index.html login.html lcd.py app.mpy :
mpremote connect /dev/cu.usbserial-0001 cp main.py :main.py
mpremote connect /dev/cu.usbserial-0001 reset
```
Upload app.mpy, not app.py. If the board says "incompatible .mpy", upload app.py instead.

## What happens in a dose
1. 2 beeps.
2. Each wheel turns 360 degrees until the beams count its pills.
3. After 3 turns with no pill, the dose shows FAIL:
   - 3 long beeps, repeated every 30 s until "Checked it" is pressed on the page.
   - FAIL on the screen, and "Failed" in History.

## Clock
- Scheduled doses need the clock. The board gets the time from the internet when it is on WiFi.
- On the CareBot WiFi, opening the page once sets the clock from your phone.

## Tests
- stepper_test.py
- turn360_test.py
- beam_test.py
- beam2_test.py
- buzzer_test.py
- station_test.py

## Files in this folder
- `main.py`, `app.py` (source) and `app.mpy` (pre-compiled, upload this one), `config.py`, `lcd.py`, `index.html`, `login.html`: the station program.
- `tests/`: bench tests for the steppers, the beam and the whole station. Run one with `mpremote run tests/stepper_test.py`.
- `docs/`: wiring diagram and dock layout.
- `hardware/`: 3D-printable pill guide / funnel parts (STL).

Demo build note: the final demo ran with the beam switched off (`BEAM = None` in `config.py`), so each dose is one wheel turn.
