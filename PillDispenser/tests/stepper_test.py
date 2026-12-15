# stepper_test.py - turn each stepper a quarter turn forward and back, one after the other.
# No buttons needed. Run with:  mpremote run stepper_test.py
# Change WHICH to test only some motors, e.g. WHICH = (1,) for stepper 1 only.
from machine import Pin
import time

WHICH = (1, 2, 3)
MOTOR_PINS = {1: (19, 5, 17, 16), 2: (32, 33, 25, 26), 3: (27, 14, 12, 13)}
HALF_STEPS = [(1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
              (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1)]


def turn(coils, steps):
    d = 1 if steps > 0 else -1
    pos = 0
    for _ in range(abs(steps)):
        pos += d
        for c, v in zip(coils, HALF_STEPS[pos % 8]):
            c(v)
        time.sleep_us(1200)
    for c in coils:
        c(0)


for n in WHICH:
    coils = [Pin(p, Pin.OUT, value=0) for p in MOTOR_PINS[n]]
    print("Stepper", n, ": forward a quarter turn...")
    turn(coils, 1024)
    time.sleep_ms(300)
    print("Stepper", n, ": back...")
    turn(coils, -1024)
    time.sleep_ms(500)
print("Done. Each motor should have turned 90 degrees and come back.")
