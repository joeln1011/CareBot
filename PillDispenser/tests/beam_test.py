# beam_test.py - check the IR break-beam on D2. No buttons needed.
# Run with:  mpremote run beam_test.py   (stop it with Ctrl-C)
# Every time something passes through the beam, the count goes up by one.
from machine import Pin
import time

beam = Pin(2, Pin.IN, Pin.PULL_UP)   # D2 has its own pull-up, no resistor needed

if beam() == 0:
    print("Beam reads BLOCKED with nothing in it.")
    print("Check: red/black on both halves, halves facing each other.")
    print("If those are fine, add a 10k resistor from D2 to 3V3 (a jumper wire to 3V3 is fine).")
else:
    print("Beam is clear. Poke a pen or drop a pill through it. Ctrl-C to stop.")

count = 0
was = beam()
while True:
    v = beam()
    if was == 1 and v == 0:
        count += 1
        print("Blocked! count =", count)
    was = v
    time.sleep_ms(1)
