# station_test.py - check the Pill Station wiring (ESP32 DevKit) one part at a time.
# Run with:  mpremote run station_test.py   (needs lcd.py on the board first)
# Each step waits for a BOOT press, so you can watch one part at a time:
#   1. screen shows "Test"
#   2..4. stepper 1, 2, 3 each turn a quarter turn forward and back
#         (the 4 LEDs on that ULN2003 board blink; the other boards stay dark)
#   5. servo opens to 90 degrees and closes
#   6. START/STOP switch: click it 3 times, the screen counts the clicks
#   7. break-beam: drop pills down the trail (or poke a pen) for 20 s, the screen counts them
from machine import Pin, PWM
import time
import lcd

MOTOR_PINS = ((19, 5, 17, 16), (32, 33, 25, 26), (27, 14, 12, 13))
HALF_STEPS = [(1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
              (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1)]
SERVO, SWITCH, BEAM = 4, 15, 2
boot = Pin(0, Pin.IN, Pin.PULL_UP)


def wait_boot(big, small):
    lcd.message(big, small)
    print(big, "-", small, "(press BOOT)")
    while boot():
        time.sleep_ms(10)
    while not boot():
        time.sleep_ms(10)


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


lcd.init()
wait_boot("Test", "BOOT = next step")
for n, pins in enumerate(MOTOR_PINS, 1):
    wait_boot("Stepper %d" % n, "BOOT = turn it")
    coils = [Pin(p, Pin.OUT, value=0) for p in pins]
    turn(coils, 1024)
    turn(coils, -1024)
    print("Stepper", n, "done")

wait_boot("Servo", "BOOT = open/close")
servo = PWM(Pin(SERVO), freq=50)
for deg in (0, 90, 0):
    servo.duty_ns(500_000 + deg * 1_900_000 // 180)
    time.sleep_ms(800)

wait_boot("Switch", "BOOT = start test")
sw = Pin(SWITCH, Pin.IN, Pin.PULL_UP)
if sw() == 0:
    lcd.message("Wrong wire", "use gray, not blue", lcd.rgb(255, 60, 60))
    print("The switch reads PRESSED without touching it: you are on the NC wire, use the other one")
    time.sleep(3)
    clicks = 3   # skip the click test
else:
    clicks = 0
    lcd.message("Switch", "Click it 3 times")
    print("Click the START/STOP switch 3 times (BOOT = skip)")
while clicks < 3 and boot():
    if sw() == 0:
        clicks += 1
        lcd.message("Click %d" % clicks, "OK" if clicks == 3 else "again")
        print("Click", clicks)
        while sw() == 0:
            time.sleep_ms(10)
        time.sleep_ms(50)
    time.sleep_ms(10)
while not boot():
    time.sleep_ms(10)

wait_boot("Beam", "BOOT = start count")
beam = Pin(BEAM, Pin.IN, Pin.PULL_UP)   # D2 has its own pull-up
if beam() == 0:
    print("The beam reads BLOCKED with nothing in it - check the wires,",
          "that the two halves face each other, or add a 10k from D2 to 3V3")
count = 0
was = beam()
t0 = time.ticks_ms()
shown = None
while time.ticks_diff(time.ticks_ms(), t0) < 20000:
    v = beam()
    if was == 1 and v == 0:
        count += 1
    was = v
    if count != shown:
        lcd.message("Beam count", str(count))
        print("Beam count:", count)
        shown = count
    time.sleep_ms(1)
lcd.message("All done", "Copy main.py next")
print("All done.")
