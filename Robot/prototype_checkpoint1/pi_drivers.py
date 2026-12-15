"""Robot hardware on the Raspberry Pi (BCM GPIO numbers).

    ST7735 80x160 LCD (SPI0)   SCL 11 · SDA 10 · CS 8 · DC 24 · RES 25 · VCC/BLK 3.3 V
    HX711 cup load cell        DT 5 · SCK 6
    HC-SR04 sonar              TRIG 22 · ECHO 26 through a 1k/2k divider (5 V -> 3.3 V)
    Cup lid servo (SG90)       GPIO 18
    Dock switch                GPIO 17 to GND (pressed = on the dock)
    UWB (Makerfabs DW1000)     USB serial, prints RANGE,<meters>,<angle_deg>
    Pi Camera                  CSI ribbon (vision.py)
    USB speaker                espeak-ng

Drive base: the course chassis. CourseBase below drives a TB6612FNG-style
controller on spare pins; if your course base has its own controller or
library, change only CourseBase.drive() and CourseBase.stop().
"""
import os
import shutil
import subprocess
import threading
import time

from gpiozero import AngularServo, Button, DigitalOutputDevice, DistanceSensor, Motor

from drivers import HardwareError

PINS = {
    "hx_dt": 5, "hx_sck": 6,
    "sonar_trig": 22, "sonar_echo": 26,
    "cup_servo": 18, "dock_switch": 17,
    "lcd_dc": 24, "lcd_rst": 25,
    # course drive base (edit to match your controller)
    "left_in1": 16, "left_in2": 20, "left_pwm": 12,
    "right_in1": 21, "right_in2": 23, "right_pwm": 13, "motor_standby": 4,
}

CUP_LOCKED_DEG, CUP_OPEN_DEG = 0, 90
DRIVE_WATCHDOG_S = 0.5
# HX711 calibration: raw counts per gram and the empty-cup reading.
# Run `python pi_drivers.py calibrate` with a known weight to find them.
HX_SCALE = float(os.environ.get("CAREBOT_HX_SCALE", "420.0"))
HX_OFFSET = float(os.environ.get("CAREBOT_HX_OFFSET", "0"))


class CourseBase:
    def __init__(self):
        self.standby = DigitalOutputDevice(PINS["motor_standby"], initial_value=True)
        self.left = Motor(PINS["left_in1"], PINS["left_in2"], enable=PINS["left_pwm"], pwm=True)
        self.right = Motor(PINS["right_in1"], PINS["right_in2"], enable=PINS["right_pwm"], pwm=True)

    def drive(self, left, right):
        self.left.value, self.right.value = left, right

    def stop(self):
        self.left.stop()
        self.right.stop()


class HX711:
    """Minimal bit-banged HX711 reader (channel A, gain 128) using lgpio."""

    def __init__(self, dt, sck):
        import lgpio
        self.lg = lgpio
        self.h = lgpio.gpiochip_open(4 if os.path.exists("/dev/gpiochip4") else 0)
        lgpio.gpio_claim_input(self.h, dt)
        lgpio.gpio_claim_output(self.h, sck, 0)
        self.dt, self.sck = dt, sck
        self.lock = threading.Lock()

    def raw(self, timeout=0.5):
        lg, h = self.lg, self.h
        t0 = time.monotonic()
        while lg.gpio_read(h, self.dt):                  # wait until data ready
            if time.monotonic() - t0 > timeout:
                raise HardwareError("The cup load cell (HX711) isn't answering. Check DT 5 / SCK 6.")
            time.sleep(0.001)
        value = 0
        with self.lock:
            for _ in range(24):
                lg.gpio_write(h, self.sck, 1)
                value = (value << 1) | lg.gpio_read(h, self.dt)
                lg.gpio_write(h, self.sck, 0)
            lg.gpio_write(h, self.sck, 1)                # 25th pulse: gain 128 next time
            lg.gpio_write(h, self.sck, 0)
        if value & 0x800000:
            value -= 1 << 24
        return value

    def average(self, n=5):
        vals = sorted(self.raw() for _ in range(n))
        return sum(vals[1:-1]) / max(1, n - 2)          # drop the highest and lowest


class RobotLCD:
    """ST7735 80x160 through luma.lcd. Falls back to printing if luma isn't installed."""

    def __init__(self):
        self.device = None
        try:
            from luma.core.interface.serial import spi
            from luma.lcd.device import st7735
            serial = spi(port=0, device=0, gpio_DC=PINS["lcd_dc"], gpio_RST=PINS["lcd_rst"],
                         bus_speed_hz=16_000_000)
            # 0.96" 80x160 panels need these offsets; flip bgr/rotate if colors or text look wrong.
            self.device = st7735(serial, width=160, height=80, h_offset=1, v_offset=26,
                                 bgr=True, rotate=0)
        except Exception as e:
            print(f"Robot LCD off ({e}). Install luma.lcd to use the screen.")

    def show(self, lines, tone="info"):
        if not self.device:
            print("LCD:", " | ".join(lines))
            return
        from luma.core.render import canvas
        bar = {"info": "#C9A227", "ok": "#3E9B6B", "warn": "#D64545"}.get(tone, "#C9A227")
        with canvas(self.device) as draw:
            draw.rectangle((0, 0, 159, 79), fill="#10261D")
            draw.rectangle((0, 0, 159, 5), fill=bar)
            for i, line in enumerate(lines[:4]):
                draw.text((6, 10 + i * 17), line[:22], fill="white")


class PiRobot:
    def __init__(self, uwb_port="/dev/ttyUSB0"):
        self._lock = threading.Lock()
        self.base = CourseBase()
        self._last_drive, self._moving = 0.0, False
        threading.Thread(target=self._watchdog, daemon=True).start()

        self.sonar = DistanceSensor(echo=PINS["sonar_echo"], trigger=PINS["sonar_trig"],
                                    max_distance=2.5)
        self.cup = AngularServo(PINS["cup_servo"], min_angle=0, max_angle=180,
                                initial_angle=CUP_LOCKED_DEG)
        self.dock_switch = Button(PINS["dock_switch"], pull_up=True)
        self.scale = HX711(PINS["hx_dt"], PINS["hx_sck"])
        self.screen = RobotLCD()
        self._tts = shutil.which("espeak-ng")

        import serial
        self.uwb = serial.Serial(uwb_port, 115200, timeout=0.05) if uwb_port else None
        self._last_uwb, self._last_uwb_time = None, 0.0

        from vision import SwallowChecker
        self.vision = SwallowChecker()

    # ----- wheels -----
    def drive(self, left, right):
        with self._lock:
            self.base.drive(max(-1.0, min(1.0, left)), max(-1.0, min(1.0, right)))
            self._last_drive, self._moving = time.monotonic(), bool(left or right)

    def stop(self):
        with self._lock:
            self.base.stop()
            self._moving = False

    def _watchdog(self):
        while True:                       # stop the wheels if the control loop freezes
            time.sleep(0.1)
            if self._moving and time.monotonic() - self._last_drive > DRIVE_WATCHDOG_S:
                self.stop()

    # ----- sensors -----
    def uwb_read(self):
        if not self.uwb:
            return None
        while self.uwb.in_waiting:
            parts = self.uwb.readline().decode(errors="ignore").strip().split(",")
            if len(parts) == 3 and parts[0] == "RANGE":
                try:
                    self._last_uwb = (float(parts[1]), float(parts[2]))
                    self._last_uwb_time = time.monotonic()
                except ValueError:
                    pass
        return self._last_uwb if time.monotonic() - self._last_uwb_time < 1.0 else None

    def obstacle_cm(self):
        return round(self.sonar.distance * 100)

    def battery(self):
        return -1                         # the course base reports its own battery

    def docked(self):
        return self.dock_switch.is_pressed

    def cup_grams(self):
        return round((self.scale.average() - HX_OFFSET) / HX_SCALE, 2)

    def cup_lock(self, locked):
        self.cup.angle = CUP_LOCKED_DEG if locked else CUP_OPEN_DEG
        time.sleep(0.4)

    # ----- outputs -----
    def lcd(self, lines, tone="info"):
        self.screen.show(lines, tone)

    def say(self, text):
        if self._tts and text:
            threading.Thread(target=subprocess.run, args=([self._tts, "-s", "140", text],),
                             kwargs={"timeout": 40, "stdout": subprocess.DEVNULL,
                                     "stderr": subprocess.DEVNULL}, daemon=True).start()

    def swallow_check(self, seconds):
        return self.vision.check(seconds)

    def close(self):
        self.stop()
        self.cup_lock(True)


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["calibrate"]:
        hx = HX711(PINS["hx_dt"], PINS["hx_sck"])
        input("Empty the cup and press Enter... ")
        zero = hx.average(15)
        grams = float(input("Put a known weight in the cup. Weight in grams: "))
        scale = (hx.average(15) - zero) / grams
        print(f"Add to carebot.service:\n  Environment=CAREBOT_HX_OFFSET={zero:.0f}\n"
              f"  Environment=CAREBOT_HX_SCALE={scale:.2f}")
