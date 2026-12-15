"""Robot hardware layer and the simulator.

The robot controller only talks to this interface, so the whole app runs on a
laptop with SimRobot and switches to PiRobot (pi_drivers.py) on the robot.

    uwb_read()        -> (distance_m, angle_deg) or None if the tag is lost
                         angle 0 = straight ahead, positive = tag is to the right
    drive(left, right)   wheel speeds -1.0..1.0
    stop()
    obstacle_cm()     -> distance to the nearest thing ahead (HC-SR04)
    battery()         -> percent 0-100, or -1 if unknown
    docked()          -> True when the dock switch is pressed
    cup_grams()       -> weight on the cup load cell (HX711)
    cup_lock(locked)     cup lid servo: True = locked shut
    lcd(lines, tone)     show up to 4 short lines on the robot's ST7735 screen
    say(text)            speak through the USB speaker
    swallow_check(seconds) -> "seen", "not_seen" or "off" (Pi Camera)
"""
import math
import random
import threading
import time


class HardwareError(Exception):
    pass


class SimRobot:
    """A small 2D world: the robot starts on the dock, the patient is 2.5-6 m away."""
    MAX_SPEED = 0.5        # m/s at drive(1, 1)
    WHEEL_BASE = 0.25      # m
    CUP_TARE_G = 0.0

    def __init__(self):
        self.lock = threading.Lock()
        self.x = self.y = self.heading = 0.0
        self.left = self.right = 0.0
        self.last = time.monotonic()
        self._battery = 94.0
        self.grams = self.CUP_TARE_G
        self.locked = True
        self.screen = {"lines": ["CareBot", "Docked"], "tone": "info"}
        self.spoken = ""
        self.auto_patient = True       # the simulated patient takes the pills and says so
        self.on_speech = None          # app.py sets this to the voice assistant: the simulated patient's voice
        self._said_at = None
        self._patient_lock = threading.Lock()
        self._arrived_at = None
        self._move_patient()
        # the simulated patient acts on their own, not only when the robot looks
        threading.Thread(target=self._patient_loop, daemon=True).start()

    def _patient_loop(self):
        while True:
            self._sim_patient()
            time.sleep(0.2)

    # ----- world -----
    def _move_patient(self):
        a = random.uniform(-math.pi, math.pi)
        r = random.uniform(2.5, 6.0)
        self.px, self.py = r * math.cos(a), r * math.sin(a)

    def new_trip(self):
        with self.lock:
            self._move_patient()
            self._arrived_at = None

    def _step(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        v_l, v_r = self.left * self.MAX_SPEED, self.right * self.MAX_SPEED
        v = (v_l + v_r) / 2
        w = (v_l - v_r) / self.WHEEL_BASE
        self.heading -= w * dt
        self.x += v * math.cos(self.heading) * dt
        self.y += v * math.sin(self.heading) * dt
        self._battery = max(5.0, self._battery - abs(v) * dt * 0.05)

    def _patient_dist(self):
        return math.hypot(self.px - self.x, self.py - self.y)

    # ----- interface -----
    def uwb_read(self):
        with self.lock:
            self._step()
            dx, dy = self.px - self.x, self.py - self.y
            bearing = math.atan2(dy, dx) - self.heading
            bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
            return (max(0.0, math.hypot(dx, dy) + random.gauss(0, 0.05)),
                    -math.degrees(bearing) + random.gauss(0, 3))

    def drive(self, left, right):
        with self.lock:
            self._step()
            self.left, self.right = max(-1.0, min(1.0, left)), max(-1.0, min(1.0, right))

    def stop(self):
        self.drive(0, 0)

    def obstacle_cm(self):
        return 250

    def battery(self):
        return round(self._battery)

    def docked(self):
        with self.lock:
            self._step()
            return math.hypot(self.x, self.y) < 0.12

    def cup_grams(self):
        self._sim_patient()
        return round(self.grams + random.gauss(0, 0.02), 2)

    def cup_lock(self, locked):
        time.sleep(0.3)
        self.locked = locked

    def lcd(self, lines, tone="info"):
        self.screen = {"lines": list(lines)[:4], "tone": tone}

    def say(self, text):
        self.spoken = text

    def swallow_check(self, seconds):
        time.sleep(min(seconds, 2.5))
        return "seen" if random.random() < 0.9 else "not_seen"

    # ----- simulator-only hooks -----
    def add_pills(self, grams):
        """The simulated dock drops pills into the cup."""
        self.grams += grams

    def _sim_patient(self):
        """Auto patient: takes the pills 3 s after the cup unlocks, says "CareBot, I took my pills" at 6 s."""
        with self._patient_lock:
            self._sim_patient_step()

    def _sim_patient_step(self):
        if not self.auto_patient or self.locked or self._patient_dist() > 1.0:
            self._arrived_at = None
            return
        self._arrived_at = self._arrived_at or time.monotonic()
        waited = time.monotonic() - self._arrived_at
        if waited > 3 and self.grams > self.CUP_TARE_G + 0.05:
            self.grams = self.CUP_TARE_G
        if waited > 6 and self._said_at != self._arrived_at:
            self._said_at = self._arrived_at   # say it only once per visit
            self._speak("CareBot, I took my pills")

    def _speak(self, text):
        """The simulated patient talks: the sentence goes to the voice assistant
        as if the microphone had heard it."""
        if self.on_speech:
            threading.Thread(target=self.on_speech, args=(text,), daemon=True).start()

    def patient(self, action):
        """Manual patient actions from the simulator panel."""
        if action == "take":
            if self.locked:
                raise HardwareError("The cup is locked. The robot unlocks it when it reaches the patient.")
            self.grams = self.CUP_TARE_G
        elif action == "say_taken":
            self._speak("CareBot, I took my pills")
        elif action == "auto_on":
            self.auto_patient = True
        elif action == "auto_off":
            self.auto_patient = False
        else:
            raise ValueError("Unknown patient action.")

    def sim_state(self):
        return {"auto_patient": self.auto_patient,
                "patient_m": round(self._patient_dist(), 2),
                "cup_g": round(self.grams, 2), "cup_locked": self.locked}
