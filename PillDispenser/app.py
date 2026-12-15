# CareBot Pill Station (MicroPython, ESP32 DevKit V1, 30 pin) - program with the
# caregiver web console (medications, dose times, history, sign in).
#
# Parts: ESP32 + 1.8" TFT + 3 x (28BYJ-48 on ULN2003) + SG90 servo + IR break-beam
#        + START/STOP lever switch + 5V supply.
#
# Each of the 3 wheels holds ONE medication (7 slots = 7 doses). The caregiver
# sets the medications on the web page: name, strength, which wheel, pills per
# dose, morning and/or evening. At a dose, the wheels of the medications due turn
# one slot each, the break-beam counts the pills, then the servo opens the gate.
#
# Control:
#   START/STOP switch (D15) = auto mode on / off (a click while turning = stop)
#   BOOT button             = one dose now
#   Web page                = everything
#
# main.py on the board only says "import app", so this file can be uploaded
# pre-compiled as app.mpy (uses much less memory on the ESP32).
from machine import Pin, PWM
import network
import socket
import time
import json
import lcd                # first: the screen needs 40 KB of memory before WiFi starts
import config

# ---------------- settings ----------------
SLOTS = getattr(config, "SLOTS", 7)          # stops per full turn; 1 = one full 360 degree turn per dose
CAPACITY = getattr(config, "CAPACITY", SLOTS if SLOTS > 1 else 30)   # doses a wheel holds when full
MAX_TRIES = getattr(config, "MAX_TRIES", 3)   # 360 mode: turns in a row with no pill before FAIL
_spr = getattr(config, "STEPS_PER_REV", 4096)
STEPS_PER_REV = tuple(_spr) if isinstance(_spr, (tuple, list)) else (_spr,) * 3   # one per wheel
STEP_DELAY_US = getattr(config, "STEP_DELAY_US", 1200)   # bigger = slower but stronger
GATE_CLOSED = 0
GATE_OPEN = 90
GATE_OPEN_MS = 800
SETTLE_MS = 300
BEAM_GAP_MS = getattr(config, "BEAM_GAP_MS", 150)   # ignore new breaks this soon after the last one (ms)
TRAVEL_MS = getattr(config, "TRAVEL_MS", 700)
STOP_ON_MISSING = getattr(config, "STOP_ON_MISSING", False)
PASSWORD = getattr(config, "WEB_PASSWORD", "")
DOSE_WINDOW_MIN = 60      # a scheduled dose is given up to 60 min after its time, never later
HISTORY_MAX = 40
COLORS = ("#E4572E", "#F3A712", "#29A36A", "#2E86AB", "#8E6BBF", "#D35D90", "#7A8B99", "#F2F0E6")

# ---------------- hardware ----------------
MOTOR_PINS = ((19, 5, 17, 16), (32, 33, 25, 26), (27, 14, 12, 13))
NW = len(MOTOR_PINS)
SERVO_PIN = getattr(config, "SERVO", 4)       # None = no servo gate (pills fall straight out)
servo = PWM(Pin(SERVO_PIN), freq=50) if SERVO_PIN is not None else None
boot_btn = Pin(0, Pin.IN, Pin.PULL_UP)
BUZZER_PIN = getattr(config, "BUZZER", None)    # buzzer + leg to this pin, - leg to GND
SWITCH_PIN = getattr(config, "SWITCH", 15)
if SWITCH_PIN is None or SWITCH_PIN == BUZZER_PIN:
    switch = lambda: 1                      # no START/STOP switch fitted
else:
    switch = Pin(SWITCH_PIN, Pin.IN, Pin.PULL_UP)   # START/STOP switch: blue to D15, black to GND
buzzer = None
if BUZZER_PIN is not None:
    buzzer = PWM(Pin(BUZZER_PIN), freq=2700, duty=0)   # works for active AND passive buzzers


def beep(times=1, on_ms=120, off_ms=120):
    if buzzer is None:
        return
    for _ in range(times):
        buzzer.duty(512)
        time.sleep_ms(on_ms)
        buzzer.duty(0)
        time.sleep_ms(off_ms)
HALF_STEPS = ((1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0),
              (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1))


def pressed(btn):
    return btn() == 0


SWITCH_LATCH = getattr(config, "SWITCH_LATCH", False)   # True = push button that stays down (latching)


def wait_release(btn):
    if SWITCH_LATCH and btn is switch:
        return
    while pressed(btn):
        time.sleep_ms(10)
    time.sleep_ms(50)


class Wheel:
    def __init__(self, pins):
        self.coils = [Pin(n, Pin.OUT, value=0) for n in pins]
        self.position = 0
        self.slot = 0

    def off(self):
        for c in self.coils:
            c(0)

    def set_phase(self):
        for c, v in zip(self.coils, HALF_STEPS[self.position % 8]):
            c(v)

    def align(self):
        self.position = 0
        self.set_phase()
        time.sleep_ms(80)
        self.off()

    def turn_to(self, target):
        stopped = False
        ref = switch()
        while self.position != target:
            if not stopped and (switch() != ref if SWITCH_LATCH else pressed(switch)):
                stopped = True
                d = 1 if target > self.position else -1
                target = self.position
                while target % 8:
                    target += d
                continue
            self.position += 1 if target > self.position else -1
            self.set_phase()
            time.sleep_us(STEP_DELAY_US)
        self.off()
        return not stopped


def slot_target(n, i=0):
    return (n * STEPS_PER_REV[i] // SLOTS + 4) // 8 * 8


wheels = [Wheel(p) for p in MOTOR_PINS]

# ---------------- break-beam (D2, + 10k to 3V3) ----------------
BEAM_PIN = getattr(config, "BEAM", 2)
counts = [0] * NW
counting = -1
last_hit = None


def on_break(p):
    global last_hit
    if p() != 0:
        return
    now = time.ticks_ms()
    if last_hit is None or time.ticks_diff(now, last_hit) > BEAM_GAP_MS:
        if counting >= 0:
            counts[counting] += 1
    last_hit = now


beam = None
if BEAM_PIN is not None:
    beam = Pin(BEAM_PIN, Pin.IN, None if 34 <= BEAM_PIN <= 39 else Pin.PULL_UP)
    beam.irq(trigger=Pin.IRQ_FALLING, handler=on_break)

# second break-beam on the trail, just below the first one (D35 + 10k to 3V3)
BEAM2_PIN = getattr(config, "BEAM2", None)
counts2 = [0] * NW
last_hit2 = None


def on_break2(p):
    global last_hit2
    if p() != 0:
        return
    now = time.ticks_ms()
    if last_hit2 is None or time.ticks_diff(now, last_hit2) > BEAM_GAP_MS:
        if counting >= 0:
            counts2[counting] += 1
    last_hit2 = now


beam2 = None
if BEAM2_PIN is not None:
    beam2 = Pin(BEAM2_PIN, Pin.IN, None if 34 <= BEAM2_PIN <= 39 else Pin.PULL_UP)
    beam2.irq(trigger=Pin.IRQ_FALLING, handler=on_break2)


def got(i):
    """Pills seen from wheel i: the higher count of the two beams (a pill one beam missed still counts)."""
    return max(counts[i], counts2[i]) if beam2 is not None else counts[i]

# ---------------- saved data (data.json) ----------------
# meds: [{id, wheel (1..3), name, strength, pills, times ["AM","PM"], food, color, notes, left, refill_at}]
data = {
    "patient": "", "times": {"AM": "08:00", "PM": "20:00"}, "tz": -5,
    "mode": "schedule", "interval": 60, "next_id": 1, "meds": [],
    "given": {"AM": "", "PM": ""},     # date (YYYY-MM-DD) each dose time was last given
}
history = []


def load():
    global data, history
    try:
        with open("data.json") as f:
            d = json.load(f)
        for k in data:
            if k in d:
                data[k] = d[k]
    except Exception:
        pass
    try:
        with open("history.json") as f:
            history = json.load(f)
    except Exception:
        history = []


def save():
    try:
        with open("data.json", "w") as f:
            json.dump(data, f)
    except Exception as e:
        print("Could not save:", e)


def save_history():
    try:
        with open("history.json", "w") as f:
            json.dump(history[-HISTORY_MAX:], f)
    except Exception as e:
        print("Could not save history:", e)


def med_on_wheel(w):
    for m in data["meds"]:
        if m["wheel"] == w:
            return m
    return None


# ---------------- clock (from the internet, after WiFi) ----------------
clock_ok = False


def set_clock():
    global clock_ok
    try:
        import ntptime
        ntptime.settime()
        clock_ok = True
        print("Clock set:", now_text())
    except Exception as e:
        print("Clock not set:", e)


def set_clock_from(unix, tz):
    """Set the clock from a Unix time (seconds since 1970, UTC) sent by the web page."""
    global clock_ok
    from machine import RTC
    if time.gmtime(0)[0] == 2000:        # this MicroPython counts from 2000
        unix -= 946684800
    t = time.gmtime(unix)
    RTC().datetime((t[0], t[1], t[2], t[6], t[3], t[4], t[5], 0))
    if -12 <= tz <= 14:
        data["tz"] = tz
    clock_ok = True
    save()
    print("Clock set from the web page:", now_text())


def local():
    return time.localtime(time.time() + int(data["tz"] * 3600))


def today():
    t = local()
    return "%04d-%02d-%02d" % (t[0], t[1], t[2])


def now_text():
    t = local()
    return "%04d-%02d-%02d %02d:%02d" % (t[0], t[1], t[2], t[3], t[4])


def minutes(hhmm):
    h, m = hhmm.split(":")
    return int(h) * 60 + int(m)


def next_half():
    """Which dose time (AM/PM) comes next, by the clock. AM if the clock isn't set."""
    if not clock_ok:
        return "AM"
    t = local()
    now = t[3] * 60 + t[4]
    for h in ("AM", "PM"):
        if now < minutes(data["times"][h]) + DOSE_WINDOW_MIN and data["given"].get(h) != today():
            return h
    return "AM"


# ---------------- screen mirror ----------------
screen = ["", "", ""]
_lcd_message = lcd.message


def show(big, small="", colour=None):
    if colour is None:
        colour = lcd.GREEN
    tone = "ok" if colour == lcd.GREEN else ("warn" if colour == WARN_C else "")
    screen[0], screen[1], screen[2] = big, small, tone
    _lcd_message(big, small, colour)


WARN_C = lcd.rgb(255, 60, 60)
ORANGE_C = lcd.rgb(255, 120, 80)
lcd.message = show

# ---------------- state ----------------
running = False
busy = False
next_due = 0
ip = "no WiFi"
check_ok = True
check_text = "No dose yet"
alert = ""
last_counts = [None] * NW
tries = [0] * NW


def gate(deg):
    if servo is None:
        return
    servo.duty_ns(500_000 + deg * 1_900_000 // 180)


def label(i):
    """Medicine name for wheel i (0..2), or "Wheel N" if no medicine is set."""
    m = med_on_wheel(i + 1)
    return m["name"] if m else "Wheel %d" % (i + 1)


def next_slot(i):
    w = wheels[i]
    nxt = w.slot + 1
    show(label(i)[:19], "Dispensing...")
    if not w.turn_to(slot_target(nxt, i)):
        return False
    w.slot = nxt
    if w.slot == SLOTS:
        w.slot = 0
        w.position = 0
    return True


def wheels_for(half):
    """Wheel indexes (0..2) to turn for a dose. half = "AM", "PM" or None (all)."""
    if not data["meds"]:
        return list(range(NW))          # no medications set yet: test with all wheels
    out = []
    for m in data["meds"]:
        if half is None or half in m["times"]:
            out.append(m["wheel"] - 1)
    out.sort()
    return out


def dispense(half, via):
    """Give one dose. Returns False if stopped mid-turn."""
    global busy, check_ok, check_text, alert, counting
    which = wheels_for(half)
    if not which:
        show("No medicine", "for this dose", ORANGE_C)
        return True
    busy = True
    try:
        beep(2)                              # dose starting
        blocked = (beam is not None and beam() == 0) or (beam2 is not None and beam2() == 0)
        for i in range(NW):
            counts[i] = 0
            counts2[i] = 0
            last_counts[i] = None
        for i in which:
            counting = i
            m = med_on_wheel(i + 1)
            want = m["pills"] if m else 1
            misses = 0
            tries[i] = 0
            while True:
                before = got(i)
                ok = next_slot(i)
                tries[i] += 1
                if ok and beam is not None:
                    time.sleep_ms(TRAVEL_MS)
                if not ok or SLOTS > 1:
                    break
                if beam is None:
                    if tries[i] >= want:
                        break
                    continue
                if got(i) >= want:
                    break
                misses = 0 if got(i) > before else misses + 1
                if misses >= MAX_TRIES:
                    break
                show(label(i)[:19], "Dispensing, try %d/%d" % (misses + 1, MAX_TRIES), ORANGE_C)
            counting = -1
            if not ok:
                add_history(half, via, which, "stopped", "Stopped mid-turn")
                return False
            if STOP_ON_MISSING and beam is not None and SLOTS == 1 and got(i) != want:
                break                        # wrong count: don't turn the other wheels
        time.sleep_ms(SETTLE_MS)
        problems = []
        notes = []
        if beam is None:
            check_text = "Not checked (no beam)"
        elif blocked:
            problems.append("Beam blocked")
        else:
            for i in which:
                m = med_on_wheel(i + 1)
                want = m["pills"] if m else 1
                n = got(i)
                last_counts[i] = n
                if n < want and SLOTS == 1:
                    problems.append("FAIL %s: %d of %d pill" % (label(i), n, want))
                elif n != want:
                    problems.append("%s: %d of %d" % (label(i), n, want))
                if beam2 is not None and counts[i] != counts2[i]:
                    notes.append("%s beams %d/%d" % (label(i), counts[i], counts2[i]))
        check_ok = not problems
        if beam is not None:
            check_text = ", ".join(problems) if problems else "All pills counted"
            if notes:
                check_text += " (" + ", ".join(notes) + ")"
        alert = "" if check_ok else (problems[0] if len(problems) == 1 else "%d wheels wrong" % len(problems))
        if not check_ok:
            alarm_start()
        if servo is not None:
            show("Dose", "Opening gate")
            gate(GATE_OPEN)
            time.sleep_ms(GATE_OPEN_MS)
            gate(GATE_CLOSED)
            time.sleep_ms(400)
        for i in which:
            m = med_on_wheel(i + 1)
            if m and (beam is None or got(i) > 0 or SLOTS > 1):
                m["left"] = max(0, m["left"] - 1)
        if half and clock_ok:
            data["given"][half] = today()
        save()
        add_history(half, via, which, "given" if check_ok else ("fail" if check_text.startswith("FAIL") else "check"), check_text)
        print("Dose given.", check_text)
        return True
    finally:
        busy = False


alarm_next = None
alarm_left = 0


def alarm_start():
    """Long beeps now, then again every 30 s until someone presses OK on the web page (max 10 times)."""
    global alarm_next, alarm_left
    beep(3, 500, 250)
    alarm_left = 10
    alarm_next = time.ticks_add(time.ticks_ms(), 30000)


def alarm_tick():
    global alarm_next, alarm_left
    if alarm_next is None or busy:
        return
    if not alert or alarm_left <= 0:
        alarm_next = None
        return
    if time.ticks_diff(alarm_next, time.ticks_ms()) <= 0:
        beep(3, 500, 250)
        alarm_left -= 1
        alarm_next = time.ticks_add(time.ticks_ms(), 30000)


def add_history(half, via, which, status, note):
    names = []
    for i in which:
        m = med_on_wheel(i + 1)
        names.append(("%dx %s" % (m["pills"], m["name"])) if m else "Wheel %d" % (i + 1))
    history.append({"at": now_text() if clock_ok else "", "half": half or "", "via": via,
                    "status": status, "meds": names, "note": note})
    del history[:-HISTORY_MAX]
    save_history()


def show_idle(note=None):
    if alert:
        show("FAIL" if alert.startswith("FAIL") else "CHECK PILLS", alert, WARN_C)
    elif running:
        show("Running", note or status_line())
    else:
        show("Stopped", note or ip, ORANGE_C)


def status_line():
    if data["mode"] == "interval":
        left = max(0, time.ticks_diff(next_due, time.ticks_ms()) // 1000 + 1)
        return "Next dose in %ds" % left
    if not clock_ok:
        return "Clock not set"
    h = next_half()
    return "Next %s %s" % ("morning" if h == "AM" else "evening", data["times"][h])


def start_auto():
    global running, next_due
    running = True
    next_due = time.ticks_ms()
    show_idle()


def stop_auto(note=None):
    global running
    running = False
    show_idle(note)


def dose_now(via):
    if not robot_ready():
        show_idle("Robot not home")
        return
    half = None if data["mode"] == "interval" else next_half()
    if not dispense(half, via):
        stop_auto("Stopped mid-turn")
        wait_release(switch)
    elif alert and STOP_ON_MISSING:
        if running:
            stop_auto("CHECK PILLS")        # wrong count: no robot, auto mode off
    else:
        send_robot()
        show_idle("Dose given")


def scheduled_due():
    """In schedule mode: the dose time (AM/PM) that is due now, or None."""
    if not clock_ok:
        return None
    t = local()
    now = t[3] * 60 + t[4]
    for h in ("AM", "PM"):
        start = minutes(data["times"][h])
        if start <= now < start + DOSE_WINDOW_MIN and data["given"].get(h) != today():
            if wheels_for(h):
                return h
    return None


# ---------------- delivery robot ----------------
ROBOT = getattr(config, "ROBOT", False)
PATIENT = getattr(config, "PATIENT", 1)
ROBOT_STATES = ("docked", "undocked", "delivering", "at_patient", "returning", "lost")
robot_state = "offline"
robot_seen = None
robot_job = 0
robot_note = ""


def robot_now():
    if robot_seen is None:
        return "offline"
    if robot_state in ("docked", "undocked") and time.ticks_diff(time.ticks_ms(), robot_seen) > 5000:
        return "offline"
    return robot_state


def robot_ready():
    return not ROBOT or (robot_now() == "docked" and not robot_job)


def send_robot():
    global robot_job
    if ROBOT:
        robot_job = PATIENT


def robot_text():
    st = robot_now()
    if st == "docked":
        return "Robot ready" if not robot_job else "Robot loading"
    return {"offline": "Robot offline", "undocked": "Robot not in dock", "delivering": "Robot to patient",
            "at_patient": "Robot at patient", "returning": "Robot coming back",
            "lost": "ROBOT NEEDS HELP"}.get(st, st)


def robot_message(q):
    global robot_state, robot_seen, robot_job, robot_note
    st = q.get("state", "")
    if st not in ROBOT_STATES:
        return {"ok": False}
    robot_seen = time.ticks_ms()
    robot_state = st
    if st == "docked":
        if robot_note.startswith("Help"):
            robot_note = ""
        return {"ok": True, "go": robot_job}
    if st == "undocked":
        return {"ok": True, "go": 0}
    robot_job = 0
    if st == "returning":
        robot_note = "Taken" if q.get("taken") == "1" else "NOT taken"
    elif st == "lost":
        robot_note = "Help: " + q.get("why", "?")
    return {"ok": True, "go": 0}


# ---------------- WiFi ----------------
def connect_wifi():
    global ip
    show("CareBot", "WiFi...")
    sta = network.WLAN(network.STA_IF)
    sta.active(True)
    try:
        network.hostname("carebot")
    except Exception:
        pass
    if config.WIFI_SSID and config.WIFI_SSID != "YourWiFiName":
        sta.connect(config.WIFI_SSID, config.WIFI_PASSWORD)
        for _ in range(30):
            if sta.isconnected():
                ip = sta.ifconfig()[0]
                print("WiFi OK. Open http://%s" % ip)
                show("WiFi OK", ip)
                set_clock()
                time.sleep(2)
                return
            time.sleep_ms(500)
        print("Could not join", config.WIFI_SSID)
    sta.active(False)
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=config.AP_SSID, password=config.AP_PASSWORD, authmode=network.AUTH_WPA_WPA2_PSK)
    ip = ap.ifconfig()[0]
    print("Own WiFi '%s'. Open http://%s" % (config.AP_SSID, ip))
    show("Join " + config.AP_SSID, ip)
    time.sleep(2)


# ---------------- web: helpers ----------------
sessions = []     # sign-in tokens of the phones/PCs that are signed in (max 5)


def new_token():
    import os
    return "".join("%02x" % b for b in os.urandom(12))


def unquote(s):
    s = s.replace("+", " ")
    out = bytearray()
    i = 0
    b = s.encode()
    while i < len(b):
        if b[i] == 37 and i + 2 < len(b):
            try:
                out.append(int(b[i + 1:i + 3], 16))
                i += 3
                continue
            except ValueError:
                pass
        out.append(b[i])
        i += 1
    return out.decode()


def parse_qs(q):
    d = {}
    for part in q.split("&"):
        if part:
            k, _, v = part.partition("=")
            d[unquote(k)] = unquote(v)
    return d


def send(cl, code, ctype, body=b"", extra=""):
    if isinstance(body, str):
        body = body.encode()
    cl.sendall(("HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %d\r\nCache-Control: no-store\r\n%sConnection: close\r\n\r\n"
                % (code, ctype, len(body), extra)).encode())
    if body:
        cl.sendall(body)


def send_json(cl, obj, code="200 OK"):
    send(cl, code, "application/json", json.dumps(obj))


def send_err(cl, msg, code="400 Bad Request"):
    send_json(cl, {"error": msg}, code)


def send_file(cl, name):
    try:
        f = open(name, "rb")
    except OSError:
        send(cl, "404 Not Found", "text/plain", name + " is missing on the board")
        return
    cl.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n")
    with f:
        while True:
            chunk = f.read(1024)
            if not chunk:
                break
            cl.sendall(chunk)


def redirect(cl, where, extra=""):
    send(cl, "303 See Other", "text/plain", "", "Location: %s\r\n%s" % (where, extra))


# ---------------- web: state ----------------
def state():
    low = []
    meds = []
    for m in data["meds"]:
        if m["left"] <= m["refill_at"]:
            low.append(m["id"])
        meds.append(m)
    alerts = []
    if alert:
        alerts.append({"id": "check", "kind": "check", "text": "Check pills: " + check_text})
    for m in data["meds"]:
        if m["left"] == 0:
            alerts.append({"id": "", "kind": "supply", "text": "Wheel %d (%s) is empty. Refill it." % (m["wheel"], m["name"])})
        elif m["left"] <= m["refill_at"]:
            alerts.append({"id": "", "kind": "supply", "text": "Wheel %d (%s): %d dose%s left. Refill soon."
                           % (m["wheel"], m["name"], m["left"], "" if m["left"] == 1 else "s")})
    if data["mode"] == "schedule" and not clock_ok:
        alerts.append({"id": "", "kind": "clock", "text": "The station's clock isn't set (no internet), so dose times can't run. Use test mode in Settings, or connect it to home WiFi."})
    if ROBOT and robot_now() == "lost":
        alerts.append({"id": "", "kind": "robot", "text": "The robot needs help: " + robot_note})
    left = 0
    if running and data["mode"] == "interval":
        left = max(0, time.ticks_diff(next_due, time.ticks_ms()) // 1000 + 1)
    return {
        "running": running, "busy": busy, "slots": SLOTS, "capacity": CAPACITY, "screen": screen,
        "status": status_line(), "next_s": left, "clock": now_text() if clock_ok else "",
        "clock_ok": clock_ok, "today": today() if clock_ok else "",
        "wheels": [{"slot": wheels[i].slot, "count": last_counts[i]} for i in range(NW)],
        "meds": meds, "low": low, "alerts": alerts, "check_ok": check_ok, "check": check_text,
        "settings": {"patient": data["patient"], "times": data["times"], "tz": data["tz"],
                     "mode": data["mode"], "interval": data["interval"]},
        "given": data["given"], "next_half": next_half(), "history": history[-HISTORY_MAX:],
        "robot": robot_text() if ROBOT else "", "robot_note": robot_note, "colors": COLORS,
        "password": bool(PASSWORD),
    }


# ---------------- web: medications ----------------
def clean_med(b, old):
    """Check a medication sent by the web page. Returns (med, error)."""
    try:
        name = str(b.get("name", "")).strip()[:24]
        if not name:
            return None, "Give the medication a name."
        wheel = int(b.get("wheel", 0))
        if not 1 <= wheel <= NW:
            return None, "Pick wheel 1, 2 or 3."
        other = med_on_wheel(wheel)
        if other and (old is None or other["id"] != old["id"]):
            return None, "Wheel %d already holds %s." % (wheel, other["name"])
        pills = int(b.get("pills", 1))
        if not 1 <= pills <= 4:
            return None, "Pills per dose must be 1 to 4."
        times = [t for t in ("AM", "PM") if t in b.get("times", [])]
        if not times:
            return None, "Tick morning, evening or both."
        color = b.get("color", COLORS[0])
        if color not in COLORS:
            color = COLORS[0]
        left = int(b.get("left", CAPACITY))
        refill_at = int(b.get("refill_at", 2))
        return {"id": old["id"] if old else data["next_id"], "wheel": wheel, "name": name,
                "strength": str(b.get("strength", "")).strip()[:16], "pills": pills, "times": times,
                "food": bool(b.get("food")), "color": color, "notes": str(b.get("notes", "")).strip()[:60],
                "left": max(0, min(CAPACITY, left)), "refill_at": max(0, min(CAPACITY, refill_at))}, None
    except (ValueError, TypeError):
        return None, "Some numbers are not valid."


def find_med(mid):
    for m in data["meds"]:
        if m["id"] == mid:
            return m
    return None


def api_meds(cl, method, parts, body):
    if method == "POST" and len(parts) == 2:
        if len(data["meds"]) >= NW:
            return send_err(cl, "All 3 wheels are in use. Delete a medication first.")
        m, err = clean_med(body, None)
        if err:
            return send_err(cl, err)
        data["next_id"] += 1
        data["meds"].append(m)
        save()
        return send_json(cl, {"ok": True})
    if len(parts) >= 3:
        try:
            mid = int(parts[2])
        except ValueError:
            return send_err(cl, "Bad id", "404 Not Found")
        old = find_med(mid)
        if not old:
            return send_err(cl, "That medication is gone.", "404 Not Found")
        if len(parts) == 4 and parts[3] == "refill" and method == "POST":
            old["left"] = CAPACITY
            save()
            return send_json(cl, {"ok": True})
        if method == "PUT":
            m, err = clean_med(body, old)
            if err:
                return send_err(cl, err)
            data["meds"][data["meds"].index(old)] = m
            save()
            return send_json(cl, {"ok": True})
        if method == "DELETE":
            data["meds"].remove(old)
            save()
            return send_json(cl, {"ok": True})
    send_err(cl, "Not found", "404 Not Found")


def api_settings(cl, b):
    global next_due
    try:
        times = b.get("times", {})
        for h in ("AM", "PM"):
            t = str(times.get(h, data["times"][h]))
            if len(t) != 5 or t[2] != ":" or not 0 <= minutes(t) < 1440:
                return send_err(cl, "Dose times must look like 08:00.")
        if minutes(times["AM"]) >= minutes(times["PM"]):
            return send_err(cl, "The morning dose must be before the evening dose.")
        tz = float(b.get("tz", data["tz"]))
        if not -12 <= tz <= 14:
            return send_err(cl, "Time zone must be between -12 and +14.")
        mode = b.get("mode", data["mode"])
        if mode not in ("schedule", "interval"):
            return send_err(cl, "Bad mode.")
        interval = int(b.get("interval", data["interval"]))
        if interval < 5:
            return send_err(cl, "Test mode needs 5 seconds or more.")
    except (ValueError, TypeError, KeyError):
        return send_err(cl, "Some values are not valid.")
    data["patient"] = str(b.get("patient", "")).strip()[:24]
    data["times"] = {"AM": times["AM"], "PM": times["PM"]}
    data["tz"] = tz
    data["mode"] = mode
    data["interval"] = interval
    if running and mode == "interval":
        next_due = time.ticks_add(time.ticks_ms(), interval * 1000)
    save()
    send_json(cl, {"ok": True})


# ---------------- web: requests ----------------
def read_request(cl):
    cl.settimeout(3)
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = cl.recv(512)
        if not chunk:
            break
        buf += chunk
        if len(buf) > 4096:
            break
    head, _, body = buf.partition(b"\r\n\r\n")
    lines = head.decode().split("\r\n")
    try:
        method, path, _ = lines[0].split(" ", 2)
    except ValueError:
        return None
    headers = {}
    for ln in lines[1:]:
        k, _, v = ln.partition(":")
        headers[k.strip().lower()] = v.strip()
    n = int(headers.get("content-length", "0") or 0)
    n = min(n, 4096)
    while len(body) < n:
        chunk = cl.recv(512)
        if not chunk:
            break
        body += chunk
    return method, path, headers, body[:n]


def logged_in(headers):
    if not PASSWORD:
        return True
    for part in headers.get("cookie", "").split(";"):
        k, _, v = part.strip().partition("=")
        if k == "cb" and v in sessions:
            return True
    return False


def handle(cl):
    global alert, check_ok, next_due, alarm_next
    req = read_request(cl)
    if not req:
        return None
    method, path, headers, raw = req
    route, _, query = path.partition("?")
    if route != "/api/robot" and route != "/api/state":
        print("Web:", method, route)

    # the robot talks without a password (it only reports its state)
    if route == "/api/robot":
        return send_json(cl, robot_message(parse_qs(query)))

    if route == "/login":
        if method == "POST":
            form = parse_qs(raw.decode())
            if PASSWORD and form.get("password") == PASSWORD:
                tok = new_token()
                sessions.append(tok)
                del sessions[:-5]
                return redirect(cl, "/", "Set-Cookie: cb=%s; Path=/; HttpOnly\r\n" % tok)
            return redirect(cl, "/login?bad=1")
        return send_file(cl, "login.html")
    if route == "/logout":
        for part in headers.get("cookie", "").split(";"):
            k, _, v = part.strip().partition("=")
            if k == "cb" and v in sessions:
                sessions.remove(v)
        return redirect(cl, "/login", "Set-Cookie: cb=; Path=/; Max-Age=0\r\n")

    if not logged_in(headers):
        if route.startswith("/api/"):
            return send_err(cl, "Please sign in.", "401 Unauthorized")
        return redirect(cl, "/login")

    if route == "/":
        return send_file(cl, "index.html")
    if route == "/api/state":
        return send_json(cl, state())

    body = {}
    if raw:
        try:
            body = json.loads(raw.decode())
        except ValueError:
            return send_err(cl, "Bad data.")
    parts = route.strip("/").split("/")      # e.g. ["api", "meds", "3"]

    if method == "GET":
        return send_err(cl, "Not found", "404 Not Found")
    if parts[:2] == ["api", "meds"]:
        return api_meds(cl, method, parts, body)
    if route == "/api/settings":
        return api_settings(cl, body)
    if route == "/api/clock":
        # the web page sends the phone's clock when the station has no internet time
        try:
            set_clock_from(int(body["epoch"]), float(body.get("tz", data["tz"])))
        except Exception:
            return send_err(cl, "Bad clock.")
        return send_json(cl, {"ok": True})
    if route == "/api/ack":
        alarm_next = None
        alert = ""
        check_ok = True
        send_json(cl, {"ok": True})
        return "idle"
    if route == "/api/dispense":
        if busy:
            return send_err(cl, "Busy, try again in a moment.")
        if not robot_ready():
            return send_err(cl, "The robot is not in the dock.")
        send_json(cl, {"ok": True})
        return "dose"
    if route == "/api/turn":
        try:
            i = int(body.get("wheel", 0)) - 1
            assert 0 <= i < NW
        except Exception:
            return send_err(cl, "Bad wheel number.")
        if busy or running:
            return send_err(cl, "Stop auto mode first.")
        send_json(cl, {"ok": True})
        return i
    if route == "/api/start":
        if not running:
            start_auto()
        return send_json(cl, {"ok": True})
    if route == "/api/stop":
        if running:
            stop_auto()
        return send_json(cl, {"ok": True})
    send_err(cl, "Not found", "404 Not Found")


def check_web(server):
    try:
        cl, addr = server.accept()
    except OSError:
        return None
    job = None
    try:
        job = handle(cl)
    except Exception as e:
        print("Web error:", e)
    finally:
        cl.close()
    return job


def turn_one(i):
    global busy, counting
    busy = True
    counts[i] = 0
    counts2[i] = 0
    counting = i
    ok = next_slot(i)
    if ok and beam is not None:
        time.sleep_ms(TRAVEL_MS)
    counting = -1
    last_counts[i] = got(i)
    busy = False
    show_idle("%s dispensed" % label(i) if ok else "Stopped mid-turn")
    wait_release(switch)


# ---------------- start ----------------
def main():
    global next_due
    lcd.init()
    gate(GATE_CLOSED)
    for w in wheels:
        w.align()
    load()
    connect_wifi()
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("0.0.0.0", 80))
    server.listen(3)
    server.setblocking(False)
    show_idle()
    beep(1, 60)
    print("Pill Station ready. Switch = start/stop, BOOT = one dose. http://%s" % ip)
    last = None
    sw_was = False
    if getattr(config, "AUTO_START", False):
        start_auto()
        next_due = time.ticks_add(time.ticks_ms(), data["interval"] * 1000)   # test mode: no dose right at power-on
        print("Auto mode started (AUTO_START = True)")
    while True:
        job = check_web(server)
        if job == "dose":
            dose_now("web")
            last = None
        elif job == "idle":
            show_idle()
            last = None
        elif isinstance(job, int):
            turn_one(job)
            last = None

        if SWITCH_LATCH:
            sw = pressed(switch)
            if sw != sw_was:
                time.sleep_ms(30)
                if pressed(switch) == sw:
                    sw_was = sw
                    if sw and not running:
                        start_auto()
                    elif not sw and running:
                        stop_auto()
                    last = None
        elif pressed(switch):
            if running:
                stop_auto()
            else:
                start_auto()
            wait_release(switch)
            last = None

        if pressed(boot_btn):
            wait_release(boot_btn)
            dose_now("button")
            last = None

        if running and not busy:
            half = "x"
            if data["mode"] == "interval":
                if time.ticks_diff(next_due, time.ticks_ms()) <= 0:
                    half = None
            else:
                half = scheduled_due()
                if half is None:
                    half = "x"
            if half != "x":
                if not robot_ready():
                    if last != "wait":
                        show("Dose due", robot_text(), lcd.rgb(255, 180, 0))
                        last = "wait"
                elif dispense(half, "auto"):
                    next_due = time.ticks_add(time.ticks_ms(), data["interval"] * 1000)
                    if alert and STOP_ON_MISSING:
                        stop_auto("CHECK PILLS")    # wrong count: no robot, auto mode off
                    else:
                        send_robot()
                    last = None
                else:
                    stop_auto("Stopped mid-turn")
                    wait_release(switch)
                    last = None
            else:
                line = (alert, status_line())
                if line != last:
                    show_idle()
                    last = line
        alarm_tick()
        time.sleep_ms(20)


main()
