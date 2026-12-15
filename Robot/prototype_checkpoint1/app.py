"""CareBot caregiver web app.

Runs on the robot's Raspberry Pi. Open http://<pi-address>:5000 on any phone
or laptop on the same Wi-Fi.

    python app.py                       simulator: no hardware needed
    CAREBOT_MODE=pi python app.py       real robot + dock

Environment variables:
    CAREBOT_MODE         sim (default) or pi
    CAREBOT_DOCK_URL     dock ESP32 address, pi mode (default http://carebot-dock.local)
    CAREBOT_DOCK_KEY     shared key, must match DOCK_KEY in the dock firmware
    CAREBOT_UWB_PORT     UWB module serial port, pi mode (default /dev/ttyUSB0)
    CAREBOT_PASSWORD     caregiver password; if set, the app asks for it
    CAREBOT_SECRET       session secret (otherwise one is made and saved in data/)
    CAREBOT_VOICE_MODEL  unzipped Vosk model folder; turns on the microphone
    CAREBOT_MIC          optional microphone device number or name
    CAREBOT_DATA         data file (default data/carebot.json)
    CAREBOT_PORT         web port (default 5000)
"""
import atexit
import csv
import functools
import hmac
import io
import os
import secrets

from flask import (Flask, Response, jsonify, redirect, render_template, request, session,
                   url_for)

from dock import DockError, HttpDock, SimDock
from drivers import HardwareError, SimRobot
from robot import STAGES, RobotBusy, RobotController, Scheduler
from store import HALF_NAME, PILL_COLORS, DoseError, Store

MODE = os.environ.get("CAREBOT_MODE", "sim")
DATA_PATH = os.environ.get("CAREBOT_DATA", os.path.join("data", "carebot.json"))
PASSWORD = os.environ.get("CAREBOT_PASSWORD", "")


def secret_key():
    if os.environ.get("CAREBOT_SECRET"):
        return os.environ["CAREBOT_SECRET"]
    path = os.path.join(os.path.dirname(os.path.abspath(DATA_PATH)), "secret.key")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if not os.path.exists(path):
        with open(path, "w") as f:
            f.write(secrets.token_hex(32))
    with open(path) as f:
        return f.read().strip()


# ---------- hardware ----------
if MODE == "pi":
    from pi_drivers import PiRobot
    drivers = PiRobot(uwb_port=os.environ.get("CAREBOT_UWB_PORT", "/dev/ttyUSB0"))
    dock = HttpDock(os.environ.get("CAREBOT_DOCK_URL", "http://carebot-dock.local"),
                    key=os.environ.get("CAREBOT_DOCK_KEY", ""))
    atexit.register(drivers.close)
else:
    drivers = SimRobot()
    dock = SimDock(drivers)

# Remember what each screen shows so the app can mirror it.
screens = {"robot": {"lines": ["CareBot", "Docked"], "tone": "info"},
           "dock": {"lines": ["CareBot dock", "Ready"]}}
_robot_lcd, _dock_show = drivers.lcd, dock.show


def robot_lcd(lines, tone="info"):
    screens["robot"] = {"lines": list(lines)[:4], "tone": tone}
    _robot_lcd(lines, tone)


def dock_show(lines):
    screens["dock"] = {"lines": list(lines)[:4]}
    _dock_show(lines)


drivers.lcd, dock.show = robot_lcd, dock_show

store = Store(DATA_PATH)
robot = RobotController(drivers, dock, store)
scheduler = Scheduler(robot, store, dock)

from voice import VoiceAssistant  # noqa: E402  (needs robot to exist)
voice = VoiceAssistant(robot, store, say=drivers.say)
if MODE == "sim":
    drivers.on_speech = voice.handle   # the simulated patient confirms by voice

app = Flask(__name__)
app.secret_key = secret_key()


# ---------- login ----------
def login_required(view):
    @functools.wraps(view)
    def wrapped(*a, **kw):
        if PASSWORD and not session.get("ok"):
            if request.path.startswith("/api/"):
                return jsonify(error="Sign in again."), 401
            return redirect(url_for("login"))
        return view(*a, **kw)
    return wrapped


@app.route("/login", methods=["GET", "POST"])
def login():
    if not PASSWORD:
        return redirect(url_for("index"))
    error = None
    if request.method == "POST":
        if hmac.compare_digest(request.form.get("password", ""), PASSWORD):
            session["ok"] = True
            session.permanent = True
            return redirect(url_for("index"))
        error = "That password isn't right."
    return render_template("login.html", error=error)


@app.post("/logout")
def logout():
    session.clear()
    return redirect(url_for("login"))


# ---------- errors ----------
@app.errorhandler(ValueError)
def bad_input(e):
    return jsonify(error=str(e)), 400


@app.errorhandler(KeyError)
def not_found(e):
    return jsonify(error="Not found."), 404


@app.errorhandler(DoseError)
@app.errorhandler(RobotBusy)
def conflict(e):
    return jsonify(error=str(e)), 409


@app.errorhandler(HardwareError)
@app.errorhandler(DockError)
def hardware(e):
    return jsonify(error=str(e)), 503


def body():
    return request.get_json(silent=True) or {}


# ---------- pages ----------
@app.get("/")
@login_required
def index():
    return render_template("index.html", colors=PILL_COLORS, stages=STAGES,
                           password=bool(PASSWORD), mode=MODE)


@app.get("/api/state")
@login_required
def state():
    with store.lock:
        d = store.data
        return jsonify(
            settings=d["settings"],
            meds=d["meds"],
            low_supply=[m["id"] for m in store.low_supply()],
            doses=store.doses_today(),
            carousel=store.carousel(),
            cup=d["cup"],
            alerts=store.open_alerts(),
            log=list(reversed(d["log"][-150:])),
            robot=robot.snapshot(),
            dock=dock.last_status(),
            screens=screens,
            voice=voice.snapshot(),
            mode=MODE,
            sim=drivers.sim_state() if MODE == "sim" else None,
        )


# ---------- medications ----------
@app.post("/api/meds")
@login_required
def add_med():
    return jsonify(store.add_med(body())), 201


@app.put("/api/meds/<med_id>")
@login_required
def update_med(med_id):
    return jsonify(store.update_med(med_id, body()))


@app.delete("/api/meds/<med_id>")
@login_required
def delete_med(med_id):
    store.delete_med(med_id)
    return jsonify(ok=True)


@app.post("/api/meds/<med_id>/supply")
@login_required
def add_supply(med_id):
    return jsonify(store.add_supply(med_id, int(body().get("count", 0))))


# ---------- carousel and dock ----------
@app.post("/api/carousel/fill")
@login_required
def fill():
    filled = store.load_slots(body().get("slots"))
    return jsonify(filled=filled)


@app.post("/api/carousel/<int:slot>/empty")
@login_required
def empty(slot):
    store.empty_slot(slot)
    return jsonify(ok=True)


@app.post("/api/dock/home")
@login_required
def dock_home():
    if robot.busy():
        raise RobotBusy("Wait until the robot is finished.")
    dock.home()
    return jsonify(ok=True)


@app.post("/api/cup/emptied")
@login_required
def cup_emptied():
    if robot.busy():
        raise RobotBusy("Wait until the robot is back on the dock.")
    store.set_cup(False)
    for a in store.open_alerts():
        if a["kind"] in ("cup", "stopped"):
            store.ack_alert(a["id"])
    return jsonify(ok=True)


# ---------- doses ----------
@app.post("/api/doses/<key>/deliver")
@login_required
def deliver(key):
    robot.deliver(key)
    return jsonify(ok=True)


@app.post("/api/doses/<key>/approve")
@login_required
def approve(key):
    store.approve_late(key)
    for a in store.open_alerts():
        if a["key"] == key and a["kind"] == "missed":
            store.ack_alert(a["id"])
    return jsonify(ok=True)


@app.post("/api/doses/<key>/given")
@login_required
def given_by_hand(key):
    dose = store.find_dose(key)
    if not dose:
        raise DoseError("That dose isn't on the schedule.")
    if dose["status"] == "upcoming":
        raise DoseError("That dose isn't open yet.")
    if robot.busy() and robot.snapshot().get("dose_key") == key:
        raise RobotBusy("The robot is delivering this dose right now.")
    entry = store.record(key, "given", "caregiver",
                         checks={"confirmed_by": "caregiver", "verified": False},
                         note=str(body().get("note", "")).strip() or "Given by the caregiver")
    if dose["slot_ready"]:
        store.empty_slot(dose["slot"])
    return jsonify(entry)


@app.post("/api/doses/<key>/skip")
@login_required
def skip(key):
    dose = store.find_dose(key)
    if not dose:
        raise DoseError("That dose isn't on the schedule.")
    return jsonify(store.record(key, "skipped", "caregiver",
                                note=str(body().get("note", "")).strip() or "Skipped by the caregiver"))


@app.get("/api/log.csv")
@login_required
def log_csv():
    out = io.StringIO()
    w = csv.writer(out)
    w.writerow(["date", "dose", "slot", "medications", "status", "recorded", "via", "verified",
                "beam_count", "expected_pills", "weight_g", "removed", "camera", "confirmed_by", "note"])
    for e in store.data["log"]:
        c = e.get("checks", {})
        w.writerow([e["date"], HALF_NAME.get(e["half"], e["half"]), e["slot"], "; ".join(e["meds"]),
                    e["status"], e["at"], e["via"], e["verified"], c.get("beam_count"),
                    c.get("expected_pills"), c.get("weight_g"), c.get("removed"),
                    c.get("camera"), c.get("confirmed_by"), e.get("note", "")])
    return Response(out.getvalue(), mimetype="text/csv",
                    headers={"Content-Disposition": "attachment; filename=carebot-dose-log.csv"})


# ---------- alerts ----------
@app.post("/api/alerts/<alert_id>/ack")
@login_required
def ack(alert_id):
    store.ack_alert(alert_id)
    return jsonify(ok=True)


# ---------- robot ----------
@app.post("/api/robot/summon")
@login_required
def summon():
    robot.summon()
    return jsonify(ok=True)


@app.post("/api/robot/dock")
@login_required
def return_to_dock():
    robot.return_to_dock()
    return jsonify(ok=True)


@app.post("/api/robot/stop")
@login_required
def stop():
    robot.stop()
    return jsonify(ok=True)


@app.post("/api/robot/confirm")
@login_required
def confirm():
    robot.confirm(bool(body().get("taken")), "caregiver")
    return jsonify(ok=True)


@app.post("/api/voice")
@login_required
def voice_text():
    text = str(body().get("text", "")).strip()
    if not text:
        raise ValueError("Type a command, for example: CareBot, what's my next dose.")
    reply = voice.handle(text)
    return jsonify(reply=reply or "Start with the wake word, for example: CareBot, come here.")


@app.put("/api/settings")
@login_required
def settings():
    return jsonify(store.update_settings(body()))


# ---------- simulator ----------
@app.post("/api/sim/patient")
@login_required
def sim_patient():
    if MODE != "sim":
        raise ValueError("Simulator only.")
    drivers.patient(body().get("action"))
    return jsonify(ok=True)


@app.post("/api/sim/jam")
@login_required
def sim_jam():
    if MODE != "sim":
        raise ValueError("Simulator only.")
    dock.jam_next = True
    return jsonify(ok=True)


def start_voice():
    model = os.environ.get("CAREBOT_VOICE_MODEL")
    if not model:
        return
    try:
        mic = os.environ.get("CAREBOT_MIC")
        voice.start_listening(model, int(mic) if mic and mic.isdigit() else mic)
    except Exception as e:
        print(f"Voice commands are off: {e}")


if __name__ == "__main__":
    scheduler.start()
    start_voice()
    app.run(host="0.0.0.0", port=int(os.environ.get("CAREBOT_PORT", 5050)),
            debug=False, threaded=True)
