"""Robot state machine: one dose, start to finish.

    1 Plan      a dose opens (schedule, caregiver app or voice)
    2 Fill      robot is on the dock; the dock drops the slot's pills into the cup;
                break-beam count and cup weight are checked; the cup locks
    3 Locate    UWB distance and direction to the patient's wrist tag
    4 Deliver   stop 0.6 m away, screen and voice prompt, unlock the cup
    5 Verify    load cell sees the pills removed, camera checks hand-to-mouth,
                patient confirms by voice ("CareBot, I took my pills")
    6 Return    retrace the path back onto the dock rails and log the result

Any failed check stops the motors and keeps the cup locked.
Only one job runs at a time; stop() cancels it.
"""
import threading
import time
from datetime import datetime

from dock import DockError, SimDock
from drivers import HardwareError
from store import HALF_NAME, DoseError

STOP_DISTANCE_M = 0.6
OBSTACLE_STOP_CM = 30
APPROACH_TIMEOUT_S = 120
TAG_LOST_TIMEOUT_S = 8
CONTROL_PERIOD_S = 0.1
WAIT_FOR_PATIENT_S = 300      # how long the robot waits with the cup open
REMOVED_FRACTION = 0.3        # pills count as taken when the cup weighs < 30% of the dose
WEIGHT_MIN_FRACTION = 0.5     # after filling, the cup must hold at least 50% of the expected weight
CAMERA_WINDOW_S = 20
DOCK_CREEP_S = 4

STAGES = ["plan", "fill", "locate", "deliver", "verify", "return"]


class RobotBusy(Exception):
    pass


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Stopped(Exception):
    pass


class RobotController:
    IDLE = ("docked", "with_patient", "idle", "error")

    def __init__(self, drivers, dock, store, voice_say=None):
        self.d = drivers
        self.dock = dock
        self.store = store
        self.lock = threading.Lock()
        self._cancel = threading.Event()
        self._confirm = None                 # set by confirm() while waiting
        self._confirm_event = threading.Event()
        self._path = []                      # (left, right, seconds) since leaving the dock
        self._state = {"status": "docked", "label": "On the dock", "detail": "Ready",
                       "stage": None, "progress": 0.0, "dose_key": None,
                       "distance_m": None, "checks": {}}

    # ---------- state ----------
    def _set(self, force=False, **kw):
        if self._cancel.is_set() and not force:
            return
        with self.lock:
            self._state.update(kw)

    def snapshot(self):
        with self.lock:
            s = dict(self._state)
        s["battery"] = self.d.battery()
        s["busy"] = s["status"] not in self.IDLE
        s["away"] = bool(self._path)
        return s

    def busy(self):
        with self.lock:
            return self._state["status"] not in self.IDLE

    def _start(self, job, *args):
        with self.lock:
            if self._state["status"] not in self.IDLE:
                raise RobotBusy("The robot is busy. Stop it first or wait.")
            self._state["status"] = "starting"
        self._cancel.clear()
        threading.Thread(target=self._run, args=(job, *args), daemon=True).start()

    def _run(self, job, *args):
        try:
            job(*args)
        except Stopped:
            pass
        except (HardwareError, DockError, DoseError) as e:
            self._fail(str(e))
        except Exception as e:
            self._fail(f"Unexpected error: {e}")

    def _fail(self, message):
        self._safe_stop()
        self._lock_cup()
        self.store.alert("error", message, key=self._state.get("dose_key") and
                         f"{self._state['dose_key']}:{message[:40]}")
        self.d.lcd(["Please wait", "Help is coming"], "warn")
        self._set(force=True, status="error", label="Needs attention", detail=message,
                  progress=0.0)

    def _safe_stop(self):
        try:
            self.d.stop()
        except Exception:
            pass

    def _lock_cup(self):
        try:
            self.d.cup_lock(True)
        except Exception:
            pass

    def _check_cancel(self):
        if self._cancel.is_set():
            raise Stopped()

    # ---------- commands ----------
    def deliver(self, key):
        self.store.check_deliverable(key)          # raises DoseError with the reason
        if not self.d.docked():
            raise DoseError("The robot must be on the dock to be filled. Send it back to the dock first.")
        self._start(self._job_deliver, key)

    def summon(self):
        self._start(self._job_summon)

    def return_to_dock(self):
        if self.d.docked() and not self._path:
            raise DoseError("The robot is already on the dock.")
        self._start(self._job_return)

    def stop(self):
        self._cancel.set()
        self._confirm_event.set()
        self._safe_stop()
        self._lock_cup()
        key = self._state.get("dose_key")
        if key and self.store.data["cup"]["holding"]:
            self.store.alert("stopped", "Delivery was stopped with pills in the cup. "
                             "The dose is not recorded.", key=f"{key}:stopped")
        self.d.lcd(["Stopped"], "warn")
        self._set(force=True, status="idle", label="Stopped", detail="Waiting for a command",
                  progress=0.0, stage=None)

    def confirm(self, taken, via="app"):
        with self.lock:
            if self._state["status"] != "waiting":
                raise DoseError("No dose is waiting for the patient right now.")
        self._confirm = (bool(taken), via)
        self._confirm_event.set()

    # ---------- jobs ----------
    def _job_deliver(self, key):
        s = self.store
        dose = s.check_deliverable(key)
        contents = dose["contents"]
        expect = sum(c["pills"] for c in contents)
        expect_g = sum(c["pills"] * c["pill_mg"] for c in contents) / 1000
        when = HALF_NAME[dose["half"]]
        checks = {"expected_pills": expect, "expected_g": round(expect_g, 2)}
        self._set(dose_key=key, checks=checks, stage="fill", progress=0.0,
                  status="filling", label=f"Filling the {when} dose",
                  detail=f"Dock turning to slot {dose['slot']} ({dose['slot_label']})")

        # --- 2 fill at the dock ---
        self.d.cup_lock(False)                   # lid opens under the chute
        tare = self.d.cup_grams()
        self.dock.show([f"Filling slot {dose['slot']}", dose["slot_label"]])
        try:
            if isinstance(self.dock, SimDock):
                count = self.dock.dispense(dose["slot"], expect, grams_per_pill=expect_g / expect)
            else:
                count = self.dock.dispense(dose["slot"], expect)
        except DockError:
            self.d.cup_lock(True)
            s.slot_dispensed(dose["slot"])
            s.set_cup(True, key)
            raise
        self._check_cancel()
        s.slot_dispensed(dose["slot"])
        s.set_cup(True, key)
        weight = self.d.cup_grams() - tare
        checks.update(beam_count=count, weight_g=round(weight, 2))
        self._set(checks=dict(checks), detail=f"Beam counted {count} of {expect} · cup {weight:.2f} g")
        self.d.cup_lock(True)
        if weight < WEIGHT_MIN_FRACTION * expect_g:
            raise HardwareError(f"The cup weighs {weight:.2f} g but should hold about "
                                f"{expect_g:.2f} g. Check the chute and the cup.")
        self.dock.show(["Dose sent", self._next_line()])

        # --- 3 locate and drive ---
        self._go_to_patient(f"Bringing the {when} pills")

        # --- 4 deliver ---
        name = s.settings["patient_name"]
        food = any(self.store.get_med(c["med_id"]) and self.store.get_med(c["med_id"])["with_food"]
                   for c in contents)
        prompt = f"Hello {name}. Your {when} pills are ready."
        self.d.lcd([f"Hi {name}", f"{when.capitalize()} pills", "Take them, then", "say: I took them"])
        self.d.say(prompt + (" Please take them with food." if food else "")
                   + " When you've taken them, say: CareBot, I took my pills.")
        self.d.cup_lock(False)
        self._confirm, self._confirm_event = None, threading.Event()
        self._set(status="waiting", stage="verify", label="Waiting for the patient",
                  detail="Cup unlocked. Waiting for the pills to be taken.", progress=1.0)

        # --- 5 verify ---
        outcome = self._wait_for_patient(tare, expect_g, checks)
        self.d.cup_lock(True)
        removed = checks.get("removed")
        if removed:
            s.set_cup(False)
        status, note = outcome
        camera_ok = checks.get("camera") == "seen" or (
            checks.get("camera") == "off" and not s.settings["camera_required"])
        checks["verified"] = bool(status == "given" and removed and camera_ok
                                  and checks.get("confirmed_by"))
        entry = s.record(key, status, "robot", checks=checks, note=note)
        if status == "given" and not checks["verified"]:
            s.alert("unverified", f"{when.capitalize()} dose: {note or 'not all checks passed'}. "
                    "Please review.", key=f"{key}:unverified")
        if not removed:
            s.alert("cup", f"The {when} pills came back in the cup. Empty the cup, "
                    "then press 'Cup emptied'.", key=f"{key}:cup")
        self.d.lcd(["Thank you" if status == "given" else "OK", "Going back"], "ok")
        self._set(checks=dict(checks), detail=self._outcome_text(entry))

        # --- 6 return ---
        self._return("Returning to the dock")
        self._set(force=False, dose_key=None)

    def _wait_for_patient(self, tare, expect_g, checks):
        start = time.monotonic()
        camera = {}
        threshold = tare + REMOVED_FRACTION * expect_g
        while time.monotonic() - start < WAIT_FOR_PATIENT_S:
            self._check_cancel()
            if not checks.get("removed") and self.d.cup_grams() < threshold:
                checks["removed"] = True
                checks["removed_after_s"] = round(time.monotonic() - start)
                self._set(checks=dict(checks), detail="Pills taken from the cup. Watching for the swallow.")
                threading.Thread(target=lambda: camera.update(
                    r=self.d.swallow_check(CAMERA_WINDOW_S)), daemon=True).start()
            if self._confirm_event.wait(0.2):
                self._check_cancel()
                taken, via = self._confirm
                checks["confirmed_by"] = via if taken else None
                if not taken:
                    checks.setdefault("removed", False)
                    return "refused", f"Patient declined ({via})"
                if not checks.get("removed"):
                    # Confirmed but the pills are still in the cup: don't trust it.
                    self._confirm, self._confirm_event = None, threading.Event()
                    self.d.say("The pills are still in the cup. Please take them first.")
                    self._set(detail="Confirmed, but the pills are still in the cup.")
                    continue
                t0 = time.monotonic()
                while "r" not in camera and time.monotonic() - t0 < CAMERA_WINDOW_S + 3:
                    time.sleep(0.2)
                checks["camera"] = camera.get("r", "off")
                self._set(checks=dict(checks))
                note = "" if checks["camera"] != "not_seen" else "Camera did not see the swallow"
                return "given", note
            self._set(detail=("Pills taken. Waiting for the patient to say they took them" if checks.get("removed") else "Cup unlocked") + f" · {int(time.monotonic() - start)} s")
        checks.setdefault("removed", False)
        checks["camera"] = camera.get("r", "off")
        if checks["removed"]:
            return "given", "Pills taken from the cup, but nobody confirmed"
        return "not_taken", "Patient did not take the pills in time"

    def _job_summon(self):
        self._go_to_patient("Coming to the patient")
        self.d.lcd(["Hello", "I'm here"])
        self._set(status="with_patient", stage=None, label="With the patient",
                  detail="Standing by", progress=1.0)

    def _job_return(self):
        self._return("Returning to the dock")

    # ---------- motion ----------
    def _drive(self, left, right, seconds):
        self.d.drive(left, right)
        self._path.append((left, right, seconds))
        time.sleep(seconds)

    def _go_to_patient(self, label):
        if hasattr(self.d, "new_trip"):
            self.d.new_trip()
        tag = self.store.settings["tag_name"]
        self.d.lcd(["CareBot", "On my way"])
        self._set(status="locating", stage="locate", label="Finding the patient",
                  detail=f"Ranging the {tag} over UWB", progress=0.0)
        start_dist, lost_since, started = None, None, time.monotonic()
        while True:
            self._check_cancel()
            if time.monotonic() - started > APPROACH_TIMEOUT_S:
                raise HardwareError("Couldn't reach the patient in time. Is the path blocked?")
            reading = self.d.uwb_read()
            if reading is None:
                lost_since = lost_since or time.monotonic()
                if time.monotonic() - lost_since > TAG_LOST_TIMEOUT_S:
                    raise HardwareError(f"Lost the {tag}. Check that it is on and charged.")
                self._drive(0.25, -0.25, CONTROL_PERIOD_S)
                self._set(label="Searching for the tag", detail="UWB signal lost")
                continue
            lost_since = None
            dist, angle = reading
            start_dist = start_dist or max(dist, STOP_DISTANCE_M + 0.01)
            if dist <= STOP_DISTANCE_M:
                self.d.stop()
                self._set(distance_m=round(dist, 2))
                return
            if self.d.obstacle_cm() < OBSTACLE_STOP_CM:
                self.d.stop()
                self._set(detail="Something is in the way. Waiting.")
                time.sleep(0.5)
                continue
            turn = _clamp(angle / 45.0, -1.0, 1.0)
            if abs(angle) > 60:
                left, right = 0.35 * turn, -0.35 * turn
            else:
                speed = _clamp((dist - STOP_DISTANCE_M) / 1.5, 0.25, 0.7) * (1 - 0.5 * abs(turn))
                left, right = speed + 0.35 * turn, speed - 0.35 * turn
            progress = 1 - (dist - STOP_DISTANCE_M) / (start_dist - STOP_DISTANCE_M)
            self._set(status="moving", stage="locate", label=label, distance_m=round(dist, 2),
                      detail=f"{dist:.1f} m away", progress=_clamp(progress, 0.0, 1.0))
            self._drive(left, right, CONTROL_PERIOD_S)

    def _return(self, label):
        """Retrace the recorded path backwards, then back slowly onto the dock rails."""
        self._set(status="returning", stage="return", label=label, detail="", progress=0.0)
        path = list(reversed(self._path))
        total = len(path) or 1
        for i, (left, right, seconds) in enumerate(path):
            self._check_cancel()
            if self.d.obstacle_cm() < OBSTACLE_STOP_CM and (left + right) > 0:
                self.d.stop()
                time.sleep(0.5)
            self.d.drive(-left, -right)
            time.sleep(seconds)
            if i % 5 == 0:
                self._set(progress=i / total, detail=f"{100 * i // total}% of the way back")
        t0 = time.monotonic()
        while not self.d.docked():
            self._check_cancel()
            if time.monotonic() - t0 > DOCK_CREEP_S:
                self.d.stop()
                self._path = []
                raise HardwareError("Couldn't find the dock rails. Place the robot on the dock by hand.")
            self.d.drive(-0.2, -0.2)
            time.sleep(CONTROL_PERIOD_S)
        self.d.stop()
        self._path = []
        self.d.lcd(["CareBot", "Docked"])
        self.dock.show(["Robot docked", self._next_line()])
        self._set(status="docked", stage=None, label="On the dock", detail="Ready", progress=0.0,
                  distance_m=None)

    # ---------- text ----------
    def _next_line(self):
        for d in self.store.doses_today():
            if d["status"] in ("due", "upcoming"):
                return f"Next {d['half']} {d['time']}"
        return "No more today"

    @staticmethod
    def _outcome_text(entry):
        return {"given": "Dose taken", "refused": "Patient declined the dose",
                "not_taken": "Pills not taken"}.get(entry["status"], entry["status"])


class Scheduler(threading.Thread):
    """Raises missed-dose alerts, updates the dock screen, and can send the robot
    out on its own when a dose opens (Settings > Auto deliver)."""

    def __init__(self, robot, store, dock, period_s=20):
        super().__init__(daemon=True)
        self.robot, self.store, self.dock, self.period = robot, store, dock, period_s
        self.tried = set()

    def run(self):
        while True:
            try:
                self.tick()
            except Exception as e:
                print("Scheduler:", e)
            time.sleep(self.period)

    def tick(self, now=None):
        now = now or datetime.now()
        for d in self.store.doses_today(now):
            when = HALF_NAME[d["half"]]
            if d["status"] == "missed" and not d["approved_late"]:
                self.store.alert("missed", f"The {when} dose ({d['time']}) was missed.", key=d["key"])
            busy_with = self.robot.snapshot().get("dose_key") or self.store.data["cup"]["key"]
            if d["status"] == "due" and not d["slot_ready"] and not d["entry"] and busy_with != d["key"]:
                self.store.alert("slot", f"The {when} dose is due but slot {d['slot']} "
                                 f"({d['slot_label']}) isn't filled.", key=f"{d['key']}:slot")
        for m in self.store.low_supply():
            self.store.alert("supply", f"{m['name']} is running low: {m['supply']} pills left "
                             "in the bottle.", key=f"supply:{m['id']}:{m['supply'] // 5}")
        self.dock.status()
        if not self.store.settings["auto_deliver"] or self.robot.busy():
            return
        today = now.date().isoformat()
        self.tried = {k for k in self.tried if k.startswith(today)}
        for d in self.store.doses_today(now):
            if d["status"] == "due" and d["key"] not in self.tried:
                self.tried.add(d["key"])
                try:
                    self.robot.deliver(d["key"])
                except (RobotBusy, DoseError) as e:
                    self.store.alert("auto", f"Auto delivery didn't start: {e}", key=f"{d['key']}:auto")
                return
