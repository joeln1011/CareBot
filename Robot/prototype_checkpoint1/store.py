"""Medications, the weekly carousel, the dose schedule and the dose-safety rules.

The dock's carousel has 14 slots, one per dose of the week:
    slot 1 = Monday morning, slot 2 = Monday evening, ... slot 14 = Sunday evening.
The caregiver fills the slots once a week. Each slot remembers which date it
was filled for, so a Monday pill can never be given on a Tuesday.

Everything is saved to one JSON file. Writes go to a temp file first and are
then renamed, so a power cut can't leave a half-written file.
"""
import json
import os
import threading
import uuid
from datetime import date, datetime, timedelta

LOG_MAX = 3000
DAYS = ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"]
HALVES = ["AM", "PM"]
HALF_NAME = {"AM": "morning", "PM": "evening"}
PILL_COLORS = ["#D64545", "#E8A33D", "#3E9B6B", "#3A7BD5",
               "#8E5CC4", "#D96BA8", "#8A99A6", "#F4F4F0"]

DEFAULT_DATA = {
    "meds": [],
    "slots": {},            # "1".."14" -> {"loaded", "for_date", "contents", "loaded_at"}
    "log": [],              # one entry per dose attempt that reached an outcome
    "alerts": [],
    "approvals": [],        # dose keys a caregiver allowed to be given late
    "cup": {"holding": False, "key": None, "since": None},
    "settings": {
        "patient_name": "Patient",
        "times": {"AM": "08:00", "PM": "20:00"},
        "opens_before_min": 60,     # a dose can be delivered this long before its time
        "missed_after_min": 60,     # after this it is missed and needs caregiver approval
        "min_gap_hours": 4,         # never give two doses closer together than this
        "auto_deliver": False,      # robot goes out by itself when a dose opens
        "voice_enabled": True,
        "camera_required": False,   # if True, a dose without a seen swallow is logged as unverified
        "tag_name": "Wrist tag",
    },
}


class DoseError(Exception):
    """A dose action that would break a safety rule."""


def slot_for(day, half):
    """Carousel slot (1-14) for a date and 'AM'/'PM'."""
    return day.weekday() * 2 + HALVES.index(half) + 1


def slot_label(slot):
    i = int(slot) - 1
    return f"{DAYS[i // 2]} {HALVES[i % 2]}"


def _at(day, hhmm):
    h, m = map(int, hhmm.split(":"))
    return datetime(day.year, day.month, day.day, h, m)


def _valid_time(t):
    try:
        datetime.strptime(t, "%H:%M")
        return True
    except (TypeError, ValueError):
        return False


def _now_iso():
    return datetime.now().isoformat(timespec="seconds")


class Store:
    def __init__(self, path):
        self.path = path
        self.lock = threading.RLock()
        self.data = self._load()

    # ---------- persistence ----------
    def _load(self):
        data = json.loads(json.dumps(DEFAULT_DATA))
        if os.path.exists(self.path):
            with open(self.path, encoding="utf-8") as f:
                saved = json.load(f)
            for k, v in saved.items():
                if k == "settings":
                    data["settings"].update(v)
                else:
                    data[k] = v
        return data

    def save(self):
        with self.lock:
            self.data["log"] = self.data["log"][-LOG_MAX:]
            self.data["alerts"] = self.data["alerts"][-300:]
            folder = os.path.dirname(os.path.abspath(self.path))
            os.makedirs(folder, exist_ok=True)
            tmp = self.path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(self.data, f, indent=2)
            os.replace(tmp, self.path)

    @property
    def settings(self):
        return self.data["settings"]

    # ---------- medications ----------
    def get_med(self, med_id):
        with self.lock:
            return next((m for m in self.data["meds"] if m["id"] == med_id), None)

    def _clean_med(self, f, med_id=None):
        name = str(f.get("name", "")).strip()
        if not name:
            raise ValueError("Add a medication name.")
        times = [h for h in HALVES if h in (f.get("times") or [])]
        if not times:
            raise ValueError("Pick morning, evening, or both.")
        try:
            pills = int(f.get("pills", 1))
            supply = int(f.get("supply", 0))
            refill_at = int(f.get("refill_at", 14))
            pill_mg = int(f.get("pill_mg", 300))
        except (TypeError, ValueError):
            raise ValueError("Pills, supply and weight must be whole numbers.")
        if not 1 <= pills <= 4:
            raise ValueError("Use 1 to 4 pills per dose; one slot holds about 6 pills in total.")
        color = f.get("color") if f.get("color") in PILL_COLORS else PILL_COLORS[3]
        return {
            "id": med_id or uuid.uuid4().hex[:10],
            "name": name,
            "strength": str(f.get("strength", "")).strip(),
            "pills": pills,
            "times": times,
            "supply": max(0, supply),
            "refill_at": max(0, refill_at),
            "pill_mg": max(20, min(3000, pill_mg)),
            "color": color,
            "with_food": bool(f.get("with_food", False)),
            "notes": str(f.get("notes", "")).strip(),
        }

    def add_med(self, fields):
        with self.lock:
            med = self._clean_med(fields)
            self.data["meds"].append(med)
            self.save()
            return med

    def update_med(self, med_id, fields):
        with self.lock:
            if not self.get_med(med_id):
                raise KeyError(med_id)
            med = self._clean_med(fields, med_id)
            self.data["meds"] = [med if m["id"] == med_id else m for m in self.data["meds"]]
            self.save()
            return med

    def delete_med(self, med_id):
        with self.lock:
            self.data["meds"] = [m for m in self.data["meds"] if m["id"] != med_id]
            self.save()

    def add_supply(self, med_id, count):
        with self.lock:
            med = self.get_med(med_id)
            if not med:
                raise KeyError(med_id)
            if count <= 0:
                raise ValueError("Enter how many pills you added to the bottle.")
            med["supply"] += count
            self.save()
            return med

    def low_supply(self):
        with self.lock:
            return [m for m in self.data["meds"] if m["supply"] <= m["refill_at"]]

    def meds_for(self, half):
        with self.lock:
            return [m for m in self.data["meds"] if half in m["times"]]

    # ---------- carousel ----------
    def _contents(self, half):
        return [{"med_id": m["id"], "name": m["name"], "strength": m["strength"],
                 "pills": m["pills"], "color": m["color"], "pill_mg": m["pill_mg"]}
                for m in self.meds_for(half)]

    def _next_date_for_slot(self, slot, now):
        """The next dose date this slot can still be given on."""
        i = int(slot) - 1
        weekday, half = i // 2, HALVES[i % 2]
        d = now.date()
        for k in range(8):
            day = d + timedelta(days=k)
            if day.weekday() != weekday:
                continue
            closes = _at(day, self.settings["times"][half]) + timedelta(
                minutes=self.settings["missed_after_min"])
            if closes >= now and not self.entry_for(f"{day.isoformat()}T{half}"):
                return day
        return d + timedelta(days=7)

    def carousel(self, now=None):
        """All 14 slots with what belongs in them and whether they are filled."""
        now = now or datetime.now()
        out = []
        with self.lock:
            for n in range(1, 15):
                half = HALVES[(n - 1) % 2]
                saved = self.data["slots"].get(str(n), {})
                planned = self._contents(half)
                out.append({
                    "slot": n,
                    "label": slot_label(n),
                    "half": half,
                    "loaded": bool(saved.get("loaded")),
                    "for_date": saved.get("for_date"),
                    "contents": saved.get("contents") if saved.get("loaded") else planned,
                    "pill_count": sum(c["pills"] for c in (saved.get("contents") if saved.get("loaded") else planned)),
                    "next_date": self._next_date_for_slot(n, now).isoformat(),
                })
        return out

    def load_slots(self, slots=None, now=None):
        """Caregiver filled these slots (default: every slot that has medication).

        Each slot is tagged with the date it is for, and the bottle supply goes down.
        """
        now = now or datetime.now()
        with self.lock:
            targets = slots or list(range(1, 15))
            filled = []
            for n in targets:
                n = int(n)
                if not 1 <= n <= 14:
                    raise ValueError("Slots go from 1 to 14.")
                if self.data["slots"].get(str(n), {}).get("loaded"):
                    continue
                contents = self._contents(HALVES[(n - 1) % 2])
                if not contents:
                    continue
                for c in contents:
                    med = self.get_med(c["med_id"])
                    med["supply"] = max(0, med["supply"] - c["pills"])
                self.data["slots"][str(n)] = {
                    "loaded": True, "contents": contents, "loaded_at": _now_iso(),
                    "for_date": self._next_date_for_slot(n, now).isoformat(),
                }
                filled.append(n)
            if not filled and not any(self._contents(h) for h in HALVES):
                raise ValueError("Add a medication first, then fill the carousel.")
            self.save()
            return filled

    def empty_slot(self, n):
        with self.lock:
            self.data["slots"][str(int(n))] = {"loaded": False}
            self.save()

    def slot_dispensed(self, n):
        with self.lock:
            self.data["slots"][str(int(n))] = {"loaded": False, "dispensed_at": _now_iso()}
            self.save()

    # ---------- doses ----------
    def entry_for(self, key):
        with self.lock:
            return next((e for e in reversed(self.data["log"]) if e["key"] == key), None)

    def _status(self, day, half, now):
        key = f"{day.isoformat()}T{half}"
        entry = self.entry_for(key)
        t = _at(day, self.settings["times"][half])
        if entry:
            return entry["status"], entry
        if now < t - timedelta(minutes=self.settings["opens_before_min"]):
            return "upcoming", None
        if now > t + timedelta(minutes=self.settings["missed_after_min"]):
            return "missed", None
        return "due", None

    def doses_on(self, day, now=None):
        now = now or datetime.now()
        out = []
        with self.lock:
            for half in HALVES:
                contents = self._contents(half)
                if not contents:
                    continue
                key = f"{day.isoformat()}T{half}"
                status, entry = self._status(day, half, now)
                slot = slot_for(day, half)
                s = self.data["slots"].get(str(slot), {})
                out.append({
                    "key": key, "date": day.isoformat(), "half": half,
                    "time": self.settings["times"][half], "status": status, "entry": entry,
                    "slot": slot, "slot_label": slot_label(slot),
                    "slot_ready": bool(s.get("loaded")) and s.get("for_date") == day.isoformat(),
                    "contents": s.get("contents") if s.get("loaded") else contents,
                    "approved_late": key in self.data["approvals"],
                })
        return out

    def doses_today(self, now=None):
        now = now or datetime.now()
        return self.doses_on(now.date(), now)

    def find_dose(self, key, now=None):
        now = now or datetime.now()
        try:
            day = date.fromisoformat(key.split("T")[0])
        except ValueError:
            return None
        return next((d for d in self.doses_on(day, now) if d["key"] == key), None)

    def last_given(self):
        with self.lock:
            return next((e for e in reversed(self.data["log"]) if e["status"] == "given"), None)

    def check_deliverable(self, key, now=None):
        """Raise DoseError unless this dose may be dispensed right now."""
        now = now or datetime.now()
        dose = self.find_dose(key, now)
        if not dose or dose["date"] != now.date().isoformat():
            raise DoseError("That dose isn't on today's schedule.")
        if dose["entry"]:
            raise DoseError("That dose is already recorded. CareBot never gives a dose twice.")
        if dose["status"] == "upcoming":
            raise DoseError(
                f"Too early. This dose opens {self.settings['opens_before_min']} minutes "
                f"before {dose['time']}.")
        if dose["status"] == "missed" and not dose["approved_late"]:
            raise DoseError("This dose was missed. A caregiver must approve giving it late.")
        if not dose["slot_ready"]:
            raise DoseError(f"Slot {dose['slot']} ({dose['slot_label']}) isn't filled for today. "
                            "Fill the carousel first.")
        if self.data["cup"]["holding"]:
            raise DoseError("The cup still holds pills from an earlier dose. Empty it, "
                            "then press 'Cup emptied'.")
        last = self.last_given()
        if last:
            gap = now - datetime.fromisoformat(last["at"])
            if gap < timedelta(hours=self.settings["min_gap_hours"]):
                raise DoseError(f"The last dose was given {int(gap.total_seconds() // 60)} minutes "
                                f"ago. Doses must be at least {self.settings['min_gap_hours']} "
                                "hours apart.")
        return dose

    def approve_late(self, key, now=None):
        dose = self.find_dose(key, now)
        if not dose:
            raise DoseError("That dose isn't on the schedule.")
        if dose["status"] != "missed":
            raise DoseError("Only a missed dose needs approval.")
        with self.lock:
            if key not in self.data["approvals"]:
                self.data["approvals"].append(key)
                self.data["approvals"] = self.data["approvals"][-60:]
            self.save()

    def record(self, key, status, via, checks=None, note=""):
        """Record a dose outcome once. A second record for the same dose is refused."""
        if status not in ("given", "refused", "not_taken", "skipped"):
            raise ValueError("Unknown status.")
        with self.lock:
            if self.entry_for(key):
                raise DoseError("That dose is already recorded.")
            day, half = key.split("T")
            slot = slot_for(date.fromisoformat(day), half)
            s = self.data["slots"].get(str(slot), {})
            contents = s.get("contents") if s.get("loaded") else self._contents(half)
            checks = checks or {}
            entry = {
                "id": uuid.uuid4().hex[:10], "key": key, "date": day, "half": half,
                "slot": slot, "meds": [f"{c['pills']}× {c['name']} {c['strength']}".strip()
                                       for c in contents or []],
                "at": _now_iso(), "status": status, "via": via,
                "checks": checks, "verified": bool(checks.get("verified")), "note": note,
            }
            self.data["log"].append(entry)
            self.save()
            return entry

    # ---------- cup and alerts ----------
    def set_cup(self, holding, key=None):
        with self.lock:
            self.data["cup"] = {"holding": holding, "key": key,
                                "since": _now_iso() if holding else None}
            self.save()

    def alert(self, kind, text, key=None):
        with self.lock:
            if key and any(a["key"] == key and a["kind"] == kind for a in self.data["alerts"]):
                return
            self.data["alerts"].append({"id": uuid.uuid4().hex[:10], "kind": kind,
                                        "text": text, "key": key, "at": _now_iso(),
                                        "ack": False})
            self.save()

    def ack_alert(self, alert_id):
        with self.lock:
            for a in self.data["alerts"]:
                if a["id"] == alert_id:
                    a["ack"] = True
            self.save()

    def open_alerts(self):
        with self.lock:
            return [a for a in reversed(self.data["alerts"]) if not a["ack"]]

    # ---------- settings ----------
    def update_settings(self, f):
        with self.lock:
            s = self.settings
            if "patient_name" in f:
                s["patient_name"] = str(f["patient_name"]).strip()[:40] or "Patient"
            if "times" in f:
                t = f["times"]
                if not all(_valid_time(t.get(h)) for h in HALVES):
                    raise ValueError("Use HH:MM for the morning and evening times.")
                if not t["AM"] < "12:00" <= t["PM"]:
                    raise ValueError("The morning time must be before noon and the evening time after.")
                s["times"] = {"AM": t["AM"], "PM": t["PM"]}
            for k, lo, hi in (("opens_before_min", 0, 180), ("missed_after_min", 15, 240),
                              ("min_gap_hours", 1, 12)):
                if k in f:
                    v = int(f[k])
                    if not lo <= v <= hi:
                        raise ValueError(f"{k.replace('_', ' ').capitalize()} must be {lo}–{hi}.")
                    s[k] = v
            for k in ("auto_deliver", "voice_enabled", "camera_required"):
                if k in f:
                    s[k] = bool(f[k])
            if "tag_name" in f:
                s["tag_name"] = str(f["tag_name"]).strip() or "Wrist tag"
            self.save()
            return s
