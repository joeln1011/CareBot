"""Offline voice commands (Vosk). Nothing the patient says leaves the house.

Start with the wake word "CareBot" (or "robot"). "Stop" works on its own, any time.

    CareBot, come here              CareBot, go back to the dock
    CareBot, give me my medicine    CareBot, I took my pills
    CareBot, I don't want them      CareBot, what's my next dose
    CareBot, what's left today      CareBot, help        stop

Voice follows the same dose rules as the app: it can only start a dose that is
due now. A missed dose has to be approved by a caregiver in the app.
"""
import json
import queue
import re
import threading
from datetime import datetime

from robot import RobotBusy
from store import HALF_NAME, DoseError

WAKE_WORDS = ["carebot", "care bot", "robot"]
SAMPLE_RATE = 16000


def _fmt(hhmm):
    h, m = map(int, hhmm.split(":"))
    return f"{h % 12 or 12}{':%02d' % m if m else ''} {'AM' if h < 12 else 'PM'}"


def _has(text, *phrases):
    return any(re.search(r"\b" + re.escape(p) + r"\b", text) for p in phrases)


class VoiceAssistant:
    def __init__(self, robot, store, say=None):
        self.robot, self.store = robot, store
        self.say = say or (lambda text: None)
        self.lock = threading.Lock()
        self.last = {"heard": "", "reply": "", "at": None}
        self.listening = False

    def parse(self, text):
        t = re.sub(r"\s+", " ", re.sub(r"[^a-z' ]", " ", text.lower())).strip()
        if not t:
            return None
        if _has(t, "stop", "halt", "freeze"):
            return "stop"
        found = [m.end() for w in WAKE_WORDS for m in [re.search(r"\b" + w + r"\b", t)] if m]
        if not found:
            return None
        t = t[min(found):].strip()
        if _has(t, "didn't take", "did not take", "don't want", "do not want", "no thanks", "not now"):
            return "not_taken"
        if _has(t, "took", "taken", "i've had", "done", "finished"):
            return "taken"
        if _has(t, "next dose", "next pill", "when is", "what time"):
            return "next"
        if _has(t, "what's left", "what is left", "did i take", "today"):
            return "today"
        if _has(t, "go home", "go back", "dock", "charge"):
            return "dock"
        if _has(t, "medicine", "medication", "pills", "pill", "dose", "tablets"):
            return "deliver"
        if _has(t, "come here", "come to me", "find me", "over here", "come"):
            return "come"
        if _has(t, "help", "what can you do"):
            return "help"
        return "unknown"

    def handle(self, text):
        intent = self.parse(text)
        if intent is None:
            return None
        try:
            reply = self._act(intent)
        except (RobotBusy, DoseError, ValueError) as e:
            reply = str(e)
        except Exception as e:
            reply = f"Sorry, something went wrong. {e}"
        with self.lock:
            self.last = {"heard": text, "reply": reply, "at": datetime.now().isoformat(timespec="seconds")}
        self.say(reply)
        return reply

    def _act(self, intent):
        r = self.robot
        if intent == "stop":
            r.stop()
            return "Stopping."
        if intent == "come":
            r.summon()
            return "Coming to you."
        if intent == "dock":
            r.return_to_dock()
            return "Going back to the dock."
        if intent == "taken":
            r.confirm(True, "voice")
            return "Thank you. I've recorded it."
        if intent == "not_taken":
            r.confirm(False, "voice")
            return "Okay. I'll keep them locked and tell your caregiver."
        if intent == "deliver":
            return self._deliver()
        if intent == "next":
            return self._next()
        if intent == "today":
            return self._today()
        if intent == "help":
            return ("You can say: CareBot, come here. CareBot, give me my medicine. "
                    "CareBot, I took my pills. CareBot, what's my next dose. Or just say stop.")
        return "Sorry, I didn't catch that. Say: CareBot, help."

    def _deliver(self):
        doses = self.store.doses_today()
        due = [d for d in doses if d["status"] == "due"]
        if due:
            self.robot.deliver(due[0]["key"])
            return f"I'll bring your {HALF_NAME[due[0]['half']]} pills."
        if any(d["status"] == "missed" and not d["approved_late"] for d in doses):
            return "That dose was missed. Your caregiver needs to approve it first."
        return "Nothing is due right now. " + self._next()

    def _next(self):
        left = [d for d in self.store.doses_today() if d["status"] in ("due", "upcoming")]
        if not left:
            return "You have no more doses today."
        d = left[0]
        if d["status"] == "due":
            return f"Your {HALF_NAME[d['half']]} pills are due now."
        return f"Your next dose is your {HALF_NAME[d['half']]} pills at {_fmt(d['time'])}."

    def _today(self):
        doses = self.store.doses_today()
        if not doses:
            return "You have no medications scheduled."
        taken = sum(d["status"] == "given" for d in doses)
        return f"You've taken {taken} of {len(doses)} doses today. " + self._next()

    def snapshot(self):
        with self.lock:
            return dict(self.last, listening=self.listening)

    # ---------- microphone ----------
    def phrases(self):
        cmds = ["come here", "come to me", "go back to the dock", "go home",
                "give me my medicine", "bring my pills", "i took my pills", "i took them",
                "i don't want them", "i didn't take them", "what's my next dose",
                "what's left today", "help"]
        return ["stop", "[unk]"] + [f"{w} {c}" for w in ("care bot", "robot") for c in cmds]

    def start_listening(self, model_path, device=None):
        import os
        import sounddevice  # noqa: F401
        import vosk  # noqa: F401
        if not os.path.isdir(model_path):
            raise FileNotFoundError(f"No Vosk model folder at {model_path}")
        threading.Thread(target=self._listen, args=(model_path, device), daemon=True).start()
        self.listening = True

    def _listen(self, model_path, device):
        import sounddevice as sd
        from vosk import KaldiRecognizer, Model
        rec = KaldiRecognizer(Model(model_path), SAMPLE_RATE, json.dumps(self.phrases()))
        audio = queue.Queue()
        with sd.RawInputStream(samplerate=SAMPLE_RATE, blocksize=8000, dtype="int16",
                               channels=1, device=device,
                               callback=lambda data, *_: audio.put(bytes(data))):
            while True:
                data = audio.get()
                if not self.store.settings.get("voice_enabled", True):
                    continue
                if rec.AcceptWaveform(data):
                    text = json.loads(rec.Result()).get("text", "")
                    if text and text != "[unk]":
                        self.handle(text)
