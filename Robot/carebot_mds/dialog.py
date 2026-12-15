"""CareBot's conversation: what the robot answers when the patient says something.

Pure logic (no hardware, no audio), so the same code runs on the robot, in
tools/mock_dashboard.py and in tests/test_dialog.py.  It works on *text*: the
sentence may come from a microphone + speech recogniser, from the watch, or from
the text box on the dashboard - all of them call Talk.hear().

  understand()  sentence -> intent (keyword matching, no internet, no AI model)
  Dialog        the delivery conversation: greet -> wait for a reply -> confirm /
                remind later / call the caregiver
  Talk          glue used by app.py: announcements + dialog + speaker

Rules that keep it safe and calm
  * "stop" and "help" always work, from anyone, without the wake word.
  * Anything else needs the wake word ("CareBot, come here") unless the robot is
    already with the patient - a TV in the room cannot start a delivery.
  * The robot never repeats itself more than a couple of times; after that it
    quietly tells the caregiver (an alert on the dashboard) instead of nagging.
"""

import re
import threading
from collections import deque

from voice import PHRASES, Announcer

# longest first: "hey care bot" is the wake word, not a greeting followed by it
WAKE_WORDS = (("hey", "carebot"), ("hey", "care", "bot"), ("okay", "care", "bot"), ("carebot",), ("care", "bot"),
              ("carbot",), ("care", "bought"), ("care", "but"))

# checked top to bottom; the first intent with a matching phrase wins
INTENTS = (
    ("HELP", ("help", "nurse", "caregiver", "emergency", "doctor", "dont feel well", "do not feel well",
              "not feeling well", "feel sick", "im sick", "dizzy", "hurts", "pain", "i fell", "fallen",
              "cant breathe")),
    ("STOP", ("stop", "halt", "freeze", "dont move", "stay there")),
    ("NOT_YET", ("not taken", "havent", "have not", "didnt", "did not")),
    ("GO_HOME", ("go back", "go home", "go away", "you can go", "you may go", "to the dispenser",
                 "to your station")),
    ("LATER", ("later", "not now", "not yet", "no", "nope", "dont want", "do not want", "in a minute", "busy")),
    ("WHO", ("who are you", "your name", "what are you")),
    ("WHAT", ("what is it", "what is this", "what is that", "whats this", "whats that", "whats it",
              "what medicine", "which medicine", "what pills", "what are these", "what for", "whats it for")),
    ("TAKEN", ("thank you", "thanks", "thank", "took", "taken", "got it", "have it", "done", "swallowed")),
    ("CALL", ("come here", "come to me", "come over", "come", "bring my medicine", "bring the medicine",
              "bring my pills", "need my medicine", "need my pills", "i need you")),
    ("YES", ("yes", "yeah", "yep", "okay", "ok", "sure", "please", "alright", "all right")),
    ("REPEAT", ("repeat", "again", "pardon", "say that", "what did you say", "what", "sorry", "huh")),
    ("HELLO", ("hello", "hi", "hey", "good morning", "good afternoon", "good evening")),
)
_INTENTS = tuple((name, tuple(tuple(p.split()) for p in phrases)) for name, phrases in INTENTS)
_TAKEN = dict(_INTENTS)["TAKEN"]


def words(text):
    """'I don't want it!' -> ['i', 'dont', 'want', 'it']"""
    return re.sub(r"[^a-z0-9 ]+", " ", (text or "").lower().replace("'", "").replace("’", "")).split()


def _find(tokens, phrase):
    n = len(phrase)
    for k in range(len(tokens) - n + 1):
        if tuple(tokens[k:k + n]) == phrase:
            return k
    return -1


def understand(text):
    """Sentence -> (intent or None, wake_word_heard, words_without_the_wake_word)."""
    tokens = words(text)
    woke = False
    for w in WAKE_WORDS:
        k = _find(tokens, w)
        while k >= 0:
            woke = True
            tokens = tokens[:k] + tokens[k + len(w):]
            k = _find(tokens, w)
    for name, phrases in _INTENTS:
        if any(_find(tokens, p) >= 0 for p in phrases):
            return name, woke, tokens
    return None, woke, tokens


class Dialog(object):
    """The conversation state.  hear() and step() return a list of actions:
    ("say", key, urgent), ("stop",), ("call",) or ("home",) - go back to the dispenser."""

    def __init__(self, cfg):
        self.c = cfg
        self.state = "IDLE"          # IDLE | WAIT_REPLY | LATER | QUIET | DONE
        self.mission = None          # delivery this conversation belongs to
        self.status = ""             # delivery outcome shown to the caregiver
        self.log = deque(maxlen=40)  # (t, who, text): who = patient | robot | note
        self.alerts = []             # {"id", "t", "kind", "text", "acked"}
        self.last_key = None
        self._quiet_t = 0.0          # when the room last went quiet (robot not speaking)
        self._nudged = False
        self._confused = 0
        self._reminders = 0
        self._remind_t = None
        self._attention_until = -1e9
        self._alert_n = 0
        self._go_home = False        # delivery confirmed: send the robot back once the room is quiet

    # ---------------------------------------------------------------- helpers
    @property
    def listening(self):
        """With the patient: replies are understood without the wake word."""
        return self.state != "IDLE"

    def _say(self, key, urgent=False):
        self.last_key = key
        return ("say", key, urgent)

    def _alert(self, t, kind, text):
        self._alert_n += 1
        self.alerts.append({"id": self._alert_n, "t": t, "kind": kind, "text": text, "acked": False})
        self.alerts = self.alerts[-20:]
        self.log.append((t, "note", "caregiver alerted: " + text))

    def ack(self, alert_id=None):
        for a in self.alerts:
            if alert_id is None or a["id"] == alert_id:
                a["acked"] = True

    def spoke(self, t, key):
        """Record something the robot said (also announcements made outside the dialog)."""
        self.log.append((t, "robot", PHRASES.get(key, key)))

    # ---------------------------------------------------------------- events
    def open(self, t, mission):
        """The robot has just arrived and greeted the patient."""
        self.state, self.mission, self.status = "WAIT_REPLY", mission, "arrived - waiting for a reply"
        self.last_key = "arrived"
        self._quiet_t, self._nudged, self._confused = t, False, 0
        self._reminders, self._remind_t = 0, None
        self._go_home = False

    def close(self):
        self._go_home = False
        if self.state != "IDLE":
            self.state, self._remind_t = "IDLE", None

    def step(self, t, speaking, running, mission):
        """Timers: nudge a silent patient once, then alert; remind after 'later'."""
        c = self.c
        if self.state == "IDLE":
            return []
        if not running or mission != self.mission:      # Stop pressed or a new call
            self.close()
            return []
        if speaking:
            self._quiet_t = t
            return []
        if self.state == "WAIT_REPLY" and t - self._quiet_t > c.VOICE_REPLY_WAIT_S:
            self._quiet_t = t
            if not self._nudged:
                self._nudged = True
                return [self._say("are_you_there")]
            self.state, self.status = "QUIET", "no response"
            self._alert(t, "no_response", "No reply from the patient after the medicine arrived")
            return [self._say("no_response")]
        if self.state == "LATER" and self._remind_t is not None and t >= self._remind_t:
            self._remind_t = None
            self._reminders += 1
            self.state, self._quiet_t, self._nudged = "WAIT_REPLY", t, False
            self.status = "reminded (%d) - waiting for a reply" % self._reminders
            return [self._say("reminder")]
        if self.state == "DONE" and self._go_home and t - self._quiet_t > c.RETURN_DELAY_S:
            # the patient has the medicine and nobody has spoken for a moment: the
            # conversation is over, the robot goes back to the dispenser
            self.close()
            self.status += " - robot sent back to the dispenser"
            return [("home",)]
        return []

    def hear(self, t, text, source="dashboard", speaking=False):
        text = (text or "").strip()[:200]
        if not text:
            return []
        if source == "mic" and speaking:                # the robot's own voice in its microphone
            return []
        intent, woke, tokens = understand(text)
        mic = source == "mic"
        if woke:
            self._attention_until = t + self.c.VOICE_ATTENTION_S
        addressed = self.listening or woke or t < self._attention_until
        if mic and intent is None and not woke and len(tokens) < 3:
            return []                                   # a cough or a stray word, not a sentence
        if mic and not addressed and intent not in ("HELP", "STOP"):
            return []                                   # room chatter while idle: not for the robot
        self.log.append((t, "patient", text))
        if intent == "HELP":
            self.status = "asked for help" if self.listening else self.status
            if self.listening:
                self.state = "QUIET"
            self._alert(t, "help", "The patient asked for help: \"%s\"" % text)
            return [self._say("calling_caregiver", True)]
        if intent == "STOP":
            return [("stop",), self._say("stopping", True)]
        if not addressed:
            self.log.append((t, "note", "ignored - say \"CareBot\" first"))
            return []
        self._quiet_t = t
        if intent == "CALL":
            return [("call",)]
        if intent == "GO_HOME":
            return self._sent_back(t, tokens)
        if intent == "REPEAT":
            return [self._say(self.last_key)] if self.last_key else []
        if intent == "WHO":
            return [self._say("who")]
        if intent == "HELLO":
            return [self._say("hello_reply")]
        if intent == "WHAT":
            return [self._say("medicine_info")]
        if not self.listening:                          # not with the patient: small talk only
            if intent == "TAKEN":
                return [self._say("welcome_short")]
            if intent is None and woke and not tokens:
                return [self._say("listening")]
            self.log.append((t, "note", "not understood"))
            return []
        return self._delivery_reply(t, intent)

    def _sent_back(self, t, tokens):
        """ "Go back" / "you can go": the robot returns to the dispenser now.  With a
        "thank you" in the same sentence the medicine counts as taken; without one the
        caregiver is told that it was never confirmed."""
        if self.listening and self.state != "DONE":
            if any(_find(tokens, p) >= 0 for p in _TAKEN):
                self.status = "confirmed - the patient has the medicine"
            else:
                self.status = "sent back by the patient - medicine not confirmed"
                self._alert(t, "declined", "The patient sent the robot away before confirming the medicine")
        if self.listening:
            self.status += " - robot sent back to the dispenser"
        self.close()
        return [("home",)]

    def _delivery_reply(self, t, intent):
        c = self.c
        if intent == "TAKEN":
            if self.state == "DONE":
                return [self._say("welcome_short")]
            self.state, self.status, self._remind_t = "DONE", "confirmed - the patient has the medicine", None
            self._go_home = bool(getattr(c, "RETURN_HOME", False))
            return [self._say("welcome")]
        if intent in ("YES", "NOT_YET"):
            if self.state == "DONE":
                return []
            self.state, self._nudged, self._remind_t = "WAIT_REPLY", False, None
            self.status = "waiting for the patient to take it"
            return [self._say("take_it")]
        if intent == "LATER":
            if self.state == "DONE":
                return []
            if self._reminders >= c.VOICE_MAX_REMINDERS:
                self.state, self.status, self._remind_t = "QUIET", "postponed again - caregiver alerted", None
                self._alert(t, "declined", "The patient postponed the medicine %d times" % (self._reminders + 1))
                return [self._say("no_response")]
            self.state, self._remind_t = "LATER", t + c.VOICE_REMIND_S
            self.status = "postponed - reminder in %d min" % max(1, round(c.VOICE_REMIND_S / 60.0))
            return [self._say("later")]
        if self.state == "WAIT_REPLY" and self._confused < 2:
            self._confused += 1
            return [self._say("not_understood")]
        self.log.append((t, "note", "not understood"))
        return []

    def snapshot(self, t):
        return {"state": self.state, "listening": self.listening, "status": self.status, "mission": self.mission,
                "remind_in": None if self._remind_t is None else int(max(0, self._remind_t - t)),
                "log": [[round(lt - t), who, text] for lt, who, text in list(self.log)[-14:]],
                "alerts": [{"id": a["id"], "kind": a["kind"], "text": a["text"], "age": int(t - a["t"])}
                           for a in self.alerts if not a["acked"]]}


class Talk(object):
    """Everything the robot says and hears, in one place.

        talk.hear("thank you", "dashboard")              any thread
        for action in talk.step(t, running, state, n, test):   control loop
            ...                                          "stop", "call" or "home"
    """

    def __init__(self, cfg, voice=None):
        self.voice = voice
        self.announcer = Announcer()
        self.dialog = Dialog(cfg)
        self._heard = deque()
        self._lock = threading.Lock()

    def hear(self, text, source="dashboard"):
        with self._lock:
            self._heard.append((str(text), str(source)))

    def ack(self, alert_id=None):
        self.dialog.ack(alert_id)

    def _speaking(self):
        return bool(self.voice and self.voice.busy)

    def say(self, t, key, urgent=False):
        """Something the robot says outside the conversation ("I'm going back now")."""
        self._do(t, [("say", key, urgent)], [])

    def leave(self):
        """The robot is sent back to the dispenser: whatever conversation was going
        on is over (no more "are you there?" from a robot that has driven off)."""
        d = self.dialog
        if d.listening:
            d.status += " - robot sent back to the dispenser"
        d.close()

    def _do(self, t, actions, out):
        for a in actions:
            if a[0] == "say":
                self.dialog.spoke(t, a[1])
                if self.voice:
                    self.voice.say(a[1], urgent=a[2])
            else:
                out.append(a[0])

    def step(self, t, running, state, mission, test_mode=False):
        out = []
        for key in self.announcer.step(t, running, state, mission, test_mode):
            self._do(t, [("say", key, False)], out)
            if key == "arrived":
                self.dialog.open(t, mission)
        with self._lock:
            heard, self._heard = list(self._heard), deque()
        for text, source in heard:
            self._do(t, self.dialog.hear(t, text, source, self._speaking()), out)
        self._do(t, self.dialog.step(t, self._speaking(), running, mission), out)
        return out

    def snapshot(self, t):
        return self.dialog.snapshot(t)
