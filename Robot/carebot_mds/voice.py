"""CareBot's voice: what the robot says out loud, and when.

  PHRASES    key -> sentence.  Each sentence is a pre-recorded natural-voice clip
             (voice/<key>.mp3, made on a laptop with tools/make_voice.py), so the
             robot needs no internet to speak.
  Announcer  decides what to say from the planner's state (pure logic, no
             hardware - unit-tested in tests/test_voice.py).
  Voice      plays the clips on the USB speaker in a background thread, so the
             control loop never waits for sound.

If a clip is missing the sentence is spoken by espeak (robotic but always there);
if no speaker is found the robot simply stays silent.
"""

import os
import subprocess
import threading
import time
from collections import deque

PHRASES = {
    "hello": "Hello. I'm Care Bot.",
    "on_my_way": "I'm on my way.",
    "arrived": "Hello. I've brought your medicine. Take your time, I'm right here.",
    "following": "I see you've moved. I'm coming to you.",
    "blocked": "Excuse me. Something is in my way.",
    "cant_see": "I can't see you right now. I'll keep looking.",
    "halted": "I've stopped for safety.",
    "going_back": "I'm going back to my station now. Call me if you need me.",
    # --- finding the UWB anchors (dashboard: "Find the anchors")
    "survey_start": "Let's find the anchors. Stand where I can see you, and hold still.",
    "survey_spot": "Got it. Now move to another spot.",
    "survey_done": "All done. I know where the anchors are.",
    "survey_failed": "That didn't work. Please look at the dashboard.",
    # --- conversation (dialog.py)
    "take_it": "Here it is. Take your time.",
    "welcome": "You're welcome. I'll let your caregiver know you have it.",
    "welcome_short": "You're welcome.",
    "later": "That's okay. I'll remind you a little later.",
    "reminder": "It's time for your medicine. Would you like it now?",
    "medicine_info": "This is the medicine your caregiver prepared for you. Please take it with some water.",
    "calling_caregiver": "I'm calling your caregiver now. Please stay where you are.",
    "not_understood": "Sorry, I didn't catch that. You can say, thank you, later, or help.",
    "are_you_there": "Are you there? Your medicine is here.",
    "no_response": "I'll wait here, and let your caregiver know.",
    "hello_reply": "Hello. It's nice to see you.",
    "who": "I'm Care Bot. I bring your medicine.",
    "stopping": "Okay. I'll stop.",
    "listening": "Yes? I'm listening.",
}

# planner state just entered -> (phrase, minimum seconds before saying it again)
ON_ENTER = {"STUCK": ("blocked", 30.0), "LOST": ("cant_see", 30.0), "HALTED": ("halted", 20.0)}


class Announcer(object):
    """Turns planner state changes into phrase keys.  Call step() every control
    cycle; it returns the keys to say now (usually an empty list)."""

    def __init__(self):
        self.state = "IDLE"
        self.mission_n = None
        self.arrived_for = None             # mission number already greeted on arrival
        self.last = {}                      # key -> time last said

    def _ok(self, key, t, gap):
        if t - self.last.get(key, -1e9) < gap:
            return False
        self.last[key] = t
        return True

    def step(self, t, running, state, mission_n, test_mode=False):
        out = []
        if self.mission_n is None:          # first cycle: nothing to announce yet
            self.mission_n = mission_n
        if not running and state != "HALTED":
            state = "IDLE"
        entered, left = state != self.state, self.state
        self.state = state
        if mission_n != self.mission_n:     # a new call (watch or dashboard Start)
            self.mission_n = mission_n
            if running and not test_mode and self._ok("on_my_way", t, 8.0):
                out.append("on_my_way")
        if not entered:
            return out
        if (left == "ARRIVED" and state in ("APPROACH", "SEARCH") and self.arrived_for == mission_n
                and not test_mode and self._ok("following", t, 20.0)):
            out.append("following")         # the patient walked away with the medicine still here
        if state == "ARRIVED":
            # once per delivery: the robot re-enters ARRIVED each time the patient
            # steps away and it follows, and must not greet them again every time
            if not test_mode and self.arrived_for != mission_n:
                self.arrived_for = mission_n
                self.last["arrived"] = t
                out.append("arrived")
        elif state in ON_ENTER and not (test_mode and state != "HALTED"):
            key, gap = ON_ENTER[state]
            if self._ok(key, t, gap):
                out.append(key)
        return out


def find_usb_card(cards_file="/proc/asound/cards"):
    """ALSA card number of the first USB sound device, or None."""
    try:
        with open(cards_file) as f:
            for line in f:
                head = line.split("]:")
                if len(head) == 2 and "USB-Audio" in head[1]:
                    return int(line.split("[")[0].strip())
    except (IOError, OSError, ValueError):
        pass
    return None


class Voice(threading.Thread):
    """Plays phrases on the speaker, one at a time, in the order asked."""

    FFMPEG = ("/opt/miniconda3/bin/ffmpeg", "ffmpeg")

    def __init__(self, base_dir, device="auto", volume_pct=55, enabled=True):
        threading.Thread.__init__(self, daemon=True)
        self.dir = os.path.join(base_dir, "voice")
        self.cache = os.path.join(self.dir, "cache")
        self.enabled = enabled
        self.device, self.card = device, None
        self.volume_pct = volume_pct
        self.ok, self.error = False, ""
        self.speaking = False
        self.last_key, self.last_text, self.last_t = "", "", -1e9
        self.said = deque(maxlen=12)        # (t, key, text)
        self._q = deque()
        self._wake = threading.Event()
        self._proc = None

    # ---------------------------------------------------------------- public
    def say(self, key, urgent=False):
        """Queue a phrase.  urgent=True drops whatever is waiting or playing."""
        if not self.enabled or key not in PHRASES:
            return False
        if urgent:
            self._q.clear()
            self.hush()
        if key not in self._q:              # never queue the same sentence twice
            self._q.append(key)
        self._wake.set()
        return True

    @property
    def busy(self):
        """Speaking now, or about to (a sentence is waiting)."""
        return self.speaking or bool(self._q)

    def hush(self):
        p = self._proc
        if p is not None and p.poll() is None:
            try:
                p.terminate()
            except OSError:
                pass

    def snapshot(self, t):
        return {"ok": self.ok, "enabled": self.enabled, "device": self.device, "error": self.error,
                "speaking": self.speaking, "last": self.last_key, "text": self.last_text,
                "age": round(min(t - self.last_t, 99999), 1), "phrases": sorted(PHRASES),
                "said": [[round(st - t), k, txt] for st, k, txt in self.said]}

    # ---------------------------------------------------------------- thread
    def run(self):
        self._setup()
        while True:
            self._wake.wait(1.0)
            self._wake.clear()
            while self._q:
                key = self._q.popleft()
                try:
                    self._play(key)
                except Exception as e:      # a sound problem must never stop the robot
                    self.error = "%s: %s" % (type(e).__name__, e)
                    self.speaking = False

    def _setup(self):
        if self.device == "auto":
            self.card = find_usb_card()
            if self.card is None:
                self.error = "no USB speaker found"
                return
            self.device = "plughw:%d,0" % self.card
        if self.card is not None:
            self._run(["amixer", "-c", str(self.card), "sset", "PCM", "%d%%" % self.volume_pct])
        try:
            os.makedirs(self.cache)
        except OSError:
            pass
        for key in sorted(PHRASES):         # decode every clip once, before it is needed
            self._wav(key)
        self.ok = True

    @staticmethod
    def _run(cmd, timeout=20):
        try:
            return subprocess.call(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=timeout) == 0
        except (OSError, subprocess.SubprocessError):
            return False

    def _wav(self, key):
        """Path of the playable clip for key (decoded from the mp3 once), or None."""
        mp3 = os.path.join(self.dir, key + ".mp3")
        wav = os.path.join(self.cache, key + ".wav")
        if not os.path.exists(mp3):
            return None
        if os.path.exists(wav) and os.path.getmtime(wav) >= os.path.getmtime(mp3):
            return wav
        for ff in self.FFMPEG:
            if self._run([ff, "-v", "error", "-y", "-i", mp3, "-ar", "48000", "-ac", "2", wav]):
                return wav
        return None

    def _play(self, key):
        if not self.ok:
            return
        text = PHRASES[key]
        t = time.monotonic()
        self.last_key, self.last_text, self.last_t = key, text, t
        self.said.append((t, key, text))
        self.speaking = True
        try:
            wav = self._wav(key)
            if wav:
                self._proc = subprocess.Popen(["aplay", "-q", "-D", self.device, wav],
                                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                self._proc.wait()
            else:                           # no clip: fall back to the built-in synthetic voice
                self.error = "no clip for '%s' - using espeak" % key
                tts = subprocess.Popen(["espeak", "-s", "140", "--stdout", text],
                                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                self._proc = subprocess.Popen(["aplay", "-q", "-D", self.device], stdin=tts.stdout,
                                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                tts.stdout.close()
                self._proc.wait()
                tts.wait()
        finally:
            self._proc = None
            self.speaking = False
