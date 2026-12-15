"""CareBot's ears, on a laptop: listen with the laptop's microphone, turn speech
into text offline, and send the text to the robot, which answers on its speaker.

    pip install vosk sounddevice
    python tools/laptop_ears.py --robot 192.168.137.142     # or 10.10.10.10 on the robot's Wi-Fi
    python tools/laptop_ears.py --list                      # show microphones
    python tools/laptop_ears.py --wav hello.wav --dry       # test with a recording, send nothing

Use this while the robot has no microphone of its own (the speech recogniser does
not run on the robot's old system software).  Nothing leaves the laptop except the
recognised sentence, which goes to the robot; no audio is stored or sent anywhere.
The first run downloads a 128 MB English model (needs internet once).

While the robot is speaking the microphone is ignored, so it never answers itself.
Stop with Ctrl+C.
"""
import argparse
import json
import os
import queue
import sys
import threading
import time
import urllib.request
import wave

RATE = 16000
# Everything the recogniser may output.  A small fixed vocabulary is far more
# reliable than free dictation, and matches what dialog.py understands.
# To teach the robot a new sentence: add it here (so the laptop can hear it) and
# make sure dialog.py's INTENTS has a phrase for it (so the robot knows what it means).
SENTENCES = [
    "care bot", "hey care bot", "come here", "come here please", "come to me", "come",
    "bring my medicine", "i need my medicine",
    "go back", "go home", "you can go",
    "thank you", "thanks", "thank you very much", "i took it", "got it",
    "i took my pills", "care bot i took my pills", "i took my medicine", "care bot i took my medicine", "yes", "okay", "sure",
    "no", "not now", "later", "maybe later", "not yet", "i don't want it",
    "what is it", "what is this", "what medicine is this", "repeat", "say that again", "pardon",
    "help", "help me", "i need help", "i don't feel well", "call the nurse",
    "stop", "please stop", "hello", "who are you",
]
# If the laptop keeps hearing one of your sentences as something else (watch what it
# prints), map the wrong text to the right one here.
MISHEARD = {
    "thank": "thanks",
}
# ...and words that are misheard inside a longer sentence ("are bot come here"):
MISHEARD_WORDS = (
    ("are bot", "care bot"),
)
MAX_PARTS = 3            # "care bot" + "thank you" + "later" at most; longer = someone chatting
CLEAR_WORDS = {"help": 0.8}   # lone words that must be extra clear (a false "help" alerts the caregiver)
NOISE = {"the", "[unk]"}      # what the recogniser outputs for hum, clatter and motor noise
WAKE_ONLY = ("care bot", "hey care bot")
WAKE_HOLD_S = 2.0             # after a lone "care bot", wait this long for the rest ("... come here")
STOP_CONF = 0.7               # a clear "stop" is obeyed even inside a jumble of other words
_PARTS = sorted((tuple(w for w in s.split() if w not in NOISE) for s in SENTENCES), key=len, reverse=True)
STRICT = True            # False with --free (dictation): any words are passed on


class Robot(object):
    """Sends sentences to the robot and watches whether it is speaking."""

    def __init__(self, host, dry=False):
        self.base = "http://%s" % (host if ":" in host else host + ":8000")
        self.dry = dry
        self.speaking, self.quiet_since = False, 0.0
        self.online = None

    def watch(self):
        while True:
            try:
                with urllib.request.urlopen(self.base + "/api/state", timeout=2) as r:
                    v = json.loads(r.read().decode()).get("voice", {})
                speaking = bool(v.get("speaking"))
                if self.speaking and not speaking:
                    self.quiet_since = time.monotonic()
                self.speaking = speaking
                if self.online is not True:
                    print("[robot] connected: %s" % self.base, flush=True)
                self.online = True
            except Exception as e:
                if self.online is not False:
                    print("[robot] not reachable at %s (%s) - still listening" % (self.base, type(e).__name__), flush=True)
                self.online, self.speaking = False, False
            time.sleep(0.2)

    def deaf(self):
        """True while the robot talks and for a moment after (its echo in the room)."""
        return self.speaking or time.monotonic() - self.quiet_since < 0.8

    def hear(self, text):
        if self.dry:
            return "not sent (dry run)"
        body = json.dumps({"action": "hear", "text": text, "source": "mic"}).encode()
        req = urllib.request.Request(self.base + "/api/control", body, {"Content-Type": "application/json"})
        try:
            urllib.request.urlopen(req, timeout=3).read()
            return "sent"
        except Exception as e:
            return "NOT sent (%s)" % type(e).__name__


def spot(tokens):
    """Find whole SENTENCES in the words, left to right -> (sentences found, stray words)."""
    parts, strays, k = [], 0, 0
    while k < len(tokens):
        for p in _PARTS:
            if tuple(tokens[k:k + len(p)]) == p:
                parts.append(p)
                k += len(p)
                break
        else:
            strays += 1
            k += 1
    return parts, strays


def known(tokens):
    """True when the words are one to MAX_PARTS whole SENTENCES, with at most one
    stray word beside them.  The recogniser can only output our vocabulary, so
    background talk comes out as a jumble of those words - not as whole sentences."""
    tokens = [w for w in tokens if w not in NOISE]
    parts, strays = spot(tokens)
    matched = sum(len(p) for p in parts)
    return 1 <= len(parts) <= MAX_PARTS and strays <= 1 and matched >= 2 * strays


def sentence(result, min_conf):
    """Recogniser result -> (text to send, confidence, why it is dropped or "")."""
    ws = [w for w in result.get("result", []) if w["word"] not in NOISE]
    if not ws:
        return "", 0.0, "nothing"
    text = " ".join(w["word"] for w in ws)
    for wrong, right in MISHEARD_WORDS:
        text = (" " + text + " ").replace(" " + wrong + " ", " " + right + " ").strip()
    text = MISHEARD.get(text, text)
    conf = sum(w["conf"] for w in ws) / len(ws)
    if any(w["word"] == "stop" and w["conf"] >= STOP_CONF for w in ws):
        return "stop", max(w["conf"] for w in ws if w["word"] == "stop"), ""
    if not STRICT:
        return text, conf, "" if conf >= min_conf else "unclear"
    tokens = text.split()
    if not known(tokens):
        return text, conf, "not a CareBot sentence"
    if conf < CLEAR_WORDS.get(text, min_conf):
        return text, conf, "unclear"
    return " ".join(" ".join(p) for p in spot(tokens)[0]), conf, ""    # stray word left out


MODELS = {"big": "vosk-model-en-us-0.22-lgraph",     # 128 MB, clearly better with accents
          "small": "vosk-model-small-en-us-0.15"}    # 40 MB, lighter


def make_recogniser(free, size="big"):
    import vosk
    vosk.SetLogLevel(-1)
    model = vosk.Model(model_name=MODELS[size])
    if free:
        rec = vosk.KaldiRecognizer(model, RATE)
    else:
        rec = vosk.KaldiRecognizer(model, RATE, json.dumps(SENTENCES + ["[unk]"]))
    rec.SetWords(True)
    return rec


class Outbox(object):
    """Sends sentences to the robot.  People say "care bot ... come here" with a
    pause, and the recogniser hands over "care bot" first; answering that at once
    would make the robot talk (and the microphone go deaf) right over "come here".
    So a lone wake word is held for a moment and joined with what follows."""

    def __init__(self, robot):
        self.robot = robot
        self.held, self.held_t = None, 0.0

    def add(self, text, now):
        if self.held is not None:
            if not text.startswith(WAKE_ONLY):
                text = self.held + " " + text
            self.held = None
        elif text in WAKE_ONLY:
            self.held, self.held_t = text, now
            return "waiting for the rest..."
        return "%s -> %s" % (text, self.robot.hear(text))

    def tick(self, now, talking=False):
        """Send a held wake word once nothing more is coming."""
        if self.held is None or now - self.held_t < WAKE_HOLD_S:
            return
        if talking and now - self.held_t < 3 * WAKE_HOLD_S:
            return
        text, self.held = self.held, None
        print("%s  alone: %-28s         %s" % (time.strftime("%H:%M:%S"), '"%s"' % text, self.robot.hear(text)), flush=True)


def handle(rec, out, min_conf):
    text, conf, drop = sentence(json.loads(rec.Result()), min_conf)
    if text:
        print("%s  heard: %-28s (%.2f)  %s" % (time.strftime("%H:%M:%S"), '"%s"' % text, conf,
                                             "ignored (%s)" % drop if drop else out.add(text, time.monotonic())), flush=True)


def run_wav(path, rec, robot, min_conf):
    out = Outbox(robot)
    w = wave.open(path, "rb")
    if (w.getframerate(), w.getnchannels(), w.getsampwidth()) != (RATE, 1, 2):
        sys.exit("%s must be 16 kHz mono 16-bit" % path)
    while True:
        data = w.readframes(4000)
        if not data:
            break
        if rec.AcceptWaveform(data):
            handle(rec, out, min_conf)
    rec.AcceptWaveform(b"\0" * RATE)                 # half a second of silence ends the last sentence
    handle(rec, out, min_conf)
    out.tick(time.monotonic() + WAKE_HOLD_S)          # nothing followed a lone wake word


def run_mic(device, rec, robot, min_conf):
    import sounddevice as sd
    q = queue.Queue()
    out = Outbox(robot)
    was_deaf = False

    def audio(indata, frames, t, status):
        q.put(bytes(indata))

    with sd.RawInputStream(samplerate=RATE, blocksize=4000, dtype="int16", channels=1, device=device, callback=audio):
        print("[ears] listening on: %s" % sd.query_devices(device, "input")["name"], flush=True)
        print('[ears] say "care bot, come here", "thank you", "later", "help", "stop" ...  Ctrl+C to quit', flush=True)
        while True:
            data = q.get()
            if robot.deaf():
                was_deaf = True
                continue
            if was_deaf:                             # drop whatever was half-heard before the robot spoke
                rec.Reset()
                was_deaf = False
            if rec.AcceptWaveform(data):
                handle(rec, out, min_conf)
            elif out.held is not None:               # is the rest of the sentence being spoken?
                partial = json.loads(rec.PartialResult()).get("partial", "").split()
                out.tick(time.monotonic(), any(w not in NOISE for w in partial))


def main():
    ap = argparse.ArgumentParser(description="Listen on the laptop microphone and send sentences to CareBot.")
    ap.add_argument("--robot", default=os.environ.get("ROBOT_HOST", "10.10.10.10"), help="robot address (default: ROBOT_HOST or 10.10.10.10)")
    ap.add_argument("--device", default=None, help="microphone number or name (see --list)")
    ap.add_argument("--list", action="store_true", help="list microphones and exit")
    ap.add_argument("--wav", help="recognise a 16 kHz mono WAV file instead of the microphone")
    ap.add_argument("--dry", action="store_true", help="print what is heard but send nothing to the robot")
    ap.add_argument("--min-conf", type=float, default=0.5, help="ignore sentences recognised with less confidence")
    ap.add_argument("--small", action="store_true", help="use the small 40 MB model instead of the 128 MB one")
    ap.add_argument("--free", action="store_true", help="free dictation instead of the fixed CareBot vocabulary")
    a = ap.parse_args()
    if a.list:
        import sounddevice as sd
        print(sd.query_devices())
        return
    global STRICT
    STRICT = not a.free
    robot = Robot(a.robot, a.dry)
    rec = make_recogniser(a.free, "small" if a.small else "big")
    if a.wav:
        run_wav(a.wav, rec, robot, a.min_conf)
        return
    threading.Thread(target=robot.watch, daemon=True).start()
    device = int(a.device) if a.device and a.device.isdigit() else a.device
    try:
        run_mic(device, rec, robot, a.min_conf)
    except KeyboardInterrupt:
        print("\n[ears] stopped")


if __name__ == "__main__":
    main()
