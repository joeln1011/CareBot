"""Record CareBot's sentences as natural-voice clips (run on a laptop, needs internet).

    pip install edge-tts
    python tools/make_voice.py            # make the clips that are missing
    python tools/make_voice.py --all      # re-make every clip (after changing the voice)

Reads the sentences from PHRASES in voice.py and writes voice/<key>.mp3.  The
robot decodes them once and plays them offline.  After adding a sentence to
PHRASES, run this and deploy the voice/ folder with the rest of the code.
"""
import argparse
import asyncio
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from voice import PHRASES                               # noqa: E402

VOICE = "en-US-AvaNeural"   # warm, natural; try en-US-JennyNeural or en-US-EmmaNeural
RATE = "-10%"               # a little slower than normal speech
PITCH = "-2Hz"              # slightly lower = softer


async def main(redo):
    import edge_tts
    out = os.path.join(ROOT, "voice")
    os.makedirs(out, exist_ok=True)
    for key, text in sorted(PHRASES.items()):
        path = os.path.join(out, key + ".mp3")
        if os.path.exists(path) and not redo:
            print("kept ", key)
            continue
        await edge_tts.Communicate(text, VOICE, rate=RATE, pitch=PITCH).save(path)
        print("made ", key, "-", text)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--all", action="store_true", help="re-make clips that already exist")
    asyncio.run(main(ap.parse_args().all))
