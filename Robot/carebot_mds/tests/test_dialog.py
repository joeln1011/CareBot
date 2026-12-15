"""Hardware-free tests for the conversation: what the robot answers and when.

Run: python -m unittest discover -s tests -v
"""
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import config as C
from dialog import Dialog, Talk, understand
from voice import PHRASES


def says(actions):
    return [a[1] for a in actions if a[0] == "say"]


class UnderstandTest(unittest.TestCase):
    CASES = [
        ("Thank you", "TAKEN"), ("I took it.", "TAKEN"), ("got it", "TAKEN"),
        ("No thank you", "LATER"), ("not now", "LATER"), ("Maybe later", "LATER"), ("I don't want it", "LATER"),
        ("not yet", "LATER"), ("I haven't taken it", "NOT_YET"),
        ("What is it?", "WHAT"), ("what medicine is this", "WHAT"), ("What?", "REPEAT"), ("Say that again", "REPEAT"),
        ("Help!", "HELP"), ("I don't feel well", "HELP"), ("call the nurse", "HELP"),
        ("STOP", "STOP"), ("please stop", "STOP"),
        ("come here", "CALL"), ("I need my medicine", "CALL"),
        ("yes", "YES"), ("okay", "YES"), ("who are you", "WHO"), ("hello", "HELLO"),
        ("the weather is nice", None), ("", None),
    ]

    def test_intents(self):
        for text, want in self.CASES:
            self.assertEqual(understand(text)[0], want, text)

    def test_wake_word(self):
        self.assertEqual(understand("CareBot, come here")[:2], ("CALL", True))
        self.assertEqual(understand("hey care bot come here")[:2], ("CALL", True))
        self.assertEqual(understand("come here")[:2], ("CALL", False))
        self.assertEqual(understand("Care Bot")[0:2], (None, True))
        self.assertEqual(understand("care bot")[2], [])
        self.assertEqual(understand("hey care bot"), (None, True, []))      # not a "hello"
        self.assertEqual(understand("hello care bot")[:2], ("HELLO", True))


class DialogTest(unittest.TestCase):
    def setUp(self):
        self.d = Dialog(C)

    def arrive(self, t=100.0, mission=1):
        self.d.open(t, mission)

    def step(self, t, speaking=False, running=True, mission=1):
        return self.d.step(t, speaking, running, mission)

    # ---- before the robot is with the patient
    def test_ignores_talk_without_the_wake_word(self):
        self.assertEqual(self.d.hear(1.0, "come here"), [])
        self.assertEqual(self.d.hear(2.0, "thank you"), [])
        self.assertIn("ignored", self.d.log[-1][2])

    def test_wake_word_calls_the_robot(self):
        self.assertEqual(self.d.hear(1.0, "CareBot, come here"), [("call",)])

    def test_wake_word_alone_opens_a_short_attention_window(self):
        self.assertEqual(says(self.d.hear(1.0, "CareBot")), ["listening"])
        self.assertEqual(self.d.hear(3.0, "come here"), [("call",)])
        self.assertEqual(self.d.hear(3.0 + C.VOICE_ATTENTION_S + 1, "come here"), [])

    def test_stop_and_help_always_work(self):
        acts = self.d.hear(1.0, "stop")
        self.assertEqual(acts[0], ("stop",))
        self.assertEqual(says(acts), ["stopping"])
        self.assertEqual(says(self.d.hear(2.0, "help me")), ["calling_caregiver"])
        self.assertEqual([a["kind"] for a in self.d.snapshot(3.0)["alerts"]], ["help"])
        self.d.ack()
        self.assertEqual(self.d.snapshot(3.0)["alerts"], [])

    # ---- the delivery conversation
    def test_thank_you_confirms_the_delivery(self):
        self.arrive()
        self.assertTrue(self.d.listening)
        self.assertEqual(says(self.d.hear(105.0, "Thank you")), ["welcome"])
        self.assertEqual(self.d.state, "DONE")
        self.assertIn("confirmed", self.d.status)
        self.assertEqual(says(self.d.hear(110.0, "thanks")), ["welcome_short"])
        self.assertEqual(says(self.step(400.0)), [])        # no nudges after a confirmed delivery

    def test_yes_then_taken(self):
        self.arrive()
        self.assertEqual(says(self.d.hear(104.0, "okay")), ["take_it"])
        self.assertEqual(self.d.state, "WAIT_REPLY")
        self.assertEqual(says(self.d.hear(120.0, "I took it")), ["welcome"])

    def test_what_is_it_and_repeat(self):
        self.arrive()
        self.assertEqual(says(self.d.hear(104.0, "what is it?")), ["medicine_info"])
        self.assertEqual(says(self.d.hear(108.0, "what?")), ["medicine_info"])

    def test_repeat_right_after_arrival_repeats_the_greeting(self):
        self.arrive()
        self.assertEqual(says(self.d.hear(104.0, "pardon?")), ["arrived"])

    def test_not_understood_only_twice(self):
        self.arrive()
        self.assertEqual(says(self.d.hear(104.0, "purple elephants")), ["not_understood"])
        self.assertEqual(says(self.d.hear(106.0, "purple elephants")), ["not_understood"])
        self.assertEqual(says(self.d.hear(108.0, "purple elephants")), [])

    def test_silence_nudges_once_then_alerts(self):
        self.arrive(100.0)
        self.assertEqual(self.step(103.0, speaking=True), [])            # greeting still playing
        self.assertEqual(self.step(103.0 + C.VOICE_REPLY_WAIT_S - 1), [])
        t = 103.0 + C.VOICE_REPLY_WAIT_S + 1
        self.assertEqual(says(self.step(t)), ["are_you_there"])
        self.assertEqual(self.step(t + 1), [])
        self.assertEqual(says(self.step(t + C.VOICE_REPLY_WAIT_S + 1)), ["no_response"])
        self.assertEqual([a["kind"] for a in self.d.snapshot(t + 60)["alerts"]], ["no_response"])
        self.assertEqual(self.step(t + 500), [])                         # and then it stays quiet
        self.assertEqual(says(self.d.hear(t + 600, "thank you")), ["welcome"])   # a late answer still counts

    def test_later_reminds_then_alerts_after_too_many(self):
        self.arrive(100.0)
        t = 105.0
        for n in range(C.VOICE_MAX_REMINDERS):
            self.assertEqual(says(self.d.hear(t, "later")), ["later"])
            self.assertEqual(self.d.state, "LATER")
            self.assertEqual(self.step(t + C.VOICE_REMIND_S - 5), [])
            t += C.VOICE_REMIND_S + 1
            self.assertEqual(says(self.step(t)), ["reminder"])
            self.assertEqual(self.d.state, "WAIT_REPLY")
            t += 3
        self.assertEqual(says(self.d.hear(t, "no")), ["no_response"])
        self.assertEqual([a["kind"] for a in self.d.snapshot(t)["alerts"]], ["declined"])

    def test_yes_after_later_offers_it_again(self):
        self.arrive()
        self.d.hear(105.0, "not now")
        self.assertEqual(says(self.d.hear(140.0, "okay, yes")), ["take_it"])
        self.assertEqual(self.d.state, "WAIT_REPLY")
        self.assertEqual(self.step(105.0 + C.VOICE_REMIND_S + 1, speaking=True), [])   # reminder was cancelled

    def test_help_during_delivery(self):
        self.arrive()
        acts = self.d.hear(104.0, "I don't feel well")
        self.assertEqual(acts, [("say", "calling_caregiver", True)])
        self.assertEqual(self.d.status, "asked for help")
        self.assertEqual(self.step(104.0 + 10 * C.VOICE_REPLY_WAIT_S), [])   # no "are you there" after that

    def test_stop_button_or_new_call_ends_the_conversation(self):
        self.arrive()
        self.assertEqual(self.step(101.0, running=False), [])
        self.assertFalse(self.d.listening)
        self.arrive(200.0, mission=2)
        self.step(201.0, mission=3)
        self.assertFalse(self.d.listening)

    def test_robot_does_not_answer_its_own_voice(self):
        self.arrive()
        self.assertEqual(self.d.hear(101.0, "thank you", source="mic", speaking=True), [])
        self.assertEqual(self.d.state, "WAIT_REPLY")

    def test_microphone_chatter_is_ignored_quietly(self):
        self.assertEqual(self.d.hear(1.0, "the", source="mic"), [])            # stray word
        self.assertEqual(self.d.hear(2.0, "thank you", source="mic"), [])      # idle, no wake word
        self.assertEqual(len(self.d.log), 0)                                   # and nothing in the log
        self.assertEqual(self.d.hear(3.0, "stop", source="mic")[0], ("stop",)) # stop still works
        self.assertEqual(self.d.hear(4.0, "care bot come here", source="mic"), [("call",)])
        self.arrive()
        self.assertEqual(self.d.hear(101.0, "the", source="mic"), [])          # no "sorry?" for a cough
        self.assertEqual(says(self.d.hear(102.0, "thank you", source="mic")), ["welcome"])

    def test_every_reply_has_a_sentence_and_a_clip(self):
        import re
        with open(os.path.join(ROOT, "dialog.py"), encoding="utf-8") as f:
            keys = set(re.findall(r'_say\("([a-z_]+)"', f.read()))
        self.assertGreater(len(keys), 8)
        for key in keys:
            self.assertIn(key, PHRASES)
            self.assertTrue(os.path.exists(os.path.join(ROOT, "voice", key + ".mp3")), "missing clip: " + key)


class FakeVoice(object):
    def __init__(self):
        self.busy, self.said = False, []

    def say(self, key, urgent=False):
        self.said.append(key)
        return True


class TalkTest(unittest.TestCase):
    def setUp(self):
        self.v = FakeVoice()
        self.talk = Talk(C, self.v)
        self.talk.step(0.0, False, "IDLE", 0)

    def test_full_delivery(self):
        self.talk.hear("CareBot, come here")
        self.assertEqual(self.talk.step(1.0, False, "IDLE", 0), ["call"])
        self.assertEqual(self.talk.step(1.1, True, "SEARCH", 1), [])
        self.assertEqual(self.v.said, ["on_my_way"])
        self.talk.step(9.0, True, "ARRIVED", 1)
        self.assertEqual(self.v.said[-1], "arrived")
        self.assertTrue(self.talk.dialog.listening)
        self.talk.hear("thank you")
        self.talk.step(12.0, True, "ARRIVED", 1)
        self.assertEqual(self.v.said[-1], "welcome")
        who = [w for _, w, _ in self.talk.snapshot(13.0)["log"]]
        self.assertEqual(who, ["patient", "robot", "robot", "patient", "robot"])

    def test_stop_by_voice(self):
        self.talk.step(1.0, True, "APPROACH", 1)
        self.talk.hear("stop!")
        self.assertEqual(self.talk.step(2.0, True, "APPROACH", 1), ["stop"])
        self.assertEqual(self.v.said[-1], "stopping")

    def test_works_without_a_speaker(self):
        talk = Talk(C)
        talk.step(0.0, False, "IDLE", 0)
        talk.step(1.0, True, "ARRIVED", 1)
        talk.hear("later")
        talk.step(2.0, True, "ARRIVED", 1)
        self.assertEqual(talk.snapshot(3.0)["log"][-1][2], PHRASES["later"])


if __name__ == "__main__":
    unittest.main()
