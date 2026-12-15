"""Hardware-free tests for the laptop listener's filtering (no microphone, no model).

Run: python -m unittest discover -s tests -v
"""
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from dialog import understand
from laptop_ears import MISHEARD, SENTENCES, WAKE_HOLD_S, Outbox, known, sentence


def result(text, conf=1.0):
    return {"result": [{"word": w, "conf": conf} for w in text.split()]}


class EarsTest(unittest.TestCase):
    def test_whole_sentences_pass(self):
        for text in ("thanks", "thank you", "care bot come here", "hey care bot", "okay later",
                     "care bot thank you", "i don't feel well", "stop", "call the nurse"):
            self.assertTrue(known(text.split()), text)

    def test_noise_words_do_not_spoil_a_sentence(self):
        self.assertEqual(sentence(result("the care bot"), 0.5), ("care bot", 1.0, ""))
        self.assertEqual(sentence(result("the thank you the"), 0.5)[::2], ("thank you", ""))
        self.assertEqual(sentence(result("the"), 0.5)[2], "nothing")
        self.assertEqual(sentence(result("who are you here"), 0.5)[::2], ("who are you", ""))   # one stray word

    def test_jumbled_background_talk_is_dropped(self):
        for text in ("hey say to me please to me the nurse", "is okay", "this is", "the here the",
                     "the well are is", "it this is not need that", "me don't", "maybe the",
                     "the you that is it feel the you it", "thank no the", "the call the"):
            self.assertFalse(known(text.split()), text)
            self.assertEqual(sentence(result(text), 0.5)[2], "not a CareBot sentence")

    def test_too_many_sentences_in_a_row_is_chatter(self):
        self.assertFalse(known("yes no later okay".split()))

    def test_a_clear_stop_always_gets_through(self):
        self.assertEqual(sentence(result("don't thank you the the stop"), 0.5)[::2], ("stop", ""))
        self.assertEqual(sentence(result("is it stop", 0.6), 0.5)[2], "not a CareBot sentence")   # unclear: no

    def test_unclear_words(self):
        self.assertEqual(sentence(result("later", 0.69), 0.5)[2], "")           # was dropped at 0.8 before
        self.assertEqual(sentence(result("no", 0.55), 0.5)[2], "")
        self.assertEqual(sentence(result("hey care bot", 0.43), 0.5)[2], "unclear")
        self.assertEqual(sentence(result("help", 0.63), 0.5)[2], "unclear")     # a false "help" alerts the caregiver
        self.assertEqual(sentence(result("help", 0.9), 0.5)[2], "")
        self.assertEqual(sentence({"result": [{"word": "[unk]", "conf": 1.0}]}, 0.5)[2], "nothing")

    def test_misheard_is_corrected(self):
        self.assertEqual(sentence(result("thank"), 0.5)[0], "thanks")
        for right in MISHEARD.values():
            self.assertTrue(known(right.split()), right)

    def test_the_robot_understands_every_sentence_it_can_hear(self):
        for text in SENTENCES:
            intent, woke, _ = understand(text)
            self.assertTrue(intent or woke, "dialog.py has no meaning for: " + text)


class FakeRobot(object):
    def __init__(self):
        self.got = []

    def hear(self, text):
        self.got.append(text)
        return "sent"


class OutboxTest(unittest.TestCase):
    def setUp(self):
        self.robot = FakeRobot()
        self.out = Outbox(self.robot)

    def test_wake_word_then_pause_then_command_is_one_sentence(self):
        self.out.add("care bot", 10.0)
        self.assertEqual(self.robot.got, [])                 # held: the robot must not talk over "come here"
        self.out.tick(10.5)
        self.out.add("come here", 11.2)
        self.assertEqual(self.robot.got, ["care bot come here"])

    def test_lone_wake_word_is_sent_after_the_wait(self):
        self.out.add("hey care bot", 10.0)
        self.out.tick(10.0 + WAKE_HOLD_S - 0.1)
        self.assertEqual(self.robot.got, [])
        self.out.tick(10.0 + WAKE_HOLD_S + 0.1, talking=True)    # still speaking: keep waiting
        self.assertEqual(self.robot.got, [])
        self.out.tick(10.0 + WAKE_HOLD_S + 0.6)
        self.assertEqual(self.robot.got, ["hey care bot"])
        self.out.tick(99.0)
        self.assertEqual(self.robot.got, ["hey care bot"])

    def test_waiting_ends_even_if_noise_looks_like_talking(self):
        self.out.add("care bot", 10.0)
        self.out.tick(10.0 + 3 * WAKE_HOLD_S + 0.1, talking=True)
        self.assertEqual(self.robot.got, ["care bot"])

    def test_ordinary_sentences_go_straight_through(self):
        self.out.add("care bot come here", 1.0)
        self.out.add("stop", 2.0)
        self.assertEqual(self.robot.got, ["care bot come here", "stop"])

    def test_wake_word_said_twice(self):
        self.out.add("care bot", 1.0)
        self.out.add("care bot come here", 2.0)
        self.assertEqual(self.robot.got, ["care bot come here"])


if __name__ == "__main__":
    unittest.main()
