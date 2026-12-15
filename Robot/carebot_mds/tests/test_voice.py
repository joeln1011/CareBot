"""Hardware-free tests for what the robot says and when.

Run: python -m unittest discover -s tests -v
"""
import os
import sys
import tempfile
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from voice import ON_ENTER, PHRASES, Announcer, Voice, find_usb_card


class AnnouncerTest(unittest.TestCase):
    def setUp(self):
        self.a = Announcer()
        self.a.step(0.0, False, "IDLE", 0)

    def test_idle_says_nothing(self):
        for k in range(1, 50):
            self.assertEqual(self.a.step(k * 0.1, False, "IDLE", 0), [])

    def test_new_call_then_arrival(self):
        self.assertEqual(self.a.step(1.0, True, "SEARCH", 1), ["on_my_way"])
        self.assertEqual(self.a.step(1.1, True, "SEARCH", 1), [])
        self.assertEqual(self.a.step(5.0, True, "APPROACH", 1), [])
        self.assertEqual(self.a.step(9.0, True, "ARRIVED", 1), ["arrived"])
        self.assertEqual(self.a.step(9.1, True, "ARRIVED", 1), [])

    def test_arrival_greeting_once_per_delivery(self):
        self.a.step(1.0, True, "SEARCH", 1)
        self.assertEqual(self.a.step(9.0, True, "ARRIVED", 1), ["arrived"])
        self.a.step(20.0, True, "APPROACH", 1)          # patient stepped away, robot follows
        self.assertEqual(self.a.step(25.0, True, "ARRIVED", 1), [])
        self.assertEqual(self.a.step(60.0, True, "SEARCH", 2), ["on_my_way"])   # called again
        self.assertEqual(self.a.step(70.0, True, "ARRIVED", 2), ["arrived"])

    def test_following_a_patient_who_walked_away_is_said(self):
        self.a.step(1.0, True, "SEARCH", 1)
        self.a.step(9.0, True, "ARRIVED", 1)
        self.assertEqual(self.a.step(20.0, True, "APPROACH", 1), ["following"])
        self.assertEqual(self.a.step(25.0, True, "ARRIVED", 1), [])      # no second greeting
        self.assertEqual(self.a.step(30.0, True, "SEARCH", 1), [])       # off again at once: not said so soon
        self.a.step(35.0, True, "ARRIVED", 1)
        self.assertEqual(self.a.step(60.0, True, "APPROACH", 1), ["following"])

    def test_a_new_call_or_the_obstacle_test_is_not_following(self):
        self.a.step(1.0, True, "SEARCH", 1)
        self.a.step(9.0, True, "ARRIVED", 1)
        self.assertEqual(self.a.step(60.0, True, "SEARCH", 2), ["on_my_way"])
        b = Announcer()
        b.step(0.0, False, "IDLE", 0)
        b.step(5.0, True, "ARRIVED", 0, test_mode=True)
        self.assertEqual(b.step(9.0, True, "APPROACH", 0, test_mode=True), [])

    def test_blocked_and_lost_are_not_repeated_too_soon(self):
        self.a.step(1.0, True, "SEARCH", 1)
        self.assertEqual(self.a.step(5.0, True, "STUCK", 1), ["blocked"])
        self.a.step(8.0, True, "AVOID", 1)
        self.assertEqual(self.a.step(10.0, True, "STUCK", 1), [])
        self.a.step(12.0, True, "AVOID", 1)
        self.assertEqual(self.a.step(5.0 + ON_ENTER["STUCK"][1] + 1, True, "STUCK", 1), ["blocked"])
        self.assertEqual(self.a.step(100.0, True, "LOST", 1), ["cant_see"])

    def test_obstacle_test_is_silent_except_safety_stop(self):
        self.assertEqual(self.a.step(1.0, True, "APPROACH", 0, test_mode=True), [])
        self.assertEqual(self.a.step(5.0, True, "ARRIVED", 0, test_mode=True), [])
        self.assertEqual(self.a.step(6.0, True, "STUCK", 0, test_mode=True), [])
        self.assertEqual(self.a.step(7.0, True, "HALTED", 0, test_mode=True), ["halted"])

    def test_safety_stop_is_announced_even_when_run_ends(self):
        self.a.step(1.0, True, "APPROACH", 1)
        self.assertEqual(self.a.step(2.0, False, "HALTED", 1), ["halted"])

    def test_stop_button_silences_and_resets(self):
        self.a.step(1.0, True, "SEARCH", 1)
        self.a.step(9.0, True, "ARRIVED", 1)
        self.assertEqual(self.a.step(10.0, False, "ARRIVED", 1), [])   # Stop pressed: planner state lingers
        self.assertEqual(self.a.state, "IDLE")

    def test_every_announced_key_has_a_sentence(self):
        for key, _ in ON_ENTER.values():
            self.assertIn(key, PHRASES)
        for key in ("on_my_way", "arrived", "following", "hello"):
            self.assertIn(key, PHRASES)


class VoiceTest(unittest.TestCase):
    def test_every_sentence_has_a_clip(self):
        for key in PHRASES:
            self.assertTrue(os.path.exists(os.path.join(ROOT, "voice", key + ".mp3")), "missing clip: " + key)

    def test_find_usb_card(self):
        with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as f:
            f.write(" 0 [ALSA           ]: bcm2835_alsa - bcm2835 ALSA\n"
                    "                      bcm2835 ALSA\n"
                    " 1 [P10S           ]: USB-Audio - P10S\n"
                    "                      MV-SILICON P10S at usb-3f980000.usb-1.3, full speed\n")
        try:
            self.assertEqual(find_usb_card(f.name), 1)
            self.assertIsNone(find_usb_card(f.name + ".missing"))
        finally:
            os.unlink(f.name)

    def test_say_ignores_unknown_and_muted(self):
        v = Voice(ROOT, enabled=True)                   # thread not started: nothing is played
        self.assertFalse(v.say("no_such_phrase"))
        self.assertTrue(v.say("hello"))
        self.assertTrue(v.say("hello"))                 # same sentence is not queued twice
        self.assertEqual(list(v._q), ["hello"])
        self.assertTrue(v.say("arrived", urgent=True))  # urgent drops what was waiting
        self.assertEqual(list(v._q), ["arrived"])
        v.enabled = False
        self.assertFalse(v.say("hello"))


if __name__ == "__main__":
    unittest.main()
