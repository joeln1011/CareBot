"""Hardware-free tests for going back to the dispenser after a delivery.

Run: python -m unittest discover -s tests -v
"""
import ast
import math
import os
import sys
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import config as C
from dialog import Dialog, Talk, understand
from planner import Inputs, Planner, WHEEL_BASE_MM, WHEEL_CIRC_MM, wrap180
from voice import PHRASES, Announcer
import sim

# app.py starts hardware at import time: load just the two small methods under test.
with open(os.path.join(ROOT, "app.py"), encoding="utf-8") as f:
    _app = next(n for n in ast.parse(f.read()).body if isinstance(n, ast.ClassDef) and n.name == "App")
_ns = {}
exec(compile(ast.Module(body=[n for n in _app.body if isinstance(n, ast.FunctionDef)
                              and n.name in ("_spoken_state", "_test_mode")], type_ignores=[]), "app.py", "exec"), _ns)


def drive(pl, x, y, yaw, t, seconds, tof=2000.0, until=None):
    """Step the planner and move an ideal robot (no slip, no drift) as it commands."""
    dt, odo = 1.0 / C.CONTROL_HZ, 0.0
    end = t + seconds
    while t < end:
        l, r = pl.step(Inputs(t=t, running=True, tof_mm=tof, tof_age=0.0, x=x, y=y, yaw=yaw, odo_mm=odo, battery=9.0))
        if until is not None and until(pl):
            break
        vl, vr = l / 360.0 * WHEEL_CIRC_MM, r / 360.0 * WHEEL_CIRC_MM
        v, w = (vl + vr) / 2.0, math.degrees((vr - vl) / WHEEL_BASE_MM)
        nyaw = yaw + w * dt
        x += v * dt * math.cos(math.radians((yaw + nyaw) / 2.0))
        y += v * dt * math.sin(math.radians((yaw + nyaw) / 2.0))
        yaw, odo, t = wrap180(nyaw), odo + v * dt, t + dt
    return x, y, yaw, t


class PlannerReturnTest(unittest.TestCase):
    def setUp(self):
        self.pl = Planner(C)

    def test_drives_back_to_the_start_mark_and_faces_the_start_direction(self):
        self.pl.go_home(100.0, "The patient has the medicine -> driving back to the dispenser")
        x, y, yaw, t = drive(self.pl, 2000.0, 500.0, 20.0, 100.0, 120.0, until=lambda p: p.done_request)
        self.assertEqual((self.pl.state, self.pl.phase), ("HOME", ""))
        self.assertTrue(self.pl.done_request)
        self.assertLessEqual(math.hypot(x, y), C.HOME_ARRIVE_MM + 10)
        self.assertLessEqual(abs(yaw), C.HEADING_TOL + 1)
        self.assertEqual(self.pl.trials, [])                 # a return is not a timed delivery

    def test_the_run_ends_there_and_says_so(self):
        self.pl.go_home(100.0, "test")
        x, y, yaw, t = drive(self.pl, 800.0, 0.0, 0.0, 100.0, 60.0, until=lambda p: p.done_request)
        self.pl.clear_goal()                                 # what the app does on done_request
        self.pl.step(Inputs(t=t, running=False, tof_mm=2000.0, x=x, y=y, yaw=yaw))
        self.assertEqual(self.pl.state, "IDLE")
        self.assertIn("dispenser", self.pl.reason)
        self.assertFalse(self.pl.returning or self.pl.done_request)
        self.assertIsNone(self.pl.test_goal)

    def test_the_reasons_speak_of_the_dispenser_not_the_patient(self):
        self.pl.go_home(100.0, "The patient has the medicine -> driving back to the dispenser")
        self.assertIn("The patient has the medicine", self.pl.reason)     # the trigger is left as written
        seen = set()
        drive(self.pl, 1500.0, 0.0, 0.0, 100.1, 40.0, until=lambda p: seen.add(p.reason) or p.done_request)
        self.assertTrue(any("ispenser" in r for r in seen))
        self.assertFalse([r for r in seen if "atient" in r and "has the medicine" not in r])

    def test_stops_in_front_of_what_stands_behind_the_mark(self):
        # facing the mark 400 mm away with something 200 mm ahead: the dispenser itself
        self.pl.go_home(100.0, "test")
        self.pl.step(Inputs(t=100.0, running=True, tof_mm=200.0, x=400.0, y=0.0, yaw=180.0, battery=9.0))
        self.assertEqual((self.pl.state, self.pl.phase), ("HOME", "TURN"))
        self.assertIn("short of the start mark", self.pl.reason)

    def test_far_from_the_mark_a_blocked_way_is_not_the_dispenser(self):
        self.pl.go_home(100.0, "test")
        self.pl.step(Inputs(t=100.0, running=True, tof_mm=200.0, x=2000.0, y=0.0, yaw=180.0, battery=9.0))
        self.assertIn(self.pl.state, ("APPROACH", "AVOID"))  # steers or manoeuvres around it as usual
        self.assertFalse(self.pl.done_request)

    def test_a_new_call_on_the_way_back_goes_to_the_patient_again(self):
        self.pl.person_xy, self.pl.goal_seen_heading = (2500.0, 300.0), 10.0
        self.pl.go_home(100.0, "test")
        self.pl.step(Inputs(t=100.0, running=True, tof_mm=2000.0, x=2000.0, y=300.0, yaw=0.0, battery=9.0))
        self.assertEqual(self.pl.person_xy, (0.0, 0.0))      # heading for the mark
        self.pl.new_mission(101.0, "Call #2 from the watch")
        self.assertFalse(self.pl.returning)
        self.assertIsNone(self.pl.test_goal)
        self.assertEqual(self.pl.person_xy, (2500.0, 300.0))  # starts looking where the patient was
        self.assertEqual(self.pl.state, "SEARCH")

    def test_stop_ends_the_return(self):
        self.pl.go_home(100.0, "test")
        self.pl.clear_goal()
        self.assertFalse(self.pl.returning)
        self.assertIsNone(self.pl.test_goal)
        self.assertIsNone(self.pl.person_xy)

    def test_the_obstacle_test_still_ends_at_its_point(self):
        self.pl.set_test_goal(0.0, 0.0, 0.0, 600.0)
        drive(self.pl, 0.0, 0.0, 0.0, 100.0, 40.0, until=lambda p: p.state == "ARRIVED")
        self.assertEqual(self.pl.state, "ARRIVED")
        self.assertFalse(self.pl.done_request)

    def test_the_dashboard_is_told(self):
        i = Inputs(t=100.0, running=True, tof_mm=2000.0, x=1000.0, y=0.0, yaw=0.0, battery=9.0)
        self.assertFalse(self.pl.snapshot(i)["returning"])
        self.pl.go_home(100.0, "test")
        self.pl.step(i)
        s = self.pl.snapshot(i)
        self.assertTrue(s["returning"])
        self.assertEqual(s["home_rel"], [-1000, 0])


class SimReturnTest(unittest.TestCase):
    def check(self, world):
        res, pl = sim.run("return", world, seed=1, lidar=True, go_home=True)
        self.assertTrue(res["arrived"])
        self.assertTrue(res["home"], res["reason"])
        self.assertEqual(res["collisions"] + res["home_coll"], 0)
        self.assertLessEqual(res["home_mm"], 500)            # measured in the room, with wheel and IMU errors
        self.assertLessEqual(abs(res["home_deg"]), 25)

    def test_delivery_and_back_across_an_open_room(self):
        self.check(sim.World((2500, 800)))

    def test_back_around_a_box_to_a_cabinet_behind_the_mark(self):
        self.check(sim.with_dispenser(sim.World((2600, 0), rects=[(1000, -350, 1400, 350)])))


class DialogReturnTest(unittest.TestCase):
    def setUp(self):
        self.d = Dialog(C)
        self.d.open(100.0, 1)

    def step(self, t, speaking=False):
        return self.d.step(t, speaking, True, 1)

    def test_understands_being_sent_back(self):
        for text in ("go back", "You can go now", "CareBot, go home", "go back to the dispenser", "go away"):
            self.assertEqual(understand(text)[0], "GO_HOME", text)
        self.assertEqual(understand("No thank you")[0], "LATER")
        self.assertEqual(understand("come back here")[0], "CALL")

    def test_thank_you_sends_the_robot_back_once_the_room_is_quiet(self):
        self.d.hear(105.0, "Thank you")
        self.assertEqual(self.step(106.0, speaking=True), [])              # still saying "you're welcome"
        self.assertEqual(self.step(106.0 + C.RETURN_DELAY_S - 0.5), [])    # the patient may still be speaking
        self.assertEqual(self.step(106.0 + C.RETURN_DELAY_S + 0.5), [("home",)])
        self.assertFalse(self.d.listening)                                 # the conversation is over
        self.assertIn("confirmed", self.d.status)
        self.assertIn("sent back", self.d.status)
        self.assertEqual(self.step(200.0), [])                             # only once

    def test_talking_on_keeps_the_robot_there(self):
        self.d.hear(105.0, "Thank you")
        self.d.hear(108.0, "what is it?")
        self.assertEqual(self.step(105.5 + C.RETURN_DELAY_S), [])
        self.assertEqual(self.step(108.5 + C.RETURN_DELAY_S), [("home",)])

    def test_no_return_without_a_confirmation(self):
        self.d.hear(105.0, "later")
        self.assertNotIn(("home",), self.step(200.0))
        self.d.open(300.0, 1)
        acts = self.step(301.0) + self.step(300.0 + 3 * C.VOICE_REPLY_WAIT_S) + self.step(300.0 + 9 * C.VOICE_REPLY_WAIT_S)
        self.assertNotIn(("home",), acts)                                  # silence: it waits, the caregiver is told

    def test_can_be_switched_off(self):
        cfg = types.SimpleNamespace(**{k: getattr(C, k) for k in dir(C) if k.isupper()})
        cfg.RETURN_HOME = False
        d = Dialog(cfg)
        d.open(100.0, 1)
        d.hear(105.0, "Thank you")
        self.assertEqual(d.step(200.0, False, True, 1), [])

    def test_go_back_after_thanks_is_a_confirmed_delivery(self):
        self.assertEqual(self.d.hear(105.0, "Thank you, you can go"), [("home",)])
        self.assertIn("confirmed", self.d.status)
        self.assertEqual(self.d.snapshot(106.0)["alerts"], [])

    def test_sent_away_before_taking_it_tells_the_caregiver(self):
        self.assertEqual(self.d.hear(105.0, "go away"), [("home",)])
        self.assertIn("not confirmed", self.d.status)
        self.assertEqual([a["kind"] for a in self.d.snapshot(106.0)["alerts"]], ["declined"])
        self.assertFalse(self.d.listening)

    def test_needs_the_wake_word_when_not_with_the_patient(self):
        d = Dialog(C)
        self.assertEqual(d.hear(1.0, "go back", source="mic"), [])
        self.assertEqual(d.hear(2.0, "CareBot, go back", source="mic"), [("home",)])
        self.assertEqual(d.snapshot(3.0)["alerts"], [])


class VoiceReturnTest(unittest.TestCase):
    def test_the_sentence_exists(self):
        self.assertIn("going_back", PHRASES)

    def test_driving_back_is_not_following_the_patient(self):
        a = Announcer()
        a.step(0.0, False, "IDLE", 0)
        self.assertEqual(a.step(1.0, True, "SEARCH", 1), ["on_my_way"])
        self.assertEqual(a.step(5.0, True, "ARRIVED", 1), ["arrived"])
        self.assertEqual(a.step(12.0, True, "RETURN", 1), [])
        self.assertEqual(a.step(20.0, True, "STUCK", 1), ["blocked"])      # still says when it cannot get through
        self.assertEqual(a.step(26.0, True, "RETURN", 1), [])
        self.assertEqual(a.step(40.0, True, "HOME", 1), [])
        self.assertEqual(a.step(41.0, False, "IDLE", 1), [])

    def test_leaving_ends_the_conversation(self):
        talk = Talk(C)
        talk.step(0.0, False, "IDLE", 0)
        talk.step(1.0, True, "ARRIVED", 1)
        self.assertTrue(talk.dialog.listening)
        talk.leave()                                                       # the dashboard's button
        talk.say(2.0, "going_back")
        self.assertFalse(talk.dialog.listening)
        self.assertEqual(talk.snapshot(3.0)["log"][-1][2], PHRASES["going_back"])
        self.assertEqual(talk.step(60.0, True, "RETURN", 1), [])           # no "are you there?" from a robot that left


class AppGlueTest(unittest.TestCase):
    def app(self, state, returning=False, test_goal=None):
        return types.SimpleNamespace(planner=types.SimpleNamespace(state=state, returning=returning, test_goal=test_goal))

    def test_state_for_the_voice_and_the_watch(self):
        spoken = _ns["_spoken_state"]
        self.assertEqual(spoken(self.app("APPROACH")), "APPROACH")
        self.assertEqual(spoken(self.app("APPROACH", True, (0, 0))), "RETURN")
        self.assertEqual(spoken(self.app("AVOID", True, (0, 0))), "RETURN")
        self.assertEqual(spoken(self.app("STUCK", True, (0, 0))), "STUCK")
        self.assertEqual(spoken(self.app("HOME", True, (0, 0))), "HOME")

    def test_only_the_obstacle_test_is_test_mode(self):
        test_mode = _ns["_test_mode"]
        self.assertTrue(test_mode(self.app("APPROACH", False, (2000, 0))))
        self.assertFalse(test_mode(self.app("APPROACH", True, (0, 0))))
        self.assertFalse(test_mode(self.app("APPROACH")))


if __name__ == "__main__":
    unittest.main()
