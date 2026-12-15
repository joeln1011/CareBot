"""Hardware-free regressions for stalled avoidance and power recovery.

Run: python -m unittest discover -s tests -v
"""
import ast
import os
import sys
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import config as C
from planner import Inputs, Planner, Target

# app.py starts hardware at import time. Load its real diagnostic method only.
with open(os.path.join(ROOT, "app.py"), encoding="utf-8") as f:
    tree = ast.parse(f.read())
app_class = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "App")
method = next(n for n in app_class.body if isinstance(n, ast.FunctionDef) and n.name == "_check_wheels")
namespace = {"C": C}
exec(compile(ast.Module(body=[method], type_ignores=[]), "app.py", "exec"), namespace)
check_wheels = namespace["_check_wheels"]


class AvoidanceRecovery(unittest.TestCase):
    def setUp(self):
        self.planner = Planner(C)
        self.planner._enter_avoid(Inputs(t=100, tof_mm=300), 100, True, 300, False, "test")

    def step(self, t, **kw):
        return self.planner.step(Inputs(t=t, running=True, tof_mm=300, **kw))

    def test_scan_start_cannot_turn_forever(self):
        self.assertNotEqual(self.step(100), (0, 0))
        self.assertEqual(self.step(100 + C.TURN_TIMEOUT_S + .1), (0, 0))
        self.assertEqual(self.planner.phase, "SCAN")
        self.assertIn("Couldn't turn", self.planner.reason)

    def test_gap_turn_times_out_and_rescans_after_wait(self):
        self.planner.phase = "TURN"
        self.planner._p.update(heading=90, rel=90)
        self.step(100)
        self.assertEqual(self.step(109), (0, 0))
        self.assertEqual(self.planner.state, "STUCK")
        self.step(110)
        self.step(116)
        self.assertEqual((self.planner.state, self.planner.phase), ("AVOID", "SCAN_GOTO"))
        self.step(117)
        self.assertEqual(self.planner._p["goto_t"], 117)

    def test_successful_gap_turn_enters_detour(self):
        self.planner.phase = "TURN"
        self.planner._p.update(heading=90, rel=90)
        self.step(100)
        self.assertEqual(self.step(102, yaw=90), (0, 0))
        self.assertEqual(self.planner.phase, "DETOUR")

    def test_power_pause_does_not_consume_turn_timeout(self):
        self.step(100)
        self.assertEqual(self.step(101, undervolt=True), (0, 0))
        self.assertEqual(self.step(120, undervolt=True), (0, 0))
        self.assertEqual(self.step(121), (0, 0))
        self.assertNotEqual(self.step(123), (0, 0))
        self.assertEqual(self.planner.phase, "SCAN_GOTO")
        self.assertFalse(self.planner.power_paused)
        self.step(131)
        self.assertEqual(self.planner.phase, "SCAN")

    def test_stop_during_pause_clears_recovery(self):
        self.step(100, undervolt=True)
        self.assertEqual(self.planner.step(Inputs(t=101, running=False)), (0, 0))
        self.assertFalse(self.planner.power_paused)
        self.assertIsNone(self.planner._power_pause_t)

    def test_no_motion_simulation_keeps_planning_during_power_dip(self):
        self.step(100, motors_on=False, undervolt=True)
        self.assertFalse(self.planner.power_paused)

    def test_no_motion_simulation_is_not_taken_for_blocked_wheels(self):
        def drive(**kw):
            p = Planner(C)
            for k in range(45):                                    # 4.5 s of "driving", the wheels not moving
                t = 100 + .1 * k
                p.step(Inputs(t=t, running=True, tof_mm=2000, target=Target(t, 0, 0, .9, 2500), **kw))
            return p
        dry = drive(motors_on=False)
        self.assertEqual(dry.state, "APPROACH")
        self.assertFalse(any("blocked" in e[3] for e in dry.events))
        self.assertTrue(any("blocked" in e[3] for e in drive().events))

    def test_switching_the_motors_on_after_start_is_not_a_stall(self):
        p, events = Planner(C), lambda p: [e[3] for e in p.events]
        def go(t, **kw):
            p.step(Inputs(t=t, running=True, tof_mm=2000, target=Target(t, 0, 0, .9, 2500), **kw))
        for k in range(50):                                    # Start pressed, Motors still off for 5 s
            go(100 + .1 * k, motors_on=False)
        for k in range(15):                                    # switched on: the wheels need a moment
            go(105 + .1 * k)
        self.assertEqual(p.state, "APPROACH")
        self.assertFalse(any("blocked" in e for e in events(p)))
        for k in range(15):                                    # ...but 2 s with them on and no movement is one
            go(106.5 + .1 * k)
        self.assertTrue(any("blocked" in e for e in events(p)))

    def test_no_motion_simulation_says_why_a_turn_did_not_happen(self):
        self.step(100, motors_on=False)
        self.step(100 + C.TURN_TIMEOUT_S + .1, motors_on=False)
        self.assertIn("Motors are switched off", self.planner.reason)
        self.assertNotIn("blocked", self.planner.reason)

    def test_call_keeps_map_and_updates_path_to_new_sighting(self):
        p = Planner(C)
        p.step(Inputs(t=100, running=True, motors_on=False, tof_mm=300,
                      target=Target(100, 0, 0, .9, 2500)))
        self.assertTrue(p.path)
        old_path, old_map = list(p.path), list(p.map.pts)
        p.new_mission(101, "watch call")
        self.assertEqual(p.path, old_path)
        self.assertEqual(p.map.pts, old_map)
        p.step(Inputs(t=102, running=True, motors_on=False, tof_mm=300,
                      target=Target(102, 25, 25, .9, 2500)))
        self.assertTrue(p.path)
        self.assertNotEqual(p.path, old_path)

    def test_existing_power_policy_and_safety_stops(self):
        for overrides in ({"battery": 19}, {"tilt": 30}):
            p = Planner(C)
            self.assertEqual(p.step(Inputs(t=100, running=True, **overrides)), (0, 0))
            self.assertEqual(p.state, "HALTED")
        self.step(100, battery=5.8)
        self.assertFalse(self.planner.power_paused)  # preserve user's warning-only policy


class WheelWarnings(unittest.TestCase):
    def setUp(self):
        self.app = types.SimpleNamespace(
            drive=types.SimpleNamespace(enabled=True, left=-60, right=60),
            _cmd_since=None, _enc_change_t=100, battery=9.0, errors={})

    def test_stationary_turn_warns_without_claiming_a_dead_battery(self):
        check_wheels(self.app, 100)
        check_wheels(self.app, 102)
        self.assertNotIn("wheels", self.app.errors)
        check_wheels(self.app, 104)
        self.assertIn("no encoder movement", self.app.errors["wheels"])
        self.assertIn("9.0 V", self.app.errors["wheels"])
        self.assertIn("blocked wheels", self.app.errors["wheels"])

    def test_warning_clears_when_stopped_disabled_or_moving(self):
        for recovery in ("stop", "disable", "move"):
            self.setUp()
            check_wheels(self.app, 100)
            check_wheels(self.app, 104)
            self.assertIn("wheels", self.app.errors)
            if recovery == "stop":
                self.app.drive.left = self.app.drive.right = 0
            elif recovery == "disable":
                self.app.drive.enabled = False
            else:
                self.app._enc_change_t = 105
            check_wheels(self.app, 105)
            self.assertNotIn("wheels", self.app.errors, recovery)

    def test_restarting_gets_a_full_observation_window(self):
        check_wheels(self.app, 100)
        self.app.drive.left = self.app.drive.right = 0
        check_wheels(self.app, 102)
        self.app.drive.left = 60
        check_wheels(self.app, 110)
        check_wheels(self.app, 112)
        self.assertNotIn("wheels", self.app.errors)
        check_wheels(self.app, 114)
        self.assertIn("wheels", self.app.errors)


if __name__ == "__main__":
    unittest.main()
