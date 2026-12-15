"""Hardware-free tests for finding the UWB anchors by standing at a few spots.

Run: python -m unittest discover -s tests -v
"""
import ast
import math
import os
import random
import sys
import tempfile
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import config as C
import uwb
import lidar as L
from uwb import Survey, Tracker, load_anchors, locate, save_anchors, solve_anchor, spread, unbias

TAG_Z = 1100.0
ANCHORS = {"81": (-300.0, 500.0, 1500.0), "82": (3000.0, 2000.0, 1800.0), "83": (2600.0, -1800.0, 1700.0)}
SPOTS = [(1200, 0), (2500, 0), (3300, 300), (1500, 1100), (1500, -1100), (2600, 1500), (2600, -1500), (900, 500)]


def dist(a, x, y):
    return math.sqrt((x - a[0]) ** 2 + (y - a[1]) ** 2 + (a[2] - TAG_Z) ** 2)


def ranges_at(x, y, off=None, rnd=None, noise=0.0):
    return {k: dist(a, x, y) + (off or {}).get(k, 0.0) + (rnd.gauss(0, noise) if rnd else 0.0) for k, a in ANCHORS.items()}


def walk(survey, spots=SPOTS, off=None, rnd=None, xy_noise=0.0, r_noise=0.0, t=0.0):
    """Stand at each spot for three camera pictures.  Returns what the survey said.
    xy_noise: how far the tag really is from where the lidar puts the patient (the
    same at every picture of one spot), plus a third of that as jitter per picture."""
    said = []
    for x, y in spots:
        ox, oy = (rnd.gauss(0, xy_noise), rnd.gauss(0, xy_noise)) if rnd else (0.0, 0.0)
        for _ in range(survey.per_spot):
            t += 0.5
            seen = (x + ox + (rnd.gauss(0, xy_noise / 3.0) if rnd else 0.0),
                    y + oy + (rnd.gauss(0, xy_noise / 3.0) if rnd else 0.0))
            got = survey.sighting(t, seen, ranges_at(x, y, off, rnd, r_noise))
            if got:
                said.append(got)
    return said


class SolveTest(unittest.TestCase):
    def test_finds_an_anchor_and_its_height(self):
        for k, a in ANCHORS.items():
            got = solve_anchor([(x, y, dist(a, x, y)) for x, y in SPOTS])
            self.assertAlmostEqual(got["x"], a[0], delta=5)
            self.assertAlmostEqual(got["y"], a[1], delta=5)
            self.assertAlmostEqual(got["dz"], a[2] - TAG_Z, delta=15)
            self.assertLess(got["rms"], 2)

    def test_needs_spots_that_are_not_in_a_line(self):
        a = ANCHORS["82"]
        self.assertIsNone(solve_anchor([(x, 0.0, dist(a, x, 0.0)) for x in (500, 1000, 1500, 2000, 2500)]))
        self.assertIsNone(solve_anchor([(x, y, dist(a, x, y)) for x, y in SPOTS[:3]]))

    def test_spread(self):
        wide, narrow = spread([(0, 0), (1000, 0), (2000, 0), (3000, 0)])
        self.assertGreater(wide, 1000)
        self.assertLess(narrow, 1)
        self.assertGreater(spread(SPOTS)[1], 600)

    def test_a_board_that_reads_short_with_the_patient_walking_right_past_it(self):
        # the anchor stands in the middle of where the patient walks, at about tag height, and
        # reads 47 cm short (calibrated at a distance that was not what it was thought to be):
        # beside it the readings drop below zero
        a, short = (1800.0, 300.0, TAG_Z + 150.0), -470.0
        seen = [(x, y, dist(a, x, y) + short) for x, y in SPOTS]
        self.assertLess(min(r for _, _, r in seen), 600)
        got = solve_anchor(seen)
        self.assertAlmostEqual(got["bias"], short, delta=60)
        self.assertLess(math.hypot(got["x"] - a[0], got["y"] - a[1]), 60)
        self.assertLess(got["rms"], 30)                       # held a little towards zero, so not an exact fit

    def test_from_far_away_the_fixed_error_is_left_near_zero(self):
        got = solve_anchor([(x, y, dist(ANCHORS["82"], x, y)) for x, y in SPOTS])
        self.assertLess(abs(got["bias"]), 20)
        few = solve_anchor([(x, y, dist(ANCHORS["82"], x, y) + 300.0) for x, y in SPOTS[:5]])
        self.assertEqual(few["bias"], 0.0)                    # too few spots to tell: not guessed


class SurveyTest(unittest.TestCase):
    def setUp(self):
        self.s = Survey(TAG_Z, need=8)

    def test_eight_spots_place_the_anchors(self):
        self.assertEqual(walk(self.s), ["spot"] * 7 + ["done"])
        self.assertTrue(self.s.done)
        for k, a in ANCHORS.items():
            got = self.s.result["anchors"][k]
            self.assertLess(math.hypot(got[0] - a[0], got[1] - a[1]), 20, k)
            self.assertAlmostEqual(got[2], a[2], delta=30)
        self.assertIn("found 3 anchors", self.s.note)
        self.assertFalse(self.s.status()["active"])

    def test_someone_walking_is_not_a_spot(self):
        for k in range(12):                                   # 0.3 m further at every picture
            self.assertIsNone(self.s.sighting(k * 0.5, (1000 + 300 * k, 0), ranges_at(1000 + 300 * k, 0)))
        self.assertEqual(self.s.spots, [])

    def test_the_lidar_hopping_between_the_two_legs_is_standing_still(self):
        got = [self.s.sighting(k * 0.5, (1500 + (180 if k % 2 else 0), 0), ranges_at(1590, 0)) for k in range(3)]
        self.assertEqual(got, [None, None, "spot"])

    def test_standing_on_at_the_same_spot_counts_once(self):
        said = walk(self.s, [(1500, 0), (1500, 100), (1600, 0)])
        self.assertEqual(said, ["spot"])
        self.assertIn("move", self.s.note)

    def test_needs_three_anchors(self):
        r = ranges_at(1500, 0)
        del r["83"]
        for k in range(5):
            self.assertIsNone(self.s.sighting(k * 0.5, (1500, 0), r))
        self.assertIn("only 2 anchors", self.s.note)

    def test_a_spot_takes_a_second_of_holding_still(self):
        # the lidar reports seven times a second: three reports are not yet "standing"
        got = [self.s.sighting(10.0 + 0.15 * k, (1500, 0), ranges_at(1500, 0)) for k in range(8)]
        self.assertEqual(got, [None] * 7 + ["spot"])

    def test_the_tag_must_be_still_too(self):
        # the lidar found something standing, but the tag's distances keep changing:
        # the patient is still walking and that thing is not them
        for k in range(12):
            self.assertIsNone(self.s.sighting(0.5 * k, (1500, 0), ranges_at(1000 + 400 * k, 800)))
        self.assertEqual(self.s.spots, [])
        self.assertIn("still changing", self.s.note)

    def test_spots_in_one_line_ask_for_more(self):
        line = [(800 + 600 * k, 0) for k in range(8)]
        self.assertEqual(walk(self.s, line), ["spot"] * 8)
        self.assertFalse(self.s.done)
        self.assertIn("one line", self.s.note)
        self.assertEqual(walk(self.s, [(1500, 1200), (2500, -1200)], t=100.0), ["spot", "done"])

    def test_a_board_that_reads_too_long_still_gives_good_positions(self):
        # anchor 83 was never calibrated: every distance to it reads 35 cm too long
        off = {"83": 350.0}
        self.assertEqual(walk(self.s, off=off)[-1], "done")
        found = self.s.result["anchors"]
        worst = 0.0
        for x in range(1000, 3400, 400):
            for y in range(-1400, 1500, 400):
                fx, fy, _ = locate(found, unbias(ranges_at(x, y, off), self.s.result["bias"]), TAG_Z)
                worst = max(worst, math.hypot(fx - x, fy - y))
        self.assertLess(worst, 120)

    def test_real_life_noise(self):
        rnd, errs = random.Random(5), []
        for _ in range(20):
            s = Survey(TAG_Z, need=8)
            if walk(s, rnd=rnd, xy_noise=70.0, r_noise=50.0)[-1] != "done":
                continue
            for x in range(1000, 3400, 400):
                for y in range(-1400, 1500, 400):
                    fx, fy, _ = locate(s.result["anchors"], unbias(ranges_at(x, y, rnd=rnd, noise=50.0), s.result["bias"]), TAG_Z)
                    errs.append(math.hypot(fx - x, fy - y))
        errs.sort()
        self.assertGreater(len(errs), 15 * 42)                # nearly every survey succeeds
        self.assertLess(errs[len(errs) // 2], 150)            # typical position error where the patient walked
        self.assertLess(errs[int(len(errs) * 0.95)], 350)

    def test_distances_that_make_no_sense_fail_instead_of_guessing(self):
        rnd = random.Random(2)
        said, t = [], 0.0
        for x, y in SPOTS:
            r = {"81": rnd.uniform(500, 4000), "82": rnd.uniform(500, 4000), "83": dist(ANCHORS["83"], x, y)}
            for k in range(3):
                t += 0.5
                got = self.s.sighting(t, (x, y), r)
                if got:
                    said.append(got)
        self.assertEqual(said[-1], "failed")
        self.assertIsNone(self.s.result)
        self.assertIn("try again", self.s.note)

    def test_save_and_load(self):
        walk(self.s)
        with tempfile.TemporaryDirectory() as d:
            fn = os.path.join(d, "uwb_anchors.json")
            self.assertIsNone(load_anchors(fn))
            save_anchors(fn, self.s.result)
            got = load_anchors(fn)
        self.assertEqual(sorted(got["anchors"]), ["81", "82", "83"])
        self.assertEqual(got["home"], (0.0, 0.0, 0.0))
        self.assertEqual(got["tag_z"], TAG_Z)
        self.assertAlmostEqual(got["anchors"]["82"][0], ANCHORS["82"][0], delta=20)


class TrackerPlacingTest(unittest.TestCase):
    def test_distances_are_collected_before_the_anchors_are_placed(self):
        tr = Tracker({}, TAG_Z)
        for k in range(5):
            self.assertIsNone(tr.update(k * 0.2, ranges_at(2000, 500)))
        self.assertEqual(sorted(tr.raw(1.0)), ["81", "82", "83"])
        self.assertIn("not known yet", tr.note)
        self.assertEqual(tr.unknown, set())
        tr.set_anchors(ANCHORS)
        for k in range(5):
            tr.update(1.0 + k * 0.2, ranges_at(2000, 500))
        self.assertAlmostEqual(tr.xy[0], 2000, delta=5)
        self.assertAlmostEqual(tr.xy[1], 500, delta=5)

    def test_a_silent_tag_gives_no_position(self):
        tr = Tracker(ANCHORS, TAG_Z)
        tr.update(0.0, ranges_at(2000, 500))
        self.assertEqual(tr.raw(5.0), {})                      # nothing heard for 5 s

    def test_a_boards_fixed_error_is_taken_off(self):
        tr = Tracker({}, TAG_Z)
        tr.set_anchors(ANCHORS, TAG_Z, {"81": -470.0})
        for k in range(5):
            tr.update(0.2 * k, ranges_at(2000, 500, off={"81": -470.0}))
        self.assertLess(math.hypot(tr.xy[0] - 2000, tr.xy[1] - 500), 5)
        self.assertEqual(tr.snapshot(1.0)["bias"], {"81": -470})

    def test_a_reading_a_little_below_zero_is_kept(self):
        tr = Tracker({}, TAG_Z)
        for k in range(5):
            tr.update(0.2 * k, {"81": -120.0, "82": 0.0, "83": -25000.0, "84": 2500.0})
        self.assertEqual(tr.raw(1.0), {"81": -120.0, "84": 2500.0})


def room_scan(n, t, things=(), wall=4500.0, nb=180, flicker=None):
    """What the lidar at (0, 0) sees: a round room, and each thing [(x, y, half width mm)] in it."""
    bins = [wall] * nb
    for x, y, half in things:
        d, b = math.hypot(x, y), math.degrees(math.atan2(y, x))
        reach = math.degrees(math.atan2(half, d))
        for k in range(nb):
            off = ((k + 0.5) * 360.0 / nb - b + 180.0) % 360.0 - 180.0
            if abs(off) <= reach:
                bins[k] = min(bins[k], d)
    if flicker is not None and n % 2:
        bins[flicker] = 1200.0
    return L.Scan(t, n, 0.0, 0.0, [], bins, [], 0)


LEGS = 170.0          # half the width of a standing person at shin height


class StandingPersonTest(unittest.TestCase):
    def setUp(self):
        self.p, self.n = L.StandingPerson(), 0

    def look(self, things=(), scans=8, flicker=None):
        got = None
        for _ in range(scans):
            self.n += 1
            got = self.p.update(room_scan(self.n, 0.15 * self.n, things, flicker=flicker))
        return got

    def test_an_empty_room_has_nobody(self):
        self.assertIsNone(self.look(scans=20))
        self.assertIn("hold still", self.p.note)

    def test_someone_who_walks_in_and_stands_is_found(self):
        self.look(scans=8)
        for x, y in ((1500, 0), (2800, 1200), (900, -700), (3300, -300), (-1500, 1000)):
            self.look(scans=3)                                # walking: out of sight of this test
            got = self.look([(x, y, LEGS)])
            self.assertIsNotNone(got, (x, y))
            self.assertLess(math.hypot(got[0] - x, got[1] - y), 90, (x, y))

    def test_someone_still_walking_is_not(self):
        self.look(scans=8)
        for k in range(15):
            self.assertIsNone(self.look([(1000 + 150 * k, 300, LEGS)], scans=1))

    def test_whoever_was_there_from_the_start_is_part_of_the_room_until_they_move(self):
        self.assertIsNone(self.look([(1500, 0, LEGS)], scans=12))
        got = self.look([(2500, 900, LEGS)])
        self.assertLess(math.hypot(got[0] - 2500, got[1] - 900), 90)
        back = self.look([(1500, 0, LEGS)])                   # ...and where they first stood is now known to be empty
        self.assertLess(math.hypot(back[0] - 1500, back[1]), 90)

    def test_the_edge_of_a_table_leg_that_comes_and_goes_is_nobody(self):
        self.assertIsNone(self.look(scans=30, flicker=40))

    def test_something_thin_is_not_a_person(self):
        self.look(scans=8)
        self.assertIsNone(self.look([(3000, 0, 20.0)], scans=12))     # a cable, a broom handle: one direction only

    def test_a_chair_that_was_pulled_out_earlier_is_not_the_patient(self):
        self.look(scans=8)
        chair = (1200, -900, 200.0)
        self.assertIsNotNone(self.look([chair]))              # (alone, it is all there is to find)
        got = self.look([chair, (2600, 700, LEGS)])
        self.assertLess(math.hypot(got[0] - 2600, got[1] - 700), 90)
        self.assertIn("more than one", self.p.note)

    def test_the_same_revolution_is_looked_at_once(self):
        self.look(scans=8)
        self.look([(1500, 0, LEGS)])
        self.assertIsNone(self.p.update(room_scan(self.n, 0.15 * self.n, [(1500, 0, LEGS)])))


# ---- the glue in app.py (which starts hardware when imported): load just these methods
with open(os.path.join(ROOT, "app.py"), encoding="utf-8") as f:
    _app = next(n for n in ast.parse(f.read()).body if isinstance(n, ast.ClassDef) and n.name == "App")
_ns = {"C": C, "math": math, "uwb": uwb, "os": os, "L": L}
exec(compile(ast.Module(body=[n for n in _app.body if isinstance(n, ast.FunctionDef)
                              and n.name in ("_survey_step", "_uwb_snapshot", "_uwb_fix", "_uwb_anchors")],
                        type_ignores=[]), "app.py", "exec"), _ns)


class FakeTalk(object):
    def __init__(self):
        self.said = []

    def say(self, t, key, urgent=False):
        self.said.append(key)


class AppSurveyTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.app = types.SimpleNamespace(
            uwb=Tracker({}, C.UWB_TAG_Z), uwb_file=os.path.join(self.dir.name, "uwb_anchors.json"),
            uwb_home=(0.0, 0.0, 0.0), uwb_source="none", uwb_robot_placed=True, survey=Survey(TAG_Z, 8), survey_last=None, _survey_seen=None,
            running=False, _still_since=-100.0, errors={}, talk=FakeTalk(),
            pose=types.SimpleNamespace(x=0.0, y=0.0, yaw=0.0),
            lidar=types.SimpleNamespace(scan=None, ok=True, mount=types.SimpleNamespace(known=True)),
            person_finder=L.StandingPerson(),
            planner=types.SimpleNamespace(person_xy=None, goal_t=-1e9, goal_src=None))
        self.t, self.n = 10.0, 0

    def turn(self, things=(), tag=None, scans=1):
        """The lidar goes round `scans` times with these things in the room; the tag
        (if it is somewhere) reports its distances meanwhile."""
        for _ in range(scans):
            self.t, self.n = self.t + 0.15, self.n + 1
            if tag:
                self.app.uwb.update(self.t, ranges_at(tag[0], tag[1]))
            self.app.lidar.scan = room_scan(self.n, self.t, things)
            _ns["_survey_step"](self.app, self.t)
            if self.app.survey is None:
                return

    def stand(self, x, y):
        """The patient walks to (x, y) and stands there: the lidar sees their legs, and
        the tag is on their body a little behind that."""
        d = math.hypot(x, y)
        tag = (x * (1 + C.UWB_TAG_BEHIND_MM / d), y * (1 + C.UWB_TAG_BEHIND_MM / d))
        self.turn(tag=tag, scans=8)                           # on the way: not standing anywhere yet
        self.turn([(x, y, LEGS)], tag, scans=16)

    def test_walk_around_places_the_anchors_and_keeps_them(self):
        self.turn(scans=8)                                    # the room, before anyone stands in it
        for x, y in SPOTS:
            self.stand(x, y)
        a = self.app
        self.assertIsNone(a.survey)
        self.assertEqual(a.talk.said, ["survey_spot"] * 7 + ["survey_done"])
        self.assertEqual(a.uwb_source, "survey")
        self.assertEqual(a.errors, {})
        for k, pos in ANCHORS.items():
            self.assertLess(math.hypot(a.uwb.anchors[k][0] - pos[0], a.uwb.anchors[k][1] - pos[1]), 150, k)
        self.assertEqual(sorted(load_anchors(a.uwb_file)["anchors"]), ["81", "82", "83"])
        # from now on the tag alone says where the patient is, in the robot's map
        for k in range(5):
            a.uwb.update(self.t + 5 + 0.2 * k, ranges_at(2000, 700))
        fix = _ns["_uwb_fix"](a, self.t + 6)
        self.assertLess(math.hypot(fix[0] - 2000, fix[1] - 700), 100)
        # ...and a restart finds the anchors again
        again = types.SimpleNamespace(uwb=Tracker({}, C.UWB_TAG_Z), uwb_file=a.uwb_file)
        _ns["_uwb_anchors"](again)
        self.assertEqual((again.uwb_source, again.uwb_home), ("survey", (0.0, 0.0, 0.0)))
        self.assertEqual(sorted(again.uwb.anchors), ["81", "82", "83"])

    def test_nobody_standing_in_view_says_what_to_do(self):
        self.turn(scans=12)
        self.assertEqual(self.app.survey.spots, [])
        self.assertIn("hold still", self.app.survey.note)

    def test_without_the_lidar_it_says_so(self):
        self.app.lidar.ok = False
        _ns["_survey_step"](self.app, 10.0)
        self.assertIn("lidar is not running", self.app.survey.note)

    def test_the_same_revolution_is_used_once(self):
        self.turn(scans=8)
        self.turn([(1500, 0, LEGS)], (1620, 0), scans=6)
        held = self.app.survey.status()["holding"]
        self.assertGreater(held, 0)
        for _ in range(5):
            _ns["_survey_step"](self.app, self.t + 0.05)       # control loop runs on; no new revolution
        self.assertEqual(self.app.survey.status()["holding"], held)

    def test_a_robot_that_was_just_moved_starts_looking_afresh(self):
        self.turn(scans=8)
        self.turn([(1500, 0, LEGS)], (1620, 0), scans=6)
        self.app._still_since = self.t                         # it was pushed: what it knew of the room is void
        self.turn([(1500, 0, LEGS)], (1620, 0), scans=1)
        self.assertIsNone(self.app.person_finder.hist)

    def test_starting_a_run_cancels_it(self):
        self.app.running = True
        _ns["_survey_step"](self.app, 10.0)
        self.assertIsNone(self.app.survey)
        self.assertIn("cancelled", self.app.survey_last["note"])

    def test_no_tag_position_reaches_the_planner_while_surveying(self):
        self.app.uwb.set_anchors(ANCHORS, TAG_Z)
        for k in range(5):
            self.app.uwb.update(10.0 + 0.2 * k, ranges_at(2000, 700))
        self.assertIsNone(_ns["_uwb_fix"](self.app, 11.0))
        self.app.survey = None
        self.assertIsNotNone(_ns["_uwb_fix"](self.app, 11.0))
        self.assertIsNone(_ns["_uwb_fix"](self.app, 11.0 + C.UWB_FRESH_S + 1))   # tag silent: camera and lidar carry on

    def test_dashboard_gets_the_tag_position_beside_the_cameras(self):
        a = self.app
        a.survey = None
        a.uwb.set_anchors(ANCHORS, TAG_Z)
        for k in range(5):
            a.uwb.update(10.0 + 0.2 * k, ranges_at(2000, 700))
        a.planner.person_xy, a.planner.goal_t, a.planner.goal_src = (1900.0, 650.0), 10.8, "lidar"
        inp = types.SimpleNamespace(x=0.0, y=0.0, yaw=90.0)
        s = _ns["_uwb_snapshot"](a, 11.0, inp)
        self.assertTrue(s["enabled"])
        self.assertLess(math.hypot(s["map_xy"][0] - 2000, s["map_xy"][1] - 700), 10)
        self.assertLess(math.hypot(s["rel"][0] - 700, s["rel"][1] + 2000), 10)     # robot faces +y: the tag is to its right
        self.assertEqual(s["camera_src"], "lidar")
        self.assertAlmostEqual(s["camera_diff"], 112, delta=12)
        self.assertEqual(sorted(s["anchors_map"]), ["81", "82", "83"])
        a.planner.goal_src = "uwb"                             # the camera has nobody: only the tag
        self.assertNotIn("camera_xy", _ns["_uwb_snapshot"](a, 11.0, inp))


if __name__ == "__main__":
    unittest.main()
