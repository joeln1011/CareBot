"""Hardware-free tests for placing the anchors and the robot with the tag alone.

Run: python -m unittest discover -s tests -v
"""
import math
import os
import random
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from uwb_place import anchor_sides, place_robot, triangle  # noqa: E402

ANCHORS = {"81": (0.0, 0.0), "82": (3680.0, 0.0), "83": (1136.0, 2023.0)}


def reading(tag, rnd, bias=None):
    r = {}
    for k, (x, y) in ANCHORS.items():
        d = math.hypot(tag[0] - x, tag[1] - y)
        r[k] = -800.0 + rnd.uniform(-150, 150) if d < 300 else d + rnd.uniform(-60, 60) + (bias or {}).get(k, 0.0)
    return r


def visit_all(rnd, bias=None, through_person=0.0):
    rows = []
    for k, (x, y) in ANCHORS.items():
        rows += [reading((x + 400, y + 1500), rnd, bias) for _ in range(10)]          # walking to it
        for i in range(30):
            r = reading((x, y + 50), rnd, bias)                                     # touching it
            if rnd.random() < through_person:
                for o in r:
                    if o != k:
                        r[o] += 800.0                                                # body in the way: long
            rows.append(r)
    return rows


class AnchorSidesTest(unittest.TestCase):
    def test_triangle_comes_back(self):
        sides, seen, _ = anchor_sides(visit_all(random.Random(1)))
        self.assertEqual(len(sides), 3)
        tri = triangle(sides)
        for k, (x, y) in ANCHORS.items():
            self.assertLess(math.hypot(tri[k][0] - x, tri[k][1] - y), 150, k)
        self.assertTrue(all(n >= 30 for n in seen.values()))

    def test_readings_through_a_person_do_not_stretch_it(self):
        sides, _, _ = anchor_sides(visit_all(random.Random(2), through_person=0.2))
        self.assertLess(abs(sides[("81", "82")] - 3680.0), 150)

    def test_a_whole_visit_through_a_body_loses_to_the_other_way(self):
        rows = visit_all(random.Random(5))
        for r in rows:
            if r["81"] < 300:                            # standing between 81 and 82 the whole time
                r["82"] += 350.0
        sides, _, both = anchor_sides(rows)
        self.assertLess(abs(sides[("81", "82")] - 3680.0), 150)
        self.assertGreater(abs(both[("81", "82")][0] - both[("81", "82")][1]), 300)

    def test_a_board_that_reads_long_is_corrected(self):
        sides, _, _ = anchor_sides(visit_all(random.Random(3), bias={"83": -120.0}), {"83": -120.0})
        self.assertLess(abs(sides[("82", "83")] - math.hypot(3680 - 1136, 2023)), 150)

    def test_an_anchor_not_visited_is_reported(self):
        rows = [r for r in visit_all(random.Random(4)) if not r["83"] < 300]
        sides, seen, both = anchor_sides(rows)
        self.assertEqual(seen["83"], 0)
        self.assertIn(("81", "82"), sides)          # 81 and 82 were visited: their distance is known
        self.assertNotIn(("81", "83"), both)        # ...the sides to 83 only one way


class PlaceRobotTest(unittest.TestCase):
    def test_heading_from_the_spot_in_front(self):
        home, mirrored = place_robot((-505, 1130), (-430, -290))
        self.assertEqual(home[:2], (-505, 1130))
        self.assertAlmostEqual(home[2], -87.0, delta=0.5)
        self.assertFalse(mirrored)

    def test_left_spot_on_the_left_is_fine(self):
        _, mirrored = place_robot((0, 0), (1500, 0), (0, 1000))
        self.assertFalse(mirrored)

    def test_left_spot_on_the_right_means_mirrored(self):
        _, mirrored = place_robot((0, 0), (1500, 0), (0, -1000))
        self.assertTrue(mirrored)
        home, again = place_robot((0, 0), (1500, 0), (0, 1000))    # after flipping every y
        self.assertFalse(again)
        self.assertAlmostEqual(home[2], 0.0)


if __name__ == "__main__":
    unittest.main()
