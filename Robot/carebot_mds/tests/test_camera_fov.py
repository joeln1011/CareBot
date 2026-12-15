"""Hardware-free checks of the lens measurement (tools/camera_fov.py) and of the
wide-angle lens model used for bearings.

Run: python -m unittest discover -s tests -v
"""
import math
import os
import random
import sys
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import camera_fov as F
from perception import Detector

W, H = 320, 240


def column(model, f, bearing_deg):
    """Picture column where something at this bearing appears."""
    b = math.radians(bearing_deg)
    return W / 2.0 - f * (math.tan(b) if model == "pinhole" else b)


def turn_pairs(model, hfov, sign=1.0, wrong=0.15, seed=1):
    """Matched columns for a robot turning in 12-degree steps past scattered things."""
    rnd, f, pairs = random.Random(seed), F.focal(model, hfov, W), []
    for _ in range(10):
        d = rnd.uniform(8, 16) * rnd.choice((1, -1))
        m = []
        for _ in range(60):
            b = rnd.uniform(-hfov / 2 + 1, hfov / 2 - 1)
            x1, x2 = column(model, f, b), column(model, f, b - sign * d)
            if 0 <= x2 < W:
                m.append((x1 + rnd.gauss(0, 0.5), x2 + rnd.gauss(0, 0.5)))
        for _ in range(int(len(m) * wrong)):          # false matches
            m.append((rnd.uniform(0, W), rnd.uniform(0, W)))
        pairs.append((d, m))
    return pairs


class LensFit(unittest.TestCase):
    def test_normal_lens(self):
        r = F.fit_lens(turn_pairs("pinhole", 62.2), W, H)
        self.assertEqual(r["model"], "pinhole")
        self.assertAlmostEqual(r["hfov"], 62.2, delta=1.5)
        self.assertAlmostEqual(r["vfov"], 48.7, delta=1.5)
        self.assertFalse(r["mirrored"])

    def test_wide_angle_lens(self):
        r = F.fit_lens(turn_pairs("fisheye", 120.0), W, H)
        self.assertEqual(r["model"], "fisheye")
        self.assertAlmostEqual(r["hfov"], 120.0, delta=3.0)
        self.assertAlmostEqual(r["vfov"], 90.0, delta=3.0)

    def test_upside_down_picture_is_reported(self):
        self.assertTrue(F.fit_lens(turn_pairs("fisheye", 100.0, sign=-1.0), W, H)["mirrored"])

    def test_too_little_to_go_on(self):
        self.assertIsNone(F.fit_lens([(12.0, [(10.0, 60.0)] * 5)], W, H))


class WideAngleBearing(unittest.TestCase):
    def bearing(self, x, **cfg):
        det = Detector.__new__(Detector)              # only the lens maths, no camera or model
        det.c = types.SimpleNamespace(**cfg)
        return Detector.bearing(det, x, W)

    def test_fisheye_is_linear_across_the_picture(self):
        k = dict(CAMERA_HFOV=120.0, CAMERA_FISHEYE=True)
        self.assertAlmostEqual(self.bearing(0, **k), 60.0, places=3)
        self.assertAlmostEqual(self.bearing(80, **k), 30.0, places=3)
        self.assertAlmostEqual(self.bearing(160, **k), 0.0, places=3)
        self.assertAlmostEqual(self.bearing(320, **k), -60.0, places=3)

    def test_normal_lens_unchanged(self):
        k = dict(CAMERA_HFOV=62.2)
        self.assertAlmostEqual(self.bearing(0, **k), 31.1, places=3)
        self.assertAlmostEqual(self.bearing(80, **k), math.degrees(math.atan(0.5 * math.tan(math.radians(31.1)))), places=3)


class PatientDistance(unittest.TestCase):
    """How far away a person is, from their box in the picture (wide-angle lens:
    146 pixels per radian both ways at 320 x 240)."""

    def distance(self, x1, y1, x2, y2):
        import config as C
        det = Detector.__new__(Detector)              # only the geometry, no camera or model
        cfg = {k: getattr(C, k) for k in dir(C) if k.isupper()}
        cfg.update(CAMERA_HFOV=125.0, CAMERA_VFOV=94.0, CAMERA_FISHEYE=True)
        det.c, det._prev_box = types.SimpleNamespace(**cfg), None
        res = Detector._parse(det, [("person", 0.8, x1 / W, y1 / H, x2 / W, y2 / H)], W, H, 0.0, 1, 0.1)
        return res.target.dist_mm

    def test_whole_person(self):
        # 1.65 m tall and 0.45 m wide, 3 m away: 80 x 22 pixels
        self.assertAlmostEqual(self.distance(149, 20, 171, 100.5), 3000.0, delta=150.0)

    def test_only_head_and_shoulders_above_a_table(self):
        # the same person sitting behind a table: 30 pixels of them show, as wide as before
        self.assertAlmostEqual(self.distance(149, 30, 171, 60), 3000.0, delta=300.0)

    def test_only_legs_because_the_picture_ends_at_the_waist(self):
        # 0.7 m away: the box runs off the top of the picture; height alone would say 1.9 m
        self.assertLess(self.distance(120, 0, 193, 130), 1000.0)

    def test_a_wide_box_is_not_a_person_right_in_front(self):
        # the detector boxed the couch together with the person on it, 3 m away:
        # 137 pixels wide, 60 tall - by its width alone that would be 0.45 m
        self.assertGreater(self.distance(90, 40, 227, 100), 2500.0)

    def test_half_hidden_sideways_keeps_the_height(self):
        # behind a door frame only a strip of the person shows, at full height
        self.assertAlmostEqual(self.distance(160, 20, 168, 100.5), 3000.0, delta=150.0)


if __name__ == "__main__":
    unittest.main()
