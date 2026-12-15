"""Hardware-free checks of scene.py: where the things the camera recognises
stand in the room (direction from the camera, distance from the lidar).

Run: python -m unittest discover -s tests -v
"""
import math
import os
import sys
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import scene

W, H = 320, 240
CFG = types.SimpleNamespace(CAMERA_HFOV=125.0, CAMERA_VFOV=94.0, CAMERA_FISHEYE=True, CAMERA_PITCH_DEG=-10.0,
                            CAMERA_HEIGHT_MM=100.0, SENSOR_AHEAD_MM=90.0)
PX_PER_DEG = W / 125.0


def row_of(deg_above_level):
    """Picture row showing a point this many degrees above the horizontal."""
    return H / 2.0 - (deg_above_level + 10.0) * (H / 94.0)


def seen(label, bearing, width_deg, top_deg, bottom_deg, conf=0.6, dist_mm=None, role="other"):
    """A detection whose box spans width_deg around `bearing` (+ = left)."""
    x = W / 2.0 - bearing * PX_PER_DEG
    half = width_deg / 2.0 * PX_PER_DEG
    return types.SimpleNamespace(label=label, conf=conf, role=role, dist_mm=dist_mm, truncated=False,
                                 box=(x - half, row_of(top_deg), x + half, row_of(bottom_deg)),
                                 bearing=bearing, bearing_l=bearing + width_deg / 2.0, bearing_r=bearing - width_deg / 2.0)


def lidar(points):
    return types.SimpleNamespace(pts=list(points))


class Picture(unittest.TestCase):
    def test_rows_to_angles_with_the_camera_looking_down(self):
        self.assertAlmostEqual(scene.elevation(H / 2.0, H, CFG), -10.0, places=6)      # the middle of the picture
        self.assertAlmostEqual(scene.elevation(0, H, CFG), 37.0, places=6)             # its top edge

    def test_a_spot_on_the_floor_gives_a_distance(self):
        down = math.degrees(math.atan(100.0 / 1000.0))                                 # the floor 1 m ahead
        self.assertAlmostEqual(scene.floor_range(row_of(-down), H, CFG), 1000.0, delta=1.0)
        self.assertIsNone(scene.floor_range(row_of(-1.0), H, CFG))                     # too near the horizon to tell
        self.assertIsNone(scene.floor_range(row_of(5.0), H, CFG))                      # above it


class Placing(unittest.TestCase):
    def test_distance_comes_from_the_lidar(self):
        chair = seen("chair", 0.0, 12.0, top_deg=15.0, bottom_deg=-3.0)
        # chair legs 1.5 m ahead of the camera, a wall farther off to the side of them
        scan = lidar([(1590.0, -40.0), (1590.0, 30.0), (3000.0, 900.0)])
        o, = scene.camera_objects([chair], (W, H), (0.0, 0.0, 0.0), scan, CFG)
        self.assertEqual((o["label"], o["src"]), ("chair", "lidar"))
        self.assertAlmostEqual(o["x"], 1590.0, delta=10.0)
        self.assertAlmostEqual(o["y"], 0.0, delta=10.0)
        self.assertAlmostEqual(o["w"], 2 * 1500.0 * math.tan(math.radians(6.0)), delta=15.0)   # 12 degrees wide at 1.5 m
        self.assertAlmostEqual(o["h"], 100.0 + 1500.0 * math.tan(math.radians(15.0)), delta=15.0)

    def test_without_a_lidar_return_the_foot_of_the_box_gives_a_rough_distance(self):
        down = math.degrees(math.atan(100.0 / 800.0))
        bag = seen("backpack", 20.0, 10.0, top_deg=10.0, bottom_deg=-down)
        o, = scene.camera_objects([bag], (W, H), (0.0, 0.0, 0.0), lidar([(-2000.0, 0.0)]), CFG)
        self.assertEqual(o["src"], "camera")
        self.assertAlmostEqual(math.hypot(o["x"] - 90.0, o["y"]), 800.0, delta=20.0)
        self.assertGreater(o["y"], 0.0)                                                # to the left
        o, = scene.camera_objects([bag], (W, H), (0.0, 0.0, 0.0), None, CFG)           # no lidar at all
        self.assertEqual(o["src"], "camera")

    def test_a_thing_whose_foot_is_hidden_has_a_direction_only(self):
        couch = seen("couch", -30.0, 20.0, top_deg=12.0, bottom_deg=2.0)               # seen above a table
        o, = scene.camera_objects([couch], (W, H), (0.0, 0.0, 0.0), None, CFG)
        self.assertIsNone(o["src"])
        self.assertAlmostEqual(math.degrees(math.atan2(o["y"], o["x"] - 90.0)), -30.0, delta=0.5)

    def test_a_table_leg_in_front_of_a_person_is_not_their_distance(self):
        person = seen("person", 0.0, 8.0, top_deg=20.0, bottom_deg=8.0, dist_mm=3300.0, role="patient")
        o, = scene.camera_objects([person], (W, H), (0.0, 0.0, 0.0), lidar([(1090.0, 0.0)]), CFG)
        self.assertEqual(o["src"], "camera")
        self.assertAlmostEqual(o["x"], 3390.0, delta=10.0)
        o, = scene.camera_objects([person], (W, H), (0.0, 0.0, 0.0), lidar([(1090.0, 0.0), (3190.0, 20.0)]), CFG)
        self.assertEqual(o["src"], "lidar")
        self.assertAlmostEqual(o["x"], 3190.0, delta=10.0)

    def test_things_are_placed_in_the_room_whichever_way_the_robot_faced(self):
        chair = seen("chair", 0.0, 12.0, top_deg=15.0, bottom_deg=-3.0)
        o, = scene.camera_objects([chair], (W, H), (500.0, 200.0, 90.0), lidar([(500.0, 1790.0)]), CFG)
        self.assertAlmostEqual(o["x"], 500.0, delta=10.0)
        self.assertAlmostEqual(o["y"], 1790.0, delta=10.0)

    def test_one_thing_boxed_twice_is_one_thing(self):
        twice = [seen("chair", 10.0, 12.0, 15.0, -3.0, conf=0.45), seen("chair", 12.0, 14.0, 16.0, -3.0, conf=0.6),
                 seen("chair", 40.0, 12.0, 15.0, -3.0, conf=0.5), seen("couch", 11.0, 12.0, 15.0, -3.0, conf=0.5)]
        out = scene.camera_objects(twice, (W, H), (0.0, 0.0, 0.0), None, CFG)
        self.assertEqual(sorted((o["label"], o["conf"]) for o in out), [("chair", 0.5), ("chair", 0.6), ("couch", 0.5)])
        # the same person boxed twice: the one the robot is heading for stays
        both = [seen("person", 0.0, 8.0, 20.0, 8.0, conf=0.7, dist_mm=3000.0, role="person"),
                seen("person", 1.0, 8.0, 20.0, 8.0, conf=0.5, dist_mm=3000.0, role="patient")]
        out = scene.camera_objects(both, (W, H), (0.0, 0.0, 0.0), None, CFG)
        self.assertEqual([o["role"] for o in out], ["patient"])

    def test_faint_detections_are_left_out(self):
        self.assertEqual(scene.camera_objects([seen("chair", 0.0, 12.0, 15.0, -3.0, conf=0.3)], (W, H),
                                              (0.0, 0.0, 0.0), None, CFG), [])


if __name__ == "__main__":
    unittest.main()
