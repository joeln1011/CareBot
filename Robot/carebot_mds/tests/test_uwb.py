"""Hardware-free tests for the UWB position maths and its use in the planner.

Run: python -m unittest discover -s tests -v
"""
import math
import os
import random
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import config as C
from planner import Inputs, Planner, Target
from uwb import Tracker, locate, parse, room_to_robot

ANCHORS = {"81": (0.0, 0.0, 1800.0), "82": (4000.0, 0.0, 1800.0), "83": (0.0, 3000.0, 1800.0)}
TAG_Z = 1000.0


def ranges_to(x, y, noise=0.0, rnd=None):
    return {k: math.sqrt((x - ax) ** 2 + (y - ay) ** 2 + (az - TAG_Z) ** 2) + (rnd.gauss(0, noise) if rnd else 0.0)
            for k, (ax, ay, az) in ANCHORS.items()}


class LocateTest(unittest.TestCase):
    def test_exact(self):
        for x, y in ((1000, 1000), (3500, 2500), (200, 2800), (2000, 100)):
            fx, fy, err = locate(ANCHORS, ranges_to(x, y), TAG_Z)
            self.assertAlmostEqual(fx, x, delta=2)
            self.assertAlmostEqual(fy, y, delta=2)
            self.assertLess(err, 2)

    def test_ignoring_the_height_difference_would_be_wrong(self):
        fx, fy, _ = locate(ANCHORS, ranges_to(1000, 1000), tag_z=1800.0)     # pretends the tag is at anchor height
        self.assertGreater(math.hypot(fx - 1000, fy - 1000), 100)

    def test_noisy_distances_give_a_nearby_position(self):
        rnd = random.Random(3)
        worst = 0.0
        for _ in range(200):
            x, y = rnd.uniform(500, 3500), rnd.uniform(500, 2500)
            fx, fy, _ = locate(ANCHORS, ranges_to(x, y, 100.0, rnd), TAG_Z)
            worst = max(worst, math.hypot(fx - x, fy - y))
        self.assertLess(worst, 700)

    def test_needs_three_anchors_not_in_a_line(self):
        r = ranges_to(1000, 1000)
        self.assertIsNone(locate(ANCHORS, {"81": r["81"], "82": r["82"]}, TAG_Z))
        line = {"81": (0.0, 0.0, 1800.0), "82": (2000.0, 0.0, 1800.0), "83": (4000.0, 0.0, 1800.0)}
        self.assertIsNone(locate(line, {k: 2500.0 for k in line}, TAG_Z))

    def test_room_to_robot(self):
        x, y = room_to_robot((500, 500, 0), 1500, 700)
        self.assertEqual((round(x), round(y)), (1000, 200))
        x, y = room_to_robot((500, 500, 90), 500, 1500)        # robot faces +y: that point is straight ahead
        self.assertEqual((round(x), round(y)), (1000, 0))


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.tr = Tracker(ANCHORS, TAG_Z)

    def feed(self, t0, x, y, n=5, dt=0.2):
        for k in range(n):
            self.tr.update(t0 + k * dt, ranges_to(x, y))
        return t0 + n * dt

    def test_tracks_a_still_person(self):
        self.feed(0.0, 2000, 1500)
        self.assertAlmostEqual(self.tr.xy[0], 2000, delta=5)
        self.assertAlmostEqual(self.tr.xy[1], 1500, delta=5)

    def test_one_wild_distance_changes_nothing(self):
        t = self.feed(0.0, 2000, 1500)
        bad = ranges_to(2000, 1500)
        bad["82"] += 1500.0                                    # signal went through a body
        self.tr.update(t, bad)
        self.assertAlmostEqual(self.tr.xy[0], 2000, delta=30)
        self.assertAlmostEqual(self.tr.xy[1], 1500, delta=30)

    def test_missing_anchor_means_no_new_position(self):
        self.assertIsNone(self.tr.update(0.0, {"81": 2000.0, "82": 2500.0}))
        self.assertIn("2 of 3", self.tr.note)
        self.feed(1.0, 2000, 1500)
        r = ranges_to(2000, 1500)
        del r["83"]
        self.assertIsNone(self.tr.update(5.0, r))              # 83 not heard for 4 s

    def test_rubbish_and_unknown_anchors(self):
        self.tr.update(0.0, {"81": -5000.0, "82": 0.0, "83": 90000.0, "99": 1200.0})
        self.assertEqual(self.tr.snapshot(0.1)["ranges"], {"99": 1200})    # shown, but no part of the position
        self.assertEqual(self.tr.unknown, {"99"})
        self.assertIsNone(self.tr.xy)

    def test_follows_a_walking_person(self):
        t = 0.0
        for k in range(40):                                    # 1 m/s along x
            self.tr.update(t, ranges_to(1000 + 200 * k * 0.2 * 5, 1500))
            t += 0.2
        self.assertEqual(self.tr.rejected, 0)
        self.assertGreater(self.tr.xy[0], 1000 + 39 * 200 - 700)

    def test_parse(self):
        self.assertEqual(parse(b'{"tag":"7D","r":{"81":2.5,"82":3.125}}'), {"81": 2500.0, "82": 3125.0})
        self.assertIsNone(parse(b"not json"))
        self.assertIsNone(parse(b'{"tag":"7D"}'))


class ReceiverTest(unittest.TestCase):
    def test_a_udp_packet_from_the_tag_reaches_the_tracker(self):
        import json
        import socket
        import time
        from uwb import Receiver
        tr = Tracker(ANCHORS, TAG_Z)
        rx = Receiver(tr, 0)                                   # port 0 = any free port
        port = rx.sock.getsockname()[1]
        rx.start()
        out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        msg = json.dumps({"tag": "7D", "r": {k: v / 1000.0 for k, v in ranges_to(2000, 1500).items()}}).encode()
        out.sendto(b"garbage", ("127.0.0.1", port))
        for _ in range(3):
            out.sendto(msg, ("127.0.0.1", port))
        for _ in range(50):
            if tr.xy is not None:
                break
            time.sleep(0.02)
        self.assertIsNotNone(tr.xy)
        self.assertAlmostEqual(tr.xy[0], 2000, delta=5)
        self.assertEqual(rx.error, "")


class PlannerUwbTest(unittest.TestCase):
    def setUp(self):
        self.p = Planner(C)

    def step(self, t, **kw):
        return self.p.step(Inputs(t=t, running=True, tof_mm=2000, **kw))

    def test_tag_alone_is_enough_to_head_for_the_patient(self):
        self.step(0.0)
        self.assertEqual(self.p.state, "SEARCH")
        self.step(0.1, uwb=(2000.0, 1000.0, 0.1))
        self.assertEqual(self.p.state, "APPROACH")
        self.assertEqual(self.p.goal_src, "uwb")
        self.assertEqual(self.p.person_xy, (2000.0, 1000.0))

    def test_stale_tag_position_is_not_used(self):
        self.step(10.0, uwb=(2000.0, 1000.0, 10.0 - C.UWB_FRESH_S - 0.5))
        self.assertIsNone(self.p.person_xy)

    def test_camera_sighting_of_the_tag_wearer_is_kept(self):
        self.step(0.0)
        seen = Target(1.0, 0.0, 0.0, 0.9, 1900.0)              # straight ahead, ~2 m
        self.step(1.05, target=seen, uwb=(2100.0, 150.0, 1.05))
        self.assertEqual(self.p.goal_src, "camera")

    def test_camera_sighting_of_someone_else_is_overruled(self):
        self.step(0.0)
        other = Target(1.0, 0.0, 0.0, 0.9, 1500.0)             # a person straight ahead...
        self.step(1.05, target=other, uwb=(-2000.0, 1500.0, 1.05))   # ...but the tag is behind us
        self.assertEqual(self.p.goal_src, "uwb")
        self.assertEqual(self.p.person_xy, (-2000.0, 1500.0))


if __name__ == "__main__":
    unittest.main()
