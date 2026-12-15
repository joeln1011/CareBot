"""Hardware-free checks of the drive-based lidar mount measurement
(tools/lidar_mount.py): scans of a made-up room are laid over each other and
the mount is worked out from the robot's moves.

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
import lidar_mount as M

# a room with a corner cut off, a cupboard and a box (mm); the robot starts near (0, 0)
WALLS = [((-1500, -2000), (2600, -2000)), ((2600, -2000), (2600, 900)), ((2600, 900), (1700, 1900)),
         ((1700, 1900), (-1500, 1900)), ((-1500, 1900), (-1500, -2000)),
         ((-1500, 600), (-900, 600)), ((-900, 600), (-900, 1900)),
         ((900, -1300), (1300, -1300)), ((1300, -1300), (1300, -900)), ((1300, -900), (900, -900)),
         ((900, -900), (900, -1300))]


def ray(ox, oy, deg):
    """Range from (ox, oy) to the nearest wall in direction deg (0 = none)."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    best = 0.0
    for (x1, y1), (x2, y2) in WALLS:
        ex, ey = x2 - x1, y2 - y1
        den = c * ey - s * ex
        if abs(den) < 1e-9:
            continue
        r = ((x1 - ox) * ey - (y1 - oy) * ex) / den
        u = ((x1 - ox) * s - (y1 - oy) * c) / den
        if r > 0 and 0.0 <= u <= 1.0 and (best == 0.0 or r < best):
            best = r
    return best


def scan(x, y, yaw, mount, rnd, noise=6.0):
    """What the dashboard shows for a lidar mounted at `mount` (yaw, x, y) on a
    robot at (x, y, yaw) while the app still assumes mount (0, 0, 0): points in
    the lidar's own frame, one per 2 degrees, nothing beyond 3.5 m."""
    myaw, mx, my = mount
    h = math.radians(yaw)
    ox, oy = x + mx * math.cos(h) - my * math.sin(h), y + mx * math.sin(h) + my * math.cos(h)
    pts = []
    for k in range(180):
        a = 2.0 * k + rnd.uniform(0.0, 1.9)
        r = ray(ox, oy, yaw + myaw + a)
        if 150.0 < r <= 3500.0:
            r += rnd.gauss(0.0, noise)
            pts.append([int(r * math.cos(math.radians(a))), int(r * math.sin(math.radians(a)))])
    return pts


def capture(x, y, yaw, mount, rnd):
    return M.merge([M.lidar_frame(scan(x, y, yaw, mount, rnd), {}) for _ in range(5)])


def about(x, y, yaw, wheel_y, turn):
    """Pose after turning by `turn` deg round the wheel `wheel_y` mm to the left of the axle's centre."""
    h = math.radians(yaw)
    wx, wy = x - wheel_y * math.sin(h), y + wheel_y * math.cos(h)
    h2 = math.radians(yaw + turn)
    return wx + wheel_y * math.sin(h2), wy - wheel_y * math.cos(h2), yaw + turn


def moves(mount, rnd, back=False):
    """What the tool does: a straight move (the heading drifting 3 deg on the way),
    then a pivot on the left wheel and one on the right wheel.  Returns its legs."""
    sign = -1.0 if back else 1.0
    start = (0.0, 0.0, 20.0)
    there = (sign * 280.0 * math.cos(math.radians(21.5)), sign * 280.0 * math.sin(math.radians(21.5)), 23.0)
    left = about(there[0], there[1], there[2], M.WHEEL_BASE_MM / 2.0, 80.0)
    right = about(left[0], left[1], left[2], -M.WHEEL_BASE_MM / 2.0, -75.0)
    poses = [start, there, left, right]
    caps = [capture(x, y, yaw, mount, rnd) for x, y, yaw in poses]
    legs = []
    for i, more in enumerate(({"kind": "drive", "sign": sign, "heading": 1.5}, {"kind": "pivot", "wheel": "left"},
                              {"kind": "pivot", "wheel": "right"})):
        theta = M.wrap(poses[i + 1][2] - poses[i][2])
        m = M.match(caps[i], caps[i + 1], theta, 480.0)
        legs.append(dict(more, theta=theta, t=m["t"], cost=m["cost"], sharp=m["sharp"]))
    return legs


class ScanMatch(unittest.TestCase):
    def test_finds_how_the_lidar_moved_and_turned(self):
        rnd = random.Random(3)
        mount = (0.0, 0.0, 0.0)
        a = capture(0.0, 0.0, 0.0, mount, rnd)
        b = capture(240.0, -90.0, 7.0, mount, rnd)
        m = M.match(a, b, 6.0)                    # the IMU is a degree off
        self.assertAlmostEqual(m["t"][0], 240.0, delta=10.0)
        self.assertAlmostEqual(m["t"][1], -90.0, delta=10.0)
        self.assertAlmostEqual(m["theta"], 7.0, delta=0.6)
        self.assertLess(m["cost"], 25.0)
        self.assertGreater(m["sharp"], 4.0)

    def test_own_parts_and_flicker_are_left_out(self):
        steady = [[1000, 0], [0, 2000], [-1500, 0]]
        scans = [steady + [[150, 20]] for _ in range(6)]           # a mast 15 cm from the lidar
        scans[2] = scans[2] + [[0, -900]]                          # seen in one revolution only
        out = M.merge(scans)
        self.assertEqual(len(out), 3)
        self.assertGreater(min(math.hypot(x, y) for x, y in out), 900.0)

    def test_points_drawn_with_an_assumed_mount_go_back_to_the_lidar_frame(self):
        # the app draws lidar point (500, 0) for a mount 40 mm ahead, turned 90 deg, at (40, 500)
        out = M.lidar_frame([[40, 500]], {"x": 40, "y": 0, "yaw": 90.0})
        self.assertAlmostEqual(out[0][0], 500.0, places=6)
        self.assertAlmostEqual(out[0][1], 0.0, places=6)


class MountFromMoves(unittest.TestCase):
    def test_mount_is_recovered_whichever_way_the_lidar_faces(self):
        for seed, mount, back in ((1, (137.0, -35.0, 12.0), False), (2, (-80.0, 60.0, 0.0), True)):
            legs = moves(mount, random.Random(seed), back)
            res = M.solve(legs)
            self.assertEqual(M.verdict(res, legs), [])
            self.assertAlmostEqual(M.wrap(res["yaw"] - mount[0]), 0.0, delta=2.5)
            self.assertAlmostEqual(res["x"], mount[1], delta=15.0)
            self.assertAlmostEqual(res["y"], mount[2], delta=15.0)
            self.assertAlmostEqual(res["base_mm"], M.WHEEL_BASE_MM, delta=20.0)

    def test_pivots_alone_also_show_the_front(self):
        mount = (137.0, -35.0, 12.0)
        legs = [g for g in moves(mount, random.Random(5)) if g["kind"] == "pivot"]
        res = M.solve(legs)
        self.assertAlmostEqual(M.wrap(res["yaw"] - mount[0]), 0.0, delta=8.0)

    def test_a_straight_move_alone_gives_the_front_but_not_the_position(self):
        res = M.solve([{"kind": "drive", "sign": -1.0, "heading": 0.0, "theta": 0.0, "t": (0.0, 250.0)}])
        self.assertAlmostEqual(res["yaw"], 90.0, places=6)     # moving back, the lidar saw itself go "left"
        self.assertIsNone(res["x"])

    def test_a_curved_move_is_not_taken_for_a_straight_one(self):
        self.assertIsNone(M.solve([{"kind": "drive", "sign": 1.0, "heading": 12.0, "theta": 24.0, "t": (140.0, 20.0)}]))

    def test_a_move_whose_scans_do_not_fit_is_left_out(self):
        mount = (137.0, -35.0, 12.0)
        legs = moves(mount, random.Random(6))
        held = {"kind": "pivot", "wheel": "right", "theta": -47.0, "t": (150.0, -90.0), "cost": 69.0, "sharp": 9.0}
        res = M.solve(legs + [held])
        self.assertEqual(res["pivots"], 2)
        self.assertEqual(M.verdict(res, legs + [held]), [])
        self.assertAlmostEqual(res["x"], mount[1], delta=15.0)

    def test_wrong_wheel_distance_is_not_trusted(self):
        legs = moves((137.0, -35.0, 12.0), random.Random(4))
        res = M.solve(legs)
        res["base_mm"] = 170.0                                  # as if a "standing" wheel had slid
        self.assertTrue(any("apart" in w for w in M.verdict(res, legs)))

    def test_grip_of_a_wheel(self):
        self.assertAlmostEqual(M.grip(117.0, math.degrees(1.0)), 1.0, places=6)   # a full pivot
        self.assertLess(M.grip(185.0, 0.5), 0.02)                # turned 185 mm, robot hardly moved
        self.assertIsNone(M.grip(10.0, 3.0))                     # too little to judge


if __name__ == "__main__":
    unittest.main()
