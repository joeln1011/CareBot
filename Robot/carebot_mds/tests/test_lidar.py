"""Hardware-free checks of the lidar: packet decoding, scans in room
coordinates, the reader thread on a fake serial port, mount calibration, and
what the planner does with a scan.

Run: python -m unittest discover -s tests -v
"""
import ast
import math
import os
import random
import sys
import time
import traceback
import types
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
import config as C
import lidar as L
import sim
from drive import Pose
from planner import Inputs, LocalMap, Planner, Target
from sensors import LidarReader


def sample(angle, mm, new_turn=False, quality=15):
    """One standard-scan sample as the lidar sends it."""
    a, d = int(round(angle * 64)), int(round(mm * 4))
    return bytes(((quality << 2) | (0 if new_turn else 2) | (1 if new_turn else 0),
                  ((a & 0x7F) << 1) | 1, a >> 7, d & 0xFF, d >> 8))


def revolution(ranges):
    """360 samples, one per degree; ranges = function of the lidar's own angle."""
    return b"".join(sample(a, ranges(a), new_turn=(a == 0)) for a in range(360))


def scan_of(points, x=0.0, y=0.0, n=0, t=0.0):
    """A Scan with exactly these room points, seen from (x, y)."""
    bins = [0.0] * 180
    for px, py in points:
        k = int((math.degrees(math.atan2(py - y, px - x)) % 360.0) / 2.0) % 180
        d = math.hypot(px - x, py - y)
        bins[k] = d if bins[k] == 0 else min(bins[k], d)
    return L.Scan(t, n, x, y, list(points), bins, [0.0] * 360, 360)


class Packets(unittest.TestCase):
    def test_samples_round_trip(self):
        buf = bytearray(sample(0.0, 1234.5, True) + sample(90.25, 0) + sample(359.5, 8000))
        out, skipped = L.parse_samples(buf)
        self.assertEqual(skipped, 0)
        self.assertEqual(out, [(1, 0.0, 1234.5), (0, 90.25, 0.0), (0, 359.5, 8000.0)])
        self.assertEqual(len(buf), 0)

    def test_resyncs_after_garbage_and_keeps_a_partial_sample(self):
        whole = sample(10.0, 500) + sample(11.0, 600)
        buf = bytearray(b"\x00\x00\x00" + whole + sample(12.0, 700)[:3])
        out, skipped = L.parse_samples(buf)
        self.assertEqual([round(mm) for _, _, mm in out], [500, 600])
        self.assertEqual(skipped, 3)
        self.assertEqual(len(buf), 3)                      # the unfinished sample waits for its last bytes
        buf += sample(12.0, 700)[3:]
        self.assertEqual(L.parse_samples(buf)[0], [(0, 12.0, 700.0)])

    def test_info_and_health_replies(self):
        reply = bytes((0xA5, 0x5A, 0x14, 0, 0, 0, 0x04, 0x18, 0x1D, 0x01, 0x07)) + bytes(range(16))
        info = L.parse_info(L.parse_reply(bytearray(reply), 20))
        self.assertEqual((info["model"] >> 4, info["firmware"], info["hardware"]), (1, "1.29", 7))
        self.assertIsNone(L.parse_reply(bytearray(reply[:-1]), 20))
        self.assertEqual(L.parse_health(bytes((2, 0x34, 0x12))), (2, 0x1234))


class Scans(unittest.TestCase):
    def build(self, mount, samples, pose=(0.0, 0.0, 0.0), body=(-130.0, 140.0, 110.0)):
        b = L.ScanBuilder(mount, 2.0, 150.0, 3500.0, body)
        ox, oy = b.origin(*pose)
        for ang, mm in samples:
            b.add(ang, mm, ox, oy, pose[2])
        return b.finish(1.0, ox, oy)

    def test_angles_are_clockwise_from_the_mount_direction(self):
        s = self.build(L.Mount(0, 0, 0.0), [(0.0, 1000.0), (90.0, 500.0)])
        pts = sorted((round(x), round(y)) for x, y in s.pts)
        self.assertEqual(pts, [(0, -500), (1000, 0)])      # 90 deg clockwise = to the robot's right

    def test_mount_yaw_offset_and_robot_pose(self):
        # lidar turned so that its 90-degree mark faces the robot's front, 50 mm ahead of the axle,
        # robot at (1000, 0) facing +y: a return at the lidar's 90 deg is straight ahead of the robot
        s = self.build(L.Mount(50.0, 0.0, 90.0), [(90.0, 800.0)], pose=(1000.0, 0.0, 90.0))
        (x, y), = s.pts
        self.assertAlmostEqual(x, 1000.0, delta=1.0)
        self.assertAlmostEqual(y, 850.0, delta=1.0)
        self.assertAlmostEqual(s.oy, 50.0, delta=0.1)

    def test_no_return_too_near_and_own_body_are_dropped(self):
        s = self.build(L.Mount(0, 0, 0.0), [(0.0, 0.0), (10.0, 100.0), (180.0, 200.0), (90.0, 200.0)],
                       body=(-250.0, 140.0, 110.0))
        self.assertEqual([(round(x), round(y)) for x, y in s.pts], [(0, -200)])   # only the one beside the robot

    def test_far_returns_clear_but_are_not_mapped(self):
        s = self.build(L.Mount(0, 0, 0.0), [(0.0, 6000.0)])
        self.assertEqual(s.pts, [])
        self.assertEqual(s.bins[0], 6000.0)

    def test_free_along_and_nearest(self):
        s = scan_of([(1000.0, 50.0), (600.0, 400.0), (-500.0, 0.0)])
        self.assertAlmostEqual(s.free_along(0, 0, 0.0, 120.0, 2000.0), 1000.0)
        self.assertIsNone(s.free_along(0, 0, 0.0, 30.0, 2000.0))
        self.assertAlmostEqual(s.free_along(0, 0, 180.0, 120.0, 2000.0), 500.0)
        self.assertEqual(s.nearest(0, 0, 3.0, 5.0, 200.0, 2000.0)[1:], (1000.0, 50.0))
        self.assertIsNone(s.nearest(0, 0, 3.0, 5.0, 200.0, 900.0))


class PoseLookup(unittest.TestCase):
    def test_interpolates_and_runs_on_briefly(self):
        p = Pose()
        p.hist.extend([(10.0, 0.0, 0.0, 0.0), (10.1, 10.0, 20.0, 0.0), (10.2, 20.0, 40.0, 0.0)])
        x, y, yaw = p.at(10.05)
        self.assertAlmostEqual(yaw, 5.0)
        self.assertAlmostEqual(x, 10.0)
        self.assertAlmostEqual(p.at(10.25)[2], 25.0)       # still turning at 100 deg/s
        self.assertAlmostEqual(p.at(11.0)[2], 20.0)        # too long ago to extrapolate
        self.assertAlmostEqual(p.at(5.0)[2], 0.0)

    def test_heading_wraps(self):
        p = Pose()
        p.hist.extend([(1.0, 170.0, 0.0, 0.0), (2.0, -170.0, 0.0, 0.0)])
        self.assertAlmostEqual(abs(p.at(1.5)[2]), 180.0)


class FakePort(object):
    """A serial port that answers like an RPLIDAR A1 and then streams revolutions."""

    def __init__(self, ranges, health=0, silent_after=None):
        self.ranges, self.health, self.silent_after = ranges, health, silent_after
        self.rx, self.scanning, self.sent, self.closed = bytearray(), False, 0, False

    def write(self, data):
        cmd = data[1]
        if cmd == L.CMD_INFO:
            self.rx += bytes((0xA5, 0x5A, 0x14, 0, 0, 0, 0x04, 0x18, 0x1D, 0x01, 0x07)) + bytes(16)
        elif cmd == L.CMD_HEALTH:
            self.rx += bytes((0xA5, 0x5A, 0x03, 0, 0, 0, 0x06, self.health, 0, 0))
        elif cmd == L.CMD_SCAN:
            self.rx += L.SCAN_DESCRIPTOR
            self.scanning = True
        elif cmd == L.CMD_STOP:
            self.scanning = False

    def reset_input_buffer(self):
        self.rx = bytearray()

    @property
    def in_waiting(self):
        if self.scanning and not self.rx and (self.silent_after is None or self.sent < self.silent_after):
            self.rx += revolution(self.ranges)
            self.sent += 1
        return len(self.rx)

    def read(self, n):
        out = bytes(self.rx[:n])
        del self.rx[:n]
        return out

    def close(self):
        self.closed = True


class Reader(unittest.TestCase):
    def start(self, port):
        r = LidarReader(C, L.Mount(0, 0, 0.0), lambda t: (0.0, 0.0, 0.0), opener=lambda: port)
        r.POLL_S, r.RETRY_S = 0.002, 0.05
        r.start()
        return r

    def wait(self, cond, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            time.sleep(0.01)
        return cond()

    def test_publishes_one_scan_per_revolution(self):
        r = self.start(FakePort(lambda a: 1000.0 if a < 180 else 0.0))
        try:
            self.assertTrue(self.wait(lambda: r.count >= 3), r.error)
            s = r.scan
            self.assertTrue(r.ok)
            self.assertEqual(s.samples, 360)
            self.assertEqual(r.info["firmware"], "1.29")
            self.assertTrue(80 <= len(s.pts) <= 91, len(s.pts))            # half a circle, one point per 2 deg
            self.assertTrue(all(abs(math.hypot(x, y) - 1000.0) < 1.0 for x, y in s.pts))
            self.assertTrue(all(y <= 1.0 for x, y in s.pts))               # 0..180 clockwise = the right-hand side
        finally:
            r.close()

    def test_silence_is_reported_and_the_port_reopened(self):
        port = FakePort(lambda a: 800.0, silent_after=2)
        r = self.start(port)
        try:
            self.assertTrue(self.wait(lambda: r.restarts >= 1, 6.0))
            self.assertFalse(r.ok)
            self.assertIn("no data", r.error)
            self.assertTrue(port.closed)
        finally:
            r.close()

    def test_hardware_error_is_not_trusted(self):
        r = self.start(FakePort(lambda a: 800.0, health=2))
        try:
            self.assertTrue(self.wait(lambda: r.restarts >= 1))
            self.assertIsNone(r.scan)
            self.assertIn("hardware error", r.error)
        finally:
            r.close()


class MountCalibration(unittest.TestCase):
    """A robot standing in a cluttered room, turned to 18 headings; the lidar's
    137-degree mark really faces forward and it sits 20 mm behind the axle."""
    FRONT, LIDAR_X, SENSOR = 137.0, -20.0, 90.0

    def pairs(self, world, seed=1, headings=range(0, 360, 20)):
        rnd = random.Random(seed)
        for hd in headings:
            h = math.radians(hd)
            lx, ly = self.LIDAR_X * math.cos(h), self.LIDAR_X * math.sin(h)
            profile = [0.0] * 360
            for a in range(360):
                r = world.ray(lx, ly, math.radians(hd + self.FRONT - a), maxd=12000.0, with_person=False, lidar=True)
                profile[a] = 0.0 if rnd.random() < 0.04 else r + rnd.gauss(0, 6)
            sx, sy = self.SENSOR * math.cos(h), self.SENSOR * math.sin(h)
            tof = min(world.ray(sx, sy, math.radians(hd + d), with_person=False) for d in (-12, -6, 0, 6, 12))
            yield profile, tof + rnd.gauss(0, 10), hd

    def room(self):
        return sim.World((9000, 9000), room=(-900, -700, 1300, 1000),
                         rects=[(500, -300, 800, 100), (-700, 400, -300, 700), (-200, -700, 200, -500)],
                         circles=[(300, 700, 120), (-600, -300, 150)])

    def test_finds_the_direction_and_the_offset(self):
        cal = L.MountCalibrator(self.SENSOR)
        for profile, tof, hd in self.pairs(self.room()):
            cal.add(profile, tof, hd)
        res = cal.solve()
        self.assertTrue(res["ok"], res)
        self.assertAlmostEqual(res["front_deg"], self.FRONT, delta=3.0)
        self.assertAlmostEqual(res["mount"].yaw, self.FRONT, delta=3.0)
        self.assertAlmostEqual(res["mount"].x, self.LIDAR_X, delta=40.0)

    def test_needs_several_headings(self):
        cal = L.MountCalibrator(self.SENSOR)
        for profile, tof, hd in self.pairs(self.room(), headings=(0, 20, 40)):
            cal.add(profile, tof, hd)
        self.assertIsNone(cal.solve())
        self.assertFalse(cal.wanted(25.0))                 # that heading is already covered
        self.assertTrue(cal.wanted(100.0))

    def test_round_empty_room_is_not_conclusive(self):
        cal = L.MountCalibrator(self.SENSOR)
        for hd in range(0, 360, 20):                       # the same distance whichever way it faces
            cal.add([1000.0] * 360, 930.0, hd)
        res = cal.solve()
        self.assertFalse(res["ok"])

    def test_mount_file_round_trip(self):
        path = os.path.join(ROOT, "tests", "_mount_test.json")
        try:
            L.save_mount(path, L.Mount(-20.0, 0.0, 137.0, True), error_mm=12.0)
            m = L.load_mount(C, path)
            self.assertEqual((m.x, m.yaw, m.known, m.source), (-20.0, 137.0, True, "calibration"))
        finally:
            if os.path.exists(path):
                os.remove(path)
        self.assertEqual(L.load_mount(C, path).known, C.LIDAR_YAW_DEG is not None)


class Memory(unittest.TestCase):
    def test_lidar_points_are_remembered_and_cleared_when_seen_past(self):
        m = LocalMap()
        m.add_scan(1.0, scan_of([(1000.0, 0.0), (0.0, 800.0)]))
        self.assertEqual(len(m.pts), 2)
        m.add_scan(2.0, scan_of([(2500.0, 0.0)]))           # now sees 2.5 m where the 1 m thing was
        left = sorted((round(p[0]), round(p[1])) for p in m.pts)
        self.assertEqual(left, [(0, 800), (2500, 0)])        # the other one: no return there, nothing known

    def test_each_sensor_clears_only_its_own_points(self):
        m = LocalMap()
        m.update(1.0, 0.0, 0.0, 0.0, 600.0, 2000.0)          # distance sensor: something low at 0.6 m
        n = len(m.pts)
        m.add_scan(2.0, scan_of([(2500.0, 0.0)]))            # the lidar's plane passes over it
        self.assertEqual(len([p for p in m.pts if p[3] == LocalMap.TOF]), n)
        m.add_scan(3.0, scan_of([(900.0, 0.0)]))
        m.update(4.0, 0.0, 0.0, 0.0, 2000.0, 2000.0)         # the sensor sees nothing ahead: its points
        self.assertLess(len([p for p in m.pts if p[3] == LocalMap.TOF]), n)      # in the beam's centre go...
        self.assertEqual(len([p for p in m.pts if p[3] == LocalMap.LIDAR]), 2)   # ...the lidar's stay

    def test_the_patient_is_not_remembered_as_an_obstacle(self):
        m = LocalMap()
        m.add_scan(1.0, scan_of([(1500.0, 0.0), (1500.0, 900.0)]), skip=(1550.0, 0.0), skip_r=400.0)
        self.assertEqual([(round(p[0]), round(p[1])) for p in m.pts], [(1500, 900)])


class PlannerWithLidar(unittest.TestCase):
    def step(self, p, t, scan, **kw):
        args = dict(t=t, running=True, tof_mm=2000.0, lidar=scan, lidar_age=0.05)
        args.update(kw)
        return p.step(Inputs(**args))

    def approaching(self, **kw):
        """A planner heading for a patient 3 m straight ahead."""
        p = Planner(C)
        self.step(p, 100.0, None, target=Target(100.0, 0, 0, .9, 3000), **kw)
        self.assertEqual(p.state, "APPROACH")
        return p

    def test_something_beside_the_beam_stops_the_robot(self):
        # 100 mm left of the centre line, 300 mm ahead: the distance sensor's beam misses it
        # (it reads 2 m), the robot's left side would not
        p = self.approaching()
        l, r = self.step(p, 100.1, scan_of([(300.0, 100.0)], n=1), target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.state, "AVOID")
        self.assertLess(p.lidar_front, C.STOP_MM)
        self.assertLessEqual(max(l, r), 0.0)

    def test_without_the_lidar_the_same_thing_is_not_seen(self):
        p = self.approaching()
        l, r = self.step(p, 100.1, None, target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.state, "APPROACH")
        self.assertGreater(min(l, r), 0.0)

    def test_a_stale_scan_is_ignored(self):
        p = self.approaching()
        self.step(p, 100.1, scan_of([(300.0, 100.0)], n=1), lidar_age=C.LIDAR_STALE_S + 0.5,
                  target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.state, "APPROACH")
        self.assertIsNone(p.lidar_front)

    def test_gap_is_picked_from_the_scan_without_turning_to_look(self):
        wall = [(300.0, y) for y in range(-100, 1500, 40)]   # blocks ahead and to the left
        p = self.approaching()
        l, r = self.step(p, 100.1, scan_of(wall, n=1), target=Target(100.0, 0, 0, .9, 3000))
        # the wall is in the obstacle memory at once, so the path already bends around it...
        self.assertEqual(p.state, "APPROACH")
        self.assertGreater(l, r)                             # ...turning right, on the spot
        # ...and if an avoid manoeuvre is needed all the same, it does not sweep the sensor
        p._enter_avoid(Inputs(t=100.1, tof_mm=2000.0), 100.1, True, p.lidar_front, True, "test")
        self.assertEqual((p.state, p.phase), ("AVOID", "SCAN_GOTO"))
        self.step(p, 100.2, scan_of(wall, n=2), target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual((p.state, p.phase), ("AVOID", "TURN"))
        self.assertIn("Lidar shows a gap", p.reason)
        self.assertLess(p._p["rel"], 0)                      # the opening is to the right
        self.assertEqual(p.scan["by"], "lidar")

    def test_low_obstacle_only_the_sensor_sees_is_swept_as_before(self):
        p = self.approaching()
        self.step(p, 100.1, scan_of([(3000.0, 900.0)], n=1), tof_mm=200.0, target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual((p.state, p.phase), ("AVOID", "BACKUP"))    # first: does it recede? (see below)
        # backed up 10 cm, and the thing is 10 cm farther off: it stands in the room
        self.step(p, 101.6, scan_of([(2900.0, 900.0)], x=-100.0, n=2), tof_mm=300.0, x=-100.0, odo_mm=-100.0,
                  target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual((p.state, p.phase), ("AVOID", "SCAN_GOTO"))
        l, r = self.step(p, 101.7, scan_of([(2900.0, 900.0)], x=-100.0, n=3), tof_mm=300.0, x=-100.0,
                         odo_mm=-100.0, target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.phase, "SCAN_GOTO")               # turning to the start of the sweep
        self.assertNotEqual((l, r), (0, 0))

    def test_patient_distance_is_measured_by_the_lidar(self):
        p = Planner(C)
        legs = scan_of([(2590.0, 0.0), (2595.0, 60.0), (4000.0, 2000.0)])
        # the camera's box-height estimate says 3.0 m from the sensor; the legs are at 2.59 m
        self.step(p, 100.0, legs, target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.goal_src, "lidar")
        self.assertAlmostEqual(p.person_xy[0], 2590.0, delta=10.0)
        self.assertEqual([q for q in p.map.pts if q[0] < 3000], [])    # the patient is not an obstacle

    def test_something_much_nearer_than_the_camera_says_is_not_the_patient(self):
        p = Planner(C)
        self.step(p, 100.0, scan_of([(900.0, 0.0)]), target=Target(100.0, 0, 0, .9, 3000))
        self.assertEqual(p.goal_src, "camera")
        self.assertAlmostEqual(p.person_xy[0], 3090.0, delta=1.0)

    def test_close_up_the_camera_sees_only_legs_and_the_lidar_measures_them(self):
        # the picture ends at the patient's waist, so the box-height estimate says 3 m;
        # their legs are 0.9 m from the sensor, 20 deg to the left, a wall far behind them
        h = math.radians(20.0)
        legs = [(90.0 + 900.0 * math.cos(h), 900.0 * math.sin(h)), (90.0 + 3400.0 * math.cos(h), 3400.0 * math.sin(h))]
        p = Planner(C)
        self.step(p, 100.0, scan_of(legs), target=Target(100.0, 20, 20, .9, 3000, True))
        self.assertEqual(p.goal_src, "lidar")
        self.assertAlmostEqual(p.goal_dist, 900.0, delta=10.0)
        self.assertEqual([q for q in p.map.pts if q[0] < 3000], [])    # their legs are not an obstacle
        # a whole person in the picture is not mistaken for something that much nearer
        p = Planner(C)
        self.step(p, 100.0, scan_of(legs), target=Target(100.0, 20, 20, .9, 3000))
        self.assertEqual(p.goal_src, "lidar")
        self.assertAlmostEqual(p.goal_dist, 3400.0, delta=10.0)

    def test_legs_remembered_as_an_obstacle_are_forgotten_once_they_are_the_patient(self):
        legs = [(900.0, 300.0), (905.0, 360.0)]
        p = Planner(C)
        self.step(p, 100.0, scan_of(legs, n=1))                    # nobody seen yet: just something there
        self.assertEqual(len([q for q in p.map.pts if q[0] < 3000]), 2)
        b = math.degrees(math.atan2(330.0, 900.0 - 90.0))
        self.step(p, 100.2, scan_of(legs, n=2), target=Target(100.2, b, b, .9, 2800, True))
        self.assertEqual(p.goal_src, "lidar")
        self.assertEqual([q for q in p.map.pts if q[0] < 3000], [])

    def test_patient_placed_by_the_lidar_is_followed_when_the_camera_estimate_goes_wrong(self):
        p = Planner(C)
        self.step(p, 100.0, scan_of([(1500.0, 0.0), (4000.0, 2000.0)], n=1), target=Target(100.0, 0, 0, .9, 1700))
        self.assertAlmostEqual(p.person_xy[0], 1500.0, delta=10.0)
        # now only their legs are in the picture: "3.2 m", but nothing in it reaches the top or bottom edge
        self.step(p, 100.4, scan_of([(1480.0, 30.0), (4000.0, 2000.0)], n=2), target=Target(100.4, 0, 0, .9, 3200))
        self.assertIn(p.goal_src, ("lidar", "sensor"))
        self.assertAlmostEqual(p.person_xy[0], 1480.0, delta=30.0)
        # somebody else, in another direction, is not the patient that was measured
        self.step(p, 100.8, scan_of([(1480.0, 30.0), (4000.0, 2000.0)], n=3), target=Target(100.8, 60, 60, .9, 3200))
        self.assertEqual(p.goal_src, "camera")

    def test_patient_within_reach_but_beside_the_robot_is_faced_not_driven_past(self):
        h = math.radians(40.0)
        legs = [(90.0 + 350.0 * math.cos(h), 350.0 * math.sin(h))]     # within reach (ARRIVE_MM)
        p = Planner(C)
        self.step(p, 100.0, scan_of(legs, n=1), target=Target(100.0, 40, 40, .9, 1100, True))
        self.assertEqual(p.state, "APPROACH")
        l, r = self.step(p, 100.1, scan_of(legs, n=2), target=Target(100.1, 40, 40, .9, 1100, True))
        self.assertEqual(p.v, 0.0)
        self.assertGreater(r, l)                                   # turning left, on the spot
        self.assertIn("turning to face", p.reason)
        # facing them, with the distance sensor on their legs: arrived
        yaw = p.goal
        d = math.hypot(legs[0][0], legs[0][1]) - C.SENSOR_AHEAD_MM
        self.step(p, 100.5, scan_of(legs, n=3), yaw=yaw, tof_mm=d, target=Target(100.5, 0, yaw, .9, 1100, True))
        self.assertEqual(p.state, "ARRIVED")

    def test_patient_the_camera_lost_close_up_is_kept_while_the_lidar_still_sees_them(self):
        h = math.radians(40.0)
        legs = [(90.0 + 350.0 * math.cos(h), 350.0 * math.sin(h))]     # within reach (ARRIVE_MM)
        p = Planner(C)
        self.step(p, 100.0, scan_of(legs, n=1), target=Target(100.0, 40, 40, .9, 1100, True))
        self.step(p, 105.0, scan_of(legs, n=2))                    # 5 s without a sighting, legs still there
        self.assertEqual(p.state, "APPROACH")
        self.assertIsNotNone(p.person_xy)
        self.step(p, 105.1, scan_of([(3000.0, 2000.0)], n=3))      # they walked off
        self.assertEqual(p.state, "SEARCH")

    def test_table_leg_in_front_of_a_sitting_patient_is_not_the_patient(self):
        # as measured in the living room: the camera puts the patient at 3.3 m, a coffee
        # table's leg stands 2.15 m away in the same direction
        p = Planner(C)
        self.step(p, 100.0, scan_of([(2240.0, 0.0)]), target=Target(100.0, 0, 0, .55, 3300))
        self.assertEqual(p.goal_src, "camera")
        self.assertGreater(p.goal_dist, 3000.0)
        self.assertEqual(len(p.map.pts), 1)                        # the leg is an obstacle on the way

    def test_never_reverses_into_something_behind(self):
        p = Planner(C)
        behind = scan_of([(-200.0, 0.0), (3000.0, 0.0)])
        p._enter_avoid(Inputs(t=100, tof_mm=100), 100, True, 100, False, "test", backup=True)
        self.assertEqual(p.phase, "BACKUP")
        self.assertEqual(self.step(p, 100.0, behind, tof_mm=100.0), (0, 0))
        self.assertIn("not reversing", p.note)

    def test_lidar_alone_creeps_when_the_distance_sensor_fails(self):
        p = Planner(C)
        clear = scan_of([(3200.0, 900.0)])
        self.step(p, 100.0, clear, tof_mm=None, target=Target(100.0, 0, 0, .9, 3000))
        l, r = self.step(p, 100.1, scan_of([(3200.0, 900.0)], n=1), tof_mm=None, target=Target(100.0, 0, 0, .9, 3000))
        self.assertGreater(min(l, r), 0.0)
        self.assertLessEqual(p.v, C.MIN_MM_S * 1.5)
        self.assertIn("lidar alone", p.note)


class PatientMovesAfterArrival(unittest.TestCase):
    """Arrived, and then the patient goes somewhere else.  A sofa stands right
    behind where they were, so the place in front of the robot never looks empty."""
    SOFA = [(790.0, float(y)) for y in range(-400, 401, 40)]     # 0.7 m in front of the sensor
    LEGS = [(440.0, 0.0), (440.0, -80.0), (440.0, 80.0)]         # the patient, 0.35 m in front of it
    THERE = (90.0 + 1500.0 * math.cos(math.radians(50.0)), 1500.0 * math.sin(math.radians(50.0)))

    def step(self, p, t, points, tof, target):
        self.n = getattr(self, "n", 0) + 1
        return p.step(Inputs(t=t, running=True, tof_mm=tof, lidar=scan_of(points, n=self.n), lidar_age=0.05,
                             target=target))

    def arrived(self):
        p = Planner(C)
        near = Target(100.0, 0, 0, .9, 350)
        self.step(p, 100.0, self.SOFA + self.LEGS, 350.0, near)
        self.step(p, 100.1, self.SOFA + self.LEGS, 350.0, near)
        self.assertEqual(p.state, "ARRIVED")
        return p

    def test_patient_seen_somewhere_else_is_followed(self):
        p = self.arrived()
        for k, t in enumerate((101.0, 101.5, 102.0)):            # 1.5 m away, 50 deg to the left
            self.assertEqual(p.state, "ARRIVED")
            self.step(p, t + 0.1, self.SOFA + [self.THERE], 700.0, Target(t, 50, 50, .8, 1400))
        self.assertEqual(p.state, "APPROACH")
        self.assertIn("Patient moved", p.events[-1][3])
        self.assertEqual(p.goal_src, "lidar")
        l, r = self.step(p, 102.2, self.SOFA + [self.THERE], 700.0, Target(102.0, 50, 50, .8, 1400))
        self.assertGreater(r, l)                                 # turning left, toward them

    def test_one_far_sighting_is_not_enough(self):
        p = self.arrived()
        self.step(p, 101.1, self.SOFA + [self.THERE], 700.0, Target(101.0, 50, 50, .8, 1400))
        for k in range(1, 40):                                   # nothing more of it: a face on the television
            self.step(p, 101.1 + 0.1 * k, self.SOFA + [self.THERE], 700.0, Target(101.0, 50, 50, .8, 1400))
        self.assertEqual(p.state, "ARRIVED")

    def test_patient_seen_within_reach_again_starts_the_count_anew(self):
        p = self.arrived()
        self.step(p, 101.1, self.SOFA + [self.THERE], 700.0, Target(101.0, 50, 50, .8, 1400))
        self.step(p, 101.6, self.SOFA + [self.THERE], 700.0, Target(101.5, 50, 50, .8, 1400))
        self.step(p, 102.1, self.SOFA + self.LEGS, 350.0, Target(102.0, 0, 0, .9, 350))     # back in front
        self.step(p, 102.6, self.SOFA + [self.THERE], 700.0, Target(102.5, 50, 50, .8, 1400))
        self.assertEqual(p.state, "ARRIVED")

    def test_rough_camera_distance_just_out_of_reach_is_not_enough(self):
        p = self.arrived()
        for t in (101.0, 101.5, 102.0, 102.5):                   # no lidar return there: camera estimate only
            self.step(p, t + 0.1, self.SOFA, 700.0, Target(t, 50, 50, .8, 900))
        self.assertEqual(p.state, "ARRIVED")
        for t in (103.0, 103.5, 104.0, 104.5):
            self.step(p, t + 0.1, self.SOFA, 700.0, Target(t, 50, 50, .8, 2200))
        self.assertEqual(p.state, "APPROACH")


def room_scan(x, y, n=0, real=None, room=(-1500.0, -1200.0, 3400.0, 1200.0)):
    """What the lidar sees in an empty room with the robot's odometry at (x, y).
    real = where the robot really stands, when its wheels turned without moving it."""
    rx, ry = (x, y) if real is None else real
    x0, y0, x1, y1 = room
    bins, pts = [0.0] * 180, []
    for k in range(180):
        a = math.radians(2.0 * k + 1.0)
        ca, sa = math.cos(a), math.sin(a)
        r = min((x1 - rx) / ca if ca > 0 else (x0 - rx) / ca, (y1 - ry) / sa if sa > 0 else (y0 - ry) / sa)
        bins[k] = r
        if r <= C.LIDAR_MAX_MM:
            pts.append((x + r * ca, y + r * sa))
    return L.Scan(0.0, n, x, y, pts, bins, [0.0] * 360, 360)


class CableInFrontOfTheSensor(unittest.TestCase):
    """A near reading that only the distance sensor has is checked by backing
    away from it: a thing in the room recedes, the robot's own cable does not."""
    DT = 1.0 / 15
    FAR = staticmethod(lambda real_x: 2000.0)
    CABLE = staticmethod(lambda real_x: 120.0)

    def setUp(self):
        self.p = Planner(C)
        self.t, self.yaw, self.odo, self.n = 100.0, 0.0, 0.0, 0
        self.x = self.y = self.rx = self.ry = 0.0
        self.seen, self.covered_ever = [], False

    def run_for(self, seconds, reading, slip=False, lidar=True):
        """The planner in a closed loop, the robot moving as commanded (or, with
        slip, its wheels turning on the spot); reading(real x) = the distance sensor."""
        p = self.p
        for _ in range(int(round(seconds / self.DT))):
            self.n += 1
            scan = room_scan(self.x, self.y, self.n, real=(self.rx, self.ry)) if lidar else None
            p.step(Inputs(t=self.t, running=True, tof_mm=reading(self.rx), lidar=scan, lidar_age=0.05,
                          x=self.x, y=self.y, yaw=self.yaw, odo_mm=self.odo,
                          target=Target(self.t, -self.yaw, 0.0, .9, 3000)))
            self.seen.append((p.state, p.phase))
            self.covered_ever = self.covered_ever or p.covered
            h = math.radians(self.yaw)
            dx, dy = p.v * math.cos(h) * self.DT, p.v * math.sin(h) * self.DT
            self.x, self.y, self.odo = self.x + dx, self.y + dy, self.odo + p.v * self.DT
            if not slip:
                self.rx, self.ry = self.rx + dx, self.ry + dy
            self.yaw += p.w * self.DT
            self.t += self.DT

    def test_lidar_shows_how_far_the_robot_really_moved(self):
        here, back = room_scan(0.0, 0.0, 1), room_scan(-80.0, 0.0, 2)
        self.assertAlmostEqual(Planner._lidar_shift(here, back, 0.0), -80.0, delta=30.0)
        self.assertAlmostEqual(Planner._lidar_shift(back, here, 0.0), 80.0, delta=30.0)
        slipped = room_scan(-80.0, 0.0, 3, real=(0.0, 0.0))          # odometry moved, the robot did not
        self.assertAlmostEqual(Planner._lidar_shift(here, slipped, 0.0), 0.0, delta=5.0)
        self.assertIsNone(Planner._lidar_shift(here, scan_of([(900.0, 0.0)]), 0.0))   # nothing to compare

    def test_reading_that_does_not_recede_is_the_robots_own_cable(self):
        self.run_for(0.3, self.FAR)
        self.assertEqual(self.p.state, "APPROACH")
        self.run_for(3.0, self.CABLE)
        self.assertIn(("AVOID", "BACKUP"), self.seen)                # stopped and backed away from it...
        self.assertTrue(self.p.covered)                              # ...it came along: not an obstacle
        self.assertNotIn(("AVOID", "SCAN_GOTO"), self.seen)          # no sweep, no detour
        self.assertEqual(self.p.state, "APPROACH")
        self.assertEqual(self.p.avoid_count, 0)
        self.assertGreater(self.p.v, 0.0)                            # driving on, on the lidar, slowly
        self.assertLessEqual(self.p.v, C.MIN_MM_S * 1.5)
        self.assertIn("lidar alone", self.p.note)
        self.assertTrue(any("carries it along" in e[3] for e in self.p.events))

    def test_covered_sensor_is_used_again_once_it_reads_clear(self):
        self.run_for(0.3, self.FAR)
        self.run_for(3.0, self.CABLE)
        self.assertTrue(self.p.covered)
        self.run_for(1.5, self.FAR)
        self.assertFalse(self.p.covered)
        self.assertGreater(self.p.v, C.MIN_MM_S * 1.5)               # back to normal speed

    def test_low_thing_in_the_room_recedes_and_is_avoided(self):
        self.run_for(0.3, self.FAR)
        self.run_for(4.0, lambda real_x: 220.0 - real_x)             # a low box: nearer as the robot nears
        self.assertFalse(self.covered_ever)
        self.assertIn(("AVOID", "BACKUP"), self.seen)
        self.assertIn(("AVOID", "SCAN_GOTO"), self.seen)             # swept, as before

    def test_wheels_spinning_on_the_spot_prove_nothing(self):
        # the reading stays the same because the robot did not move: the lidar shows that
        self.run_for(0.3, self.FAR)
        self.run_for(5.0, self.CABLE, slip=True)
        self.assertFalse(self.covered_ever)
        self.assertIn(("AVOID", "SCAN_GOTO"), self.seen)

    def test_without_the_lidar_nothing_is_left_out(self):
        self.run_for(0.3, self.FAR, lidar=False)
        self.run_for(4.0, self.CABLE, lidar=False)
        self.assertFalse(self.covered_ever)
        self.assertIn(("AVOID", "SCAN_GOTO"), self.seen)

    def test_thing_gone_after_backing_up_is_not_driven_around(self):
        self.run_for(0.3, self.FAR)
        until = self.t + 0.5                                         # a cable swings past the sensor
        self.run_for(4.0, lambda real_x: 120.0 if self.t < until else 2000.0)
        self.assertIn(("AVOID", "BACKUP"), self.seen)
        self.assertNotIn(("AVOID", "SCAN_GOTO"), self.seen)
        self.assertFalse(self.covered_ever)
        self.assertEqual(self.p.state, "APPROACH")
        self.assertEqual(self.p.avoid_count, 0)
        self.assertTrue(any("carrying on" in e[3] for e in self.p.events))
        self.assertEqual([q for q in self.p.map.pts if q[3] == LocalMap.TOF], [])   # nothing remembered of it

    def test_cable_ahead_while_driving_is_noticed_without_stopping(self):
        self.run_for(0.3, self.FAR)
        self.run_for(3.0, lambda real_x: 320.0)                      # never nearer, however far the robot drives
        self.assertTrue(self.p.covered)
        self.assertFalse(any(s == "AVOID" for s, _ in self.seen))

    def test_new_thing_appearing_nearer_is_judged_on_its_own(self):
        # the cable swings away just as a real box comes into the beam: the box recedes
        # when the robot backs up, measured from where the box was first seen
        self.run_for(0.3, self.FAR)
        self.run_for(0.4, lambda real_x: 390.0)
        box = self.rx + 200.0
        self.run_for(4.0, lambda real_x: box - real_x)
        self.assertFalse(self.covered_ever)
        self.assertIn(("AVOID", "SCAN_GOTO"), self.seen)


if __name__ == "__main__":
    unittest.main()


class SensorAimCheck(unittest.TestCase):
    """The robot moves about a furnished room; the distance sensor has been
    pushed aside on its bracket and looks AIM degrees left of straight ahead."""

    def room(self, low=()):
        return sim.World((9000, 9000), room=(-1800, -1500, 2200, 1700),
                         rects=[(700, -500, 1100, 100), (-1300, 600, -700, 1000), (-300, -1500, 300, -1100),
                                (1500, 900, 2200, 1700)],
                         circles=[(300, 800, 150), (-900, -500, 180), (1400, -1000, 60)], low=low)

    def watch(self, aim_deg, places=140, seed=3, low=(), world=None, aim=None, t=0.0, each=None,
              sits=None, reads=0.0, noise=10.0):
        sits = C.SENSOR_AHEAD_MM if sits is None else sits   # where the sensor really is; how much too far it reads
        rnd, world = random.Random(seed), world or self.room(low)
        builder = L.ScanBuilder(L.Mount(sim.LIDAR_AT[0], sim.LIDAR_AT[1], 0.0), C.LIDAR_BIN_DEG, C.LIDAR_MIN_MM,
                                C.LIDAR_MAX_MM)
        aim, n = aim or L.SensorAim(C.SENSOR_AHEAD_MM), 0
        while n < places:
            x, y, yaw = rnd.uniform(-1600, 2000), rnd.uniform(-1300, 1500), rnd.uniform(-180, 180)
            if world.clearance(x, y) < 220:
                continue
            n += 1
            h = math.radians(yaw)
            sx, sy = x + sits * math.cos(h), y + sits * math.sin(h)
            tof = min(world.ray(sx, sy, math.radians(yaw + aim_deg + d), with_person=False) for d in (-12, -6, 0, 6, 12))
            scan = sim.lidar_scan(world, builder, (x, y, yaw), (x, y, yaw), 0.0, n, rnd)
            if aim.add(scan, tof + reads + rnd.gauss(0, noise), x, y, yaw, t + n) and each:
                each(n, aim.solve())
        return aim

    def test_a_straight_sensor_is_found_straight(self):
        res = self.watch(0.0).solve()
        self.assertTrue(res["known"], res)
        self.assertAlmostEqual(res["deg"], 0.0, delta=4.0)
        self.assertFalse(res["off"])

    def test_a_sensor_turned_left_is_reported(self):
        res = self.watch(20.0).solve()
        self.assertTrue(res["known"] and res["off"], res)
        self.assertAlmostEqual(res["deg"], 20.0, delta=4.0)
        self.assertGreater(res["ahead_fit_mm"], 2 * res["fit_mm"])

    def test_a_sensor_turned_right_is_reported(self):
        res = self.watch(-16.0, seed=8).solve()
        self.assertTrue(res["known"] and res["off"], res)
        self.assertAlmostEqual(res["deg"], -16.0, delta=4.0)

    def test_a_few_degrees_are_not_reported(self):
        res = self.watch(5.0, seed=5).solve()
        self.assertTrue(res["known"], res)
        self.assertFalse(res["off"])

    def test_low_things_only_the_sensor_sees_do_not_mislead(self):
        low = [(-200, 200, 100, 320), (900, 700, 1200, 800), (-1200, -200, -1100, 200), (400, -900, 700, -800)]
        for aim_deg in (0.0, 20.0):
            res = self.watch(aim_deg, seed=11, low=low).solve()
            self.assertTrue(res["known"], res)
            self.assertAlmostEqual(res["deg"], aim_deg, delta=4.0)

    def test_a_sensor_that_sits_and_reads_a_little_differently(self):
        # 40 mm further back than the config says, reading 30 mm long, twice the noise
        for aim_deg in (0.0, 20.0, -20.0):
            res = self.watch(aim_deg, seed=5, sits=C.SENSOR_AHEAD_MM - 40.0, reads=30.0, noise=20.0).solve()
            self.assertTrue(res["known"], res)
            self.assertAlmostEqual(res["deg"], aim_deg, delta=4.0)
            self.assertEqual(res["off"], aim_deg != 0.0)

    def test_needs_many_places_and_headings(self):
        self.assertIsNone(self.watch(20.0, places=12).solve())
        aim = self.watch(20.0)
        one_way = {k: v for k, v in aim.samples.items() if k[2] in (0, 1, 2)}
        aim.samples = one_way
        self.assertIsNone(aim.solve())

    def test_straightening_the_sensor_is_noticed(self):
        aim = self.watch(20.0)
        self.assertTrue(aim.solve()["off"])
        seen = []                                           # (places since, verdict) after each new pair
        self.watch(0.0, places=120, seed=21, aim=aim, t=1000.0, each=lambda n, res: seen.append((n, aim.verdict)))
        straight = [n for n, v in seen if not v["off"]]
        self.assertTrue(straight and straight[0] <= 70, [(n, v["deg"]) for n, v in seen])
        self.assertFalse(any(v["off"] for n, v in seen if n > straight[0]))
        self.assertAlmostEqual(aim.verdict["deg"], 0.0, delta=4.5)

    def test_a_knock_during_use_is_noticed(self):
        aim = self.watch(0.0)
        self.assertFalse(aim.solve()["off"])
        seen = []
        self.watch(-22.0, places=120, seed=22, aim=aim, t=1000.0, each=lambda n, res: seen.append((n, aim.verdict)))
        off = [n for n, v in seen if v["off"]]
        self.assertTrue(off and off[0] <= 70, [(n, v["deg"]) for n, v in seen])
        self.assertAlmostEqual(aim.verdict["deg"], -22.0, delta=4.5)

    def test_an_unchanged_sensor_keeps_its_verdict(self):
        for aim_deg in (0.0, 20.0):
            aim = self.watch(aim_deg)
            aim.solve()
            seen = []
            self.watch(aim_deg, places=300, seed=23, aim=aim, t=1000.0,
                       each=lambda n, res: seen.append(aim.verdict["deg"]))
            self.assertLess(max(abs(d - aim_deg) for d in seen), 5.0)
            self.assertGreater(len(aim.samples), 100)       # nothing was thrown away

    def test_starting_again_forgets_everything(self):
        aim = self.watch(20.0)
        aim.solve()
        aim.reset()
        self.assertEqual((aim.samples, aim.result, aim.verdict), ({}, None, None))

    def test_the_same_place_and_heading_counts_once(self):
        world, rnd = self.room(), random.Random(1)
        builder = L.ScanBuilder(L.Mount(sim.LIDAR_AT[0], sim.LIDAR_AT[1], 0.0), C.LIDAR_BIN_DEG, C.LIDAR_MIN_MM,
                                C.LIDAR_MAX_MM)
        aim = L.SensorAim(C.SENSOR_AHEAD_MM)
        took = 0
        for n in range(20):                                 # standing still in front of a box's corner
            scan = sim.lidar_scan(world, builder, (200.0, 0.0, 0.0), (200.0, 0.0, 0.0), 0.0, n, rnd)
            took += aim.add(scan, 410.0, 200.0, 0.0, 0.0)
        self.assertEqual((took, len(aim.samples)), (1, 1))
        for n in range(5):                                  # square in front of its long side: any direction fits
            scan = sim.lidar_scan(world, builder, (200.0, -200.0, 0.0), (200.0, -200.0, 0.0), 0.0, n, rnd)
            self.assertFalse(aim.add(scan, 410.0, 200.0, -200.0, 0.0))

    def test_open_floor_and_a_bare_round_room_say_nothing(self):
        aim = L.SensorAim(C.SENSOR_AHEAD_MM)
        ring = [(1000.0 * math.cos(math.radians(a)), 1000.0 * math.sin(math.radians(a))) for a in range(0, 360, 2)]
        for hd in range(0, 360, 10):                        # the same distance whichever way it looks
            self.assertFalse(aim.add(scan_of(ring), 910.0, 0.0, 0.0, float(hd)))
        self.assertFalse(aim.add(scan_of(ring), 2000.0, 0.0, 0.0, 0.0))     # nothing in range
        self.assertIsNone(aim.solve())


def app_methods(*names):
    """app.py starts the hardware when imported: take only these methods of App."""
    with open(os.path.join(ROOT, "app.py"), encoding="utf-8") as f:
        tree = ast.parse(f.read())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "App")
    body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    ns = {"C": C, "L": L, "traceback": traceback}
    exec(compile(ast.Module(body=body, type_ignores=[]), "app.py", "exec"), ns)
    return [ns[n] for n in names]


class SensorAimInTheApp(unittest.TestCase):
    """The app feeds the check once per lidar revolution, when the pair can be trusted."""

    def setUp(self):
        self.watch_aim, self.aim_snapshot = app_methods("_watch_aim", "_aim_snapshot")
        self.app = types.SimpleNamespace(
            aim=L.SensorAim(C.SENSOR_AHEAD_MM), _aim_n=-1, calib=None, errors={},
            lidar=types.SimpleNamespace(mount=types.SimpleNamespace(known=True), age=lambda: 0.1),
            planner=types.SimpleNamespace(covered=False), imu=types.SimpleNamespace(rate=0.0),
            pose=types.SimpleNamespace(x=0.0, y=0.0, yaw=0.0))
        self.world = SensorAimCheck().room()
        self.rnd = random.Random(4)
        self.builder = L.ScanBuilder(L.Mount(sim.LIDAR_AT[0], sim.LIDAR_AT[1], 0.0), C.LIDAR_BIN_DEG, C.LIDAR_MIN_MM,
                                     C.LIDAR_MAX_MM)
        self.n = 0

    def at(self, x, y, yaw, aim_deg=0.0, tof_age=0.02):
        """The robot stands at (x, y, yaw): one revolution and one reading reach the app."""
        self.n += 1
        p, h = self.app.pose, math.radians(yaw)
        p.x, p.y, p.yaw = x, y, yaw
        sx, sy = x + C.SENSOR_AHEAD_MM * math.cos(h), y + C.SENSOR_AHEAD_MM * math.sin(h)
        tof = min(self.world.ray(sx, sy, math.radians(yaw + aim_deg + d), with_person=False) for d in (-12, -6, 0, 6, 12))
        scan = sim.lidar_scan(self.world, self.builder, (x, y, yaw), (x, y, yaw), float(self.n), self.n, self.rnd)
        self.watch_aim(self.app, float(self.n), scan, tof, tof_age)

    def wander(self, aim_deg, places=140):
        n = 0
        while n < places:
            x, y, yaw = self.rnd.uniform(-1600, 2000), self.rnd.uniform(-1300, 1500), self.rnd.uniform(-180, 180)
            if self.world.clearance(x, y) >= 220:
                n += 1
                self.at(x, y, yaw, aim_deg)

    def test_a_turned_sensor_shows_on_the_dashboard(self):
        self.assertEqual(self.aim_snapshot(self.app), {"n": 0, "need": L.SensorAim.MIN_SAMPLES, "known": False})
        self.wander(20.0)
        snap = self.aim_snapshot(self.app)
        self.assertTrue(snap["known"] and snap["off"], snap)
        self.assertAlmostEqual(snap["deg"], 20.0, delta=4.0)
        self.assertEqual(self.app.errors, {})

    def test_a_straight_sensor_is_left_in_peace(self):
        self.wander(0.0)
        snap = self.aim_snapshot(self.app)
        self.assertTrue(snap["known"], snap)
        self.assertFalse(snap["off"])

    def test_pairs_that_cannot_be_trusted_are_not_taken(self):
        app = self.app
        app.imu.rate = 40.0                                 # turning: sensor and lidar are read at different moments
        self.at(200.0, 0.0, 0.0)
        app.imu.rate, app.planner.covered = 0.0, True       # a cable hangs in front of the sensor
        self.at(200.0, 0.0, 0.0)
        app.planner.covered, app.calib = False, object()    # the lidar's direction is being measured
        self.at(200.0, 0.0, 0.0)
        app.calib, app.lidar.mount.known = None, False      # ...or is not known at all
        self.at(200.0, 0.0, 0.0)
        app.lidar.mount.known = True
        self.at(200.0, 0.0, 0.0, tof_age=5.0)               # no fresh distance reading
        self.assertEqual(len(app.aim.samples), 0)
        self.at(200.0, 0.0, 0.0)
        self.assertEqual(len(app.aim.samples), 1)
