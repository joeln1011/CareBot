"""Hardware-free checks: a wheel that turns without moving the robot is named,
and the IMU's direction is never "corrected" from the wheels.

Run: python -m unittest discover -s tests -v
"""
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from drive import Pose, traction_fault
from planner import WHEEL_BASE_MM, WHEEL_CIRC_MM

MM = WHEEL_CIRC_MM / 360.0                   # mm rolled per degree of wheel


def turn(dl, dr):
    return math.degrees((dr - dl) / WHEEL_BASE_MM)


class TractionFault(unittest.TestCase):
    def test_measured_on_the_robot(self):
        # (left wheel deg, right wheel deg, IMU deg) from the wheel test of 2026-11-24
        self.assertEqual(traction_fault(311 * MM, 0, -0.1), "left")      # left only, forward: no turn
        self.assertEqual(traction_fault(-316 * MM, 0, -0.4), "left")     # left only, backward
        self.assertIsNone(traction_fault(0, 311 * MM, 87.4))             # right only: turns as it should
        self.assertIsNone(traction_fault(0, -315 * MM, -93.1))
        self.assertIsNone(traction_fault(151 * MM, -152 * MM, -82.2))    # spin right: fine

    def test_straight_drive_with_one_idle_wheel(self):
        d = 150.0                                     # both encoders count 150 mm
        self.assertEqual(traction_fault(d, d, math.degrees(d / WHEEL_BASE_MM)), "left")     # pivots left
        self.assertEqual(traction_fault(d, d, -math.degrees(d / WHEEL_BASE_MM)), "right")
        self.assertIsNone(traction_fault(d, d, 2.0))  # drove straight: fine

    def test_healthy_turns_and_small_moves(self):
        self.assertIsNone(traction_fault(-60.0, 60.0, turn(-60.0, 60.0) * 0.85))   # spin, a little slip
        self.assertIsNone(traction_fault(200.0, 120.0, turn(200.0, 120.0) + 6.0))  # arc
        self.assertIsNone(traction_fault(20.0, 20.0, 30.0))                        # too short to judge

    def test_pushed_by_hand_is_not_a_wheel_fault(self):
        self.assertIsNone(traction_fault(100.0, 100.0, -120.0))   # fits neither wheel being idle


class ImuDirectionIsKept(unittest.TestCase):
    def test_slipping_wheel_does_not_mirror_the_heading(self):
        pose, enc, imu = Pose(), [0.0, 0.0], 0.0
        pose.update(0.0, tuple(enc), imu, True)
        for k in range(1, 40):                        # wheels say "right turn", the robot really turns left
            enc[0] += 20.0
            imu += 2.0
            pose.update(k * 0.07, tuple(enc), imu, True)
        self.assertGreater(pose.yaw, 60.0)            # the IMU is followed
        self.assertEqual(pose.imu_sign, 1.0)
        self.assertIn("disagreed", pose.sign_note)


if __name__ == "__main__":
    unittest.main()
