"""Hardware-free checks of the camera fault report and the IMU level reference.

Run: python -m unittest discover -s tests -v
"""
import math
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import config as C
import sensors
from sensors import ImuReader


def tilted(deg):
    """Unit 'up' vector tilted `deg` from (0, 1, 0)."""
    r = math.radians(deg)
    return (math.sin(r), math.cos(r), 0.0)


class CameraFault(unittest.TestCase):
    def setUp(self):
        self._saved = sensors.PiCameraSource, sensors.camera_detected

        def no_picamera(*a, **k):
            raise RuntimeError("Camera is not enabled")
        sensors.PiCameraSource = no_picamera

    def tearDown(self):
        sensors.PiCameraSource, sensors.camera_detected = self._saved

    def test_undetected_camera_is_a_fault_not_a_working_stream(self):
        sensors.camera_detected = lambda: False
        cam = sensors.open_camera(C)
        self.assertIn("No camera detected", cam.fault)
        self.assertFalse(cam.ok)

    def test_detected_camera_held_by_motion_is_not_a_fault(self):
        sensors.camera_detected = lambda: True
        self.assertEqual(sensors.open_camera(C).fault, "")

    def test_unknown_detection_is_not_a_fault(self):
        sensors.camera_detected = lambda: None
        self.assertEqual(sensors.open_camera(C).fault, "")

    def test_upside_down_camera_is_turned_upright(self):
        import cv2
        import numpy as np
        img = np.zeros((24, 32, 3), np.uint8)
        img[:12, :16] = 255                           # white block in the top-left corner
        jpg = cv2.imencode(".jpg", img)[1].tobytes()
        for rotation, corner in ((0, (2, 2)), (180, (21, 29))):
            cam = sensors.CameraStream("http://unused/", 0.1, rotation=rotation)
            cam.jpeg, cam.count = jpg, 1
            out = cam.frame()[0]
            self.assertGreater(int(out[corner][0]), 200)


class ColourCast(unittest.TestCase):
    def test_red_picture_becomes_grey(self):
        import numpy as np
        img = np.empty((48, 64, 3), np.uint8)
        img[:] = (56, 82, 132)                        # B, G, R of the red-tinted camera picture
        bal = sensors.ColorBalance()
        b, g, r = [float(x) for x in bal.apply(img).reshape(-1, 3).mean(axis=0)]
        self.assertLess(abs(r - g), 3)
        self.assertLess(abs(b - g), 3)

    def test_gains_are_limited_and_black_frames_ignored(self):
        import numpy as np
        bal = sensors.ColorBalance(limit=2.0)
        black = np.zeros((48, 64, 3), np.uint8)
        self.assertIs(bal.apply(black), black)
        red = np.zeros((48, 64, 3), np.uint8)
        red[:] = (5, 40, 250)                         # a red wall filling the view
        bal.apply(red)
        self.assertLessEqual(max(bal.gains), 2.0)
        self.assertGreaterEqual(min(bal.gains), 0.5)


class ImuLevelReference(unittest.TestCase):
    def setUp(self):
        self.imu = ImuReader("AD1", C.BUMP_MS2, imu=object())
        self.imu.up0 = self.imu.up = tilted(0)
        self.imu.bias = -9.3                      # learned while the robot was being turned
        for _ in range(50):
            self.imu._gyro.append((0.1, -0.2, 0.05))

    def hold(self, up, seconds, still=True, t0=100.0):
        done, t = False, t0
        while t <= t0 + seconds:
            done = self.imu._relevel(t, up, still) or done
            t += 0.2
        return done

    def test_motionless_at_a_new_attitude_becomes_level(self):
        up = tilted(63.7)
        self.assertTrue(self.hold(up, ImuReader.RELEVEL_S + 0.5))
        self.assertEqual(self.imu.up0, up)
        self.assertEqual(self.imu.tilt, 0.0)
        offset = 0.1 * up[0] - 0.2 * up[1]         # the resting gyro vector projected on the new 'up'
        self.assertAlmostEqual(self.imu.bias, offset, places=6)
        self.assertEqual(self.imu.relevels, 1)

    def test_too_short_a_pause_changes_nothing(self):
        self.assertFalse(self.hold(tilted(63.7), ImuReader.RELEVEL_S - 1.0))
        self.assertEqual(self.imu.up0, tilted(0))

    def test_never_while_running_or_moving(self):
        self.assertFalse(self.hold(tilted(63.7), 10.0, still=False))
        self.assertEqual(self.imu.up0, tilted(0))

    def test_changing_attitude_restarts_the_wait(self):
        t, done = 100.0, False
        for k in range(60):                        # tilt keeps changing 5 deg per step: being carried
            done = self.imu._relevel(t, tilted(20 + 5 * (k % 9)), True) or done
            t += 0.2
        self.assertFalse(done)

    def test_small_tilt_is_left_to_the_continuous_follow(self):
        self.assertFalse(self.hold(tilted(6), 10.0))
        self.assertEqual(self.imu.relevels, 0)


if __name__ == "__main__":
    unittest.main()
