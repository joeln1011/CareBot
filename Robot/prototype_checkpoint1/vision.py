"""Pi Camera swallow check: did a hand come up to the mouth after the pills left the cup?

Uses picamera2 for frames and MediaPipe for face and hand landmarks. A check
passes when a hand point stays close to the mouth for several frames in a row.
If either library is missing the check returns "off", and the dose log shows
that the camera check didn't run (the patient's voice confirmation is still the main record).

    sudo apt install python3-picamera2
    pip install mediapipe
"""
import time

NEAR_MOUTH = 0.12        # hand point within this fraction of the frame width of the mouth
FRAMES_NEEDED = 3


class SwallowChecker:
    def __init__(self):
        self.ok = False
        try:
            import mediapipe as mp
            from picamera2 import Picamera2
            self.cam = Picamera2()
            self.cam.configure(self.cam.create_video_configuration(
                main={"size": (640, 480), "format": "RGB888"}))
            self.face = mp.solutions.face_detection.FaceDetection(model_selection=0,
                                                                  min_detection_confidence=0.5)
            self.hands = mp.solutions.hands.Hands(max_num_hands=2, min_detection_confidence=0.5)
            self.ok = True
        except Exception as e:
            print(f"Camera swallow check off ({e}).")

    def check(self, seconds):
        if not self.ok:
            return "off"
        self.cam.start()
        try:
            streak, end = 0, time.monotonic() + seconds
            while time.monotonic() < end:
                frame = self.cam.capture_array()[:, :, ::-1]          # BGR -> RGB
                faces = self.face.process(frame).detections
                hands = self.hands.process(frame).multi_hand_landmarks
                if faces and hands:
                    mouth = faces[0].location_data.relative_keypoints[3]   # mouth centre
                    near = any(((p.x - mouth.x) ** 2 + (p.y - mouth.y) ** 2) ** 0.5 < NEAR_MOUTH
                               for hand in hands for p in (hand.landmark[4], hand.landmark[8]))
                    streak = streak + 1 if near else 0
                    if streak >= FRAMES_NEEDED:
                        return "seen"
                else:
                    streak = 0
            return "not_seen"
        finally:
            self.cam.stop()
