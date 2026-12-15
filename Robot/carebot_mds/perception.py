"""Object detection on camera frames.

Two interchangeable backends, both SSD MobileNet:
  * tflite - quantized COCO model (80 classes, ~0.35 s/frame on a Pi 3) run by
             tflite_worker.py under the system Python 3.5
  * caffe  - VOC model through OpenCV dnn (20 classes, ~2.7 s/frame), fallback

Produces labelled boxes for the dashboard, the patient target (best person),
and labelled floor obstacles (chairs, couches, tables...)."""

import json
import math
import os
import select
import struct
import subprocess
import threading
import time

import cv2

VOC_CLASSES = ["background", "aeroplane", "bicycle", "bird", "boat", "bottle", "bus", "car", "cat",
               "chair", "cow", "diningtable", "dog", "horse", "motorbike", "person", "pottedplant",
               "sheep", "sofa", "train", "tvmonitor"]
# things that sit on the floor and block a small robot (VOC and COCO names).  TVs, laptops
# and appliances stand on furniture - and windows/door frames get mislabelled "tv" - so
# they are not obstacles.  "cat"/"bowl" also cover baskets and boxes on the floor.
OBSTACLE_LABELS = {
    "chair", "sofa", "couch", "diningtable", "dining table", "bed", "pottedplant", "potted plant",
    "bottle", "cup", "bowl", "vase", "dog", "cat", "bicycle", "motorbike", "motorcycle", "suitcase",
    "backpack", "handbag", "bench", "toilet", "teddy bear", "sports ball", "book", "umbrella"}


class TFLiteBackend(object):
    name = "tflite (COCO, 80 classes)"

    def __init__(self, base_dir, cfg):
        model = os.path.join(base_dir, cfg.TFLITE_MODEL)
        labels = [l.strip() for l in open(os.path.join(base_dir, cfg.TFLITE_LABELS))]
        self.labels = labels[1:] if labels and labels[0] == "???" else labels
        os.makedirs(os.path.join(base_dir, "logs"), exist_ok=True)
        self.err = open(os.path.join(base_dir, "logs", "tflite_worker.log"), "w")
        self.proc = subprocess.Popen(
            [cfg.TFLITE_PYTHON, os.path.join(base_dir, "tflite_worker.py"), model, str(cfg.DETECTOR_THREADS)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.err, bufsize=0)
        ready, _, _ = select.select([self.proc.stdout], [], [], 30)
        line = self.proc.stdout.readline() if ready else b""
        if not line:
            self.close()
            raise RuntimeError("TFLite worker did not start (see logs/tflite_worker.log)")
        info = json.loads(line.decode())
        self.h, self.w = info["input"]

    def detect(self, bgr):
        """-> ([(label, conf, x1, y1, x2, y2) normalised 0..1], inference seconds)"""
        x = cv2.resize(bgr, (self.w, self.h))[:, :, ::-1].tobytes()       # model wants RGB
        self.proc.stdin.write(struct.pack(">I", len(x)) + x)
        self.proc.stdin.flush()
        ready, _, _ = select.select([self.proc.stdout], [], [], 10)
        line = self.proc.stdout.readline() if ready else b""
        if not line:
            raise RuntimeError("TFLite worker stopped responding")
        r = json.loads(line.decode())
        out = []
        for c, s, ymin, xmin, ymax, xmax in r["dets"]:
            label = self.labels[c] if 0 <= c < len(self.labels) else "?"
            out.append((label, s, xmin, ymin, xmax, ymax))
        return out, r["ms"] / 1000.0

    def close(self):
        try:
            self.proc.kill()
        except Exception:
            pass


class CaffeBackend(object):
    name = "opencv caffe (VOC, 20 classes)"

    def __init__(self, base_dir, cfg):
        cv2.setNumThreads(cfg.DETECTOR_THREADS)
        self.net = cv2.dnn.readNetFromCaffe(os.path.join(base_dir, cfg.MODEL_PROTO),
                                            os.path.join(base_dir, cfg.MODEL_WEIGHTS))

    def detect(self, bgr):
        start = time.monotonic()
        blob = cv2.dnn.blobFromImage(cv2.resize(bgr, (300, 300)), 0.007843, (300, 300), 127.5)
        self.net.setInput(blob)
        rows = self.net.forward()[0, 0]
        out = []
        for row in rows:
            k = int(row[1])
            out.append((VOC_CLASSES[k] if 0 <= k < len(VOC_CLASSES) else "?", float(row[2]),
                        float(row[3]), float(row[4]), float(row[5]), float(row[6])))
        return out, time.monotonic() - start

    def close(self):
        pass


class Detection(object):
    __slots__ = ("label", "conf", "box", "bearing", "bearing_l", "bearing_r", "dist_mm",
                 "truncated", "posture", "role")

    def as_dict(self):
        return {"label": self.label, "conf": round(self.conf, 2), "box": [int(v) for v in self.box],
                "bearing": round(self.bearing, 1), "dist_mm": None if self.dist_mm is None else int(self.dist_mm),
                "truncated": self.truncated, "posture": self.posture, "role": self.role}


class DetectionResult(object):
    def __init__(self, frame_t, frame_n, size, dets, target, infer_s):
        self.frame_t, self.frame_n, self.size = frame_t, frame_n, size
        self.dets, self.target, self.infer_s = dets, target, infer_s


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / float(ua) if ua > 0 else 0.0


def make_backend(base_dir, cfg):
    """TFLite if configured and it starts, otherwise OpenCV. Returns (backend, note)."""
    if cfg.DETECTOR_BACKEND == "tflite":
        try:
            return TFLiteBackend(base_dir, cfg), ""
        except Exception as e:
            note = "tflite unavailable (%s) - using opencv" % str(e)[:100]
            return CaffeBackend(base_dir, cfg), note
    return CaffeBackend(base_dir, cfg), ""


class Detector(threading.Thread):
    def __init__(self, camera, cfg, base_dir):
        super(Detector, self).__init__(daemon=True)
        self.cam, self.c, self.base = camera, cfg, base_dir
        self.backend, self.note = make_backend(base_dir, cfg)
        self.result = None
        self.fps, self.error = 0.0, ""
        self._prev_box = None
        self.enabled = True
        self.max_fps = cfg.DETECTOR_FPS_IDLE    # set by the app (driving / idle / hot)

    @property
    def backend_name(self):
        return self.backend.name

    def bearing(self, x, w):
        """Pixel column -> degrees from the image centre (+ = left)."""
        half = math.radians(self.c.CAMERA_HFOV / 2.0)
        if getattr(self.c, "CAMERA_FISHEYE", False):   # wide-angle lens: equal pixels per degree
            return math.degrees((w / 2.0 - x) * half / (w / 2.0))
        f = (w / 2.0) / math.tan(half)
        return math.degrees(math.atan((w / 2.0 - x) / f))

    def run(self):
        last_n, n_done, t0 = -1, 0, time.monotonic()
        while True:
            img, ft, fn = self.cam.frame()
            if img is None or fn == last_n or not self.enabled:
                time.sleep(0.02)
                continue
            last_n = fn
            started = time.monotonic()
            try:
                raw, infer = self.backend.detect(img)
                self.result = self._parse(raw, img.shape[1], img.shape[0], ft, fn, infer)
                self.error = ""
                n_done += 1
            except Exception as e:
                self.error = str(e)[:160]
                if isinstance(self.backend, TFLiteBackend):        # worker died: fall back
                    self.backend.close()
                    self.backend = CaffeBackend(self.base, self.c)
                    self.note = "tflite worker failed (%s) - switched to opencv" % str(e)[:80]
                time.sleep(0.5)
            t = time.monotonic()
            if t - t0 >= 3.0:
                self.fps, n_done, t0 = n_done / (t - t0), 0, t
            time.sleep(max(0.0, 1.0 / max(self.max_fps, 0.1) - (time.monotonic() - started)))

    def _parse(self, raw, w, h, ft, fn, infer):
        c = self.c
        vhalf = math.radians(c.CAMERA_VFOV / 2.0)
        fy = (h / 2.0) / (vhalf if getattr(c, "CAMERA_FISHEYE", False) else math.tan(vhalf))
        dets = []
        for label, conf, x1, y1, x2, y2 in raw:
            if conf < 0.35:
                continue
            box = (max(0.0, x1 * w), max(0.0, y1 * h), min(w - 1.0, x2 * w), min(h - 1.0, y2 * h))
            if box[2] - box[0] < 4 or box[3] - box[1] < 4:
                continue
            d = Detection()
            d.label, d.conf, d.box, d.role = label, conf, box, "other"
            d.bearing = self.bearing((box[0] + box[2]) / 2.0, w)
            d.bearing_l, d.bearing_r = self.bearing(box[0], w), self.bearing(box[2], w)
            d.truncated = box[1] <= 2 or box[3] >= h - 3
            d.dist_mm, d.posture = None, None
            if label == "person":
                bw, bh = box[2] - box[0], box[3] - box[1]
                d.posture = "sitting" if bh / max(bw, 1.0) < 1.8 else "standing"
                height = c.PERSON_HEIGHT_MM * (0.75 if d.posture == "sitting" else 1.0)
                d.dist_mm = height * fy / bh
                # A box showing only part of the person - legs hidden behind a table,
                # head above the picture - is too low for their distance, but still as
                # wide as they are.  The nearer of the two estimates: an estimate that
                # is too near is corrected on the way, one that is too far puts the
                # patient behind the wall.
                # (Only for a box that stands upright.  A wide one is a person lying
                # down, or the detector boxing the couch with them: 3 m read as 0.3 m.)
                wide = math.radians(abs(d.bearing_l - d.bearing_r))
                if wide > 0.01 and bw <= bh:
                    by_width = (getattr(c, "PERSON_WIDTH_MM", 450) / 2.0) / math.tan(min(wide, 3.0) / 2.0)
                    d.dist_mm = min(d.dist_mm, by_width)
                if conf >= c.PERSON_CONF:
                    d.role = "person"
            elif (label in OBSTACLE_LABELS and conf >= c.OBSTACLE_CONF
                  and box[3] >= c.OBSTACLE_MIN_BOTTOM * h and (box[2] - box[0]) <= c.OBSTACLE_MAX_WIDTH * w):
                d.role = "obstacle"                  # standing on the floor near us
            dets.append(d)
        # the patient: most confident person.  Only a small bonus for overlapping last
        # frame's patient (a strong bonus locked onto a false detection on the real
        # robot), and a penalty for boxes cut off at a side AND top+bottom - that is what
        # dark furniture mislabelled "person" looks like
        def score(d):
            s = d.conf + (0.1 * iou(d.box, self._prev_box) if self._prev_box else 0.0)
            side_cut = d.box[0] <= 2 or d.box[2] >= w - 3
            if side_cut and d.box[1] <= 2 and d.box[3] >= h - 3:
                s -= 0.15
            return s

        people = [d for d in dets if d.role == "person"]
        target = None
        if people:
            target = max(people, key=score)
            target.role = "patient"
            self._prev_box = target.box
        return DetectionResult(ft, fn, (w, h), dets, target, infer)
