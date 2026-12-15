"""Find the pill dispenser in the camera picture by the printed square marker taped
on its front (an ArUco marker, 4x4 squares, number DISPENSER_MARKER_ID).

    find(img, cfg) -> {"bearing": deg (+ = left), "dist_mm": mm, "corners": [[x, y] * 4],
                       "size": [w, h]}  or None

The distance comes from how tall the marker looks: the printed side
(DISPENSER_MARKER_MM) and the camera's field of view give it to about 10 %.
Works with OpenCV 3.2 (Raspbian buster) and OpenCV 4.x.
"""
import math

import cv2

_detect = None


def _detector(dict_name):
    global _detect
    if _detect is not None:
        return _detect
    ar = cv2.aruco
    d = ar.getPredefinedDictionary(getattr(ar, dict_name))
    if hasattr(ar, "ArucoDetector"):                 # OpenCV 4.7 and newer
        det = ar.ArucoDetector(d, ar.DetectorParameters())
        _detect = lambda g: det.detectMarkers(g)[:2]
    else:                                            # OpenCV 3.2 - 4.6
        p = ar.DetectorParameters_create()
        _detect = lambda g: ar.detectMarkers(g, d, parameters=p)[:2]
    return _detect


def available():
    return hasattr(cv2, "aruco")


def find(img, cfg):
    if img is None or not available():
        return None
    want = getattr(cfg, "DISPENSER_MARKER_ID", 7)
    side = float(getattr(cfg, "DISPENSER_MARKER_MM", 100))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    corners, ids = _detector(getattr(cfg, "DISPENSER_MARKER_DICT", "DICT_4X4_50"))(gray)
    if ids is None:
        return None
    for c, i in zip(corners, ids.flatten()):
        if int(i) != want:
            continue
        pts = c.reshape(4, 2)
        H, W = gray.shape[:2]
        fish = getattr(cfg, "CAMERA_FISHEYE", False)
        hh = math.radians(cfg.CAMERA_HFOV / 2.0)
        f = (W / 2.0) / (hh if fish else math.tan(hh))           # focal length, pixels
        cx = float(pts[:, 0].mean())
        off = (W / 2.0 - cx) / f
        bearing = math.degrees(off if fish else math.atan(off))
        # the two upright edges: their length does not change when the marker is
        # seen from the side, so they give the distance
        tall = (math.hypot(*(pts[3] - pts[0])) + math.hypot(*(pts[2] - pts[1]))) / 2.0
        if tall < 4:
            return None
        dist = side * f / tall / max(0.3, math.cos(math.radians(bearing)))
        return {"bearing": round(bearing, 1), "dist_mm": int(dist),
                "corners": [[int(x), int(y)] for x, y in pts], "size": [W, H]}
    return None


def make_sheet(path, marker_id=7, side_mm=100, dict_name="DICT_4X4_50", dpi=300):
    """A printable page (PNG, A4/Letter safe) with the marker at its real size."""
    import numpy as np
    ar = cv2.aruco
    d = ar.getPredefinedDictionary(getattr(ar, dict_name))
    px = int(round(side_mm / 25.4 * dpi))
    if hasattr(ar, "generateImageMarker"):
        m = ar.generateImageMarker(d, marker_id, px)
    else:
        m = ar.drawMarker(d, marker_id, px)
    W, H = int(8.5 * dpi), int(11.0 * dpi)                    # US Letter
    page = np.full((H, W), 255, np.uint8)
    x0, y0 = (W - px) // 2, int(1.6 * dpi)
    q = px // 6                                               # white border round the marker
    cv2.rectangle(page, (x0 - q - 4, y0 - q - 4), (x0 + px + q + 4, y0 + px + q + 4), 0, 3)
    page[y0:y0 + px, x0:x0 + px] = m
    s = dpi / 100.0
    cv2.putText(page, "CareBot pill dispenser marker", (int(0.9 * dpi), int(0.9 * dpi)),
                cv2.FONT_HERSHEY_SIMPLEX, 1.1 * s, 0, max(2, int(2 * s)))
    lines = ["Print at 100% (no 'fit to page').",
             "The black square must measure %d mm (%.1f in) on each side." % (side_mm, side_mm / 25.4),
             "Cut along the outer line, keep the white border.",
             "Tape it flat on the front of the dispenser, facing the room,",
             "about 10-20 cm above the floor (the robot's camera height).",
             "Marker number %d, %s." % (marker_id, dict_name.replace("DICT_", ""))]
    y = y0 + px + q + int(0.7 * dpi)
    for ln in lines:
        cv2.putText(page, ln, (int(0.9 * dpi), y), cv2.FONT_HERSHEY_SIMPLEX, 0.75 * s, 0, max(1, int(1.5 * s)))
        y += int(0.38 * dpi)
    if path.lower().endswith(".pdf"):            # a PDF keeps the real size when printed
        from PIL import Image
        Image.fromarray(page).save(path, "PDF", resolution=float(dpi))
    else:
        cv2.imwrite(path, page)
    return path


if __name__ == "__main__":
    import sys
    print(make_sheet(sys.argv[1] if len(sys.argv) > 1 else "dispenser_marker.png"))
