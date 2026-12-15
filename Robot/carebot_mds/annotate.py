"""Draw what the robot is thinking on top of the camera frame."""

import math

import cv2
import numpy as np

FONT = cv2.FONT_HERSHEY_SIMPLEX
GREEN, LIGHT_GREEN, ORANGE, GRAY = (80, 220, 80), (170, 230, 170), (0, 160, 255), (170, 170, 170)
RED, AMBER, CYAN, MAGENTA, WHITE = (60, 60, 240), (0, 200, 255), (255, 220, 0), (255, 80, 255), (255, 255, 255)
STATE_BGR = {"SEARCH": (255, 140, 60), "APPROACH": (80, 220, 80), "AVOID": (0, 160, 255),
             "ARRIVED": (255, 255, 255), "LOST": (200, 120, 200), "STUCK": (60, 60, 240),
             "HALTED": (60, 60, 240), "IDLE": (170, 170, 170)}


def text(img, s, org, scale=0.5, color=WHITE, thick=1):
    # (the black edge is drawn without smoothing: smoothed thick lines cost the Pi several
    # times as much, and a dozen labels ten times a second showed up as heat)
    cv2.putText(img, s, org, FONT, scale, (0, 0, 0), thick + 3, cv2.LINE_8)
    cv2.putText(img, s, org, FONT, scale, color, thick, cv2.LINE_AA)


def shade(img, x1, y1, x2, y2, color, alpha):
    x1, y1, x2, y2 = max(0, int(x1)), max(0, int(y1)), min(img.shape[1], int(x2)), min(img.shape[0], int(y2))
    if x2 <= x1 or y2 <= y1:
        return
    roi = img[y1:y2, x1:x2]
    over = roi.copy()
    over[:] = color
    cv2.addWeighted(over, alpha, roi, 1 - alpha, 0, roi)


def elsewhere(d, tag, cfg):
    """True when the person in the picture clearly stands somewhere else than the
    patient's tag (tag = [ahead, left] mm from the robot).  The camera only estimates
    how far away somebody is, so a third of that distance is allowed on top."""
    if not tag or not d.dist_mm:
        return False
    b = math.radians(d.bearing)
    x, y = d.dist_mm * math.cos(b), d.dist_mm * math.sin(b)
    return math.hypot(x - tag[0], y - tag[1]) > getattr(cfg, "UWB_MATCH_MM", 900) + d.dist_mm / 3.0


def draw(frame, det, snap, cfg, scale=2):
    """frame: BGR camera image; det: DetectionResult or None; snap: app state dict."""
    img = cv2.resize(frame, None, fx=scale, fy=scale, interpolation=cv2.INTER_LINEAR)
    H, W = img.shape[:2]
    fish = getattr(cfg, "CAMERA_FISHEYE", False)    # wide-angle lens: equal pixels per degree
    hh = math.radians(cfg.CAMERA_HFOV / 2.0)
    f = (W / 2.0) / (hh if fish else math.tan(hh))

    def spread(deg):                                # angle from the centre -> pixels from the centre
        return f * (math.radians(deg) if fish else math.tan(math.radians(deg)))

    def col(deg):                                   # heading relative to robot -> pixel column
        return W / 2.0 - spread(deg)

    pl = snap.get("planner", {})
    tof = snap.get("tof", {})
    tag = (snap.get("uwb") or {}).get("rel")        # the patient's UWB tag, when it has a position

    # ---- distance-sensor beam (sensor and camera both point straight ahead)
    half = spread(cfg.TOF_HALF_FOV)
    mm = tof.get("mm")
    if tof.get("ok") and mm is not None:
        zone = RED if mm < cfg.STOP_MM else AMBER if mm < cfg.SLOW_MM else GREEN
        if pl.get("person_ahead"):
            zone = MAGENTA
        shade(img, W / 2 - half, 0, W / 2 + half, H, zone, 0.16)
        label = "ToF %d mm%s" % (mm, "  (patient)" if pl.get("person_ahead") else "")
        if mm >= cfg.TOF_MAX_MM:
            label = "ToF > %d mm (clear)" % cfg.TOF_MAX_MM
    else:
        shade(img, W / 2 - half, 0, W / 2 + half, H, GRAY, 0.25)
        zone, label = GRAY, "ToF: no reading"
    cv2.line(img, (int(W / 2 - half), 30), (int(W / 2 - half), H), zone, 1)
    cv2.line(img, (int(W / 2 + half), 30), (int(W / 2 + half), H), zone, 1)
    text(img, label, (int(W / 2 - half) + 4, H - 44), 0.5, zone)

    # ---- detections
    age = None
    if det is not None:
        age = snap.get("t", 0) - det.frame_t
        stale = age > 1.6
        for d in det.dets:
            x1, y1, x2, y2 = [int(v * scale) for v in d.box]
            if d.role == "patient" and elsewhere(d, tag, cfg):
                # the planner goes by the tag: this is somebody else in the room
                color, thick, s = LIGHT_GREEN, 2, "person %d%% - not the patient (no tag)" % (d.conf * 100)
            elif d.role == "patient":
                color, thick = GREEN, 3
                s = "PATIENT %d%%  %+.0f deg  ~%.1f m%s" % (d.conf * 100, d.bearing, (d.dist_mm or 0) / 1000.0,
                                                           " (%s)" % d.posture if d.posture else "")
            elif d.role == "person":
                color, thick, s = LIGHT_GREEN, 1, "person %d%%" % (d.conf * 100)
            elif d.role == "obstacle":
                color, thick, s = ORANGE, 2, "%s %d%% (obstacle)" % (d.label, d.conf * 100)
            else:
                color, thick, s = GRAY, 1, "%s %d%%" % (d.label, d.conf * 100)
            if stale:
                color = tuple(int(c * 0.55) for c in color)
            cv2.rectangle(img, (x1, y1), (x2, y2), color, thick)
            ty = y1 - 6 if y1 > 40 else y1 + 18
            text(img, s, (x1 + 2, ty), 0.48, color)

    # ---- where the planner wants to go
    g = pl.get("goal_rel")
    if g is not None:
        if abs(g) < cfg.CAMERA_HFOV / 2:
            x = int(col(g))
            for yy in range(34, H - 60, 14):
                cv2.line(img, (x, yy), (x, yy + 7), MAGENTA, 2)
            text(img, "patient (memory)", (min(x + 4, W - 150), 52), 0.45, MAGENTA)
        else:
            left = g > 0
            x = 8 if left else W - 8
            pts = [(x, 70), (x + (16 if left else -16), 60), (x + (16 if left else -16), 80)]
            cv2.fillConvexPoly(img, np.array(pts, np.int32), MAGENTA)
            text(img, "patient %+.0f deg" % g, (28 if left else W - 170, 75), 0.48, MAGENTA)
    # ---- the dispenser seen by the camera: its printed marker
    mk = snap.get("marker") or {}
    seen = bool(mk.get("seen") and mk.get("corners"))
    if seen:
        sx = W / float(mk["size"][0])
        pts = np.array([[int(x * sx), int(y * sx)] for x, y in mk["corners"]], np.int32)
        cv2.polylines(img, [pts], True, WHITE, 3)
        x0, y0 = int(pts[:, 0].min()), int(pts[:, 1].min())
        lab = "DISPENSER  %.2f m  %+.0f deg" % (mk["dist_mm"] / 1000.0, mk["bearing"])
        tx, ty = max(4, min(x0, W - 290)), max(24, y0 - 10)
        (tw, th), _ = cv2.getTextSize(lab, FONT, 0.55, 2)
        shade(img, tx - 4, ty - th - 6, tx + tw + 4, ty + 6, (0, 0, 0), 0.6)
        text(img, lab, (tx, ty), 0.55, WHITE, 2)
    # ---- the dispenser (dock): where the robot started, always marked once it has left
    hr = pl.get("home_rel")
    if hr is not None and math.hypot(hr[0], hr[1]) > 350 and not seen:
        hb = math.degrees(math.atan2(hr[1], hr[0]))
        hs = "dispenser  %.1f m" % (math.hypot(hr[0], hr[1]) / 1000.0)
        if abs(hb) < cfg.CAMERA_HFOV / 2:
            x = int(col(hb))
            for yy in range(90, H - 80, 14):
                cv2.line(img, (x, yy), (x, yy + 7), WHITE, 2)
            text(img, hs, (max(4, min(x + 4, W - 170)), 100), 0.5, WHITE, 2)
        else:
            left = hb > 0
            x = 8 if left else W - 8
            pts = [(x, 110), (x + (16 if left else -16), 100), (x + (16 if left else -16), 120)]
            cv2.fillConvexPoly(img, np.array(pts, np.int32), WHITE)
            text(img, "%s %+.0f deg" % (hs, hb), (28 if left else W - 230, 115), 0.48, WHITE)
    cor = pl.get("corridor")
    if cor is not None and abs(cor[0]) < cfg.CAMERA_HFOV / 2:
        x = int(col(cor[0]))
        cv2.fillConvexPoly(img, np.array([(x, H - 62), (x - 9, H - 46), (x + 9, H - 46)], np.int32), CYAN)
        text(img, "path", (x - 16, H - 66), 0.42, CYAN)

    # ---- steering arrow (forward speed + turn rate)
    v, w = pl.get("v", 0), pl.get("w", 0)
    cx, cy = W // 2, H - 14
    ang = math.radians(90 + max(-80, min(80, w * 1.2)))
    ln = 18 + min(60, abs(v) * 0.45)
    ex, ey = int(cx + ln * math.cos(ang)), int(cy - ln * math.sin(ang) * (1 if v >= 0 else -1))
    cv2.arrowedLine(img, (cx, cy), (ex, ey), WHITE, 3, cv2.LINE_AA, tipLength=0.35)

    # ---- status bar
    state = pl.get("state", "IDLE")
    shade(img, 0, 0, W, 30, (0, 0, 0), 0.55)
    st = state + ("/" + pl["phase"] if pl.get("phase") else "")
    text(img, st, (6, 21), 0.6, STATE_BGR.get(state, WHITE), 2)
    (tw, _), _ = cv2.getTextSize(st, FONT, 0.6, 2)
    reason = pl.get("reason", "")
    max_chars = max(10, int((W - tw - 150) / 7.2))
    text(img, reason[:max_chars] + ("..." if len(reason) > max_chars else ""), (tw + 16, 20), 0.42, WHITE)
    imu = snap.get("imu", {})
    text(img, "hdg %+4.0f" % snap.get("pose", {}).get("yaw", 0), (W - 92, 20), 0.48,
         WHITE if imu.get("ok") else AMBER)
    info = "det %.1f fps" % snap.get("detector", {}).get("fps", 0)
    if age is not None:
        info += " | boxes %.1fs old" % age
    if not snap.get("motors_enabled"):
        info += " | MOTORS OFF (dry run)"
    text(img, info, (6, H - 14), 0.42, AMBER if not snap.get("motors_enabled") else GRAY)
    return img
