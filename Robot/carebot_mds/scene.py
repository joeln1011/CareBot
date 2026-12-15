"""Where the things the camera recognises stand in the room (for the 3-D map).

The camera knows what a thing is and in which direction it lies, but one
picture does not say how far away it is.  The lidar measures distances all
around, but not what it is looking at.  Together they give every recognised
thing a place and a size:

- direction and width: the box's left and right edge in the picture;
- distance: what the lidar finds in that direction.  Without a lidar return
  there (too far, or lower than the lidar looks) the foot of the box on the
  floor gives a rough distance, from the camera's height and tilt;
- height: the top of the box, at that distance.

No hardware here: plain geometry, tested in tests/test_scene.py.
"""
import math


def elevation(row, h, cfg):
    """Picture row -> degrees above the horizontal (the camera may look down)."""
    vhalf = math.radians(cfg.CAMERA_VFOV / 2.0)
    up = h / 2.0 - row
    if getattr(cfg, "CAMERA_FISHEYE", False):        # wide-angle lens: equal pixels per degree
        a = up * vhalf / (h / 2.0)
    else:
        a = math.atan(up * math.tan(vhalf) / (h / 2.0))
    return math.degrees(a) + getattr(cfg, "CAMERA_PITCH_DEG", 0.0)


def floor_range(row, h, cfg):
    """Distance (mm) to the spot on the floor seen at picture row `row`; None
    at or above the horizon, and where a pixel more or less is half a metre."""
    down = -elevation(row, h, cfg)
    if down < 2.5:
        return None
    return getattr(cfg, "CAMERA_HEIGHT_MM", 100.0) / math.tan(math.radians(down))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def _lidar_ranges(scan, sx, sy, lo, hi):
    """Ranges from (sx, sy) of the lidar returns between world bearings lo..hi."""
    mid, half = lo + _wrap(hi - lo) / 2.0, abs(_wrap(hi - lo)) / 2.0
    out = []
    for px, py in scan.pts:
        dx, dy = px - sx, py - sy
        if abs(_wrap(math.degrees(math.atan2(dy, dx)) - mid)) <= half:
            out.append(math.hypot(dx, dy))
    return sorted(out)


def camera_objects(dets, size, pose, scan, cfg, min_conf=0.4):
    """One entry per recognised thing: {"label", "role", "conf", "x", "y" (room
    mm), "w", "h" (mm), "src"}.  src says where the distance comes from:
    "lidar" (measured), "camera" (estimated from the picture alone), or None
    (direction only - x, y are then a point 3 m out along it).

    dets: perception.Detection list of one frame; size: (w, h) of that frame;
    pose: (x, y, yaw) of the robot when it was taken; scan: lidar.Scan or None."""
    w, h = size
    x, y, yaw = pose
    hr = math.radians(yaw)
    ahead = getattr(cfg, "SENSOR_AHEAD_MM", 90.0)
    sx, sy = x + ahead * math.cos(hr), y + ahead * math.sin(hr)      # the camera
    cam_h = getattr(cfg, "CAMERA_HEIGHT_MM", 100.0)
    out = []
    for d in dets:
        if d.conf < min_conf:
            continue
        lo, hi = yaw + d.bearing_r, yaw + d.bearing_l                # world bearings, right edge to left edge
        span = max(1.0, abs(_wrap(hi - lo)))
        mid = lo + _wrap(hi - lo) / 2.0
        guess = d.dist_mm if d.label == "person" else floor_range(d.box[3], h, cfg)
        dist, src = None, None
        if scan is not None:
            # the middle of the box: its edges usually show what stands beside the thing
            near = _lidar_ranges(scan, sx, sy, mid - 0.35 * span, mid + 0.35 * span)
            if d.label == "person" and guess:
                near = [r for r in near if 0.5 * guess - 100.0 <= r <= 1.4 * guess + 250.0]
            if near:
                dist, src = near[int(0.3 * (len(near) - 1))], "lidar"    # its front, not one stray return
        if dist is None and guess:
            dist, src = min(guess, 6000.0), "camera"
        far = dist if dist is not None else 3000.0
        top = elevation(d.box[1], h, cfg)
        cut_off = d.box[1] <= 2                                      # runs off the top of the picture
        height = cam_h + far * math.tan(math.radians(min(max(top, -20.0), 60.0)))
        if d.label == "person" and (cut_off or height < 600.0):
            height = max(height, 1200.0)
        out.append({
            "label": d.label, "role": d.role, "conf": round(d.conf, 2),
            "x": sx + far * math.cos(math.radians(mid)), "y": sy + far * math.sin(math.radians(mid)),
            "w": min(max(2.0 * far * math.tan(math.radians(min(span, 120.0)) / 2.0), 80.0), 2500.0),
            "h": min(max(height, 120.0), 2000.0), "src": src, "_span": (mid - span / 2.0, mid + span / 2.0)})
    return _one_each(out)


def _one_each(objs):
    """The detector often boxes the same thing two or three times.  Of boxes
    with the same label that overlap by half the narrower one, keep the surest
    (the patient before any other person)."""
    kept = []
    for o in sorted(objs, key=lambda o: (o["role"] != "patient", -o["conf"])):
        lo, hi = o["_span"]
        for k in kept:
            klo, khi = k["_span"]
            shared = min(hi, khi) - max(lo, klo)
            if k["label"] == o["label"] and shared > 0.5 * min(hi - lo, khi - klo):
                break
        else:
            kept.append(o)
    for o in kept:
        del o["_span"]
    return kept
