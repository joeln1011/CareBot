"""Where the patient is, from UWB radio distances.

Setup (4 boards): three ANCHORS fixed in the room and one TAG worn by the
patient.  The tag measures its distance to each anchor a few times a second
and sends the numbers to the robot over Wi-Fi (UDP).  Three distances to three
known points give one position - through furniture, in the dark, and for the
right person in a crowd, which the camera cannot do.

  locate()      distances -> (x, y) in room coordinates          (pure maths)
  Tracker       smooths the readings, throws out bad ones        (pure logic)
  Survey        finds where the anchors are, without a tape measure
  room_to_robot room coordinates -> the robot's own map coordinates
  Receiver      listens for the tag's UDP packets                (thread)

The robot carries no board, so it knows its own place only from its wheels and
IMU, counted from where it was switched on / "Reset map" was pressed.  That
spot (UWB_HOME in config.py) must be measured in the same room coordinates as
the anchors.  Everything is in millimetres; headings in degrees, counter-clockwise.
"""

import json
import math
import socket
import threading
import time
from collections import deque


def flat(r_mm, dz_mm):
    """Slanted distance (anchor high on the wall, tag on a wrist) -> distance along the floor."""
    return math.sqrt(max(r_mm * r_mm - dz_mm * dz_mm, 1.0))


def locate(anchors, ranges, tag_z=1000.0):
    """anchors {id: (x, y, z)}, ranges {id: mm} for at least 3 of them ->
    (x, y, rms_error_mm), or None if the anchors do not pin down a position
    (fewer than 3, or all in one line)."""
    pts = [(anchors[k][0], anchors[k][1], flat(ranges[k], anchors[k][2] - tag_z)) for k in sorted(ranges) if k in anchors]
    if len(pts) == 2 and len(anchors) == 2:
        return locate2(anchors, pts)
    if len(pts) < 3:
        return None
    # subtracting the first circle's equation from the others leaves straight lines
    x0, y0, d0 = pts[0]
    a11 = a12 = a22 = b1 = b2 = 0.0
    for x, y, d in pts[1:]:
        ax, ay = 2.0 * (x - x0), 2.0 * (y - y0)
        rhs = d0 * d0 - d * d + x * x - x0 * x0 + y * y - y0 * y0
        a11 += ax * ax
        a12 += ax * ay
        a22 += ay * ay
        b1 += ax * rhs
        b2 += ay * rhs
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-6 * max(a11 * a22, 1.0):
        return None                                   # anchors in a straight line
    px, py = (b1 * a22 - b2 * a12) / det, (a11 * b2 - a12 * b1) / det
    for _ in range(8):                                # polish: least squares on the distances themselves
        g11 = g12 = g22 = h1 = h2 = 0.0
        for x, y, d in pts:
            dx, dy = px - x, py - y
            r = math.hypot(dx, dy) or 1.0
            ux, uy, e = dx / r, dy / r, r - d
            g11 += ux * ux
            g12 += ux * uy
            g22 += uy * uy
            h1 += ux * e
            h2 += uy * e
        det = g11 * g22 - g12 * g12
        if abs(det) < 1e-9:
            break
        sx, sy = (h1 * g22 - h2 * g12) / det, (g11 * h2 - g12 * h1) / det
        px, py = px - sx, py - sy
        if abs(sx) + abs(sy) < 0.5:
            break
    err = math.sqrt(sum((math.hypot(px - x, py - y) - d) ** 2 for x, y, d in pts) / len(pts))
    return px, py, err


def locate2(anchors, pts):
    """Two anchors on one wall (the CareBot GoPiGo setup): the two circles cross
    in two places, one on each side of the wall.  The room is on the LEFT of the
    line from the lower-id anchor to the other one (anchor 1 at (0, 0), anchor 2
    at (gap, 0): the room is where y > 0).  Returns (x, y, err) like locate()."""
    a = anchors[sorted(anchors)[0]]
    b = anchors[sorted(anchors)[1]]
    da = db = None
    for x, y, d in pts:
        if (x, y) == (a[0], a[1]):
            da = d
        elif (x, y) == (b[0], b[1]):
            db = d
    if da is None or db is None:
        return None
    ux, uy = b[0] - a[0], b[1] - a[1]
    gap = math.hypot(ux, uy)
    if gap < 300.0:
        return None
    ux, uy = ux / gap, uy / gap
    along = (da * da - db * db + gap * gap) / (2.0 * gap)
    out2 = da * da - along * along
    # circles that just miss each other (noise): the error says by how much
    err = 0.0 if out2 >= 0 else (abs(da - db) - gap if abs(da - db) > gap else gap - da - db)
    out = math.sqrt(out2) if out2 > 0 else 0.0
    return a[0] + along * ux - out * uy, a[1] + along * uy + out * ux, abs(err) / 2.0


def room_to_robot(home, x, y):
    """Room coordinates -> the robot's map (origin and 0 deg = where it started).
    home = (x, y, heading) of that starting spot, measured in the room."""
    hx, hy, hyaw = home
    c, s = math.cos(math.radians(hyaw)), math.sin(math.radians(hyaw))
    dx, dy = x - hx, y - hy
    return dx * c + dy * s, -dx * s + dy * c


def _solve(a, b):
    """Solve the small linear system a x = b (lists; Gauss with pivoting).  None if singular."""
    n = len(b)
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        if abs(m[p][c]) < 1e-12:
            return None
        m[c], m[p] = m[p], m[c]
        for r in range(c + 1, n):
            f = m[r][c] / m[c][c]
            for k in range(c, n + 1):
                m[r][k] -= f * m[c][k]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        x[r] = (m[r][n] - sum(m[r][k] * x[k] for k in range(r + 1, n))) / m[r][r]
    return x


def spread(points):
    """How widely the points [(x, y)] are scattered: (longest, shortest) standard
    deviation in mm.  A small second number means they lie more or less in a line."""
    n = len(points)
    if n < 2:
        return 0.0, 0.0
    mx, my = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
    sxx = sum((p[0] - mx) ** 2 for p in points) / n
    syy = sum((p[1] - my) ** 2 for p in points) / n
    sxy = sum((p[0] - mx) * (p[1] - my) for p in points) / n
    mid, dif = (sxx + syy) / 2.0, math.hypot((sxx - syy) / 2.0, sxy)
    return math.sqrt(mid + dif), math.sqrt(max(mid - dif, 0.0))


def unbias(ranges, bias):
    """Readings {id: mm} with each board's fixed error taken off."""
    return {k: r - (bias or {}).get(k, 0.0) for k, r in ranges.items()}


def solve_anchor(samples, bias_sigma_mm=300.0, noise_mm=60.0):
    """Where is one anchor?  samples = [(x, y, r)]: with the tag at (x, y) mm the
    anchor was r mm away.  Returns {"x", "y", "dz", "bias", "rms", "n"} or None.

      dz    how much higher (or lower) the anchor is than the tag was
      bias  how much this board reads too long (negative: too short), mm
      rms   how well the answer explains the readings, mm

    A board whose antenna delay was never calibrated, or calibrated at a wrong
    distance, reads a fixed amount off.  Far from the anchor that looks just
    like the anchor standing somewhere slightly different; close to it, it does
    not (a reading cannot drop below zero) - so with six or more spots the
    fixed error is found as well.  It is held near zero unless the readings
    insist (bias_sigma_mm), because from far away the two cannot be told apart.
    """
    n = len(samples)
    if n < 4:
        return None
    nb = 4 if n >= 6 else 3
    w2 = (noise_mm / bias_sigma_mm) ** 2
    # start: r^2 - x^2 - y^2 = -2 x ax - 2 y ay + c is a straight-line fit in (ax, ay, c)
    a = [[0.0] * 3 for _ in range(3)]
    b = [0.0] * 3
    for x, y, r in samples:
        row, rhs = (-2.0 * x, -2.0 * y, 1.0), r * r - x * x - y * y
        for i in range(3):
            b[i] += row[i] * rhs
            for j in range(3):
                a[i][j] += row[i] * row[j]
    s = _solve(a, b)
    if s is None:
        return None
    p = [s[0], s[1], max(s[2] - s[0] * s[0] - s[1] * s[1], 0.0), 0.0]    # ax, ay, dz^2, bias

    def errors(q):
        return [math.sqrt((x - q[0]) ** 2 + (y - q[1]) ** 2 + q[2]) + q[3] - r for x, y, r in samples]

    def total(q):
        return sum(v * v for v in errors(q)) + w2 * q[3] * q[3]

    cost = total(p)
    lam = 1e-3
    for _ in range(80):                                  # polish on the distances themselves
        e = errors(p)
        jtj = [[0.0] * nb for _ in range(nb)]
        jte = [0.0] * nb
        for (x, y, r), ei in zip(samples, e):
            d = math.sqrt((x - p[0]) ** 2 + (y - p[1]) ** 2 + p[2]) or 1.0
            row = (-(x - p[0]) / d, -(y - p[1]) / d, 0.5 / d, 1.0)
            for i in range(nb):
                jte[i] += row[i] * ei
                for j in range(nb):
                    jtj[i][j] += row[i] * row[j]
        if nb == 4:
            jtj[3][3] += w2
            jte[3] += w2 * p[3]
        step = _solve([[jtj[i][j] + (lam * jtj[i][i] + 1e-12 if i == j else 0.0) for j in range(nb)] for i in range(nb)],
                      [-v for v in jte])
        if step is None:
            break
        q = [p[0] + step[0], p[1] + step[1], max(p[2] + step[2], 0.0), p[3] + (step[3] if nb == 4 else 0.0)]
        c2 = total(q)
        if c2 < cost:
            moved = abs(step[0]) + abs(step[1])
            p, cost, lam = q, c2, max(lam / 5.0, 1e-7)
            if moved < 0.05:
                break
        else:
            lam *= 8.0
            if lam > 1e8:
                break
    return {"x": p[0], "y": p[1], "dz": math.sqrt(p[2]), "bias": p[3],
            "rms": math.sqrt(sum(v * v for v in errors(p)) / n), "n": n}


class Survey(object):
    """Finds the anchors without a tape measure.

    The robot stands still on its start mark.  The patient, wearing the tag,
    stands at several spots where the camera sees them; the lidar measures
    each spot to a few centimetres, and at each one the tag reports its
    distance to every anchor.  A handful of spots that are not in one line pin
    down every anchor, in the robot's own map - so afterwards the tag's
    position comes out directly in the coordinates the robot drives in.

        s.sighting(t, (x, y), {"81": mm, ...})    once per camera picture of the patient
        s.status()                                for the dashboard
        s.result                                  {"anchors": {id: (x, y, z)}, ...} when done
    """

    def __init__(self, tag_z=1000.0, need=8, apart_mm=500.0, still_mm=250.0, sightings=3, min_spread_mm=350.0,
                 max_rms_mm=200.0, hold_s=1.0, steady_mm=350.0):
        self.tag_z, self.need, self.apart, self.still = tag_z, need, apart_mm, still_mm
        self.per_spot, self.min_spread, self.max_rms = sightings, min_spread_mm, max_rms_mm
        self.hold_s, self.steady = hold_s, steady_mm
        self.spots = []              # finished: {"xy": (x, y), "r": {id: mm}}
        self._run = []               # sightings at the spot being measured: (x, y, {id: mm}, t)
        self.result, self.note = None, "stand where the robot's camera sees you, and hold still"
        self.failed = False

    @property
    def done(self):
        return self.result is not None or self.failed

    def sighting(self, t, xy, ranges):
        """One camera+lidar sighting of the patient at xy (robot's map, mm) with the
        tag's distances at that moment.  Returns "spot" when a spot has just been
        measured, "done" / "failed" when the survey ends, else None."""
        if self.done:
            return None
        if len(ranges) < 3:
            self._run, self.note = [], "the tag hears only %d anchor%s - 3 are needed" % (len(ranges), "" if len(ranges) == 1 else "s")
            return None
        near = [s for s in self.spots if math.hypot(xy[0] - s["xy"][0], xy[1] - s["xy"][1]) < self.apart]
        if near:
            self._run = []
            self.note = "spot %d of %d measured - move at least %.1f m to a new spot" % (
                len(self.spots), self.need, self.apart / 1000.0)
            return None
        # (standing still, the lidar's point still hops between the two legs: that is
        # not walking.  Someone walking is farther on at every picture.)
        if self._run and math.hypot(xy[0] - self._run[0][0], xy[1] - self._run[0][1]) > self.still:
            self._run = []                                # still walking
        self._run.append((xy[0], xy[1], dict(ranges), t))
        ids = set(self._run[0][2])
        for s in self._run:
            ids &= set(s[2])
        # (the tag must stand still as well: its distances while the patient walks,
        # paired with something else the lidar found, would be a wrong spot)
        if any(max(s[2][k] for s in self._run) - min(s[2][k] for s in self._run) > self.steady for k in ids):
            self._run = self._run[-1:]
            self.note = "the tag's distances are still changing - hold still"
            return None
        if len(self._run) < self.per_spot or t - self._run[0][3] < self.hold_s:
            self.note = "hold still..."
            return None
        if len(ids) < 3:
            self._run, self.note = [], "the tag did not hear 3 anchors all the time - hold still again"
            return None
        mid = lambda v: sorted(v)[len(v) // 2]
        self.spots.append({"xy": (mid([s[0] for s in self._run]), mid([s[1] for s in self._run])),
                           "r": {k: mid([s[2][k] for s in self._run]) for k in ids}})
        self._run = []
        if len(self.spots) < self.need:
            self.note = "spot %d of %d measured - move at least %.1f m to a new spot" % (
                len(self.spots), self.need, self.apart / 1000.0)
            return "spot"
        return self._finish()

    def _finish(self):
        pts = [s["xy"] for s in self.spots]
        wide, narrow = spread(pts)
        if narrow < self.min_spread:
            # all the spots more or less in one line: an anchor could be on either side of it
            self.need += 2
            self.note = "the spots are almost in one line - stand at two more, well off to the side of the others"
            return "spot"
        anchors, fit, bias = {}, {}, {}
        ids = set(self.spots[0]["r"])
        for s in self.spots:
            ids |= set(s["r"])
        for k in sorted(ids):
            got = solve_anchor([(s["xy"][0], s["xy"][1], s["r"][k]) for s in self.spots if k in s["r"]])
            if got is None:
                continue
            fit[k] = int(round(got["rms"]))
            if got["rms"] <= self.max_rms:
                anchors[k] = (round(got["x"]), round(got["y"]), round(self.tag_z + got["dz"]))
                bias[k] = round(got["bias"])
        bad = sorted(k for k in fit if k not in anchors)
        if len(anchors) < 3:
            self.failed = True
            self.note = "could not place 3 anchors (fit in mm: %s) - try again, standing still at each spot" % (
                ", ".join("%s %d" % kv for kv in sorted(fit.items())) or "no anchor heard at enough spots")
            return "failed"
        self.result = {"anchors": anchors, "bias": bias, "fit_mm": fit,
                       "spots": [[round(p[0]), round(p[1])] for p in pts],
                       "tag_z": self.tag_z, "spread_mm": [round(wide), round(narrow)]}
        self.note = "found %d anchors from %d spots (fit %s mm)%s" % (
            len(anchors), len(pts), ", ".join("%s: %d" % (k, fit[k]) for k in sorted(anchors)),
            "; left out: %s" % ", ".join(bad) if bad else "")
        return "done"

    def status(self):
        return {"active": not self.done, "spots": [[round(s["xy"][0]), round(s["xy"][1])] for s in self.spots],
                "need": self.need, "note": self.note, "failed": self.failed,
                "holding": len(self._run), "per_spot": self.per_spot}


def save_anchors(path, result, home=(0.0, 0.0, 0.0)):
    """Keep a survey's answer: it is read again at every start."""
    with open(path, "w") as f:
        json.dump({"anchors": {k: list(v) for k, v in result["anchors"].items()}, "tag_z": result["tag_z"],
                   "bias": result.get("bias", {}), "home": list(home), "fit_mm": result.get("fit_mm", {}),
                   "spots": result.get("spots", []), "source": "survey"}, f, indent=1, sort_keys=True)


def load_anchors(path):
    """-> {"anchors": {id: (x, y, z)}, "tag_z", "home", ...} from an earlier survey, or None."""
    try:
        with open(path) as f:
            d = json.load(f)
        d["anchors"] = {str(k): (float(v[0]), float(v[1]), float(v[2])) for k, v in d["anchors"].items()}
        d["home"] = tuple(float(v) for v in d.get("home", (0.0, 0.0, 0.0)))
        d["tag_z"] = float(d.get("tag_z", 1000.0))
        d["bias"] = {str(k): float(v) for k, v in (d.get("bias") or {}).items()}
        return d if len(d["anchors"]) >= 3 else None
    except (IOError, OSError, ValueError, KeyError, TypeError, IndexError):
        return None


class Tracker(object):
    """Turns the stream of distances into a steady position."""

    def __init__(self, anchors, tag_z=1000.0, range_keep_s=1.0, max_err_mm=600.0, max_speed_mm_s=2500.0,
                 smooth=0.4, max_range_mm=30000.0):
        self.tag_z = tag_z
        self.range_keep_s, self.max_err, self.max_speed = range_keep_s, max_err_mm, max_speed_mm_s
        self.smooth, self.max_range = smooth, max_range_mm
        self.hist = {}                               # (t, mm) per anchor id heard, placed or not
        self.packets, self.rejected, self.last_packet_t = 0, 0, -1e9
        self.set_anchors(anchors)

    def set_anchors(self, anchors, tag_z=None, bias=None):
        """Where the anchors are: {id: (x, y, z)}.  Empty = not known yet (distances
        are still collected, for the survey that finds them).  bias {id: mm} is how
        much each board reads too long; it is taken off before locating."""
        self.anchors = dict(anchors)
        self.bias = dict(bias or {})
        if tag_z is not None:
            self.tag_z = tag_z
        self.xy, self.t = None, -1e9                 # last accepted position (room mm) and its time
        self.err = None                              # how well the distances agreed (mm)
        self.unknown = set()                         # anchor ids heard that have no position
        self.note = ""

    def raw(self, t):
        """Every anchor's distance now, {id: mm}: the median of the last second, so
        that one wild reading changes nothing."""
        now = {}
        for k, h in list(self.hist.items()):         # (copies: the receiver thread adds to these)
            vals = sorted(r for ht, r in list(h) if t - ht <= self.range_keep_s)
            if vals:
                now[k] = vals[len(vals) // 2]
        return now

    def update(self, t, ranges_mm):
        """Fold in one packet {anchor id: mm}.  Returns the position if it moved."""
        self.packets += 1
        self.last_packet_t = t
        for k, r in ranges_mm.items():
            if self.anchors and k not in self.anchors:
                self.unknown.add(k)
            # (the chip reports rubbish as exactly 0, far below zero or huge.  A little
            # below zero is real: a board that reads short, with the tag right beside it)
            if -1000.0 < r < self.max_range and abs(r) > 1.0 and (k in self.hist or len(self.hist) < 8):
                self.hist.setdefault(k, deque(maxlen=5)).append((t, float(r)))
        if not self.anchors:
            self.note = "the anchors' places are not known yet"
            return None
        now = unbias({k: v for k, v in self.raw(t).items() if k in self.anchors}, self.bias)
        if len(now) < min(3, len(self.anchors)) or len(now) < 2:   # 2 anchors on one wall is enough
            self.note = "only %d of %d anchors heard" % (len(now), len(self.anchors))
            return None
        fix = locate(self.anchors, now, self.tag_z)
        if fix is None:
            self.note = "anchors do not pin down a position (in one line?)"
            return None
        x, y, err = fix
        if err > self.max_err:
            self.rejected += 1
            self.note = "distances disagree by %d mm - reading dropped" % err
            return None
        if self.xy is not None and 0.0 < t - self.t < 3.0:
            if math.hypot(x - self.xy[0], y - self.xy[1]) > self.max_speed * (t - self.t) + 400.0:
                self.rejected += 1
                self.note = "jump too large for a person - reading dropped"
                return None
            a = self.smooth
            x, y = self.xy[0] + a * (x - self.xy[0]), self.xy[1] + a * (y - self.xy[1])
        self.xy, self.t, self.err, self.note = (x, y), t, err, ""
        return self.xy

    def snapshot(self, t):
        return {"anchors": {k: [int(v[0]), int(v[1]), int(v[2])] for k, v in self.anchors.items()},
                "bias": {k: int(v) for k, v in self.bias.items()},
                "ranges": {k: int(h[-1][1]) for k, h in list(self.hist.items())
                           if h and t - h[-1][0] <= self.range_keep_s},
                "xy": None if self.xy is None else [int(self.xy[0]), int(self.xy[1])],
                "age": round(min(t - self.t, 9999), 1), "err": None if self.err is None else int(self.err),
                "packet_age": round(min(t - self.last_packet_t, 9999), 1), "packets": self.packets,
                "rejected": self.rejected, "unknown": sorted(self.unknown), "note": self.note}


def parse(packet):
    """Tag packet -> {anchor id: mm}.  Two formats:
      JSON  {"tag": "7D", "r": {"81": 2.31, ...}}       (firmware/uwb_tag, metres)
      text  R,1,2.31,-58.2  one line per distance     (CareBot GoPiGo firmware, metres)
    """
    text = packet.decode("ascii", "replace") if isinstance(packet, bytes) else packet
    if text.lstrip().startswith("R,"):
        out = {}
        for line in text.splitlines():
            parts = line.strip().split(",")
            if len(parts) >= 3 and parts[0] == "R":
                try:
                    out[str(parts[1]).upper()] = float(parts[2]) * 1000.0
                except ValueError:
                    pass
        return out or None
    try:
        d = json.loads(text)
        return {str(k).upper(): float(v) * 1000.0 for k, v in d["r"].items()}
    except (ValueError, KeyError, TypeError, AttributeError):
        return None


class Receiver(threading.Thread):
    """Listens for the tag's UDP packets and feeds the tracker."""

    def __init__(self, tracker, port, clock=time.monotonic):
        threading.Thread.__init__(self, daemon=True)
        self.tracker, self.port, self.clock = tracker, port, clock
        self.error = ""
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))

    def run(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(512)
                ranges = parse(data)
                if ranges:
                    self.tracker.update(self.clock(), ranges)
            except Exception as e:                    # a bad packet must never stop the robot
                self.error = "%s: %s" % (type(e).__name__, e)
                time.sleep(0.2)
