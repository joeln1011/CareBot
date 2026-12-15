# uwb_pi.py - UWB positions on the Raspberry Pi (GoPiGo3).
#
# Each UWB tag sends lines like  "R,2,3.41,-81.2"  = anchor 2 is 3.41 m away.
#   RobotTag   - the tag on the robot, plugged into the Pi by USB.
#   PatientTag - the tag with the patient, heard over WiFi (UDP).
# Same maths as robot/uwb/robot/uwb.py (the ESP32 version):
#   2 anchors -> the spot on the room side of the anchor wall,
#   3+ anchors -> least squares.
import glob
import os
import math
import socket
import time

import serial   # pyserial

KEEP = 5            # remember the last 5 distances per anchor and use the middle one
FRESH_S = 1.5       # a distance older than this is ignored


class Tag:
    def __init__(self, anchors, tag_z=0.0, offset=0.0):
        self.anchors = anchors              # {id: (x, y, z)}
        self.tag_z = tag_z
        self.offset = offset
        self.hist = {}                      # id -> list of (time, metres)
        self.fresh_s = FRESH_S

    def feed(self, text):
        """Take one or more lines from a tag."""
        for line in text.split("\n"):
            line = line.strip()
            if not line.startswith("R,"):
                continue
            try:
                _, aid, metres, _rx = line.split(",")
                aid = int(aid)
                off = self.offset.get(aid, 0.0) if isinstance(self.offset, dict) else self.offset
                metres = float(metres) + off
            except ValueError:
                continue
            if aid not in self.anchors or not (0.05 < metres < 60):
                continue
            h = self.hist.setdefault(aid, [])
            h.append((time.monotonic(), metres))
            if len(h) > KEEP:
                h.pop(0)

    def ranges(self):
        """{anchor id: metres} for anchors heard recently (middle of the last few)."""
        self.poll()
        now = time.monotonic()
        out = {}
        for aid, h in self.hist.items():
            vals = sorted(m for t, m in h if now - t < self.fresh_s)
            if vals:
                out[aid] = vals[len(vals) // 2]
        return out

    def position(self):
        """(x, y) in metres, or None if not enough anchors are heard."""
        flat = {}                           # anchor id -> distance squared along the floor
        for aid, d in self.ranges().items():
            dz = self.anchors[aid][2] - self.tag_z
            flat[aid] = max(d * d - dz * dz, 0.0)
        if len(flat) >= 3:
            return solve([(self.anchors[a][0], self.anchors[a][1], f) for a, f in flat.items()])
        if len(flat) == 2 and len(self.anchors) == 2:
            a1, a2 = sorted(self.anchors)
            return solve2(self.anchors[a1], self.anchors[a2], flat[a1], flat[a2])
        return None

    def flush(self):
        self.poll()
        self.hist = {}

    def measure(self, seconds=0.6):
        """Forget old readings, listen for a moment, then return (x, y) or None."""
        self.flush()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.poll()
            time.sleep(0.01)
        return self.position()

    def poll(self):
        pass


class RobotTag(Tag):
    """The tag on the robot, plugged into a USB port of the Pi."""
    def __init__(self, anchors, tag_z, offset, port=None):
        super().__init__(anchors, tag_z, offset)
        self.port = port or find_tag_port()
        if not self.port:
            raise RuntimeError("UWB robot tag not found on any USB port")
        self.ser = open_port(self.port)
        self.buf = ""

    def poll(self):
        try:
            n = self.ser.in_waiting
            if not n:
                return
            self.buf += self.ser.read(n).decode("ascii", "ignore")
        except (OSError, serial.SerialException):
            return
        if "\n" in self.buf:
            done, self.buf = self.buf.rsplit("\n", 1)
            self.feed(done)
        if len(self.buf) > 500:
            self.buf = ""


class PatientTag(Tag):
    """The tag with the patient. Its lines arrive over WiFi (UDP broadcast)."""
    def __init__(self, anchors, tag_z, offset, port=4210):
        super().__init__(anchors, tag_z, offset)
        # The patient tag shares the anchors with the robot tag, so it gets
        # fewer readings. A person moves slowly: keep its distances longer.
        self.fresh_s = 6.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("", port))
        self.sock.setblocking(False)
        self.last = None
        self.last_t = 0

    def poll(self):
        for _ in range(100):
            try:
                data = self.sock.recv(2048)
            except (BlockingIOError, OSError):
                return
            self.feed(data.decode("ascii", "ignore"))

    def where(self, max_age_s=15):
        """Patient's position, or the last one seen in the past few seconds."""
        p = self.position()
        if p:
            self.last, self.last_t = p, time.monotonic()
            return p
        if self.last and time.monotonic() - self.last_t < max_age_s:
            return self.last
        return None


def open_port(port):
    """Open a USB serial port without resetting the ESP32 on it."""
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0
    s.dtr = False
    s.rts = False
    s.open()
    return s


def usb_ports():
    return sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))


def find_tag_port(skip=(), listen_s=4):
    """Look at every USB serial port and return the one sending "R," lines.
    (The RPLidar is silent until it is asked to scan, so it is never picked.)"""
    for port in usb_ports():
        if port in skip:
            continue
        try:
            s = open_port(port)
        except (OSError, serial.SerialException):
            continue
        text = ""
        end = time.monotonic() + listen_s
        while time.monotonic() < end:
            text += s.read(512).decode("ascii", "ignore")
            if "\nR," in text or "# found" in text or "UWB" in text:
                s.close()
                return port
            time.sleep(0.05)
        s.close()
    # Nobody talking (e.g. the anchors are off): fall back to the USB chip.
    # The Makerfabs UWB board uses a CP2104, the RPLidar adapter a CP2102.
    for port in usb_ports():
        if port in skip:
            continue
        name = os.path.basename(port)
        try:
            with open("/sys/class/tty/%s/device/../../product" % name) as f:
                if "CP2104" in f.read():
                    return port
        except OSError:
            pass
    return None


def solve2(a, b, d1, d2):
    """Two anchors a, b = (x, y, z). d1, d2 = distance squared along the floor.
    Returns the spot on the LEFT of the line a -> b (looking from a to b).
    With A1 at (0, 0) and A2 at (gap, 0) that is the side where y > 0."""
    ux, uy = b[0] - a[0], b[1] - a[1]
    gap = math.sqrt(ux * ux + uy * uy)
    if gap < 0.3:
        return None
    ux, uy = ux / gap, uy / gap
    along = (d1 - d2 + gap * gap) / (2 * gap)
    out = d1 - along * along
    out = math.sqrt(out) if out > 0 else 0.0
    return (a[0] + along * ux - out * uy, a[1] + along * uy + out * ux)


def solve(pts):
    """Least squares trilateration, 3 or more anchors: [(x, y, flat_d_squared), ...]."""
    x0, y0, d0 = pts[0]
    a11 = a12 = a22 = b1 = b2 = 0.0
    for xi, yi, di in pts[1:]:
        ax = 2 * (xi - x0)
        ay = 2 * (yi - y0)
        b = d0 - di + xi * xi - x0 * x0 + yi * yi - y0 * y0
        a11 += ax * ax
        a12 += ax * ay
        a22 += ay * ay
        b1 += ax * b
        b2 += ay * b
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-6:
        return None
    return ((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det)


def dist(p, q):
    return math.sqrt((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2)
