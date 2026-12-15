"""The pill dispenser link (CareBot GoPiGo setup).

The dispenser (an ESP32 on the same Wi-Fi) drops a dose into the robot's cup
only while the robot is home and empty.  Once a second the robot tells it what
it is doing, and the answer says whether a dose is waiting:

    GET http://<DISPENSER_IP>/api/robot?state=docked     ->  {"ok": true, "go": 1}
        states: docked, undocked, delivering, at_patient, returning (&taken=1), lost (&why=...)

"go" > 0 while docked = a dose is in the cup: the robot starts a delivery, the
same as the watch's CALL or the dashboard's Start.  Pure state mapping in
robot_state() (no network), the talking in Link (a thread).
"""

import json
import socket
import threading
import time
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor

# the dispenser's own Wi-Fi ("CareBot", when it is not on a home network) always
# puts it here
OWN_WIFI_IP = "192.168.4.1"


def my_ip():
    """This robot's address on the Wi-Fi (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("192.168.4.1", 80))
        return s.getsockname()[0]
    except OSError:
        return ""
    finally:
        s.close()


def is_dispenser(ip, timeout=0.6):
    try:
        with urllib.request.urlopen("http://%s/api/robot?state=undocked" % ip, timeout=timeout) as r:
            a = json.loads(r.read().decode("utf-8", "replace"))
        return isinstance(a, dict) and "go" in a
    except Exception:
        return False


def find(candidates=(), mine=None, probe=is_dispenser):
    """Look for the dispenser: the known addresses first, then every address on
    this robot's own network (x.y.z.1 - 254).  Returns its address or None."""
    seen = []
    for ip in list(candidates) + [OWN_WIFI_IP]:
        if ip and ip not in seen:
            seen.append(ip)
            if probe(ip):
                return ip
    mine = my_ip() if mine is None else mine
    if mine.count(".") != 3:
        return None
    base = mine.rsplit(".", 1)[0]
    rest = ["%s.%d" % (base, i) for i in range(1, 255) if "%s.%d" % (base, i) not in seen + [mine]]
    with ThreadPoolExecutor(32) as ex:
        for ip, ok in zip(rest, ex.map(probe, rest)):
            if ok:
                return ip
    return None


def robot_state(running, state, returning, home_mm, home_near_mm, taken):
    """What to tell the dispenser.  state = the planner's state, home_mm = how far
    the robot is from the start mark (the dock).  Returns (state, extra query)."""
    if state == "HALTED":
        return "lost", "why=" + urllib.parse.quote("halted")
    if not running or state in ("IDLE", "HOME"):
        return ("docked" if home_mm <= home_near_mm else "undocked"), ""
    if returning:
        return "returning", ("taken=1" if taken else "taken=0")
    if state == "ARRIVED":
        return "at_patient", ""
    return "delivering", ""


class Link(threading.Thread):
    """Talks to the dispenser once a second.  get() -> (running, state, returning,
    home_mm, taken) from the app; on_go() starts a delivery."""

    def __init__(self, ip, get, on_go, home_near_mm=250, period_s=1.0, search_after=5, search_every_s=20.0):
        threading.Thread.__init__(self, daemon=True)
        ips = [ip] if isinstance(ip, str) else list(ip)
        self.known = [i for i in ips if i and i != "auto"]
        self.ip = self.known[0] if self.known else ""
        self.get, self.on_go = get, on_go
        self.search_after, self.search_every = search_after, search_every_s
        self.fails, self.last_search, self.searching = 0, -1e9, False
        self.home_near_mm, self.period = home_near_mm, period_s
        self.sent, self.answer, self.error, self.t = "", None, "", 0.0
        self._go_seen = False

    def run(self):
        while True:
            if (not self.ip or self.fails >= self.search_after) and \
                    time.monotonic() - self.last_search > self.search_every:
                # the address changed (a new Wi-Fi or phone hotspot): look for it
                self.last_search, self.searching = time.monotonic(), True
                try:
                    found = find([self.ip] + self.known)
                except Exception:
                    found = None
                self.searching = False
                if found:
                    if found != self.ip:
                        self.error = "found the dispenser at %s" % found
                    self.ip, self.fails = found, 0
            if not self.ip:
                self.error = "looking for the dispenser on the Wi-Fi ..."
                time.sleep(self.period)
                continue
            try:
                running, state, returning, home_mm, taken = self.get()
                st, extra = robot_state(running, state, returning, home_mm, self.home_near_mm, taken)
                url = "http://%s/api/robot?state=%s" % (self.ip, st) + ("&" + extra if extra else "")
                with urllib.request.urlopen(url, timeout=2) as r:
                    self.answer = json.loads(r.read().decode("utf-8", "replace"))
                self.sent, self.error, self.t, self.fails = st, "", time.monotonic(), 0
                go = int(self.answer.get("go", 0) or 0)
                if st == "docked" and go > 0 and not self._go_seen:
                    self._go_seen = True               # one delivery per dose
                    self.on_go()
                elif go == 0:
                    self._go_seen = False
            except Exception as e:                    # dispenser off / not on the Wi-Fi: keep trying
                self.error = "%s: %s" % (type(e).__name__, e)
                self.fails += 1
            time.sleep(self.period)

    def snapshot(self):
        return {"ip": self.ip, "searching": self.searching, "sent": self.sent, "answer": self.answer, "error": self.error,
                "age": round(time.monotonic() - self.t, 1) if self.t else None}
