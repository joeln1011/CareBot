"""Talks to the dock station's ESP32 over Wi-Fi (HTTP + JSON).

Dock API (implemented in dock_firmware/dock_firmware.ino):
    GET  /status                      -> {"ok": true, "slot": 3, "homed": true, "busy": false, "error": null}
    POST /home                        -> {"ok": true, "slot": 1}
    POST /dispense {"slot": 5, "expect": 3}
                                      -> {"ok": true, "count": 3}
                                         {"ok": false, "count": 1, "error": "jam"}
    POST /lcd {"lines": ["...", "..."]}  -> {"ok": true}

Every request carries the header X-CareBot-Key, so nobody else on the Wi-Fi
can make the dock dispense. Slot 1 sits under the chute when the home switch is pressed.
"""
import json
import threading
import time
import urllib.error
import urllib.request


class DockError(Exception):
    pass


class HttpDock:
    def __init__(self, base_url, key="", timeout=4.0):
        self.base = base_url.rstrip("/")
        self.key = key                # must match DOCK_KEY in the dock firmware
        self.timeout = timeout
        self._last = {"online": False, "error": "Not contacted yet"}
        self._lock = threading.Lock()

    def _call(self, method, path, body=None, timeout=None):
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.base + path, data=data, method=method,
                                     headers={"Content-Type": "application/json",
                                              "X-CareBot-Key": self.key})
        try:
            with urllib.request.urlopen(req, timeout=timeout or self.timeout) as r:
                return json.loads(r.read().decode() or "{}")
        except urllib.error.HTTPError as e:
            if e.code == 401:
                raise DockError("The dock refused the request: CAREBOT_DOCK_KEY doesn't match DOCK_KEY.")
            try:
                return json.loads(e.read().decode() or "{}")
            except ValueError:
                raise DockError(f"The dock answered with error {e.code}.")
        except (urllib.error.URLError, OSError, ValueError) as e:
            raise DockError(f"Can't reach the dock at {self.base}. Is it powered and on Wi-Fi? ({e})")

    def status(self):
        try:
            s = self._call("GET", "/status", timeout=2)
            s["online"] = True
        except DockError as e:
            s = {"online": False, "error": str(e)}
        with self._lock:
            self._last = s
        return s

    def last_status(self):
        with self._lock:
            return dict(self._last)

    def home(self):
        r = self._call("POST", "/home", {}, timeout=30)
        if not r.get("ok"):
            raise DockError(r.get("error") or "The carousel couldn't find its home switch.")

    def dispense(self, slot, expect):
        """Turn to the slot, open the gate, return how many pills the break-beam counted."""
        r = self._call("POST", "/dispense", {"slot": slot, "expect": expect}, timeout=45)
        count = int(r.get("count", 0))
        if not r.get("ok"):
            raise DockError(f"Dock counted {count} of {expect} pills from slot {slot}: "
                            f"{r.get('error') or 'unknown error'}.")
        return count

    def show(self, lines):
        try:
            self._call("POST", "/lcd", {"lines": list(lines)[:4]}, timeout=2)
        except DockError:
            pass                      # the dock screen is informational only


class SimDock:
    """Pretend dock. Drops pills into the simulated robot's cup."""

    def __init__(self, robot_sim):
        self.robot = robot_sim
        self.slot = 1
        self.jam_next = False
        self.screen = ["CareBot dock", "Ready"]

    def status(self):
        return {"online": True, "ok": True, "slot": self.slot, "homed": True,
                "busy": False, "error": None}

    last_status = status

    def home(self):
        time.sleep(0.5)
        self.slot = 1

    def dispense(self, slot, expect, grams_per_pill=0.3):
        steps = (slot - self.slot) % 14
        time.sleep(0.4 + 0.12 * steps)          # 28BYJ-48 is slow: ~0.1 s per slot here
        self.slot = slot
        count = expect
        if self.jam_next:
            self.jam_next = False
            count = max(0, expect - 1)
        for _ in range(count):
            time.sleep(0.35)
            self.robot.add_pills(grams_per_pill)
        if count != expect:
            raise DockError(f"Dock counted {count} of {expect} pills from slot {slot}: jam.")
        return count

    def show(self, lines):
        self.screen = list(lines)[:4]
