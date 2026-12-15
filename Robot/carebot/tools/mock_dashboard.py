"""Run the dashboard on the laptop against the simulator (no robot needed).

    python tools/mock_dashboard.py [scenario]     ->  http://localhost:8765

Serves the real static/dashboard.html with /api/state built from a live
simulation of planner.py in one of the tools/sim.py rooms (no camera video)."""
import json, math, os, random, sys, threading, time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
import config as C                                       # noqa: E402
import sim                                               # noqa: E402
from planner import Inputs, Planner, Target, wrap180, WHEEL_BASE_MM, WHEEL_CIRC_MM  # noqa: E402
from dialog import Talk                                  # noqa: E402

ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
SCEN = ARGS[0] if ARGS else "box_in_the_way"
world = dict(sim.SCENARIOS)[SCEN]
state = {"snap": {}, "running": False, "motors": True, "mission": 0}
talk = Talk(C)                       # no speaker on the laptop: replies show in the Conversation card


def loop():
    rnd = random.Random(2)
    pl = Planner(C)
    x = y = yaw = 0.0
    odo, t0 = 0.0, time.monotonic()
    hist, tof_hist, trail = [], [], []
    target, det_t, next_det, dets = None, 0.0, 0.5, []
    while True:
        t = time.monotonic() - t0
        hist.append((t, yaw, x, y))
        sx, sy = x + 90 * math.cos(math.radians(yaw)), y + 90 * math.sin(math.radians(yaw))
        d = min(world.ray(sx, sy, math.radians(yaw + a)) for a in (-12, -6, 0, 6, 12))
        tof = d + rnd.gauss(0, 8) if d < C.TOF_MAX_MM else C.TOF_MAX_MM
        tof_hist = (tof_hist + [(t, int(tof))])[-90:]
        if t >= next_det:
            next_det += 1.0
            past = [h for h in hist if h[0] <= t - 0.9]
            if past:
                _, cyaw, cx, cy = past[-1]
                px, py = world.person
                rng = math.hypot(px - cx, py - cy)
                b = wrap180(math.degrees(math.atan2(py - cy, px - cx)) - cyaw)
                det_t, dets = t - 0.9, []
                if abs(b) < C.CAMERA_HFOV / 2:
                    dd = (rng - 270) * rnd.uniform(0.85, 1.15)
                    target = Target(det_t, b, wrap180(cyaw + b), 0.86, dd)
                    dets.append({"label": "person", "conf": 0.86, "box": [0, 0, 0, 0], "bearing": round(b, 1),
                                 "dist_mm": int(dd), "truncated": False, "posture": "standing", "role": "patient"})
        inp = Inputs(t=t, running=state["running"], tof_mm=tof, tof_age=0.0, x=x, y=y, yaw=yaw,
                     odo_mm=odo, target=target, det_frame_t=det_t, battery=9.1)
        if state.pop("clear", False):                    # Stop pressed
            pl.clear_goal()
        if state.pop("home", False):                     # "Return to dispenser" pressed
            pl.go_home(t, "Sent back from the dashboard -> driving back to the dispenser (the start mark)")
            talk.leave()
            talk.say(t, "going_back")
            state["running"] = True
        l, r = pl.step(inp)
        if pl.halt_request:
            state["running"] = False
        if pl.done_request and state["running"]:         # back at the dispenser
            state["running"] = False
            pl.clear_goal()
        spoken = "RETURN" if (pl.returning and pl.state in ("APPROACH", "AVOID", "SEARCH", "LOST")) else pl.state
        for act in talk.step(t, state["running"], spoken, state["mission"]):
            if act == "stop":
                state["running"] = False
                pl.clear_goal()
            elif act == "call":
                state["mission"] += 1
                state["running"] = True
                pl.new_mission(t, "Call #%d by voice" % state["mission"])
            elif act == "home":
                pl.go_home(t, "The patient has the medicine -> driving back to the dispenser (the start mark)")
                talk.say(t, "going_back")
        if not state["motors"]:
            l = r = 0.0
        vl, vr = l / 360.0 * WHEEL_CIRC_MM, r / 360.0 * WHEEL_CIRC_MM
        v, w = (vl + vr) / 2, math.degrees((vr - vl) / WHEEL_BASE_MM)
        dt = 1.0 / C.CONTROL_HZ
        nyaw = yaw + w * dt
        x += v * dt * math.cos(math.radians((yaw + nyaw) / 2))
        y += v * dt * math.sin(math.radians((yaw + nyaw) / 2))
        yaw, odo = wrap180(nyaw), odo + v * dt
        if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 20:
            trail.append((round(x), round(y)))
        state["snap"] = {
            "t": t, "uptime": int(t), "running": state["running"], "motors_enabled": state["motors"],
            "loop_hz": C.CONTROL_HZ, "battery": 9.1, "returning": pl.returning,
            "tof": {"mm": int(tof), "ok": True, "age": 0.03, "rate": 25, "errors": 0, "error": "",
                    "history": [[round(ht - t, 2), mm] for ht, mm in tof_hist]},
            "imu": {"ok": True, "ready": True, "yaw": round(yaw, 1), "rate": round(w, 1), "tilt": 0.4,
                    "lin_acc": 0.12, "bump_age": 999, "bump_mag": 0, "calib": [0, 3, 1, 0], "hz": 50, "bias": 0.01, "error": ""},
            "pose": {"x": round(x), "y": round(y), "yaw": round(yaw, 1), "odo": round(odo), "source": "imu",
                     "sign_note": "simulation", "trail": trail[-300:]},
            "enc": [0, 0], "cmd": [round(l), round(r)],
            "camera": {"ok": False, "fps": 0, "error": "simulation (no camera)", "size": [320, 240]},
            "detector": {"ok": True, "fps": 1.0, "error": "", "enabled": True, "infer_ms": 900,
                         "age": round(t - det_t, 2), "dets": dets, "size": [320, 240]},
            "visual": [], "planner": pl.snapshot(inp), "errors": {}, "log_file": None,
            "dialog": talk.snapshot(t),
            "voice": {"ok": False, "enabled": False, "error": "simulation (no speaker) - replies are shown as text"},
            "cfg": {k: getattr(C, k) for k in ("STOP_MM", "SLOW_MM", "CLEAR_MM", "ARRIVE_MM", "TOF_MAX_MM",
                                                 "TOF_HALF_FOV", "CAMERA_HFOV", "BUMP_MS2", "TILT_STOP_DEG",
                                                 "BATTERY_MIN_V", "BATTERY_WARN_V", "PERSON_CONF")},
        }
        time.sleep(dt)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, body, ctype="application/json", code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            with open(os.path.join(ROOT, "static", "dashboard.html"), "rb") as f:
                self._send(f.read(), "text/html; charset=utf-8")
        elif self.path.startswith("/api/state"):
            self._send(json.dumps(state["snap"]).encode())
        else:
            self._send(b"", "text/plain", 404)

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        cmd = json.loads(self.rfile.read(n) or b"{}")
        a = cmd.get("action")
        if a == "start":
            state["mission"] += 1
            state["running"] = True
        elif a == "hear":
            talk.hear(cmd.get("text", ""), cmd.get("source", "dashboard"))
        elif a == "ack_alert":
            talk.ack(cmd.get("id"))
        elif a == "stop":
            state["running"] = False
            state["clear"] = True
        elif a == "home":
            state["home"] = True
        elif a == "motors":
            state["motors"] = bool(cmd.get("on"))
        self._send(json.dumps({"ok": True, "running": state["running"], "motors_enabled": state["motors"]}).encode())


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True


if __name__ == "__main__":
    if "--autostart" in sys.argv:
        state["running"] = True
    threading.Thread(target=loop, daemon=True).start()
    print("simulated room '%s' -> http://localhost:8765" % SCEN)
    Server(("127.0.0.1", 8765), Handler).serve_forever()
