#!/usr/bin/env python3
# live_cam.py - show the robot's camera live in a web browser.
#     python3 live_cam.py
# Then on your Mac open  http://dex.local:8000   (Ctrl+C on the robot to stop)
# Uses the Pi camera (picamera). Only one program can use the camera at a time.
import io
import socketserver
import threading
from http import server

import picamera

PAGE = b"""<html><head><title>CareBot camera</title></head>
<body style="margin:0;background:#111;text-align:center">
<img src="stream.mjpg" style="max-width:100%;height:auto">
</body></html>"""


class Frames:
    def __init__(self):
        self.frame = None
        self.buffer = io.BytesIO()
        self.cond = threading.Condition()

    def write(self, buf):
        if buf.startswith(b"\xff\xd8"):          # start of a new JPEG
            self.buffer.truncate()
            with self.cond:
                self.frame = self.buffer.getvalue()
                self.cond.notify_all()
            self.buffer.seek(0)
        return self.buffer.write(buf)


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(PAGE)))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with frames.cond:
                        frames.cond.wait()
                        frame = frames.frame
                    self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(("Content-Length: %d\r\n\r\n" % len(frame)).encode())
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
            except Exception:
                pass                               # browser closed
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


with picamera.PiCamera(resolution="640x480", framerate=20) as camera:
    # camera.rotation = 180     # uncomment if the picture is upside down
    frames = Frames()
    camera.start_recording(frames, format="mjpeg")
    try:
        print("Live camera: open http://dex.local:8000 on your Mac (Ctrl+C to stop)")
        Server(("", 8000), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        camera.stop_recording()
