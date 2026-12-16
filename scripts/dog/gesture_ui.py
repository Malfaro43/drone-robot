"""
The page for ``hand_gestures`` (127.0.0.1 only): the camera with the tracked hand on the
left, the 3D dog doing what the commands say on the right, and a Stop button. Pictures
are drawn here and streamed as MJPEG, so the page needs no internet (the router has none).

Routes: ``/`` (``ui/gestures.html``), ``/state`` (JSON), ``/camera.mjpg``, ``/dog.mjpg``,
``/front.mjpg``, ``/side.mjpg``, ``POST /stop``.
"""

from __future__ import annotations

import collections
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional
from urllib.parse import urlsplit

from hand_gestures import (ACTIONS, GESTURE_NAMES, WALK_ACTIONS, Command, GestureController,
                           GestureReader, HandReading, Mailbox)
from sim3d import FRONT, SIDE, DogView, SimLink

PAGE = Path(__file__).resolve().parent / "ui" / "gestures.html"
HAND_CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8), (5, 9),
                    (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15), (15, 16),
                    (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]
CAMERA_WIDTH = 720          # camera pictures are scaled to this width for the page
DOG_FPS = 20.0
REAL_EVERY_S = 0.5          # how often the real dog's readings are fetched
BOUNDARY = b"frame"


def _jpeg(img, quality: int = 82) -> Optional[bytes]:
    import cv2

    ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return buf.tobytes() if ok else None


def draw_hand(frame, landmarks):
    """The hand's skeleton on ``frame`` (in place): white bones, blue joints."""

    import cv2

    if landmarks is None:
        return frame
    h, w = frame.shape[:2]
    pts = [(int(m.x * w), int(m.y * h)) for m in landmarks]
    for a, b in HAND_CONNECTIONS:
        cv2.line(frame, pts[a], pts[b], (25, 25, 25), 4, cv2.LINE_AA)
        cv2.line(frame, pts[a], pts[b], (245, 245, 245), 2, cv2.LINE_AA)
    for i, p in enumerate(pts):
        r = 4 if i in (0, 4, 8, 12, 16, 20) else 3      # wrist and fingertips a bit bigger
        cv2.circle(frame, p, r + 1, (25, 25, 25), -1, cv2.LINE_AA)
        cv2.circle(frame, p, r, (232, 120, 40), -1, cv2.LINE_AA)    # BGR: the page's blue
    return frame


def _name(gesture: str) -> str:
    return GESTURE_NAMES.get(gesture, gesture)


class GestureUI:
    """The page's server and what it shows. Call it with each frame (``run``'s ``show``).

    :param mode: ``sim`` (simulated dog), ``dog`` (real dog; the 3D dog shows what it
        should be doing) or ``dry-run``.
    """

    def __init__(self, reader: GestureReader, controller: GestureController, sim: SimLink,
                 mode: str, flip_roll: bool = False, port: int = 8790, real=None,
                 camera: str = "This Mac's camera") -> None:
        self.reader, self.controller, self.sim = reader, controller, sim
        self.real = real                                      # the real dog, for its readings
        self._real: Optional[dict] = None
        self.port = port
        walks = {} if mode == "dog" else WALK_ACTIONS         # the real dog never walks
        self._fixed = {"mode": mode, "camera": camera, "flip_roll": flip_roll, "gestures": [
            {"gesture": g, "name": _name(g), "action": a.name, "walk": g in WALK_ACTIONS,
             "enabled": g in controller.actions} for g, a in {**ACTIONS, **walks}.items()]}
        self.boxes = {name: Mailbox() for name in ("camera", "dog", "front", "side")}
        self.views = {"dog": DogView((800, 600), insets=False),
                      "front": DogView((320, 240), **FRONT), "side": DogView((320, 240), **SIDE)}
        self.stop_requested = threading.Event()
        self._closed = threading.Event()
        self._lock = threading.Lock()
        self._events = collections.deque(maxlen=8)
        self._frame_times = collections.deque(maxlen=30)
        self._state = {"hand": None, "pending": None, "action": "level"}
        self.server: Optional[ThreadingHTTPServer] = None

    # ---- what run() calls --------------------------------------------------------------
    def __call__(self, frame, reading: Optional[HandReading], cmd: Command) -> None:
        import cv2

        now = time.monotonic()
        self._frame_times.append(now)
        if self.boxes["camera"].viewers:                      # nobody watching: skip it
            h, w = frame.shape[:2]
            picture = cv2.resize(frame, (CAMERA_WIDTH, round(h * CAMERA_WIDTH / w))) \
                if w > CAMERA_WIDTH else frame.copy()
            jpeg = _jpeg(draw_hand(picture, self.reader.landmarks))
            if jpeg:
                self.boxes["camera"].put(jpeg)
        pending = self.controller.pending(now)
        with self._lock:
            self._state.update(
                hand=None if reading is None else {
                    "gesture": reading.gesture, "name": _name(reading.gesture),
                    "score": round(reading.score, 2), "angle": round(reading.angle, 1)},
                pending=None if pending is None else {
                    "name": _name(pending[0]), "progress": round(pending[1], 2)},
                action=cmd.action)

    def say(self, text: str) -> None:
        """Also show a script message on the page."""

        with self._lock:
            self._events.appendleft({"t": time.strftime("%H:%M:%S"), "text": text})

    # ---- serving -------------------------------------------------------------------------
    def state(self) -> dict:
        board = self.sim.snapshot()
        times = list(self._frame_times)
        fps = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and \
            times[-1] > times[0] else 0.0
        with self._lock:
            state = dict(self._state, events=list(self._events))
        state.update(self._fixed, fps=round(fps, 1), real=self._real, dog={
            "lean": round(board.lean_right, 1), "nose": round(board.nose_up, 1),
            "walk": board.walk, "about_to_walk": board.walk != 0 and board.t < board.live_at,
            "moved": round(math.hypot(board.x, board.y), 1)})
        return state

    def _draw_dog(self) -> None:
        period = 1.0 / DOG_FPS
        while not self._closed.is_set():
            started = time.monotonic()
            watched = [name for name in self.views if self.boxes[name].viewers]
            board = self.sim.snapshot() if watched else None
            for name in watched:
                jpeg = _jpeg(self.views[name].scene(board), 85)
                if jpeg:
                    self.boxes[name].put(jpeg)
            self._closed.wait(max(0.0, period - (time.monotonic() - started)))

    def _read_real(self) -> None:
        """What the real dog reports (its IMU and battery), for the page."""

        while not self._closed.is_set():
            try:
                stats = self.real.read()
            except Exception as exc:          # keep the page going whatever happens
                stats = {"ok": False, "error": str(exc)}
            if stats.get("ok"):
                rotation = (stats.get("imu") or {}).get("rotation") or {}
                self._real = {"ok": True, "roll": rotation.get("roll"),
                              "pitch": rotation.get("pitch"),
                              "battery": stats.get("battery_percent")}
            else:
                self._real = {"ok": False, "error": str(stats.get("error", "no reply"))[:160]}
            self._closed.wait(REAL_EVERY_S)

    def start(self) -> str:
        """Start serving (trying the next ports if this one is taken); returns the URL."""

        handler = type("Handler", (_Handler,), {"ui": self})
        for port in range(self.port, self.port + 10):
            try:
                self.server = _Server(("127.0.0.1", port), handler)
                break
            except OSError:
                continue
        else:
            raise SystemExit(f"Ports {self.port}-{self.port + 9} are all taken.")
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, name="gesture-ui", daemon=True).start()
        threading.Thread(target=self._draw_dog, name="gesture-ui-dog", daemon=True).start()
        if self.real is not None:
            threading.Thread(target=self._read_real, name="gesture-ui-real", daemon=True).start()
        return f"http://127.0.0.1:{self.port}/"

    def close(self) -> None:
        self._closed.set()
        for box in self.boxes.values():
            box.wake()
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class _Handler(BaseHTTPRequestHandler):
    ui: GestureUI

    def _host_ok(self) -> bool:
        # Only this machine's own page (blocks DNS rebinding and other sites' POSTs).
        port = self.ui.port
        if self.headers.get("Host", "") not in (f"127.0.0.1:{port}", f"localhost:{port}"):
            return False
        origin = self.headers.get("Origin")
        return origin is None or urlsplit(origin).netloc == self.headers.get("Host", "")

    def _send(self, status: int, body: bytes, kind: str) -> None:
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        if not self._host_ok():
            self._send(403, b"Forbidden", "text/plain")
            return
        path = self.path.split("?", 1)[0]
        if path == "/":
            self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        elif path == "/state":
            self._send(200, json.dumps(self.ui.state()).encode(), "application/json")
        elif path.endswith(".mjpg") and path[1:-5] in self.ui.boxes:
            self._stream(self.ui.boxes[path[1:-5]])
        else:
            self._send(404, b"Not found", "text/plain")

    def do_POST(self) -> None:
        if not self._host_ok() or self.headers.get("Origin") is None:
            self._send(403, b"Forbidden", "text/plain")
            return
        if self.path.split("?", 1)[0] != "/stop":
            self._send(404, b"Not found", "text/plain")
            return
        self.ui.stop_requested.set()
        self.ui.say("Stop pressed on the page.")
        self._send(200, b'{"ok": true}', "application/json")

    def _stream(self, box: Mailbox) -> None:
        self.send_response(200)
        self.send_header("Content-Type",
                         f"multipart/x-mixed-replace; boundary={BOUNDARY.decode()}")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        seq = 0
        with box.watching():
            while not self.ui._closed.is_set():
                new, jpeg = box.wait(seq)
                if new == seq or jpeg is None:
                    continue
                seq = new
                try:
                    self.wfile.write(b"--" + BOUNDARY + b"\r\nContent-Type: image/jpeg\r\n"
                                     + f"Content-Length: {len(jpeg)}\r\n\r\n".encode()
                                     + jpeg + b"\r\n")
                    self.wfile.flush()
                except OSError:
                    return

    def log_message(self, *args) -> None:
        pass
