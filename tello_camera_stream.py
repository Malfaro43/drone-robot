"""
Local HTTP camera stream with a top-right telemetry panel (XGO-style layout).

Purpose:
    Runs on your laptop after you join the drone's Wi‑Fi. Serves a browser page at
    ``http://<this-host>:8080/`` with a full-viewport MJPEG feed (``/stream``) and
    JSON telemetry (``/stats``) polled by the panel in the top-right corner—same
    visual pattern as the XGO live page: dark stage, ``object-fit: contain`` video,
    frosted stats card.

    The default backend is a DJI Tello–protocol drone (RoboMaster TT / Tello Edu
    class) via ``djitellopy``. For development without the aircraft, use
    ``--camera 0`` (or another OpenCV index / video path).

Key terms:
    - MJPEG: multipart JPEG over HTTP; browsers show it as a live image.
    - LiveHub: holds only the newest JPEG so slow clients skip frames instead of
      queuing behind real time.

CLI:
    python tello_camera_stream.py
    python tello_camera_stream.py --port 9000 --camera 0
    python tello_camera_stream.py --wifi-interval 5   # fewer wifi? polls; use 0 for every tick

Dependencies:
    pip install opencv-python djitellopy
    (``djitellopy`` is only needed for drone mode; omit for webcam-only use.)

:author: Course helper script (standalone).
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import logging
import math
import numbers
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Optional

# --- constants (aligned with XGO http_stream / models) ---------------------------------

JPEG_QUALITY = 80
MJPEG_BOUNDARY = b"frame"
DEFAULT_BIND = "0.0.0.0"
DEFAULT_PORT = 8080
DEFAULT_TELEMETRY_HZ = 4.0
# ``wifi?`` each telemetry tick (same pacing as earlier builds). Set >0 via CLI to throttle.
DEFAULT_WIFI_REFRESH_S = 0.0

# Drone video arrives as raw H.264 over UDP 11111. ``overrun_nonfatal`` + a large FIFO:
# a burst the decoder can't keep up with drops packets instead of ending the stream.
VIDEO_URL = "udp://@0.0.0.0:11111?overrun_nonfatal=1&fifo_size=50000"
VIDEO_OPEN_TIMEOUT_S = 5.0   # wait this long for the first video when (re)opening
FPS_WINDOW_S = 2.0           # the Video reading counts frames received over this long
VIDEO_STALL_S = 3.0          # no video this long = stalled: re-send streamon and reopen
# The drone heats up sitting on the ground (no airflow), faster with video on, and
# switches itself off when too hot: it then drops off Wi-Fi with no warning.
HOT_C = 90.0

# Video quality flags -> SDK commands (RoboMaster TT / Tello EDU, SDK 3.0).
BITRATES = {"auto": "0", "1": "1", "2": "2", "3": "3", "4": "4", "5": "5"}   # Mbps
RESOLUTIONS = {"480p": "low", "720p": "high"}
FRAME_RATES = {"5": "low", "15": "middle", "30": "high"}
VIDEO_SETTING_NAMES = {
    **{("setbitrate", v): ("auto bitrate" if k == "auto" else f"{k} Mbps") for k, v in BITRATES.items()},
    **{("setresolution", v): k for k, v in RESOLUTIONS.items()},
    **{("setfps", v): f"{k} fps" for k, v in FRAME_RATES.items()},
}


# Measured 2026-12-08 on the travel router: at 30 fps (any bitrate) or 720p the drone's
# Wi-Fi overflowed (60-82 % ping loss, picture smearing and stalling); at 2 Mbps / 480p /
# 15 fps it delivered a steady 12-13 frames/s with 6 % loss. On its own Wi-Fi it copes
# with full quality, so that's left as the drone has it.
ROUTER_QUALITY = {"bitrate": "2", "resolution": "480p", "fps": "15"}
AP_HOST = "192.168.10.1"   # the drone's address on its own Wi-Fi


def video_quality(bitrate: Optional[str], resolution: Optional[str], fps: Optional[str],
                  host: str = AP_HOST) -> dict[str, str]:
    """SDK commands for the video settings: the ones given, else the router-safe ones when
    the drone is on a router (any address but its own Wi-Fi's)."""
    if host != AP_HOST:
        bitrate = bitrate or ROUTER_QUALITY["bitrate"]
        resolution = resolution or ROUTER_QUALITY["resolution"]
        fps = fps or ROUTER_QUALITY["fps"]
    out = {}
    if bitrate:
        out["setbitrate"] = BITRATES[bitrate]
    if resolution:
        out["setresolution"] = RESOLUTIONS[resolution]
    if fps:
        out["setfps"] = FRAME_RATES[fps]
    return out

# --- HTML: same layout/CSS vocabulary as XGO ``PAGE_HTML``; content tuned for Tello -------

PAGE_HTML = """<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>Tello camera</title>
  <style>
    body { margin: 0; background: #111; color: #eee; font-family: system-ui, sans-serif; }
    .stage { position: relative; width: 100vw; height: 100vh; overflow: hidden; background: #000; }
    .feed { display: block; width: 100%; height: 100%; object-fit: contain; position: relative; z-index: 1; }
    #stats-panel {
      position: absolute; top: 12px; right: 12px; width: min(340px, 42vw);
      max-height: calc(100vh - 24px); overflow: auto; z-index: 1000;
      background: rgba(10, 12, 18, 0.92); border: 2px solid rgba(120, 200, 255, 0.55);
      border-radius: 10px; padding: 12px 14px; font-size: 13px; line-height: 1.35;
      box-shadow: 0 8px 28px rgba(0,0,0,0.45); backdrop-filter: blur(6px);
    }
    #stats-panel h2 { margin: 0 0 8px; font-size: 15px; font-weight: 600; }
    #stats-panel h3 { margin: 12px 0 6px; font-size: 12px; text-transform: uppercase; letter-spacing: 0.04em; color: #9ab; }
    .stat-row { display: flex; justify-content: space-between; gap: 8px; padding: 2px 0; }
    .stat-row span:last-child { font-variant-numeric: tabular-nums; color: #dfe; }
    .battery-bar { height: 8px; border-radius: 4px; background: #333; margin-top: 6px; overflow: hidden; }
    .battery-fill { height: 100%; background: linear-gradient(90deg, #3d8, #6c6); width: 0%; transition: width 0.3s; }
    .servo-list { max-height: 220px; overflow: auto; padding-right: 4px; }
    .warn { color: #f88; font-size: 12px; margin-top: 8px; }
  </style>
</head>
<body>
  <div class="stage">
    <img class="feed" src="/stream" alt="Tello camera">
    <aside id="stats-panel" aria-live="polite">
      <h2>Drone stats</h2>
      <div id="stats-body">Connecting to telemetry…</div>
    </aside>
  </div>
  <script>
    function fmt(n, digits) {
      if (n === null || n === undefined || Number.isNaN(n)) return "—";
      return Number(n).toFixed(digits);
    }
    function row(label, value) {
      return '<div class="stat-row"><span>' + label + '</span><span>' + value + '</span></div>';
    }
    function renderStats(data) {
      const root = document.getElementById("stats-body");
      if (!data.ok) {
        root.innerHTML = '<p class="warn">' + (data.error || "Telemetry unavailable") + '</p>';
        return;
      }
      const mode = data.mode || "unknown";
      if (mode === "webcam") {
        const w = data.stream || {};
        root.innerHTML =
          '<h3>Camera</h3>' +
          row("Source", w.source || "—") +
          row("Resolution", (w.width || "—") + " × " + (w.height || "—")) +
          row("FPS (approx)", fmt(w.fps, 1)) +
          row("Frames", String(w.frames ?? "—")) +
          '<h3>Host</h3>' +
          row("Uptime s", fmt(data.uptime_s, 1)) +
          row("Updated", data.updated_at || "—");
        return;
      }
      const t = data.telemetry || {};
      const bat = t.battery_percent;
      const imu = t.imu || {};
      const acc = imu.acceleration || {};
      const rot = imu.rotation || {};
      const gyro = imu.gyroscope || {};
      const vel = t.velocity || {};
      root.innerHTML =
        '<h3>Battery</h3>' +
        row("Charge", (bat != null ? bat : "—") + (bat != null ? "%" : "")) +
        '<div class="battery-bar"><div class="battery-fill" style="width:' +
          (bat != null ? Math.max(0, Math.min(100, bat)) : 0) + '%"></div></div>' +
        '<h3>State</h3>' +
        row("Height cm", fmt(t.height_cm, 1)) +
        row("Baro m", fmt(t.baro_m, 2)) +
        row("Distance cm", fmt(t.tof_cm, 1)) +
        row("Flight time", fmt(t.flight_time_s, 1) + " s") +
        '<h3>Attitude (°)</h3>' +
        row("Pitch", fmt(rot.pitch, 2)) +
        row("Roll", fmt(rot.roll, 2)) +
        row("Yaw", fmt(rot.yaw, 2)) +
        '<h3>Velocity (cm/s)</h3>' +
        row("X", fmt(vel.x, 2)) +
        row("Y", fmt(vel.y, 2)) +
        row("Z", fmt(vel.z, 2)) +
        '<h3>Acceleration (cm/s²)</h3>' +
        row("X", fmt(acc.x, 2)) +
        row("Y", fmt(acc.y, 2)) +
        row("Z", fmt(acc.z, 2)) +
        '<h3>Gyro (°/s)</h3>' +
        row("X", fmt(gyro.x, 2)) +
        row("Y", fmt(gyro.y, 2)) +
        row("Z", fmt(gyro.z, 2)) +
        '<h3>Environment</h3>' +
        row("Temp °C", t.temp_c != null ? fmt(t.temp_c, 1) : "—") +
        row("Wi‑Fi SNR", t.wifi_snr != null ? fmt(t.wifi_snr, 1) : "—") +
        '<h3>Host</h3>' +
        row("Uptime s", fmt(data.uptime_s, 1)) +
        row("Updated", data.updated_at || "—");
    }
    async function refreshStats() {
      try {
        const response = await fetch("/stats", { cache: "no-store" });
        const text = await response.text();
        if (!response.ok) {
          renderStats({
            ok: false,
            error: "/stats HTTP " + response.status + ": " + text.slice(0, 200)
          });
          return;
        }
        let data;
        try {
          data = JSON.parse(text);
        } catch (parseErr) {
          renderStats({
            ok: false,
            error: "Bad JSON from /stats (invalid JSON breaks the panel; often NaN from the server). Snippet: "
              + text.slice(0, 160)
          });
          return;
        }
        renderStats(data);
      } catch (err) {
        renderStats({ ok: false, error: "Could not load /stats: " + err });
      }
    }
    refreshStats();
    setInterval(refreshStats, 400);
  </script>
</body>
</html>
"""


class LiveHub:
    """Mailbox that stores only the newest camera JPEG for MJPEG clients.

    :param: none
    """

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._jpeg: bytes | None = None
        self._sequence = 0

    def publish(self, frame: object) -> None:
        """Replace the stored JPEG with a compressed copy of ``frame`` (BGR ndarray).

        :param frame: BGR image from OpenCV or ``djitellopy`` frame reader.
        :returns: None
        """

        import cv2  # local import so ``--help`` works without OpenCV

        encoded, buffer = cv2.imencode(
            ".jpg",
            frame,
            [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY],
        )
        if not encoded:
            return
        with self._condition:
            self._jpeg = buffer.tobytes()
            self._sequence += 1
            self._condition.notify_all()

    def wake(self) -> None:
        """Notify waiters (e.g. so streaming threads can exit).

        :returns: None
        """

        with self._condition:
            self._condition.notify_all()

    def wait_next(self, last_sequence: int, timeout: float = 1.0) -> tuple[int, bytes | None]:
        """Block until a JPEG newer than ``last_sequence`` arrives or timeout.

        :param last_sequence: Last sequence the caller already sent (0 = none yet).
        :param timeout: Seconds to wait before returning the same sequence.
        :returns: ``(sequence, jpeg_bytes)``; jpeg is None until the first ``publish``.
        """

        with self._condition:
            if self._sequence == last_sequence:
                self._condition.wait(timeout=timeout)
            return self._sequence, self._jpeg


class StreamHandler(BaseHTTPRequestHandler):
    """Serve ``/``, ``/stream`` (MJPEG), and ``/stats`` (JSON).

    Class attributes are set by ``start_http_server`` before requests arrive.

    :param: inherited from ``BaseHTTPRequestHandler``
    """

    hub: LiveHub | None = None
    stop: threading.Event | None = None
    telemetry: Any = None

    def do_GET(self) -> None:
        """Route GET requests to HTML, MJPEG, or JSON.

        :returns: None
        """

        path = self.path.split("?", 1)[0]
        if path == "/stream":
            self._write_stream()
            return
        if path == "/stats":
            self._write_stats()
            return
        body = PAGE_HTML.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _write_stats(self) -> None:
        """Write JSON from the telemetry poller's ``snapshot()`` method.

        :returns: None
        """

        if self.telemetry is None:
            payload = {"ok": False, "error": "Telemetry not initialized."}
        else:
            payload = self.telemetry.snapshot()
        try:
            body = json.dumps(_json_safe(payload), allow_nan=False).encode("utf-8")
        except (TypeError, ValueError) as exc:
            err = {"ok": False, "error": f"Stats serialization failed: {exc}"}
            body = json.dumps(err).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _write_stream(self) -> None:
        """Push multipart JPEG until disconnect or ``stop`` is set.

        :returns: None
        """

        if self.hub is None or self.stop is None:
            self.send_error(503, "Camera hub is not ready")
            return
        self.send_response(200)
        self.send_header(
            "Content-Type",
            f"multipart/x-mixed-replace; boundary={MJPEG_BOUNDARY.decode('ascii')}",
        )
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        sequence = 0
        while not self.stop.is_set():
            sequence, jpeg = self._next_jpeg(sequence)
            if jpeg is None:
                continue
            try:
                self.wfile.write(b"--" + MJPEG_BOUNDARY + b"\r\n")
                self.wfile.write(b"Content-Type: image/jpeg\r\n")
                self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
                self.wfile.write(jpeg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, TimeoutError, OSError):
                break

    def _next_jpeg(self, sequence: int) -> tuple[int, bytes | None]:
        """Return the next JPEG after ``sequence``, or ``(sequence, None)`` on timeout.

        :param sequence: Last sent sequence number for this client.
        :returns: Updated sequence and bytes, or unchanged sequence and None.
        """

        assert self.hub is not None
        new_sequence, jpeg = self.hub.wait_next(sequence)
        if new_sequence == sequence:
            return sequence, None
        return new_sequence, jpeg

    def log_message(self, format: str, *args: object) -> None:
        """Prefix HTTP access logs for clarity.

        :param format: ``printf``-style format string.
        :param args: Values for the format string.
        :returns: None
        """

        # Never let a closed stderr (the console that started us has gone) break a request.
        _safe_call(lambda: sys.stderr.write("[tello-stream] " + (format % args) + "\n"))


class CameraHTTPServer(ThreadingHTTPServer):
    """Threaded HTTP server with SO_REUSEADDR for quick restarts."""

    allow_reuse_address = True
    daemon_threads = True


def start_http_server(
    bind: str,
    port: int,
    hub: LiveHub,
    stop: threading.Event,
    telemetry: Any,
) -> CameraHTTPServer:
    """Start the browser server on a background thread.

    :param bind: Listen address (use ``0.0.0.0`` for all interfaces).
    :param port: TCP port (default 8080).
    :param hub: ``LiveHub`` the camera loop publishes JPEGs into.
    :param stop: Event set on shutdown so MJPEG handlers exit.
    :param telemetry: Object with ``snapshot()`` returning a JSON-serializable dict.
    :returns: Running ``CameraHTTPServer`` instance.
    :raises RuntimeError: If the port cannot be bound.
    """

    StreamHandler.hub = hub
    StreamHandler.stop = stop
    StreamHandler.telemetry = telemetry
    try:
        server = CameraHTTPServer((bind, port), StreamHandler)
    except OSError as exc:
        raise RuntimeError(
            f"Could not listen on {bind}:{port} ({exc}). "
            "Another process may be using the port."
        ) from exc
    thread = threading.Thread(target=server.serve_forever, name="tello-http", daemon=True)
    thread.start()
    return server


def _safe_call(fn: Callable[[], Any], default: Any = None) -> Any:
    """Call ``fn`` and return ``default`` on any exception.

    :param fn: Zero-argument callable (often a drone getter).
    :param default: Value used when ``fn`` raises.
    :returns: Result of ``fn()`` or ``default``.
    """

    try:
        return fn()
    except Exception:
        return default


def _finite_or_none(value: Any) -> float | None:
    """Return ``value`` as a finite float, or None if missing or non-finite (NaN/inf).

    JSON has no NaN; browsers reject it, so stats must use null for unknown sensors.

    :param value: Raw number or string from the drone SDK.
    :returns: Finite float, or None.
    """

    if value is None:
        return None
    try:
        if hasattr(value, "item") and callable(getattr(value, "item", None)):
            value = value.item()
        x = float(value)
    except (TypeError, ValueError):
        return None
    if math.isnan(x) or math.isinf(x):
        return None
    return x


def _json_safe(obj: Any) -> Any:
    """Recursively convert telemetry to plain JSON types (no NaN, no numpy scalars).

    ``djitellopy`` sometimes returns ``numpy`` scalar types. Those are not JSON-serializable
    and can make ``/stats`` invalid; the browser then fails ``JSON.parse`` and the panel
    stays blank.

    :param obj: Dict/list or leaf value from a telemetry snapshot.
    :returns: Structure safe for ``json.dumps(..., allow_nan=False)``.
    """

    if obj is None:
        return None
    if isinstance(obj, bool):
        return obj
    if isinstance(obj, dict):
        return {str(k): _json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_json_safe(v) for v in obj]
    if isinstance(obj, str):
        return obj
    if isinstance(obj, numbers.Integral):
        return int(obj)
    if isinstance(obj, numbers.Real):
        x = float(obj)
        if math.isnan(x) or math.isinf(x):
            return None
        return x
    if hasattr(obj, "item") and callable(getattr(obj, "item", None)):
        try:
            return _json_safe(obj.item())
        except (AttributeError, TypeError, ValueError):
            return None
    return None


class TelloTelemetryPoller:
    """Background polling of ``djitellopy.Tello`` state for the stats panel.

    :param drone: Connected ``Tello`` instance with video stream already started.
    :param poll_hz: Samples per second (keep modest to avoid flooding the drone).
    :param wifi_refresh_s: Minimum seconds between ``wifi?`` queries (each query is a UDP round-trip and logs at INFO in djitellopy).
    """

    def __init__(
        self,
        drone: object,
        poll_hz: float = DEFAULT_TELEMETRY_HZ,
        wifi_refresh_s: float = DEFAULT_WIFI_REFRESH_S,
        command_lock: Optional[threading.Lock] = None,
        extra: Optional[Callable[[], dict[str, Any]]] = None,
    ) -> None:
        self._drone = drone
        self._extra = extra          # more readings merged into each snapshot (video health)
        self._hot = False
        # ``wifi?`` is a command with a reply; share a lock with anything else that sends
        # commands (the video restart) so replies aren't handed to the wrong caller.
        self._command_lock = command_lock or threading.Lock()
        self._interval = 1.0 / max(poll_hz, 0.25)
        self._wifi_refresh_s = max(wifi_refresh_s, 0.0)
        self._last_wifi_mono = -1e9
        self._wifi_snr_cache: Any = None
        self._lock = threading.Lock()
        self._start = time.monotonic()
        self._snapshot: dict[str, Any] = {"ok": False, "error": "Starting…"}
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="tello-telemetry", daemon=True)
        self._thread.start()

    def snapshot(self) -> dict[str, Any]:
        """Thread-safe copy of the latest telemetry for ``GET /stats``.

        :returns: JSON-serializable dict including ``ok``, ``mode``, and fields used by PAGE_HTML.
        """

        with self._lock:
            snap = dict(self._snapshot)
        if self._extra is not None:
            snap["video"] = _safe_call(self._extra, None)
        return json.loads(json.dumps(_json_safe(snap), allow_nan=False))

    def _check_heat(self, temp: Any) -> None:
        """Say once when the drone gets hot enough to switch itself off."""
        t = _finite_or_none(temp)
        if t is None:
            return
        if t >= HOT_C and not self._hot:
            self._hot = True
            _safe_call(lambda: print(
                f"Drone is very hot ({t:.0f} °C): it may switch itself off. Turn the camera "
                "off or give it airflow (a fan) until it cools.", flush=True))
        elif t < HOT_C - 5:
            self._hot = False

    def close(self) -> None:
        """Stop the poller thread.

        :returns: None
        """

        self._stop.set()
        self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        """Repeatedly query the drone and refresh ``_snapshot``.

        :returns: None
        """

        d = self._drone
        while not self._stop.is_set():
            try:
                battery = int(_safe_call(lambda: d.get_battery(), -1))
                if battery < 0:
                    battery = None

                pitch = _finite_or_none(_safe_call(lambda: d.get_pitch(), None))
                roll = _finite_or_none(_safe_call(lambda: d.get_roll(), None))
                yaw = _finite_or_none(_safe_call(lambda: d.get_yaw(), None))

                ax = _finite_or_none(_safe_call(lambda: d.get_acceleration_x(), None))
                ay = _finite_or_none(_safe_call(lambda: d.get_acceleration_y(), None))
                az = _finite_or_none(_safe_call(lambda: d.get_acceleration_z(), None))

                gx = _finite_or_none(_safe_call(lambda: d.get_angular_velocity_x(), None))
                gy = _finite_or_none(_safe_call(lambda: d.get_angular_velocity_y(), None))
                gz = _finite_or_none(_safe_call(lambda: d.get_angular_velocity_z(), None))

                vx = _finite_or_none(_safe_call(lambda: d.get_speed_x(), None))
                vy = _finite_or_none(_safe_call(lambda: d.get_speed_y(), None))
                vz = _finite_or_none(_safe_call(lambda: d.get_speed_z(), None))

                height = _safe_call(lambda: d.get_height(), None)
                baro = _safe_call(lambda: d.get_barometer(), None)
                tof = _safe_call(lambda: d.get_distance_tof(), None)
                flight_time = _safe_call(lambda: d.get_flight_time(), None)

                temp = _safe_call(lambda: d.get_temperature(), None)
                if temp is None:
                    t_lo = _safe_call(lambda: d.get_lowest_temperature(), None)
                    t_hi = _safe_call(lambda: d.get_highest_temperature(), None)
                    if t_lo is not None and t_hi is not None:
                        temp = (float(t_lo) + float(t_hi)) / 2.0
                    elif t_lo is not None:
                        temp = float(t_lo)
                    elif t_hi is not None:
                        temp = float(t_hi)

                self._check_heat(temp)
                now_mono = time.monotonic()
                if self._wifi_refresh_s <= 0.0 or now_mono - self._last_wifi_mono >= self._wifi_refresh_s:
                    with self._command_lock:
                        self._wifi_snr_cache = _safe_call(lambda: d.query_wifi_signal_noise_ratio(), None)
                    self._last_wifi_mono = now_mono
                wifi = self._wifi_snr_cache

                payload = {
                    "ok": True,
                    "mode": "tello",
                    "uptime_s": time.monotonic() - self._start,
                    "updated_at": datetime.now().isoformat(timespec="seconds"),
                    "telemetry": {
                        "battery_percent": battery,
                        "height_cm": _finite_or_none(height),
                        "baro_m": _finite_or_none(baro),
                        "tof_cm": _finite_or_none(tof),
                        "flight_time_s": _finite_or_none(flight_time),
                        "temp_c": _finite_or_none(temp),
                        "wifi_snr": _finite_or_none(wifi),
                        "imu": {
                            "acceleration": {"x": ax, "y": ay, "z": az},
                            "gyroscope": {"x": gx, "y": gy, "z": gz},
                            "rotation": {"roll": roll, "pitch": pitch, "yaw": yaw},
                        },
                        "velocity": {"x": vx, "y": vy, "z": vz},
                    },
                }
                with self._lock:
                    self._snapshot = payload
            except Exception as exc:
                with self._lock:
                    self._snapshot = {
                        "ok": False,
                        "mode": "tello",
                        "error": f"Telemetry read failed: {exc}",
                    }
            time.sleep(self._interval)


class WebcamTelemetryPoller:
    """Lightweight stats when using a local camera instead of a drone.

    :param source_label: Human-readable source string for the panel.
    :param dims_fn: Callable returning ``(width, height)`` for the current frame.
    :param frames_counter: Callable returning total frames published so far.
    :param fps_ema: Smoothed frames-per-second estimate updated by the capture loop.
    """

    def __init__(
        self,
        source_label: str,
        dims_fn: Callable[[], tuple[int, int]],
        frames_counter: Callable[[], int],
        fps_ema: list[float],
    ) -> None:
        self._source_label = source_label
        self._dims_fn = dims_fn
        self._frames_counter = frames_counter
        self._fps_ema = fps_ema
        self._start = time.monotonic()
        self._snapshot: dict[str, Any] = {"ok": False, "error": "Starting…", "mode": "webcam"}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="webcam-telemetry", daemon=True)
        self._thread.start()

    def snapshot(self) -> dict[str, Any]:
        """Return webcam-oriented stats for ``GET /stats``.

        :returns: Dict with ``ok``, ``mode`` ``webcam``, and ``stream`` metadata.
        """

        with self._lock:
            return json.loads(json.dumps(_json_safe(self._snapshot), allow_nan=False))

    def close(self) -> None:
        """Stop the background refresh thread.

        :returns: None
        """

        self._stop.set()
        self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        """Refresh the cached snapshot a few times per second.

        :returns: None
        """

        while not self._stop.is_set():
            w, h = self._dims_fn()
            with self._lock:
                self._snapshot = {
                    "ok": True,
                    "mode": "webcam",
                    "uptime_s": time.monotonic() - self._start,
                    "updated_at": datetime.now().isoformat(timespec="seconds"),
                    "stream": {
                        "source": self._source_label,
                        "width": w,
                        "height": h,
                        "fps": self._fps_ema[0] if self._fps_ema else 0.0,
                        "frames": self._frames_counter(),
                    },
                }
            time.sleep(0.25)


class TelloVideo:
    """The drone's H.264 video, decoded in the background; keeps only the newest frame.

    djitellopy's own reader stops for good on the first corrupt packet or after 5 s
    without video, so on a busy router the picture froze after a moment. This one skips
    packets it can't decode and, when no video arrives for ``stall_s``, reopens the
    stream and calls ``restart`` (which re-sends ``streamon``).

    :param restart: Called after a stall, before reopening (e.g. send ``streamon``).
    :param opener: Returns a PyAV container; defaults to opening ``url`` (tests pass fakes).
    :param say: Where to report a stall and the recovery (the console shows stdout).
    """

    def __init__(
        self,
        restart: Callable[[], Any],
        url: str = VIDEO_URL,
        stall_s: float = VIDEO_STALL_S,
        open_timeout_s: float = VIDEO_OPEN_TIMEOUT_S,
        opener: Optional[Callable[[], Any]] = None,
        say: Callable[[str], Any] = print,
    ) -> None:
        self._restart = restart
        self._url = url
        self._stall_s = stall_s
        self._open_timeout_s = open_timeout_s
        self._open = opener or self._av_open
        self._say = say
        self._cv = threading.Condition()
        self._frame: Any = None
        self._seq = 0
        self._last_frame_t: Optional[float] = None
        self._recent: deque = deque()     # arrival times over the last FPS_WINDOW_S
        self.restarts = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="tello-video", daemon=True)

    def start(self) -> "TelloVideo":
        self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        self._thread.join(timeout=self._open_timeout_s + self._stall_s + 1.0)

    def stats(self) -> dict[str, Any]:
        """Video health for ``/stats``: frame rate, age of the newest frame, restarts."""
        with self._cv:
            now = time.monotonic()
            age = None if self._last_frame_t is None else now - self._last_frame_t
            # frames actually received recently: bursts after a hiccup don't inflate it
            fps = sum(1 for t in self._recent if now - t <= FPS_WINDOW_S) / FPS_WINDOW_S
            return {"fps": round(fps, 1), "age_s": None if age is None else round(age, 1),
                    "frames": self._seq, "restarts": self.restarts}

    def wait_next(self, last: int, timeout: float) -> tuple[int, Any]:
        """``(sequence, BGR frame)`` once a frame newer than ``last`` arrives, or on timeout."""
        with self._cv:
            if self._seq == last and not self._stop.is_set():
                self._cv.wait(timeout)
            return self._seq, self._frame

    def _av_open(self) -> Any:
        import av

        return av.open(self._url, timeout=(self._open_timeout_s, self._stall_s))

    def _loop(self) -> None:
        import av

        receiving = None      # None until the first open, then True/False
        while not self._stop.is_set():
            reason = "no video"
            container = None
            try:
                container = self._open()
                for packet in container.demux(container.streams.video[0]):
                    if self._stop.is_set():
                        break
                    try:
                        frames = packet.decode()
                    except av.FFmpegError:
                        continue      # a lost packet; the next keyframe repairs the picture
                    for frame in frames:
                        image = frame.to_ndarray(format="bgr24")
                        now = time.monotonic()
                        with self._cv:
                            self._recent.append(now)
                            while self._recent and now - self._recent[0] > FPS_WINDOW_S:
                                self._recent.popleft()
                            self._frame, self._seq, self._last_frame_t = image, self._seq + 1, now
                            self._cv.notify_all()
                        if receiving is not True:
                            if receiving is False:
                                self._say("Drone video is back.")
                            receiving = True
            except (av.FFmpegError, OSError, IndexError) as exc:
                reason = str(exc) or type(exc).__name__
            finally:
                if container is not None:
                    _safe_call(container.close)
            if self._stop.is_set():
                break
            if receiving is not False:
                self._say(f"Drone video stopped ({reason}); restarting it ...")
            receiving = False
            self.restarts += 1
            _safe_call(self._restart)
            self._stop.wait(0.5)


def _configure_djitellopy_logging(verbose: bool = False) -> None:
    """Set djitellopy log levels so routine command traffic does not flood stderr.

    :param verbose: If True, keep INFO on djitellopy loggers; if False, use WARNING.
    :returns: None
    """

    level = logging.INFO if verbose else logging.WARNING
    for name in ("djitellopy", "djitellopy.tello"):
        logging.getLogger(name).setLevel(level)


def _run_tello(
    bind: str,
    port: int,
    stop: threading.Event,
    hub: LiveHub,
    verbose: bool = False,
    wifi_refresh_s: float = DEFAULT_WIFI_REFRESH_S,
    host: str = "192.168.10.1",
    quality: Optional[dict[str, str]] = None,
) -> None:
    """Connect to a Tello, start video, publish frames to ``hub``, and block until ``stop``.

    :param quality: SDK video settings to send before ``streamon``, e.g.
        ``{"setbitrate": "2", "setresolution": "low", "setfps": "middle"}``. On the router
        the full-rate stream overflows the drone's Wi-Fi (frames lost, picture smears).

    :param host: Drone address: ``192.168.10.1`` on the drone's own Wi-Fi (AP mode), or
        its router address in station mode (video was seen there on 2026-12-07).
    :param bind: HTTP bind address (informational; HTTP server started by caller).
    :param port: HTTP port (informational).
    :param stop: Set externally to end the capture loop.
    :param hub: JPEG mailbox for MJPEG clients.
    :param verbose: Pass True to print per-command djitellopy INFO logs (``wifi?``, etc.).
    :param wifi_refresh_s: Minimum seconds between ``wifi?`` queries; ``0`` means every poll (original pacing).
    :returns: None
    """

    try:
        from djitellopy import Tello
    except ImportError as exc:
        raise SystemExit(
            "djitellopy is required for drone mode. Install with: pip install djitellopy"
        ) from exc

    _configure_djitellopy_logging(verbose=verbose)

    import cv2

    if host == "192.168.10.1":
        print(f"Connecting to Tello at {host} (join the drone Wi‑Fi first: TELLO-… / RMTT-…)…")
    else:
        print(f"Connecting to Tello at {host} (on the travel router)…")
    from tello_xgo_bridge.readonly import WITH_VIDEO, guard

    # The camera page never flies: only SDK mode, queries and streamon/streamoff can
    # reach the drone; takeoff, rc, motoron and the rest raise before they're sent.
    drone = guard(Tello(host), WITH_VIDEO, "the camera page")
    try:
        drone.connect()
    except Exception as exc:  # no reply / no route: say what to check, not a traceback
        _safe_call(lambda: drone.end(), None)
        raise SystemExit(
            f"The drone didn't answer at {host} ({exc}). Check it's on and on this network: "
            "on the travel router it's listed as Unknown (48:1C:B9:98:FB:35) at "
            "http://192.168.8.1. If it was reset it's on its own Wi-Fi (TELLO-…): join that "
            "and use --net direct."
        ) from None
    commands = threading.Lock()   # one command/reply at a time (telemetry + video restart)

    def restart_video() -> None:
        if stop.is_set():
            return
        with commands:   # one try, short timeout: drone.streamon() retries for ~20 s
            drone.send_command_with_return("streamon", timeout=3)

    for command, value in (quality or {}).items():
        reply = drone.send_command_with_return(f"{command} {value}", timeout=3)
        if str(reply).strip().lower() != "ok":
            print(f"The drone didn't take '{command} {value}' ({reply}); keeping its setting.")
    if quality:
        print("Video: " + ", ".join(VIDEO_SETTING_NAMES.get((c, v), f"{c} {v}")
                                    for c, v in quality.items()))
    drone.streamon()
    video = TelloVideo(restart_video).start()
    poller = TelloTelemetryPoller(drone, wifi_refresh_s=wifi_refresh_s, command_lock=commands,
                                  extra=video.stats)
    server = start_http_server(bind, port, hub, stop, poller)

    print(f"Open http://127.0.0.1:{port}/ in a browser (or http://<your-LAN-IP>:{port}/).")
    print("Ctrl+C to stop.")

    try:
        seen = 0
        while not stop.is_set():
            seq, frame = video.wait_next(seen, timeout=0.5)
            if seq != seen and frame is not None:   # only new frames: no re-encoding repeats
                seen = seq
                hub.publish(frame)
    finally:
        stop.set()
        hub.wake()
        video.close()
        poller.close()
        with commands:
            _safe_call(lambda: drone.streamoff(), None)
        _safe_call(drone.end)        # the drone may be gone (off, out of range): still clean up
        server.shutdown()


def _run_webcam(
    bind: str,
    port: int,
    stop: threading.Event,
    hub: LiveHub,
    source: str,
) -> None:
    """Capture from OpenCV ``VideoCapture`` and serve the same HTTP UI.

    :param bind: HTTP listen address.
    :param port: HTTP port.
    :param stop: Event to end capture.
    :param hub: JPEG mailbox.
    :param source: Camera index or path passed to ``cv2.VideoCapture``.
    :returns: None
    """

    import cv2

    cap = cv2.VideoCapture(int(source) if source.isdigit() else source)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera source {source!r}")

    frames = 0
    dims_cache: list[int] = [0, 0]
    fps_ema: list[float] = [0.0]
    last_t = time.monotonic()
    frame_interval: list[float] = [0.0]

    def dims() -> tuple[int, int]:
        return int(dims_cache[0]), int(dims_cache[1])

    def nframes() -> int:
        return frames

    label = f"webcam:{source}"
    poller = WebcamTelemetryPoller(label, dims, nframes, fps_ema)
    server = start_http_server(bind, port, hub, stop, poller)

    print(f"Webcam streaming. Open http://127.0.0.1:{port}/")
    print("Ctrl+C to stop.")

    try:
        while not stop.is_set():
            ok, frame = cap.read()
            if not ok or frame is None:
                time.sleep(0.02)
                continue
            frames += 1
            h, w = frame.shape[:2]
            dims_cache[0], dims_cache[1] = w, h
            now = time.monotonic()
            dt = now - last_t
            last_t = now
            if dt > 0:
                inst_fps = 1.0 / dt
                fps_ema[0] = fps_ema[0] * 0.85 + inst_fps * 0.15
            hub.publish(frame)
    finally:
        stop.set()
        hub.wake()
        poller.close()
        cap.release()
        server.shutdown()


def main(argv: list[str] | None = None) -> int:
    """Parse CLI flags and run the HTTP camera + telemetry server.

    :param argv: Optional argument list (defaults to ``sys.argv[1:]``).
    :returns: Process exit code (0 on clean shutdown).
    """

    parser = argparse.ArgumentParser(
        description="Tello / RoboMaster TT camera stream with XGO-style stats panel.",
    )
    parser.add_argument("--bind", default=DEFAULT_BIND, help="HTTP bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="HTTP port (default: 8080)")
    parser.add_argument(
        "--camera",
        default=None,
        metavar="SRC",
        help="Use a local OpenCV camera instead of the drone: index (0) or video path. "
        "If omitted, djitellopy + Tello is used.",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Show djitellopy INFO logs (every UDP command such as wifi?).",
    )
    parser.add_argument(
        "--wifi-interval",
        type=float,
        default=DEFAULT_WIFI_REFRESH_S,
        metavar="SEC",
        help="Minimum seconds between wifi? queries (0 = every telemetry poll, original pacing; default: 0).",
    )
    router = "on the router: {}; on the drone's own Wi-Fi: the drone's setting"
    parser.add_argument("--bitrate", choices=list(BITRATES), default=None,
                        help="video Mbps (default " + router.format(ROUTER_QUALITY["bitrate"]) + ")")
    parser.add_argument("--resolution", choices=list(RESOLUTIONS), default=None,
                        help="default " + router.format(ROUTER_QUALITY["resolution"]))
    parser.add_argument("--fps", choices=list(FRAME_RATES), default=None,
                        help="frames per second (default " + router.format(ROUTER_QUALITY["fps"]) + ")")
    from tello_xgo_bridge import network

    network.add_args(parser, dog=False)  # video works on the router and on the drone's Wi-Fi
    args = parser.parse_args(argv)

    hub = LiveHub()
    stop = threading.Event()

    def handle_sigint(*_a: object) -> None:
        stop.set()          # first: printing can fail if whoever started us is gone
        hub.wake()
        _safe_call(lambda: print("\nStopping…", file=sys.stderr, flush=True))

    try:
        import signal

        signal.signal(signal.SIGINT, handle_sigint)
        if sys.platform != "win32":
            signal.signal(signal.SIGTERM, handle_sigint)
    except Exception:
        pass

    try:
        if args.camera is not None:
            _run_webcam(args.bind, args.port, stop, hub, args.camera)
        else:
            _run_tello(
                args.bind,
                args.port,
                stop,
                hub,
                verbose=args.verbose,
                wifi_refresh_s=args.wifi_interval,
                host=network.from_args(args).drone,
                quality=video_quality(args.bitrate, args.resolution, args.fps,
                                      host=network.from_args(args).drone),
            )
    except KeyboardInterrupt:
        stop.set()
        hub.wake()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
