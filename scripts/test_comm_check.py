"""Offline tests for comm_check.py: a fake Pi web server and a fake drone. No hardware."""

from __future__ import annotations

import json
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]

import comm_check  # noqa: E402
from pi_xgo_bridge.remote_command import parse_remote_command  # noqa: E402


class FakePi:
    """GET /stats and POST /command like the dog's main.py stream, using the real parser.
    Records every command that would have reached the motors."""

    def __init__(self, stats_ok=True, has_command=True):
        self.motor_commands: list = []
        self.posts: list = []
        pi = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _json(self, status, payload):
                body = json.dumps(payload).encode()
                self.send_response(status)
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if stats_ok:
                    self._json(200, {"ok": True, "battery_percent": 80,
                                     "imu": {"rotation": {"yaw": 12.5}}})
                else:
                    self._json(200, {"ok": False, "error": "Telemetry disabled"})

            def do_POST(self):
                if not has_command:
                    self._json(501, {"error": "Unsupported method"})
                    return
                raw = self.rfile.read(int(self.headers["Content-Length"]))
                pi.posts.append(json.loads(raw))
                try:
                    parsed = parse_remote_command(json.loads(raw))
                except ValueError as exc:
                    self._json(400, {"ok": False, "error": str(exc)})
                    return
                pi.motor_commands.append(parsed)
                self._json(200, {"ok": True})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.url = f"http://127.0.0.1:{self.server.server_address[1]}"
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture
def pi():
    fake = FakePi()
    yield fake
    fake.close()


class FakeTello:
    """Records every SDK command; answers like a drone sitting on the floor."""

    def __init__(self, host, fail_connect=False):
        self.host = host
        self.sent: list[str] = []
        self.fail_connect = fail_connect
        self.ended = False

    def send_command_with_return(self, command, timeout=7):
        if self.fail_connect:
            raise Exception("Aborting command 'command'. Did not receive a response after 7 seconds")
        self.sent.append(command)
        return "87" if command.endswith("?") else "ok"

    def send_control_command(self, command, timeout=7):       # as in djitellopy
        return self.send_command_with_return(command, timeout) == "ok"

    def send_read_command(self, command):
        return self.send_command_with_return(command)

    def send_expansion_command(self, cmd):
        self.send_control_command(f"EXT {cmd}")

    def connect(self):
        self.send_control_command("command")

    def takeoff(self):
        self.send_control_command("takeoff")

    def get_battery(self):
        return 87

    def get_highest_temperature(self):
        return 60

    def get_height(self):
        return 0

    def get_distance_tof(self):
        return 10

    def end(self):
        self.ended = True


def run(argv, drones=None, **kw):
    lines: list[str] = []
    made = drones if drones is not None else []

    def factory(host):
        d = FakeTello(host, **kw)
        made.append(d)
        return d

    code = comm_check.main(argv + ["--interval", "0"], tello_factory=factory, say=lines.append)
    return code, "\n".join(lines), made


def test_both_robots_pass_and_nothing_moves(pi):
    code, out, drones = run(["--pi", pi.url, "--drone", "127.0.0.1", "--rounds", "3", "--led"])
    assert code == 0, out
    assert "RESULT: PASS" in out and "3/3 OK" in out
    # the dog: one probe without walk/yaw, refused before the motors
    assert pi.motor_commands == []
    assert all("walk" not in b and "yaw" not in b for b in pi.posts)
    # the drone: only SDK mode, read queries and the LED
    (drone,) = drones
    assert drone.host == "127.0.0.1"
    assert all(comm_check.SAFE_DRONE_COMMAND.match(c) for c in drone.sent), drone.sent
    assert "command" in drone.sent and drone.sent[-1] == "EXT led 0 0 0"
    assert drone.ended


def test_json_report_is_one_object_with_robot_facts(pi):
    lines: list[str] = []
    code = comm_check.main(["--pi", pi.url, "--drone", "127.0.0.1", "--rounds", "1",
                            "--interval", "0", "--json"], tello_factory=FakeTello,
                           say=lines.append)
    assert code == 0 and len(lines) == 1, lines
    data = json.loads(lines[0])
    assert data["ok"] and data["layout"] == "router"
    dog, drone = data["robots"]["dog"], data["robots"]["drone"]
    assert dog["reachable"] and dog["battery"] == 80 and dog["command_path"] is True
    assert drone["reachable"] and drone["battery"] == 87 and drone["temp"] == 60
    assert {c["robot"] for c in data["checks"]} == {"laptop", "dog", "drone", "both"}


def test_json_report_when_nothing_answers():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    lines: list[str] = []
    code = comm_check.main(["--pi", f"http://127.0.0.1:{port}", "--no-drone", "--json"],
                           say=lines.append)
    data = json.loads(lines[0])
    assert code == 1 and not data["ok"]
    assert data["robots"]["dog"]["reachable"] is False and data["robots"]["drone"] == {}


def test_guard_refuses_every_motion_command():
    drone = comm_check.guard(FakeTello("x"))
    for cmd in ("takeoff", "land", "go 20 0 0 30", "rc 0 0 0 0", "motoron", "emergency",
                "up 20", "cw 90", "streamon", "ap GL 1234", "EXT mled l r 2.5 hi"):
        with pytest.raises(comm_check.MotionRefused):
            drone.send_command_with_return(cmd)
    with pytest.raises(comm_check.MotionRefused):
        drone.takeoff()                      # also through djitellopy's own helpers
    assert drone.sent == []
    drone.connect()
    drone.send_read_command("battery?")
    drone.send_expansion_command("led 0 255 0")
    assert drone.sent == ["command", "battery?", "EXT led 0 255 0"]


def test_dog_only(pi):
    code, out, drones = run(["--pi", pi.url, "--no-drone", "--rounds", "2"])
    assert code == 0, out
    assert drones == [] and "Drone (" not in out
    assert "refused the no-walk/yaw probe" in out


def test_web_server_not_running_points_at_main_py_stream():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                   # nothing listens there now
    code, out, _ = run(["--pi", f"http://127.0.0.1:{port}", "--no-drone"])
    assert code == 1
    assert "main.py stream" in out


def test_old_pi_server_without_post_command():
    fake = FakePi(has_command=False)
    try:
        code, out, _ = run(["--pi", fake.url, "--no-drone", "--rounds", "0"])
    finally:
        fake.close()
    assert code == 1 and "too old to take commands" in out


def test_stats_without_telemetry_fails():
    fake = FakePi(stats_ok=False)
    try:
        code, out, _ = run(["--pi", fake.url, "--no-drone"])
    finally:
        fake.close()
    assert code == 1 and "Telemetry disabled" in out


def test_silent_drone_fails_with_a_hint(pi, monkeypatch):
    # "Ping works, UDP doesn't": stand in a ping that answers, since some machines
    # (a sandboxed terminal, macOS 27) get no reply even from 127.0.0.1.
    monkeypatch.setattr(comm_check, "ping", lambda host: 1.0)
    code, out, drones = run(["--no-dog", "--drone", "127.0.0.1"], fail_connect=True)
    assert code == 1
    assert 'SDK mode ("command")' in out and "Local Network" in out   # ping works, UDP doesn't
    assert drones[0].ended


def test_refuses_checking_nothing():
    with pytest.raises(SystemExit):
        comm_check.main(["--no-dog", "--no-drone"])


def test_lan_checks():
    assert comm_check.same_subnet("192.168.8.170", "192.168.8.189")
    assert not comm_check.same_subnet("10.202.3.172", "192.168.8.189")
    assert comm_check.is_lan_ip("192.168.8.228")
    assert not comm_check.is_lan_ip("127.0.0.1") and not comm_check.is_lan_ip("dog.local")
