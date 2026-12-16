"""Hand gestures to dog commands (no dog; MediaPipe only for the photo test)."""

from __future__ import annotations

import io
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import hand_gestures as hg  # noqa: E402
from hand_gestures import (Command, DogOutput, GestureController, MjpegFrames,  # noqa: E402
                           hand_angle, iter_mjpeg, run)
from sim3d import hand  # noqa: E402

TESTDATA = Path(__file__).resolve().parent / "testdata"


def palm(angle=0.0, gesture="Open_Palm", score=0.9):
    return hand(gesture, angle, score)


def feed(ctrl, reading, start, seconds, rate=10):
    cmd = None
    for i in range(int(seconds * rate)):
        cmd = ctrl.update(reading, start + i / rate)
    return cmd


def test_hand_angle_is_clockwise_on_screen() -> None:
    p = lambda x, y: SimpleNamespace(x=x, y=y)  # noqa: E731
    marks = [p(0.5, 0.8)] + [p(0.5, 0.5)] * 20
    assert hand_angle(marks) == pytest.approx(0.0)
    marks[9] = p(0.8, 0.5)                                  # fingers to the right
    assert hand_angle(marks) == pytest.approx(45.0)
    assert hand_angle(marks, aspect=16 / 9) > 45.0          # wide frame: x counts more
    marks[9] = p(0.2, 0.5)
    assert hand_angle(marks) == pytest.approx(-45.0)


def test_a_gesture_must_be_held_before_the_dog_acts() -> None:
    ctrl = GestureController()
    assert ctrl.update(palm(gesture="Thumb_Up"), 0.0).action == "level"
    assert ctrl.update(palm(gesture="Thumb_Up"), 0.2).action == "level"
    cmd = ctrl.update(palm(gesture="Thumb_Up"), 0.35)
    assert cmd.action == "nose up" and cmd.kind == "tilt" and cmd.pitch > 0
    assert ctrl.update(palm(gesture="Thumb_Up", score=0.3), 0.4).action == "nose up"


def test_fist_stops_at_once_and_no_hand_levels() -> None:
    ctrl = GestureController()
    feed(ctrl, palm(gesture="Thumb_Down"), 0, 1)
    assert ctrl.action.name == "nose down"
    assert ctrl.update(palm(gesture="Closed_Fist"), 1.0).action == "stop"
    feed(ctrl, palm(gesture="Thumb_Down"), 2, 1)
    assert ctrl.update(None, 3.7).action == "level"          # hand gone for > 0.7 s


def test_unknown_or_unsure_gestures_keep_the_current_action() -> None:
    ctrl = GestureController()
    feed(ctrl, palm(20), 0, 1)
    assert ctrl.update(palm(30, gesture="None"), 1.0).action == "lean"     # tilted palm
    assert ctrl.update(palm(30, gesture="ILoveYou"), 1.1).action == "lean"
    assert ctrl.update(palm(30, gesture="Pointing_Up"), 1.2).action == "lean"   # no --walk
    feed(ctrl, palm(30, gesture="Pointing_Up"), 1.3, 2)
    assert ctrl.action.name == "lean"


def test_lean_ignores_the_angle_of_other_gestures() -> None:
    ctrl = GestureController(gain=0.5, smoothing=1.0, camera_leans=False)
    feed(ctrl, palm(20), 0, 1)
    # An unsure thumb up (below the score to switch) keeps the lean but not its angle:
    # a sideways fist reads about -64°.
    cmd = feed(ctrl, palm(-64, gesture="Thumb_Up", score=0.5), 1, 1)
    assert (cmd.action, cmd.roll * hg.ROLL_SIGN) == ("lean", 10.0)
    cmd = feed(ctrl, palm(-30, gesture="None"), 2, 1)              # a tilted palm, unlabelled
    assert cmd.roll * hg.ROLL_SIGN == -15.0


def test_lean_follows_the_hand_with_gain_and_limits() -> None:
    # A webcam or video file doesn't lean with the dog: no camera correction.
    ctrl = GestureController(gain=0.5, smoothing=1.0, camera_leans=False)
    cmd = feed(ctrl, palm(30), 0, 1)
    assert (cmd.roll, cmd.pitch) == (15.0 * hg.ROLL_SIGN, 0.0)
    cmd = feed(ctrl, palm(80), 1, 1)
    assert abs(cmd.roll) == 20.0                             # the dog's roll limit
    flipped = feed(GestureController(gain=0.5, smoothing=1.0, flip_roll=True, camera_leans=False),
                   palm(30), 0, 1)
    assert flipped.roll == -15.0 * hg.ROLL_SIGN


def lean_with_camera(ctrl, hand, sign_right=True, seconds=6.0, rate=10):
    """The camera rolls with the dog, so it sees the hand minus the dog's lean."""

    history, cmd = [], None
    for i in range(int(seconds * rate)):
        now = i / rate
        shown = 0.0
        for t, roll in history:
            if t <= now - 0.3:
                shown = roll if sign_right else -roll      # physical "lean right"
        cmd = ctrl.update(palm(hand - shown * hg.ROLL_SIGN), now)
        history.append((now, cmd.roll))
    return cmd


def test_the_dogs_own_lean_is_added_back() -> None:
    cmd = lean_with_camera(GestureController(gain=0.5), hand=30)
    assert cmd.roll * hg.ROLL_SIGN == pytest.approx(15.0, abs=1.0)  # not 10 (= 30 / 3)
    # Wrong roll sign: the lean runs away to the limit, the cue to use --flip-roll.
    runaway = lean_with_camera(GestureController(gain=0.5), hand=10, sign_right=False)
    assert abs(runaway.roll) == 20.0


def test_walking_needs_the_flag_and_a_steady_gesture() -> None:
    assert feed(GestureController(), palm(gesture="Victory"), 0, 1).kind == "tilt"
    ctrl = GestureController(walk=True)
    cmd = feed(ctrl, palm(gesture="Pointing_Up"), 0, 1)
    assert (cmd.kind, cmd.walk) == ("walk", hg.WALK_SPEED)
    assert ctrl.update(palm(gesture="None"), 1.1).kind == "walk"     # brief gap
    assert ctrl.update(palm(gesture="None"), 1.6).action == "level"  # 0.6 s without it
    feed(ctrl, palm(gesture="Victory"), 2, 1)
    assert ctrl.update(palm(gesture="Closed_Fist"), 3.0).kind == "tilt"


def test_walking_ignores_unsure_or_brief_gestures() -> None:
    ctrl = GestureController(walk=True)
    # A finger on the lips reads as Pointing_Up around 0.67 (gesture_eval.py).
    assert feed(ctrl, palm(gesture="Pointing_Up", score=0.7), 0, 2).kind == "tilt"
    assert feed(ctrl, palm(gesture="Pointing_Up"), 2, 0.5).kind == "tilt"   # < 0.6 s
    assert ctrl.update(palm(gesture="Pointing_Up"), 2.65).kind == "walk"


class FakeDog:
    def __init__(self):
        self.sent = []

    def tilt(self, roll=0.0, pitch=0.0):
        self.sent.append(("tilt", roll, pitch))
        return {"ok": True}

    def write(self, walk=0.0, yaw=0.0):
        self.sent.append(("walk", walk, yaw))
        return {"ok": True}

    def stop(self):
        self.sent.append(("stop",))
        return {"ok": True}


def test_output_stops_before_leaning_and_levels_before_walking() -> None:
    dog = FakeDog()
    out = DogOutput(dog)
    out.send(Command("tilt", "lean", roll=5))
    out.send(Command("walk", "walk forward", walk=8))
    out.send(Command("tilt", "stop"))
    out.close()
    assert dog.sent == [("tilt", 5, 0.0), ("tilt", 0.0, 0.0), ("walk", 8, 0.0), ("stop",),
                        ("tilt", 0.0, 0.0), ("stop",), ("tilt", 0.0, 0.0)]


def test_run_sends_at_the_command_rate_and_levels_on_exit() -> None:
    t = [0.0]

    class Frames:
        error = None

        def next(self, timeout=0.2):
            t[0] += 0.05                                    # a 20 fps camera
            return "frame"

    class Reader:
        def read(self, frame, now):
            return palm(gesture="Thumb_Up")

    dog, said = FakeDog(), []
    run(Frames(), Reader(), GestureController(), DogOutput(dog), stop_after=2.0,
        clock=lambda: t[0], say=said.append)
    tilts = [s for s in dog.sent if s[0] == "tilt"]
    assert 18 <= len(tilts) <= 24                            # ~10 a second, not 20
    assert any(s[2] > 0 for s in tilts)                       # nose up happened
    assert dog.sent[-2:] == [("stop",), ("tilt", 0.0, 0.0)]
    assert "nose up (Thumb_Up, 0.90)" in said and said[-1] == "Dog stopped and levelled."


def test_stop_ends_run_even_without_camera_frames() -> None:
    """The page's Stop must work when the dog's camera has gone quiet."""

    class NoFrames:
        error = "timed out"

        def next(self, timeout=0.2):
            return None

    stop, dog = threading.Event(), FakeDog()
    stop.set()
    run(NoFrames(), None, GestureController(), DogOutput(dog), say=lambda _: None, stop=stop)
    assert dog.sent[-2:] == [("stop",), ("tilt", 0.0, 0.0)]


def mjpeg(parts):
    body = b""
    for jpeg in parts:
        body += (b"--frame\r\nContent-Type: image/jpeg\r\n"
                 + f"Content-Length: {len(jpeg)}\r\n\r\n".encode() + jpeg + b"\r\n")
    return body


def test_mjpeg_parts_are_split_by_length() -> None:
    parts = [b"\xff\xd8one\r\n\r\nstill one\xff\xd9", b"\xff\xd8two\xff\xd9"]
    assert list(iter_mjpeg(io.BytesIO(mjpeg(parts)))) == parts
    assert list(iter_mjpeg(io.BytesIO(mjpeg(parts)[:-8]))) == parts[:1]   # cut short


def test_mjpeg_frames_from_a_server() -> None:
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    ok, jpeg = cv2.imencode(".jpg", np.full((48, 64, 3), 200, np.uint8))
    body = mjpeg([jpeg.tobytes()])

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, args=(0.05,), daemon=True).start()
    frames = MjpegFrames(f"http://127.0.0.1:{server.server_port}/stream").start()
    try:
        frame = frames.next(timeout=3.0)
        assert frame is not None and frame.shape == (48, 64, 3)
        assert frames.next(timeout=0.1) is None              # nothing newer yet
    finally:
        frames.close()
        server.shutdown()


@pytest.mark.parametrize("photo,gesture", [("fist.jpg", "Closed_Fist"),
                                           ("thumb_up.jpg", "Thumb_Up"),
                                           ("victory.jpg", "Victory")])
def test_recogniser_reads_photos(photo, gesture) -> None:
    pytest.importorskip("mediapipe")
    cv2 = pytest.importorskip("cv2")
    if not hg.MODEL.exists():
        pytest.skip("models/gesture_recognizer.task not downloaded")
    reader = hg.GestureReader(video=False)
    try:
        reading = reader.read(cv2.imread(str(TESTDATA / photo)))
    finally:
        reader.close()
    assert reading is not None and reading.gesture == gesture and reading.score > hg.MIN_SCORE


def test_in_place_dog_refuses_any_walking_or_turning() -> None:
    dog = FakeDog()
    safe = hg.InPlaceDog(dog)
    assert not safe.write(walk=8)["ok"] and not safe.write(yaw=20)["ok"]
    assert safe.write(0, 0)["ok"] and safe.tilt(5, -3)["ok"]
    assert dog.sent == [("stop",), ("tilt", 5, -3)]


def test_walk_is_refused_for_the_real_dog(capsys) -> None:
    assert hg.main(["--walk", "--pi", "http://127.0.0.1:9", "--no-ui"]) == 2
    assert "only leans in place" in capsys.readouterr().out


@pytest.fixture
def fake_pi():
    """A fake Pi: its camera stream shows a thumb up, /stats reads a simulated dog, and
    POST /command goes through the Pi's own parser into it. Yields (url, bodies, link)."""

    import json
    import time

    pytest.importorskip("mediapipe")
    cv2 = pytest.importorskip("cv2")
    if not hg.MODEL.exists():
        pytest.skip("models/gesture_recognizer.task not downloaded")
    from sim3d import SimLink

    jpeg = cv2.imencode(".jpg", cv2.imread(str(TESTDATA / "thumb_up.jpg")))[1].tobytes()
    link, bodies, done = SimLink(), [], threading.Event()

    class Pi(BaseHTTPRequestHandler):
        def _json(self, payload):
            body = json.dumps(payload).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/stats":
                return self._json(link.read())
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while not done.is_set():
                    self.wfile.write(mjpeg([jpeg]))
                    time.sleep(0.05)
            except OSError:
                pass

        def do_POST(self):
            body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            bodies.append(body)
            self._json(link._command(body))

        def log_message(self, *args):
            pass

    pi = ThreadingHTTPServer(("127.0.0.1", 0), Pi)
    pi.daemon_threads = True
    threading.Thread(target=pi.serve_forever, args=(0.05,), daemon=True).start()
    try:
        yield f"http://127.0.0.1:{pi.server_port}", bodies, link
    finally:
        done.set()
        pi.shutdown()


def free_port() -> int:
    import socket

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def assert_only_leaned_and_ended_level(bodies, link) -> None:
    assert bodies and all("tilt" in b or (b["walk"] == 0 and b["yaw"] == 0) for b in bodies)
    assert any("tilt" in b and b["tilt"]["pitch"] > 0 for b in bodies)      # nose up happened
    assert bodies[-1] == {"tilt": {"roll": 0.0, "pitch": 0.0}}
    assert link.board.walk == 0 and (link.board.x, link.board.y) == (0.0, 0.0)


def test_real_dog_end_to_end_only_leans_and_stops_from_the_page(fake_pi) -> None:
    """The whole real-dog path: the dog's camera shows a thumb up, the page shows it and
    what the dog reports, and the page's Stop button ends it."""

    import json
    import time
    import urllib.request

    url, bodies, link = fake_pi
    page = f"http://127.0.0.1:{free_port()}"
    result = {}
    argv = ["--pi", url, "--port", page.rsplit(":", 1)[1], "--no-browser"]
    runner = threading.Thread(target=lambda: result.update(code=hg.main(argv)), daemon=True)
    runner.start()
    state = None
    for _ in range(100):                                     # up to 10 s for nose up
        time.sleep(0.1)
        try:
            state = json.load(urllib.request.urlopen(f"{page}/state", timeout=1))
        except OSError:
            continue
        if state["action"] == "nose up" and state["real"]:
            break
    assert state and state["mode"] == "dog" and state["action"] == "nose up"
    assert state["camera"] == "The dog's camera"
    assert state["real"]["ok"] and state["real"]["battery"] == 100
    assert not any(row["walk"] for row in state["gestures"])  # no walking on the page
    stop = urllib.request.Request(f"{page}/stop", data=b"", method="POST",
                                  headers={"Origin": page})
    assert json.load(urllib.request.urlopen(stop, timeout=2))["ok"]
    runner.join(10)
    assert result.get("code") == 0
    assert_only_leaned_and_ended_level(bodies, link)


@pytest.mark.parametrize("sig", ["SIGINT", "SIGTERM"])
def test_ctrl_c_or_terminate_levels_the_dog_even_from_a_background_job(fake_pi, sig) -> None:
    """Started with Ctrl+C ignored (as a background job is), Ctrl+C and the console's
    terminate step still stop the script the clean way: the dog ends level."""

    import os
    import signal
    import subprocess
    import time

    url, bodies, link = fake_pi
    script = Path(__file__).resolve().parent / "hand_gestures.py"
    proc = subprocess.Popen(
        [sys.executable, str(script), "--pi", url, "--port", str(free_port()), "--no-browser"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN))
    try:
        deadline = time.time() + 20
        while time.time() < deadline and not any(
                "tilt" in b and b["tilt"]["pitch"] > 0 for b in bodies):
            time.sleep(0.1)
        os.kill(proc.pid, getattr(signal, sig))
        assert proc.wait(timeout=10) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
    assert_only_leaned_and_ended_level(bodies, link)
