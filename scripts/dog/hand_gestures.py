"""
The dog reacts to your hand: show its camera a gesture and it leans, in place.

Open palm leans side to side with your hand, thumb up/down raises/lowers the nose, a fist
stops and levels it (``ACTIONS``). The real dog never walks or turns: ``InPlaceDog`` drops
any such command and ``--walk`` only works with ``--sim`` or ``--dry-run``. Ctrl+C, the
console's Stop and the page's Stop all stop and level the dog; the Pi does the same after
1 s without commands. See README.md for the details and the numbers.

    python scripts/dog/hand_gestures.py                        # the dog, router layout
    python scripts/dog/hand_gestures.py --sim --walk           # this Mac's camera, 3D dog only
    python scripts/dog/hand_gestures.py --dry-run --source clip.mp4
"""

from __future__ import annotations

import argparse
import contextlib
import math
import signal
import sys
import threading
import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO, Path(__file__).resolve().parent):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from mirror_tilt import RATE_HZ, SMOOTHING, TiltMirror  # noqa: E402
from tello_xgo_bridge import network  # noqa: E402
from tello_xgo_bridge.xgo_link import PITCH_MAX, XgoLink  # noqa: E402

MODEL = REPO / "models" / "gesture_recognizer.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/gesture_recognizer/"
             "gesture_recognizer/float16/latest/gesture_recognizer.task")

MIN_SCORE = 0.6         # gesture confidence below this counts as "no gesture"
HOLD_S = 0.3            # a new gesture must be seen this long before the dog acts on it
# Walking is stricter. On HaGRID photos (gesture_eval.py) a finger on the lips ("mute")
# reads as Pointing_Up with a median score of 0.67 against 0.84 for a real point.
WALK_SCORE = 0.8
WALK_HOLD_S = 0.6
LOST_S = 0.7            # no hand this long: stand level
WALK_GAP_S = 0.4        # walking stops if its gesture isn't seen for this long
LEAN_GAIN = 1.0         # dog degrees of roll per degree of hand angle (20° hand: 20°, the limit)
NOSE_DEG = PITCH_MAX    # thumb up/down pitch: the dog's full ±10°
# MediaPipe's "Open_Palm" fades as a palm tilts (61% of palms at 20°, 3% at 60°, HaGRID),
# but its landmarks don't: four straight fingers count as a palm at any tilt (100% there;
# also "four" and about half of relaxed open hands, which is fine for a lean). A finger is
# straight when its tip is this much farther from the wrist than its middle joint.
STRAIGHT_RATIO = 1.15
PALM_SCORE = 0.75       # the score a palm found that way gets
FINGERS = ((6, 8), (10, 12), (14, 16), (18, 20))   # (middle joint, tip): index .. little
WALK_SPEED = 8.0        # xgolib walk speed (chase.py uses 8; the limit is 25)
CAMERA_SETTLE_S = 0.45  # real dog: read the hand angle again only after the body is this still
BODY_RATE = 60.0        # deg/s the body is assumed to lean at, for that (a guess, like sim3d's)
DETECT_WIDTH = 640      # frames are shrunk to this width before recognition
# Unverified on hardware: which sign of xgolib roll/pitch is "lean right"/"nose up".
ROLL_SIGN = 1.0
PITCH_UP_SIGN = 1.0


@dataclass(frozen=True)
class Action:
    """What the dog does for one gesture."""

    name: str
    lean: bool = False      # roll follows the hand's angle
    pitch: float = 0.0      # nose up (+) / down (-), degrees
    walk: float = 0.0       # xgolib walk speed; non-zero means walking
    hold_s: float = HOLD_S  # how long the gesture must be seen first
    min_score: float = MIN_SCORE


LEVEL = Action("level")
ACTIONS = {
    "Open_Palm": Action("lean", lean=True),
    "Thumb_Up": Action("nose up", pitch=NOSE_DEG),
    "Thumb_Down": Action("nose down", pitch=-NOSE_DEG),
    "Closed_Fist": Action("stop", hold_s=0.0),
}
# What people call MediaPipe's gestures (for messages and the page).
GESTURE_NAMES = {"Open_Palm": "Open palm", "Thumb_Up": "Thumb up", "Thumb_Down": "Thumb down",
                 "Closed_Fist": "Fist", "Pointing_Up": "Pointing up", "Victory": "Victory",
                 "ILoveYou": "I love you", "None": "No gesture"}
WALK_ACTIONS = {
    "Pointing_Up": Action("walk forward", walk=WALK_SPEED, hold_s=WALK_HOLD_S,
                          min_score=WALK_SCORE),
    "Victory": Action("walk back", walk=-WALK_SPEED, hold_s=WALK_HOLD_S, min_score=WALK_SCORE),
}


@dataclass(frozen=True)
class HandReading:
    """One hand in one frame. ``angle``: degrees, 0 = fingers up, + = clockwise on screen."""

    gesture: str
    score: float
    angle: float


@dataclass(frozen=True)
class Command:
    """One message for the dog: a lean (``tilt``) or a walking speed (``walk``)."""

    kind: str
    action: str
    roll: float = 0.0
    pitch: float = 0.0
    walk: float = 0.0


def hand_angle(landmarks, aspect: float = 1.0) -> float:
    """Wrist to middle-finger knuckle, in degrees: 0 = fingers up, + = clockwise on screen.

    :param landmarks: MediaPipe's 21 hand landmarks (``.x``/``.y`` in 0..1, y down).
    :param aspect: Frame width / height (landmarks are normalised separately per axis).
    """

    wrist, knuckle = landmarks[0], landmarks[9]
    dx = (knuckle.x - wrist.x) * aspect
    dy = knuckle.y - wrist.y
    return math.degrees(math.atan2(dx, -dy))


def straight_fingers(landmarks, aspect: float = 1.0) -> int:
    """How many of the four fingers (not the thumb) are straight. Rotation doesn't matter."""

    wrist = landmarks[0]

    def reach(i: int) -> float:
        return math.hypot((landmarks[i].x - wrist.x) * aspect, landmarks[i].y - wrist.y)

    return sum(reach(tip) > reach(joint) * STRAIGHT_RATIO for joint, tip in FINGERS)


class GestureReader:
    """MediaPipe's gesture recogniser for one hand, frame by frame (BGR in)."""

    def __init__(self, model: Path = MODEL, video: bool = True) -> None:
        import mediapipe as mp
        from mediapipe.tasks.python import BaseOptions, vision

        ensure_model(model)
        self._mp = mp
        self._video = video
        mode = vision.RunningMode.VIDEO if video else vision.RunningMode.IMAGE
        self._recognizer = vision.GestureRecognizer.create_from_options(
            vision.GestureRecognizerOptions(base_options=BaseOptions(model_asset_path=str(model)),
                                            running_mode=mode, num_hands=1))
        self._last_ms = -1
        self.landmarks = None   # of the last hand found, for the page

    def read(self, frame, now: float = 0.0) -> Optional[HandReading]:
        import cv2

        h, w = frame.shape[:2]
        if w > DETECT_WIDTH:
            frame = cv2.resize(frame, (DETECT_WIDTH, round(h * DETECT_WIDTH / w)))
            h, w = frame.shape[:2]
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        image = self._mp.Image(image_format=self._mp.ImageFormat.SRGB, data=rgb)
        if self._video:
            ms = max(self._last_ms + 1, int(now * 1000))   # must keep increasing
            self._last_ms = ms
            result = self._recognizer.recognize_for_video(image, ms)
        else:
            result = self._recognizer.recognize(image)
        if not result.hand_landmarks:
            self.landmarks = None
            return None
        marks = result.hand_landmarks[0]
        self.landmarks = marks
        top = result.gestures[0][0] if result.gestures and result.gestures[0] else None
        gesture = top.category_name if top else "None"
        score = float(top.score) if top else 0.0
        angle = hand_angle(marks, w / h)
        if (gesture != "Open_Palm" or score < PALM_SCORE) and abs(angle) <= 90 \
                and straight_fingers(marks, w / h) == 4:
            gesture, score = "Open_Palm", PALM_SCORE      # a tilted palm the model lost
        return HandReading(gesture=gesture, score=score, angle=angle)

    def close(self) -> None:
        self._recognizer.close()


def ensure_model(path: Path = MODEL) -> None:
    """Download the model file if it's missing (needs internet)."""

    if path.exists():
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f"Downloading {path.name} (8 MB) ...", flush=True)
    try:
        tmp = path.with_suffix(".part")
        with urllib.request.urlopen(MODEL_URL, timeout=60) as resp:
            tmp.write_bytes(resp.read())
        tmp.rename(path)
    except OSError as exc:
        raise SystemExit(f"Couldn't download the gesture model ({exc}). The travel router has "
                         f"no internet: join a normal Wi-Fi once and run this again, or put "
                         f"the file at {path} ({MODEL_URL}).")


def accepted(actions: dict, reading: HandReading) -> Optional[Action]:
    """The action a reading asks for, or None if it's unknown or not sure enough."""

    action = actions.get(reading.gesture)
    return action if action is not None and reading.score >= action.min_score else None


def approach(value: float, target: float, step: float) -> float:
    """``value`` moved toward ``target`` by at most ``step``."""

    return target if abs(target - value) <= step else value + math.copysign(step, target - value)


class GestureController:
    """Gestures in, dog commands out: debounce, timeouts, smoothing, camera-lean correction."""

    def __init__(self, walk: bool = False, gain: float = LEAN_GAIN, flip_roll: bool = False,
                 smoothing: float = SMOOTHING, camera_leans: bool = True) -> None:
        self.actions = dict(ACTIONS, **(WALK_ACTIONS if walk else {}))
        self.gain = gain
        self.roll_sign = -ROLL_SIGN if flip_roll else ROLL_SIGN
        self.mirror = TiltMirror(smoothing=smoothing)
        self.camera_leans = camera_leans                  # False for a webcam or a video file
        self.action = LEVEL
        self._candidate: Optional[str] = None
        self._since = 0.0
        self._hand_seen = self._action_seen = -math.inf
        self._hand: Optional[float] = None                # hand angle, corrected for the camera
        self._body = 0.0                                  # modelled body lean, "lean right"
        self._still_since = 0.0
        self._last_t: Optional[float] = None

    def update(self, reading: Optional[HandReading], now: float) -> Command:
        """The command for this moment. Call it about ``RATE_HZ`` times a second."""

        if reading is not None:
            self._hand_seen = now
            gesture = reading.gesture
            action = accepted(self.actions, reading)
            if action is None:                            # unknown or unsure: keep going
                self._candidate = None
            elif action == self.action:
                self._action_seen = now
                self._candidate = None
            else:
                if self._candidate != gesture:
                    self._candidate, self._since = gesture, now
                if now - self._since >= action.hold_s:
                    self._switch(action, now)
        if now - self._hand_seen > LOST_S:
            self._switch(LEVEL, now)
        elif self.action.walk and now - self._action_seen > WALK_GAP_S:
            self._switch(LEVEL, now)
        return self._command(reading, now)

    def pending(self, now: float) -> Optional[tuple]:
        """``(gesture, 0..1)`` while a new gesture is being held long enough, else None."""

        if self._candidate is None:
            return None
        hold = self.actions[self._candidate].hold_s
        return self._candidate, 1.0 if hold <= 0 else min(1.0, (now - self._since) / hold)

    def _switch(self, action: Action, now: float) -> None:
        if action != self.action:
            self.action = action
            if action.walk:
                self.mirror.reset()
        self._action_seen = now
        self._candidate = None

    def _model_body(self, lean: float, now: float) -> None:
        """Follow the body's lean (``lean`` sent, "lean right" degrees) at ``BODY_RATE``."""

        dt = 0.0 if self._last_t is None else max(0.0, now - self._last_t)
        self._last_t = now
        if abs(lean - self._body) > 0.3:
            self._still_since = now
        self._body = approach(self._body, lean, BODY_RATE * dt)

    def _command(self, reading: Optional[HandReading], now: float) -> Command:
        a = self.action
        if a.walk:
            self._model_body(0.0, now)                    # DogOutput levels before walking
            self._hand = None
            return Command("walk", a.name, walk=a.walk)
        if a.lean:
            # Only a palm's angle means anything (a tilted palm often loses its label, so
            # "None" counts too); while another gesture shows, hold the lean.
            if reading is not None and reading.gesture in ("Open_Palm", "None"):
                if not self.camera_leans:
                    self._hand = reading.angle
                elif self._hand is None or now - self._still_since >= CAMERA_SETTLE_S:
                    # The picture is tilted by the dog's own lean: add it back, once the
                    # picture has had time to show where the body is.
                    self._hand = reading.angle + self._body
            lean = self.gain * self._hand if self._hand is not None else 0.0
        else:
            lean, self._hand = 0.0, None
        roll, pitch = self.mirror.step(self.roll_sign * lean, PITCH_UP_SIGN * a.pitch)
        self._model_body(self.roll_sign * roll, now)
        return Command("tilt", a.name, roll=roll, pitch=pitch)


class DogOutput:
    """Sends commands to the dog; stops walking before leaning and levels before walking."""

    def __init__(self, dog) -> None:
        self.dog = dog
        self._kind: Optional[str] = None

    def send(self, cmd: Command) -> dict:
        if self._kind == "walk" and cmd.kind != "walk":
            self.dog.stop()
        elif self._kind == "tilt" and cmd.kind == "walk":
            self.dog.tilt(0.0, 0.0)
        self._kind = cmd.kind
        if cmd.kind == "walk":
            return self.dog.write(walk=cmd.walk, yaw=0.0)
        return self.dog.tilt(cmd.roll, cmd.pitch)

    def close(self, sleep=time.sleep) -> None:
        """Stop and level, retrying so the last command lands."""

        for _ in range(3):
            stopped = self.dog.stop().get("ok")
            levelled = self.dog.tilt(0.0, 0.0).get("ok")
            if stopped and levelled:
                return
            sleep(0.1)


class InPlaceDog:
    """The real dog, leaning only: any walking or turning speed is refused here, before it
    can reach the Pi. Only ``tilt``, ``stop`` (zero speeds) and ``read`` get through."""

    def __init__(self, dog) -> None:
        self.dog = dog

    def tilt(self, roll: float = 0.0, pitch: float = 0.0) -> dict:
        return self.dog.tilt(roll, pitch)

    def stop(self) -> dict:
        return self.dog.stop()

    def write(self, walk: float = 0.0, yaw: float = 0.0) -> dict:
        if walk or yaw:
            return {"ok": False, "error": "Refused: this script only leans the dog in place."}
        return self.dog.stop()


class PrintDog:
    """Stands in for the dog with ``--dry-run``: prints commands when they change."""

    def __init__(self, say=print) -> None:
        self.say = say
        self._last = None

    def _show(self, text: str) -> dict:
        if text != self._last:
            self._last = text
            self.say(f"[dry run] {text}")
        return {"ok": True}

    def tilt(self, roll: float = 0.0, pitch: float = 0.0) -> dict:
        return self._show(f"lean roll {roll:+5.1f}° pitch {pitch:+5.1f}°")

    def write(self, walk: float = 0.0, yaw: float = 0.0) -> dict:
        return self._show(f"walk {walk:+.0f}")

    def stop(self) -> dict:
        return self._show("stop")


class TeeDog:
    """Each command to the dog also goes to a simulated one, to show what it should be doing."""

    def __init__(self, dog, sim) -> None:
        self.dog, self.sim = dog, sim

    def tilt(self, roll: float = 0.0, pitch: float = 0.0) -> dict:
        self.sim.tilt(roll, pitch)
        return self.dog.tilt(roll, pitch)

    def write(self, walk: float = 0.0, yaw: float = 0.0) -> dict:
        self.sim.write(walk, yaw)
        return self.dog.write(walk, yaw)

    def stop(self) -> dict:
        self.sim.stop()
        return self.dog.stop()


# ---- frame sources ------------------------------------------------------------------------
class Mailbox:
    """The newest JPEG of a stream; readers wait for a newer one. Counts its viewers."""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._seq = 0
        self.viewers = 0

    def put(self, jpeg: bytes) -> None:
        with self._cond:
            self._jpeg, self._seq = jpeg, self._seq + 1
            self._cond.notify_all()

    def wait(self, seq: int, timeout: float = 1.0):
        """``(seq, jpeg)`` once newer than ``seq``, or as it is after ``timeout``."""

        with self._cond:
            if self._seq == seq:
                self._cond.wait(timeout)
            return self._seq, self._jpeg

    def wake(self) -> None:
        with self._cond:
            self._cond.notify_all()

    @contextlib.contextmanager
    def watching(self):
        with self._cond:
            self.viewers += 1
        try:
            yield
        finally:
            with self._cond:
                self.viewers -= 1


class MjpegFrames:
    """The newest frame of an MJPEG stream (the dog's ``/stream``), read in a thread."""

    label = "The dog's camera"

    def __init__(self, url: str, timeout_s: float = 5.0) -> None:
        self.url = url
        self.timeout_s = timeout_s
        self.error: Optional[str] = None
        self._box = Mailbox()
        self._taken = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._loop, name="mjpeg", daemon=True)

    def start(self) -> "MjpegFrames":
        self._thread.start()
        return self

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=self.timeout_s) as resp:
                    self.error = None
                    for jpeg in iter_mjpeg(resp):
                        self._box.put(jpeg)
                        if self._stop.is_set():
                            return
            except OSError as exc:
                self.error = str(exc)
            self._stop.wait(1.0)            # stream ended or failed: retry

    def next(self, timeout: float = 0.2):
        """A frame newer than the last one returned, or None."""

        import cv2
        import numpy as np

        seq, jpeg = self._box.wait(self._taken, timeout)
        if seq == self._taken or jpeg is None:
            return None
        self._taken = seq
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)

    def close(self) -> None:
        self._stop.set()
        self._box.wake()


def iter_mjpeg(stream):
    """JPEGs from a ``multipart/x-mixed-replace`` body with Content-Length parts."""

    length = None
    while True:
        line = stream.readline()
        if not line:
            return
        line = line.strip()
        if line.lower().startswith(b"content-length:"):
            length = int(line.split(b":", 1)[1])
        elif not line and length is not None:
            jpeg = stream.read(length)
            if len(jpeg) < length:
                return
            yield jpeg
            length = None


class CaptureFrames:
    """Frames from a webcam index or a video file (OpenCV), for trying it without the dog."""

    def __init__(self, source) -> None:
        import cv2

        self._cap = cv2.VideoCapture(source)
        if not self._cap.isOpened():
            if isinstance(source, int):
                raise SystemExit(
                    "Couldn't open this Mac's camera. If macOS just asked about camera access, "
                    "allow it and start again. Otherwise turn on the app this runs in (Terminal "
                    "for the robot console) under System Settings > Privacy & Security > Camera.")
            raise SystemExit(f"Couldn't open {source!r}.")
        self.error = None
        self.label = "This Mac's camera" if isinstance(source, int) else "A video"
        # A file plays at its own frame rate, so hold times work as they would live.
        fps = self._cap.get(cv2.CAP_PROP_FPS) if not isinstance(source, int) else 0
        self._period = 1.0 / fps if fps and fps > 0 else 0.0
        self._due = None

    def next(self, timeout: float = 0.2):
        ok, frame = self._cap.read()
        if not ok:
            raise EOFError
        if self._period:
            now = time.monotonic()
            self._due = now if self._due is None else self._due + self._period
            time.sleep(max(0.0, self._due - now))
        return frame

    def close(self) -> None:
        self._cap.release()


# ---- main loop ----------------------------------------------------------------------------
def run(frames, reader, controller: GestureController, out: DogOutput, stop_after=None,
        clock=time.monotonic, say=print, show=None, stop: Optional[threading.Event] = None) -> None:
    """Read frames and drive the dog until Ctrl+C, the end of a video, ``stop`` (the page's
    Stop button) or ``stop_after``. Stops and levels the dog however it ends."""

    start = clock()
    sent_at, action, last_error, last_problem = -math.inf, None, None, ""
    try:
        while (stop_after is None or clock() - start < stop_after) and \
                not (stop is not None and stop.is_set()):
            try:
                frame = frames.next(timeout=0.2)
            except EOFError:
                say("End of the video.")
                break
            now = clock()
            reading = reader.read(frame, now) if frame is not None else None
            if frame is None and frames.error and frames.error != last_error:
                say(f"No picture from the dog's camera ({frames.error}); the dog stands level.")
            last_error = frames.error
            cmd = controller.update(reading, now)
            if cmd.action != action:
                action = cmd.action
                seen = f" ({reading.gesture}, {reading.score:.2f})" if reading else ""
                say(f"{action}{seen}")
            if now - sent_at >= 1.0 / RATE_HZ:
                sent_at = now
                reply = out.send(cmd)
                problem = "" if reply.get("ok") else str(reply.get("error", "no reply"))
                if problem and problem != last_problem:          # once, not 10 times a second
                    say(f"The dog didn't take it: {problem}")
                elif last_problem and not problem:
                    say("The dog is taking commands again.")
                last_problem = problem
            if show is not None and frame is not None:
                show(frame, reading, cmd)
    finally:
        out.close()
        say("Dog stopped and levelled.")


def _stop_like_ctrl_c(*_args) -> None:
    raise KeyboardInterrupt


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="The dog leans in place to hand gestures it sees.")
    p.add_argument("--walk", action="store_true", help="also walk (--sim or --dry-run only): "
                   "pointing up = forward, victory = back")
    p.add_argument("--flip-roll", action="store_true", help="dog leans the other way")
    p.add_argument("--source", default="dog",
                   help="dog (default), webcam, a webcam number, or a video file")
    p.add_argument("--dry-run", action="store_true", help="print commands, don't send them")
    p.add_argument("--sim", action="store_true", help="drive the 3D dog only (this Mac's "
                   "camera unless --source says otherwise)")
    p.add_argument("--no-ui", action="store_true", help="no page")
    p.add_argument("--port", type=int, default=8790, help="the page's port (default 8790)")
    p.add_argument("--no-browser", action="store_true", help="don't open the page")
    network.add_args(p)
    args = p.parse_args(argv)
    net = network.from_args(args)
    if threading.current_thread() is threading.main_thread():
        # However it was started (a background job ignores Ctrl+C), Ctrl+C and the
        # console's second stop step (terminate) both stop and level the dog.
        signal.signal(signal.SIGINT, signal.default_int_handler)
        signal.signal(signal.SIGTERM, _stop_like_ctrl_c)
    if args.walk and not (args.sim or args.dry_run):
        print("--walk only works with --sim or --dry-run: the real dog only leans in place.")
        return 2
    if args.sim and args.source == "dog":
        args.source = "webcam"           # a simulated dog has no camera of its own

    from sim3d import SimLink

    view = SimLink()                     # the 3D dog: what the dog does (or should be doing)
    if args.sim:
        mode, dog = "sim", view
    elif args.dry_run:
        mode, dog = "dry-run", TeeDog(PrintDog(), view)
    else:
        link = XgoLink(net.pi_url, timeout_s=1.0)
        stats = link.read()
        if not stats.get("ok"):
            print(f"The dog's server isn't answering at {net.pi_url}. Start the dog first "
                  f"({stats.get('error', 'no reply')}).")
            return 1
        mode, dog = "dog", InPlaceDog(TeeDog(link, view))   # 3D dog shows only what got through
    if args.source == "dog":
        frames = MjpegFrames(f"{net.pi_url.rstrip('/')}/stream").start()
    else:
        src = "0" if args.source == "webcam" else args.source
        frames = CaptureFrames(int(src) if src.isdigit() else src)
    reader = GestureReader()
    # Only the real dog's camera leans with its body.
    controller = GestureController(walk=args.walk, flip_roll=args.flip_roll,
                                   camera_leans=mode == "dog" and isinstance(frames, MjpegFrames))
    say, ui = print, None
    if not args.no_ui:
        from gesture_ui import GestureUI

        ui = GestureUI(reader, controller, view, mode, flip_roll=args.flip_roll, port=args.port,
                       real=link if mode == "dog" else None, camera=frames.label)
        url = ui.start()

        def say(text: str) -> None:
            print(text, flush=True)
            ui.say(text)

        print(f"Page: {url}", flush=True)
        if not args.no_browser:
            import webbrowser

            webbrowser.open(url)
    moves = "palm = lean, thumb up/down = nose up/down, fist = stop"
    if args.walk:
        moves += ", pointing up = walk forward, victory = walk back"
    say(f"Show the camera your hand: {moves}. Ctrl+C to stop.")
    try:
        run(frames, reader, controller, DogOutput(dog), say=say, show=ui,
            stop=ui.stop_requested if ui else None)
    except KeyboardInterrupt:
        pass
    finally:
        frames.close()
        reader.close()
        if ui is not None:
            ui.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
