"""
The dog reacts to your hand: show its camera a gesture and it moves.

Purpose:
    Reads the dog's camera (its MJPEG stream), finds one hand with MediaPipe's
    gesture model and turns what it sees into a dog command:

        open palm      lean side to side with your hand's angle (feet planted)
        thumb up       nose up
        thumb down     nose down
        fist           stop and stand level
        no hand        stand level (after 0.7 s)
      only with --walk, and only with --sim or --dry-run (the real dog leans in place):
        pointing up    walk forward slowly
        victory        walk backward slowly

    The table is ``ACTIONS`` / ``WALK_ACTIONS`` below. A gesture has to be seen for
    0.3 s before the dog acts on it (the fist acts at once), so a passing hand shape
    doesn't jerk the dog around. Walking needs 0.6 s and a surer reading (0.8).

Safety:
    - The real dog only leans in place: every command is a body lean (xgolib
      ``attitude``, feet planted) clamped to ±20° roll, ±10° pitch. ``--walk`` is
      refused for it, and ``InPlaceDog`` refuses any walking or turning speed before
      it reaches the Pi, so it never moves forward, back or sideways.
    - ``--walk`` (simulated dog or dry run only) walks while you keep showing the walk
      gesture (a gap of 0.4 s stops it), slowly. A fist stops it at once.
    - The page's Stop button ends the script, which stops and levels the dog.
    - Ctrl+C stops and levels the dog. If this laptop stops sending, the Pi does the
      same after 1 s.
    - ``--dry-run`` prints the commands instead of sending them, so you can try it
      with ``--source webcam`` without the dog.

Leaning and the camera:
    The camera is in the dog's body, so when the dog leans the picture tilts the other
    way and your hand looks less tilted than it is. The script adds the dog's lean back,
    but only reads a new hand angle once the body has been still for ``CAMERA_SETTLE_S``
    (by a model of how fast it leans), so a late camera picture can't make it wobble
    (stable in ``sim3d`` with the picture up to 0.4 s late). If the lean runs away to
    one side and stays there, the dog's roll sign is the other way round: ``--flip-roll``.

Needs: ``mediapipe`` (requirements.txt) and the model file ``models/gesture_recognizer.task``
(downloaded on first use; fetch it before joining the router, which has no internet).

CLI:
    python scripts/dog/hand_gestures.py                       # the dog's camera, router layout
    python scripts/dog/hand_gestures.py --walk                # also walk on gestures
    python scripts/dog/hand_gestures.py --dry-run --source webcam --show   # no dog
    python scripts/dog/hand_gestures.py --dry-run --source clip.mp4
    python scripts/dog/hand_gestures.py --sim --show      # simulated dog in 3D (sim3d.py)
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import threading
import time
import urllib.request
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

if str(Path(__file__).resolve().parents[2]) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # repo root
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from mirror_tilt import TiltMirror  # noqa: E402
from tello_xgo_bridge import network  # noqa: E402
from tello_xgo_bridge.xgo_link import PITCH_MAX, XgoLink  # noqa: E402

REPO = Path(__file__).resolve().parents[2]
MODEL = REPO / "models" / "gesture_recognizer.task"
MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/gesture_recognizer/"
             "gesture_recognizer/float16/latest/gesture_recognizer.task")

RATE_HZ = 10.0          # dog commands per second (the Pi's watchdog needs > 1 per second)
MIN_SCORE = 0.6         # gesture confidence below this counts as "no gesture"
HOLD_S = 0.3            # a new gesture must be seen this long before the dog acts on it
# Walking is stricter. On HaGRID photos (gesture_eval.py) a finger on the lips ("mute")
# reads as Pointing_Up with a median score of 0.67 against 0.84 for a real point.
WALK_SCORE = 0.8
WALK_HOLD_S = 0.6
LOST_S = 0.7            # no hand this long: stand level
WALK_GAP_S = 0.4        # walking stops if its gesture isn't seen for this long
LEAN_GAIN = 1.0         # dog degrees of roll per degree of hand angle (20° hand: 20°, the limit)
NOSE_DEG = 10.0         # thumb up/down pitch: the dog's full ±10°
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
SMOOTHING = 0.5         # 0 = frozen, 1 = no smoothing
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
    x: float = 0.5          # hand centre, 0..1 across the frame
    y: float = 0.5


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
        self.landmarks = None   # of the last hand found, for --show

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
        return HandReading(gesture=gesture, score=score, angle=angle,
                           x=sum(m.x for m in marks) / len(marks),
                           y=sum(m.y for m in marks) / len(marks))

    def close(self) -> None:
        self._recognizer.close()


def ensure_model(path: Path = MODEL, url: str = MODEL_URL) -> Path:
    """Download the model file if it's missing (needs internet)."""

    if path.exists():
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    print(f"Downloading {path.name} (8 MB) ...", flush=True)
    try:
        tmp = path.with_suffix(".part")
        with urllib.request.urlopen(url, timeout=60) as resp:
            tmp.write_bytes(resp.read())
        tmp.rename(path)
    except OSError as exc:
        raise SystemExit(f"Couldn't download the gesture model ({exc}). The travel router has "
                         f"no internet: join a normal Wi-Fi once and run this again, or put "
                         f"the file at {path} ({url}).")
    return path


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
        self._lean = 0.0                                  # last lean target, "lean right" degrees
        self._hand: Optional[float] = None                # hand angle, corrected for the camera
        self._body = 0.0                                  # modelled body lean, "lean right"
        self._still_since = 0.0
        self._last_t: Optional[float] = None

    def update(self, reading: Optional[HandReading], now: float) -> Command:
        """The command for this moment. Call it about ``RATE_HZ`` times a second."""

        if reading is not None:
            self._hand_seen = now
            gesture = reading.gesture
            action = self.actions.get(gesture)
            if action is None or reading.score < action.min_score:
                # No, unknown or unsure gesture: keep doing the same.
                gesture, action = "None", None
            if action is None:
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
        step = BODY_RATE * dt
        self._body = lean if abs(lean - self._body) <= step else \
            self._body + math.copysign(step, lean - self._body)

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
            self._lean = self.gain * self._hand if self._hand is not None else 0.0
        else:
            self._lean, self._hand = 0.0, None
        roll, pitch = self.mirror.step(self.roll_sign * self._lean, PITCH_UP_SIGN * a.pitch)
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
        self.refused = 0

    @property
    def base_url(self) -> str:
        return getattr(self.dog, "base_url", "")

    def read(self) -> dict:
        return self.dog.read()

    def tilt(self, roll: float = 0.0, pitch: float = 0.0) -> dict:
        return self.dog.tilt(roll, pitch)

    def stop(self) -> dict:
        return self.dog.stop()

    def write(self, walk: float = 0.0, yaw: float = 0.0) -> dict:
        if walk or yaw:
            self.refused += 1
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


# ---- frame sources ------------------------------------------------------------------------
class MjpegFrames:
    """The newest frame of an MJPEG stream (the dog's ``/stream``), read in a thread."""

    def __init__(self, url: str, timeout_s: float = 5.0) -> None:
        self.url = url
        self.timeout_s = timeout_s
        self.error: Optional[str] = None
        self._cond = threading.Condition()
        self._jpeg: Optional[bytes] = None
        self._seq = 0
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
                        with self._cond:
                            self._jpeg, self._seq = jpeg, self._seq + 1
                            self._cond.notify_all()
                        if self._stop.is_set():
                            return
            except OSError as exc:
                self.error = str(exc)
            self._stop.wait(1.0)            # stream ended or failed: retry

    def next(self, timeout: float = 0.2):
        """A frame newer than the last one returned, or None."""

        import cv2
        import numpy as np

        with self._cond:
            if self._seq == self._taken:
                self._cond.wait(timeout)
            if self._seq == self._taken or self._jpeg is None:
                return None
            self._taken, jpeg = self._seq, self._jpeg
        return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)

    def close(self) -> None:
        self._stop.set()
        with self._cond:
            self._cond.notify_all()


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
        clock=time.monotonic, say=print, show=None) -> None:
    """Read frames and drive the dog until Ctrl+C, the end of a video, or ``stop_after``."""

    start = clock()
    sent_at, action, last_error, last_problem = -math.inf, None, None, ""
    try:
        while stop_after is None or clock() - start < stop_after:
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


def annotate(frame, reader: GestureReader, reading: Optional[HandReading], cmd: Command):
    """Draw the hand's landmarks and the current action on ``frame``."""

    import cv2

    h, w = frame.shape[:2]
    if reader.landmarks is not None:
        for m in reader.landmarks:
            cv2.circle(frame, (int(m.x * w), int(m.y * h)), 4, (0, 255, 0), -1)
    text = cmd.action if cmd.kind == "walk" else \
        f"{cmd.action}  roll {cmd.roll:+.0f}  pitch {cmd.pitch:+.0f}"
    if reading is not None:
        text += f"   [{reading.gesture} {reading.score:.2f}, hand {reading.angle:+.0f}]"
    cv2.putText(frame, text, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
    return frame


class Window:
    """What ``run`` shows: the camera with the hand (``--show``) and/or the simulated dog
    in 3D (``--sim``), side by side, optionally recorded. Esc or q stops."""

    def __init__(self, reader: GestureReader, camera: bool = True, sim=None,
                 record: Optional[Path] = None, fps: float = 20.0) -> None:
        self.reader, self.camera, self.sim = reader, camera, sim
        self.view = None
        if sim is not None:
            from sim3d import DogView

            self.view = DogView()
        self.record, self.fps, self._writer = record, fps, None

    def __call__(self, frame, reading, cmd) -> None:
        import cv2
        import numpy as np

        parts = []
        if self.camera:
            parts.append(annotate(frame, self.reader, reading, cmd))
        if self.sim is not None:
            self.sim.sync()
            parts.append(self.view.render(self.sim.board, f"you: {cmd.action}"))
        if len(parts) == 2:
            h = parts[1].shape[0]
            cam = parts[0]
            parts[0] = cv2.resize(cam, (round(cam.shape[1] * h / cam.shape[0]), h))
        img = np.hstack(parts) if len(parts) > 1 else parts[0]
        if self.record is not None:
            if self._writer is None:
                self._writer = cv2.VideoWriter(str(self.record), cv2.VideoWriter_fourcc(*"mp4v"),
                                               self.fps, (img.shape[1], img.shape[0]))
            self._writer.write(img)
        cv2.imshow("dog (simulated)" if self.sim is not None else "hand gestures", img)
        if cv2.waitKey(1) & 0xFF in (27, ord("q")):
            raise KeyboardInterrupt

    def close(self) -> None:
        import cv2

        if self._writer is not None:
            self._writer.release()
        cv2.destroyAllWindows()


def _stop_like_ctrl_c(*_args) -> None:
    raise KeyboardInterrupt


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="The dog reacts to hand gestures it sees.")
    p.add_argument("--walk", action="store_true",
                   help="also walk: pointing up = forward, victory = back (slow)")
    p.add_argument("--gain", type=float, default=LEAN_GAIN,
                   help=f"dog lean per degree of hand angle (default {LEAN_GAIN})")
    p.add_argument("--flip-roll", action="store_true", help="dog leans the other way")
    p.add_argument("--source", default="dog",
                   help="dog (default), webcam, a webcam number, or a video file")
    p.add_argument("--dry-run", action="store_true", help="print commands, don't send them")
    p.add_argument("--show", action="store_true",
                   help="also an OpenCV window with the camera (and the 3D dog with --sim)")
    p.add_argument("--sim", action="store_true",
                   help="drive a simulated dog in 3D instead (this Mac's camera unless "
                        "--source says otherwise)")
    p.add_argument("--record", type=Path, metavar="FILE.mp4",
                   help="save what the OpenCV window shows (implies --show)")
    p.add_argument("--no-ui", action="store_true",
                   help="no page (by default a page shows your hand and the dog in 3D)")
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
    if args.sim and args.source == "dog":
        args.source = "webcam"           # a simulated dog has no camera of its own

    real = None
    if args.walk and not (args.sim or args.dry_run):
        print("--walk only works with --sim or --dry-run: the real dog only leans in place.")
        return 2
    sim = None
    if args.sim:
        from sim3d import SimLink

        dog = sim = SimLink()
    elif args.dry_run:
        dog = PrintDog()
    else:
        dog = real = InPlaceDog(XgoLink(net.pi_url, timeout_s=1.0))
        stats = dog.read()
        if not stats.get("ok"):
            print(f"The dog's server isn't answering at {net.pi_url}. Start the dog first "
                  f"({stats.get('error', 'no reply')}).")
            return 1
    if args.source == "dog":
        frames = MjpegFrames(f"{net.pi_url.rstrip('/')}/stream").start()
    else:
        src = 0 if args.source == "webcam" else args.source
        frames = CaptureFrames(int(src) if str(src).isdigit() else src)
    reader = GestureReader()
    # Only the real dog's camera leans with its body; a Mac's camera or a video doesn't.
    leans = args.source == "dog" and not args.dry_run
    controller = GestureController(walk=args.walk, gain=args.gain, flip_roll=args.flip_roll,
                                   camera_leans=leans)
    shows, say, ui = [], print, None
    if not args.no_ui:
        from gesture_ui import GestureUI, TeeDog
        from sim3d import SimLink

        if sim is None:              # show what the real dog (or a dry run) should be doing
            shadow = SimLink()
            dog = TeeDog(dog, shadow)
        mode = "sim" if args.sim else "dry-run" if args.dry_run else "dog"
        ui = GestureUI(reader, controller, sim or shadow, mode, flip_roll=args.flip_roll,
                       port=args.port, real=real,
                       camera="The dog's camera" if args.source == "dog" else
                       "This Mac's camera" if args.source == "webcam" or args.source.isdigit()
                       else "A video")
        url = ui.start()
        shows.append(ui)

        def say(text: str) -> None:
            print(text, flush=True)
            ui.say(text)

        print(f"Page: {url}", flush=True)
        if not args.no_browser:
            import webbrowser

            webbrowser.open(url)
    window = None
    if args.show or args.record:
        window = Window(reader, camera=True, sim=sim, record=args.record)
        shows.append(window)
    moves = "palm = lean, thumb up/down = nose up/down, fist = stop"
    if args.walk:
        moves += ", pointing up = walk forward, victory = walk back"
    say(f"Show the camera your hand: {moves}. Ctrl+C to stop.")

    def show(frame, reading, cmd) -> None:
        for each in shows:
            each(frame, reading, cmd)

    try:
        run(frames, reader, controller, DogOutput(dog), say=say, show=show if shows else None)
    except KeyboardInterrupt:
        pass
    finally:
        frames.close()
        reader.close()
        if window is not None:
            window.close()
        if ui is not None:
            ui.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
