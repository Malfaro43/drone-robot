"""
A simulated XGO Lite in 3D: see what the dog would do, without the dog.

Purpose:
    ``SimLink`` stands in for ``XgoLink`` (``read``/``write``/``tilt``/``stop``). Each
    command goes through the Pi's own code, ``pi_xgo_bridge.remote_command`` (the same
    parser and 1 s watchdog), into ``SimXgo``, a model of the motion board: the body
    leans at a limited rate, walking and turning use the speeds measured for
    ``sim_dog.FakeXgo``, and a stopped dog waits 0.6 s before its legs move (measured).
    ``DogView`` draws it in 3D with OpenCV (no browser, works offline on the router).

    The scenarios below are the 3D test suite: scripted hands go through the real
    ``hand_gestures`` controller into the simulated dog, and each scenario checks
    where the dog ended up. pytest runs them (``test_sim3d.py``); this script runs
    them in a window or records them to video.

    In the scenarios the simulated camera leans with the body, as the real one does, so
    the hand-angle correction in ``hand_gestures`` is exercised too. (Live with
    ``hand_gestures --sim`` the picture comes from the Mac's camera, which doesn't lean.)

Model (approximate, adjustable):
    - Body 20 x 11 x 6 cm, legs 6 + 6.5 cm, standing 11 cm: rough XGO Lite sizes.
    - ``ATT_RATE``: how fast the body leans, deg/s. A guess, not measured.
    - ``roll_right_sign`` / ``pitch_up_sign``: which sign of xgolib roll/pitch is a
      right lean / nose up on the real dog. Not measured; flip them to see what the
      wrong guess looks like.

CLI:
    python scripts/dog/sim3d.py                      # every scenario, in a window
    python scripts/dog/sim3d.py lean walk            # some of them
    python scripts/dog/sim3d.py --record out/        # one .mp4 per scenario, no window
    python scripts/dog/sim3d.py --list
    python scripts/dog/hand_gestures.py --sim --show # live: your webcam drives the 3D dog
"""

from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Optional

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT, Path(__file__).resolve().parent):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from hand_gestures import RATE_HZ, Command, DogOutput, GestureController, HandReading  # noqa: E402
from pi_xgo_bridge.remote_command import (PITCH_MAX, ROLL_MAX, WALK_MAX, YAW_MAX,  # noqa: E402
                                          CommandWatchdog, parse_remote_command)
from sim_dog import FakeXgo  # noqa: E402  (measured walk/turn speeds)

# ---- the dog's shape (cm, approximate XGO Lite) -----------------------------------------
BODY = (20.0, 11.0, 6.0)        # length, width, height
HEAD = (6.0, 8.0, 5.5)
HIP_X, HIP_Y = 7.5, 4.5         # hips, from the body's centre
FOOT_Y = 6.0                    # feet a little wider than the hips
STAND_Z = 11.0                  # body centre height, standing level
THIGH, SHIN = 6.0, 6.5
CAMERA_FOV = 60.0               # degrees across the dog camera's picture (a guess)

ATT_RATE = 60.0                 # deg/s the body leans at (a guess)
START_DELAY = 0.6               # s before a stopped dog's legs respond (measured)
STEP_HZ = 2.5                   # trot steps per second, for the drawing only


def _clamp(v: float, limit: float) -> float:
    return max(-limit, min(limit, float(v)))


def _approach(value: float, target: float, step: float) -> float:
    return target if abs(target - value) <= step else value + math.copysign(step, target - value)


class SimXgo:
    """The motion board's side of xgolib (``attitude``/``move``/``turn``/``stop``) with physics.

    :param roll_right_sign: +1 if a positive xgolib roll leans the dog to its right.
    :param pitch_up_sign: +1 if a positive xgolib pitch raises the nose.
    """

    def __init__(self, roll_right_sign: float = 1.0, pitch_up_sign: float = 1.0,
                 att_rate: float = ATT_RATE, start_delay: float = START_DELAY) -> None:
        self.roll_right_sign, self.pitch_up_sign = roll_right_sign, pitch_up_sign
        self.att_rate, self.start_delay = att_rate, start_delay
        self.t = 0.0
        self.x = self.y = 0.0           # cm on the floor
        self.heading = 0.0              # degrees, anticlockwise from +x (seen from above)
        self.roll = self.pitch = 0.0    # xgolib values, as the body is now
        self.target_roll = self.target_pitch = 0.0
        self.walk = self.yaw = 0.0
        self.live_at = 0.0
        self.phase = 0.0                # gait, for the drawing
        self.stride = 0.0               # 0 standing .. 1 stepping
        self.trail = [(0.0, 0.0)]

    # ---- xgolib (what pi_xgo_bridge.remote_command calls) ------------------------------
    def attitude(self, axes, values) -> None:
        for axis, value in zip(axes, values):
            if axis == "r":
                self.target_roll = _clamp(value, ROLL_MAX)
            elif axis == "p":
                self.target_pitch = _clamp(value, PITCH_MAX)

    def _wake(self) -> None:
        if not (self.walk or self.yaw):
            self.live_at = self.t + self.start_delay

    def move(self, axis: str, value: float) -> None:
        if axis == "x":
            value = _clamp(value, WALK_MAX)
            if value:
                self._wake()
            self.walk = value

    def turn(self, value: float) -> None:
        value = _clamp(value, YAW_MAX)
        if value:
            self._wake()
        self.yaw = value

    def stop(self) -> None:
        self.walk = self.yaw = 0.0

    # ---- physics -------------------------------------------------------------------------
    @property
    def lean_right(self) -> float:
        """Degrees the body leans to the dog's right (its camera turns with it)."""

        return self.roll_right_sign * self.roll

    @property
    def nose_up(self) -> float:
        return self.pitch_up_sign * self.pitch

    @property
    def stepping(self) -> bool:
        return self.t >= self.live_at and (bool(self.walk) or FakeXgo.deg_per_s(self.yaw) > 0)

    def advance(self, dt: float) -> None:
        while dt > 1e-9:
            step = min(dt, 0.02)
            self.roll = _approach(self.roll, self.target_roll, self.att_rate * step)
            self.pitch = _approach(self.pitch, self.target_pitch, self.att_rate * step)
            if self.stepping:
                self.heading += math.copysign(FakeXgo.deg_per_s(self.yaw), self.yaw) * step
                v = math.copysign(FakeXgo.cm_per_s(self.walk), self.walk)
                self.x += v * step * math.cos(math.radians(self.heading))
                self.y += v * step * math.sin(math.radians(self.heading))
                self.phase += 2 * math.pi * STEP_HZ * step
            self.stride = _approach(self.stride, 1.0 if self.stepping else 0.0, 4 * step)
            self.t += step
            dt -= step
        if math.dist(self.trail[-1], (self.x, self.y)) > 0.5:
            self.trail.append((self.x, self.y))


class SimLink:
    """``XgoLink`` for a simulated dog: the Pi's parser and watchdog in front of ``SimXgo``."""

    base_url = "sim"

    def __init__(self, board: Optional[SimXgo] = None, clock: Callable[[], float] = time.monotonic,
                 watchdog_s: Optional[float] = None) -> None:
        self.board = board or SimXgo()
        self._clock = clock
        self._last = clock()
        self.lock = threading.RLock()          # the gesture loop and a drawing thread share it
        kw = {} if watchdog_s is None else {"timeout": watchdog_s}
        self.watchdog = CommandWatchdog(lambda fn: fn(self.board), clock=clock, **kw)

    def sync(self) -> None:
        """Move the simulation up to now and let the watchdog look."""

        with self.lock:
            now = self._clock()
            self.board.advance(max(0.0, now - self._last))
            self._last = now
            self.watchdog.check()

    def snapshot(self) -> SimXgo:
        """A copy of the dog as it is now, safe to draw from another thread."""

        with self.lock:
            self.sync()
            copy = SimXgo.__new__(SimXgo)
            copy.__dict__.update(self.board.__dict__)
            copy.trail = list(self.board.trail)
            return copy

    def _command(self, payload: dict) -> dict:
        try:
            parsed = parse_remote_command(payload)
        except ValueError as exc:
            return {"ok": False, "error": str(exc), "status": 400}
        with self.lock:
            self.sync()
            self.watchdog.command(parsed)
        reply = {"ok": True, "stop": parsed.stop, "walk": parsed.walk, "yaw": parsed.yaw,
                 "watchdog_s": self.watchdog.timeout}
        if parsed.tilt is not None:
            reply["tilt"] = {"roll": parsed.tilt[0], "pitch": parsed.tilt[1]}
        return reply

    def read(self) -> dict:
        self.sync()
        b = self.board
        return {"ok": True, "sim": True, "battery_percent": 100,
                "imu": {"rotation": {"roll": b.roll, "pitch": b.pitch, "yaw": b.heading}}}

    def write(self, walk: float = 0.0, yaw: float = 0.0) -> dict:
        return self._command({"walk": walk, "yaw": yaw})

    def tilt(self, roll: float = 0.0, pitch: float = 0.0) -> dict:
        # Clamped like XgoLink.tilt, so the Pi's range check sees what the real one would.
        return self._command({"tilt": {"roll": round(_clamp(roll, ROLL_MAX), 2),
                                       "pitch": round(_clamp(pitch, PITCH_MAX), 2)}})

    def stop(self) -> dict:
        return self.write(0.0, 0.0)


def seen_angle(hand_angle: float, board: SimXgo) -> float:
    """The hand's angle as the leaning camera sees it."""

    return hand_angle - board.lean_right


def camera_view(frame, board: SimXgo, fov: float = CAMERA_FOV):
    """``frame`` as the dog's camera would see it with the body leaning (for ``--sim``)."""

    import cv2

    h, w = frame.shape[:2]
    # Leaning right turns the camera clockwise, so the picture turns anticlockwise
    # (OpenCV: + = anticlockwise). Nose up moves the scene down the picture.
    m = cv2.getRotationMatrix2D((w / 2, h / 2), board.lean_right, 1.0)
    focal = (w / 2) / math.tan(math.radians(fov / 2))
    m[1, 2] += focal * math.tan(math.radians(board.nose_up))
    return cv2.warpAffine(frame, m, (w, h), borderMode=cv2.BORDER_CONSTANT, borderValue=(40, 40, 40))


# ---- drawing ---------------------------------------------------------------------------------
def _rot(heading: float, nose_up: float, lean_right: float):
    """Body rotation: yaw (anticlockwise), then pitch (nose up), then roll (lean right)."""

    import numpy as np

    h, p, r = math.radians(heading), math.radians(-nose_up), math.radians(-lean_right)
    rz = np.array([[math.cos(h), -math.sin(h), 0], [math.sin(h), math.cos(h), 0], [0, 0, 1]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    return rz @ ry @ rx


def _box(center, size, rot):
    """Corners and faces (corner indices, outward normal in body axes) of a box."""

    import numpy as np

    sx, sy, sz = (s / 2 for s in size)
    local = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    corners = (rot @ local.T).T + center
    faces = [((0, 1, 3, 2), (-1, 0, 0)), ((4, 6, 7, 5), (1, 0, 0)),
             ((0, 4, 5, 1), (0, -1, 0)), ((2, 3, 7, 6), (0, 1, 0)),
             ((0, 2, 6, 4), (0, 0, -1)), ((1, 5, 7, 3), (0, 0, 1))]
    return corners, [(idx, rot @ np.array(n, float)) for idx, n in faces]


def leg_points(board: SimXgo):
    """``(hip, knee, foot)`` in world cm for the four legs (front-left first)."""

    import numpy as np

    rot = _rot(board.heading, board.nose_up, board.lean_right)
    yaw = _rot(board.heading, 0, 0)
    centre = np.array([board.x, board.y, STAND_Z])
    forward = yaw @ np.array([1.0, 0, 0])
    direction = 1.0 if board.walk >= 0 else -1.0
    legs = []
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        pair = 0 if i in (0, 3) else 1                    # diagonal pairs step together
        swing = math.sin(board.phase + pair * math.pi) * 2.5 * board.stride * direction
        lift = max(0.0, math.cos(board.phase + pair * math.pi)) * 1.8 * board.stride
        hip = centre + rot @ np.array([sx * HIP_X, sy * HIP_Y, -BODY[2] / 2])
        foot = np.array([board.x, board.y, 0.0]) + yaw @ np.array([sx * HIP_X + swing,
                                                                   sy * FOOT_Y, lift])
        d_vec = foot - hip
        d = min(float(np.linalg.norm(d_vec)), THIGH + SHIN - 1e-3)
        u = d_vec / max(np.linalg.norm(d_vec), 1e-6)
        a = (THIGH ** 2 - SHIN ** 2 + d ** 2) / (2 * d)
        bend = math.sqrt(max(THIGH ** 2 - a ** 2, 0.0))
        back = -forward - np.dot(-forward, u) * u          # knees point backwards
        back /= max(np.linalg.norm(back), 1e-6)
        legs.append((hip, hip + a * u + bend * back, hip + d * u))
    return legs


class DogView:
    """Draws a ``SimXgo`` in 3D with OpenCV. Default view: in front of the dog, where you'd stand.

    :param azimuth: Degrees around the dog's start, 0 = straight in front of it.
    """

    BG = (236, 233, 228)
    GRID = (205, 200, 192)
    BODY_C = (225, 228, 232)
    HEAD_C = (70, 66, 62)
    LEG_C = (60, 58, 56)
    TRAIL_C = (40, 140, 230)

    def __init__(self, size=(640, 480), azimuth: float = 35.0, elevation: float = 22.0,
                 distance: float = 68.0, fov: float = 45.0, follow: bool = False,
                 insets: bool = True) -> None:
        self.w, self.h = size
        self.azimuth, self.elevation, self.distance = azimuth, elevation, distance
        self.follow = follow                    # turn the view with the dog
        self.focal = (self.h / 2) / math.tan(math.radians(fov / 2))
        # Small views that turn with the dog: from the front (lean) and its right (nose).
        self.insets = [] if not insets else [
            ("front (lean)", DogView((200, 150), 0.0, 4.0, 48.0, follow=True, insets=False)),
            ("right side (nose)", DogView((200, 150), -90.0, 4.0, 48.0, follow=True,
                                          insets=False)),
        ]

    @property
    def frame_size(self) -> tuple:
        """``(width, height)`` of what ``render`` returns (the insets add a column)."""

        extra = max((inset.w for _, inset in self.insets), default=-20) + 20
        return self.w + extra, self.h

    def _camera(self, target, heading: float = 0.0):
        import numpy as np

        az = math.radians(self.azimuth + (heading if self.follow else 0.0))
        el = math.radians(self.elevation)
        eye = target + self.distance * np.array([math.cos(el) * math.cos(az),
                                                 math.cos(el) * math.sin(az), math.sin(el)])
        fwd = (target - eye) / np.linalg.norm(target - eye)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        return eye, fwd, right, np.cross(right, fwd)

    def project(self, points, cam):
        """Screen ``(x, y)`` and depth for world points; depth <= 1 means behind the camera."""

        import numpy as np

        eye, fwd, right, up = cam
        v = np.atleast_2d(points) - eye
        z = v @ fwd
        zs = np.maximum(z, 1e-3)
        xy = np.stack([self.w / 2 + self.focal * (v @ right) / zs,
                       self.h / 2 - self.focal * (v @ up) / zs], axis=1)
        return xy, z

    def render(self, board: SimXgo, caption: str = ""):
        """The dog in 3D, with its readings and (main view) the front and side insets."""

        import cv2

        import numpy as np

        img = self.scene(board)
        if not self.insets:
            return img
        aa = cv2.LINE_AA
        side = max(inset.w for _, inset in self.insets) + 20
        img = np.hstack([img, np.full((self.h, side, 3), self.BG, np.uint8)])
        cv2.line(img, (self.w, 0), (self.w, self.h), (200, 196, 190), 1)
        lines = [caption] if caption else []
        lines.append(f"lean {board.lean_right:+5.1f} deg right   nose {board.nose_up:+5.1f} deg up")
        moving = "walking" if board.walk else "standing"
        if board.walk and board.t < board.live_at:
            moving = "about to walk"
        lines.append(f"{moving}  walk {board.walk:+.0f}  turn {board.yaw:+.0f}   "
                     f"moved {math.hypot(board.x, board.y):.0f} cm   t {board.t:4.1f} s")
        for i, text in enumerate(lines):
            cv2.putText(img, text, (12, 26 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (40, 40, 40), 1, aa)
        y = 10
        for name, inset in self.insets:
            small = inset.scene(board)
            cv2.rectangle(small, (0, 0), (inset.w - 1, inset.h - 1), (170, 165, 160), 1)
            cv2.putText(small, name, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1, aa)
            img[y:y + inset.h, self.w + 10:self.w + 10 + inset.w] = small
            y += inset.h + 10
        cv2.putText(img, "SIMULATED", (self.w - 118, self.h - 14), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (120, 120, 120), 1, aa)
        return img

    def scene(self, board: SimXgo):
        """Just the 3D picture: no readings, no insets."""

        import cv2
        import numpy as np

        img = np.full((self.h, self.w, 3), self.BG, np.uint8)
        target = np.array([board.x, board.y, STAND_Z * 0.6])
        cam = self._camera(target, board.heading)
        aa = cv2.LINE_AA

        def pt(p):
            return tuple(int(round(c)) for c in p)

        # Floor grid (10 cm squares) around the dog, in 10 cm pieces so that pieces
        # behind the camera can be skipped.
        gx, gy = round(board.x / 10) * 10, round(board.y / 10) * 10
        k, a = np.meshgrid(np.arange(-12, 13) * 10.0, np.arange(-12, 12) * 10.0, indexing="ij")
        k, a = k.ravel(), a.ravel()
        flat = np.zeros_like(k)
        starts = np.concatenate([np.stack([gx + k, gy + a, flat], 1),
                                 np.stack([gx + a, gy + k, flat], 1)])
        ends = starts + np.concatenate([np.tile([0.0, 10.0, 0.0], (len(k), 1)),
                                        np.tile([10.0, 0.0, 0.0], (len(k), 1))])
        xy0, z0 = self.project(starts, cam)
        xy1, z1 = self.project(ends, cam)
        keep = (z0 > 5) & (z1 > 5)
        segments = np.stack([xy0[keep], xy1[keep]], axis=1).round().astype(np.int32)
        cv2.polylines(img, list(segments), False, self.GRID, 1, aa)
        if len(board.trail) > 1:
            xy, z = self.project([[x, y, 0.05] for x, y in board.trail], cam)
            good = xy[z > 5]
            if len(good) > 1:
                cv2.polylines(img, [good.astype(np.int32)], False, self.TRAIL_C, 2, aa)

        # Shadow
        yaw = _rot(board.heading, 0, 0)
        ring = [np.array([board.x, board.y, 0]) + yaw @ np.array([12 * math.cos(a), 8 * math.sin(a), 0])
                for a in np.linspace(0, 2 * math.pi, 24, endpoint=False)]
        xy, z = self.project(ring, cam)
        if (z > 5).all():
            shade = img.copy()
            cv2.fillPoly(shade, [xy.astype(np.int32)], (150, 146, 140), aa)
            img = cv2.addWeighted(shade, 0.45, img, 0.55, 0)

        rot = _rot(board.heading, board.nose_up, board.lean_right)
        centre = np.array([board.x, board.y, STAND_Z])
        head_c = centre + rot @ np.array([BODY[0] / 2 + HEAD[0] / 2 - 1.0, 0, BODY[2] / 2 + 0.5])
        light = np.array([0.4, 0.3, 0.86])
        items = []                                         # (depth, draw function)
        for corners, faces, colour in (_box(centre, BODY, rot) + (self.BODY_C,),
                                       _box(head_c, HEAD, rot) + (self.HEAD_C,)):
            xy, z = self.project(corners, cam)
            for idx, normal in faces:
                centre_f = corners[list(idx)].mean(axis=0)
                if np.dot(normal, cam[0] - centre_f) <= 0 or (z[list(idx)] <= 1).any():
                    continue
                k = 0.55 + 0.45 * max(0.0, float(np.dot(normal, light)))
                c = tuple(int(v * k) for v in colour)
                poly = xy[list(idx)].astype(np.int32)
                items.append((float(z[list(idx)].mean()),
                              lambda poly=poly, c=c: (cv2.fillPoly(img, [poly], c, aa),
                                                      cv2.polylines(img, [poly], True, (90, 90, 90), 1, aa))))
        # The camera lens on the head's front.
        lens = head_c + rot @ np.array([HEAD[0] / 2 + 0.05, 0, 0.5])
        lxy, lz = self.project(lens, cam)
        facing = np.dot(rot @ np.array([1.0, 0, 0]), cam[0] - lens) > 0
        if lz[0] > 1 and facing:
            r = max(2, int(self.focal * 1.3 / lz[0]))
            items.append((float(lz[0]) - 0.5, lambda p=pt(lxy[0]), r=r: (
                cv2.circle(img, p, r, (30, 30, 30), -1, aa),
                cv2.circle(img, p, max(1, r // 2), (190, 120, 60), -1, aa))))
        for hip, knee, foot in leg_points(board):
            xy, z = self.project([hip, knee, foot], cam)
            if (z <= 1).any():
                continue
            width = max(2, int(self.focal * 1.6 / z.mean()))
            p = [pt(q) for q in xy]
            items.append((float(z.mean()), lambda p=p, width=width: (
                cv2.line(img, p[0], p[1], self.LEG_C, width, aa),
                cv2.line(img, p[1], p[2], self.LEG_C, width, aa),
                cv2.circle(img, p[1], width // 2 + 1, (110, 105, 100), -1, aa),
                cv2.circle(img, p[2], width // 2 + 1, (40, 40, 40), -1, aa))))
        for _, draw in sorted(items, key=lambda item: -item[0]):
            draw()
        return img


# ---- scenarios: the 3D test suite ------------------------------------------------------------
def hand(gesture: str = "Open_Palm", angle: float = 0.0, score: float = 0.9) -> HandReading:
    return HandReading(gesture=gesture, score=score, angle=angle)


@dataclass
class Step:
    """``seconds`` of one hand (None: no hand). ``quiet``: the laptop sends nothing."""

    seconds: float
    hand: Optional[HandReading]
    label: str = ""
    quiet: bool = False
    check: Optional[Callable[["Run"], bool]] = None
    expect: str = ""


@dataclass
class Scenario:
    name: str
    about: str
    steps: list
    walk: bool = False
    flip_roll: bool = False
    roll_right_sign: float = 1.0
    correct_camera: bool = True     # hand_gestures adds the dog's own lean back


@dataclass
class Run:
    """What happened in one scenario: the simulated dog, link and check results."""

    link: SimLink
    results: list = field(default_factory=list)          # (expect, passed)
    start: tuple = (0.0, 0.0)                              # position when the step began

    @property
    def board(self) -> SimXgo:
        return self.link.board

    @property
    def moved(self) -> float:
        """cm moved during the current step."""

        return math.dist(self.start, (self.board.x, self.board.y))

    @property
    def passed(self) -> bool:
        return all(ok for _, ok in self.results)


def _near(value: float, want: float, tol: float = 1.5) -> bool:
    return abs(value - want) <= tol


PALM = "Open_Palm"
SCENARIOS = [
    Scenario("lean", "Open palm tilted 15° each way: the dog leans as far, then levels.", [
        Step(1.0, hand(PALM, 0), "palm upright"),
        Step(3.0, hand(PALM, 15), "palm tilted 15° clockwise",
             check=lambda r: _near(r.board.lean_right, 15), expect="leans ~15° right"),
        Step(3.0, hand(PALM, -15), "palm tilted 15° anticlockwise",
             check=lambda r: _near(r.board.lean_right, -15), expect="leans ~15° left"),
        Step(1.5, None, "hand gone",
             check=lambda r: _near(r.board.lean_right, 0, 0.5), expect="level again"),
    ]),
    Scenario("lean-limit", "A hand tilted 70°: the lean stops at the dog's 20° limit.", [
        Step(1.0, hand(PALM, 0), "palm upright"),
        Step(3.0, hand(PALM, 70), "palm tilted 70°",
             check=lambda r: _near(r.board.lean_right, 20, 0.1), expect="leans 20° (the limit)"),
    ]),
    Scenario("wrong-roll-sign", "If xgolib's roll is the other way round, the lean runs away "
             "to the limit: the sign to look for on the real dog.", [
        Step(1.0, hand(PALM, 0), "palm upright"),
        Step(3.0, hand(PALM, 10), "palm tilted 10°",
             check=lambda r: _near(abs(r.board.lean_right), 20, 0.1),
             expect="runs away to 20°"),
    ], roll_right_sign=-1.0),
    Scenario("flip-roll", "Same dog, with --flip-roll: it leans the right way again.", [
        Step(1.0, hand(PALM, 0), "palm upright"),
        Step(3.0, hand(PALM, 15), "palm tilted 15° clockwise",
             check=lambda r: _near(r.board.lean_right, 15), expect="leans ~15° right"),
    ], flip_roll=True, roll_right_sign=-1.0),
    Scenario("nose", "Thumb up/down raise and lower the nose; a fist levels it.", [
        Step(1.0, hand("Thumb_Up"), "thumb up",
             check=lambda r: _near(r.board.nose_up, 10, 0.5), expect="nose up 10° (the limit)"),
        Step(1.0, hand("Thumb_Down"), "thumb down",
             check=lambda r: _near(r.board.nose_up, -10, 0.5),
             expect="nose down 10° (the limit)"),
        Step(1.0, hand("Closed_Fist"), "fist",
             check=lambda r: _near(r.board.nose_up, 0, 0.5), expect="level"),
    ]),
    Scenario("no-walk", "Without --walk, pointing up does nothing.", [
        Step(3.0, hand("Pointing_Up"), "pointing up",
             check=lambda r: r.moved < 0.1, expect="doesn't move"),
    ]),
    Scenario("walk", "With --walk: point up to walk forward, a fist stops it.", [
        Step(0.5, hand("Pointing_Up"), "pointing up (half a second)",
             check=lambda r: r.moved < 0.1, expect="not yet (needs 0.6 s)"),
        Step(4.0, hand("Pointing_Up"), "still pointing up",
             check=lambda r: r.moved > 10 and r.board.x > 0, expect="walks forward"),
        Step(0.1, hand("Closed_Fist"), "fist"),
        Step(2.0, hand("Closed_Fist"), "fist held",
             check=lambda r: r.moved < 0.1, expect="stopped at once"),
        Step(5.0, hand("Victory"), "victory",
             check=lambda r: r.board.walk < 0 and r.moved > 10, expect="walks back"),
    ], walk=True),
    Scenario("shush", "With --walk: a finger on the lips (an unsure 'pointing up') doesn't walk.", [
        Step(4.0, hand("Pointing_Up", score=0.7), "finger on lips",
             check=lambda r: r.moved < 0.1, expect="doesn't move"),
    ], walk=True),
    Scenario("laptop-quiet", "The laptop stops sending: the Pi's watchdog stops and levels the dog.", [
        Step(2.0, hand(PALM, 30), "palm tilted 30°"),
        Step(2.0, hand(PALM, 30), "laptop goes quiet", quiet=True,
             check=lambda r: _near(r.board.lean_right, 0, 0.5) and r.link.watchdog.tripped == 1,
             expect="levelled by the watchdog"),
    ]),
    Scenario("walk-quiet", "Walking when the laptop goes quiet: the watchdog stops it.", [
        Step(3.0, hand("Pointing_Up"), "pointing up"),
        Step(1.2, hand("Pointing_Up"), "laptop goes quiet", quiet=True),
        Step(2.0, hand("Pointing_Up"), "still quiet", quiet=True,
             check=lambda r: r.moved < 0.1 and r.board.walk == 0, expect="stopped"),
    ], walk=True),
]


def play(scenario: Scenario, fps: float = 30.0,
         on_frame: Optional[Callable[[SimXgo, str], None]] = None) -> Run:
    """Run one scenario in simulated time; ``on_frame`` gets every frame (for drawing)."""

    t = [0.0]
    link = SimLink(SimXgo(roll_right_sign=scenario.roll_right_sign), clock=lambda: t[0])
    ctrl = GestureController(walk=scenario.walk, flip_roll=scenario.flip_roll,
                             camera_leans=scenario.correct_camera)
    out = DogOutput(link)
    run = Run(link)
    sent_at = -math.inf
    dt = 1.0 / fps
    for step in scenario.steps:
        run.start = (link.board.x, link.board.y)
        end = t[0] + step.seconds
        while t[0] < end - 1e-9:
            t[0] = min(end, t[0] + dt)
            reading = None
            if step.hand is not None:
                reading = HandReading(step.hand.gesture, step.hand.score,
                                      seen_angle(step.hand.angle, link.board))
            cmd: Command = ctrl.update(reading, t[0])
            if not step.quiet and t[0] - sent_at >= 1.0 / RATE_HZ - 1e-9:
                sent_at = t[0]
                out.send(cmd)
            link.sync()
            if on_frame is not None:
                on_frame(link.board, f"{scenario.name}: {step.label}  ->  {cmd.action}")
        if step.check is not None:
            run.results.append((f"{step.label}: {step.expect}", bool(step.check(run))))
    return run


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Simulated dog in 3D: the gesture scenarios.")
    p.add_argument("names", nargs="*", help="scenarios to run (default: all)")
    p.add_argument("--list", action="store_true", help="list the scenarios")
    p.add_argument("--record", type=Path, metavar="DIR", help="write one .mp4 per scenario")
    p.add_argument("--no-window", action="store_true", help="just run the checks")
    p.add_argument("--speed", type=float, default=1.0, help="playback speed in the window")
    args = p.parse_args(argv)
    if args.list:
        for s in SCENARIOS:
            print(f"{s.name:16} {s.about}")
        return 0
    chosen = [s for s in SCENARIOS if not args.names or s.name in args.names]
    unknown = set(args.names) - {s.name for s in SCENARIOS}
    if unknown:
        print(f"No such scenario: {', '.join(sorted(unknown))} (see --list)")
        return 2

    import cv2

    view = DogView()
    window = not (args.no_window or args.record)
    failed = 0
    try:
        for scenario in chosen:
            writer = None
            if args.record:
                args.record.mkdir(parents=True, exist_ok=True)
                writer = cv2.VideoWriter(str(args.record / f"{scenario.name}.mp4"),
                                         cv2.VideoWriter_fourcc(*"mp4v"), 30, view.frame_size)

            def frame(board, caption, writer=writer):
                if writer is None and not window:
                    return
                img = view.render(board, caption)
                if writer is not None:
                    writer.write(img)
                if window:
                    cv2.imshow("dog (simulated)", img)
                    if cv2.waitKey(max(1, int(1000 / 30 / args.speed))) & 0xFF in (27, ord("q")):
                        raise KeyboardInterrupt

            run = play(scenario, on_frame=frame)
            if writer is not None:
                writer.release()
            print(f"{scenario.name}: {scenario.about}")
            for expect, ok in run.results:
                print(f"  {'pass' if ok else 'FAIL'}  {expect}")
                failed += not ok
    except KeyboardInterrupt:
        pass
    finally:
        if window:
            cv2.destroyAllWindows()
    if args.record:
        print(f"Videos in {args.record}/")
    print("All checks passed." if not failed else f"{failed} check(s) failed.")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
