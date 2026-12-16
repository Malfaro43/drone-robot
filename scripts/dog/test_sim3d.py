"""The simulated dog in 3D: its physics, the Pi's rules, the drawing, and the scenarios."""

from __future__ import annotations

import dataclasses
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import sim3d  # noqa: E402
from sim3d import SCENARIOS, DogView, SimLink, SimXgo, play  # noqa: E402


@pytest.mark.parametrize("scenario", SCENARIOS, ids=lambda s: s.name)
def test_scenario(scenario) -> None:
    run = play(scenario)
    assert run.results, "every scenario checks something"
    failed = [expect for expect, ok in run.results if not ok]
    assert not failed, failed


def test_checks_catch_a_missing_camera_correction() -> None:
    lean = next(s for s in SCENARIOS if s.name == "lean")
    run = play(dataclasses.replace(lean, correct_camera=False))
    assert not run.passed
    # Uncorrected, the camera's own lean eats into the hand angle: 15° -> 7.5°, not 15°.
    assert run.board.lean_right == pytest.approx(0.0, abs=0.5)   # ends level either way
    first = play(dataclasses.replace(lean, correct_camera=False, steps=lean.steps[:2]))
    assert first.board.lean_right == pytest.approx(7.5, abs=1.0)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def test_body_leans_at_a_limited_rate_within_the_limits() -> None:
    board = SimXgo()
    board.attitude(["r", "p"], [30, -30])
    board.advance(0.1)
    assert board.roll == pytest.approx(sim3d.ATT_RATE * 0.1)
    board.advance(2.0)
    assert (board.roll, board.pitch) == (20.0, -10.0)              # XGO Lite limits
    assert SimXgo(roll_right_sign=-1, pitch_up_sign=-1).lean_right == 0.0


def test_walking_and_turning_use_the_measured_speeds() -> None:
    board = SimXgo()
    board.move("x", 8)
    board.advance(0.5)
    assert board.x == 0.0                                         # 0.6 s start delay
    board.advance(4.6)                                            # 4.5 s of walking
    assert board.x == pytest.approx(8 * 0.8 * 4.5, rel=0.02)
    turner = SimXgo()
    turner.turn(20)
    turner.advance(1.6)
    assert turner.heading == pytest.approx(19.0, rel=0.05)        # positive turns left
    turner.stop()
    turner.advance(1.0)
    assert turner.heading == pytest.approx(19.0, rel=0.05)


def test_link_uses_the_pis_parser_and_watchdog() -> None:
    clock = Clock()
    link = SimLink(clock=clock)
    assert not link.write(walk=30)["ok"]                          # out of range: refused
    assert link.tilt(roll=45)["tilt"] == {"roll": 20.0, "pitch": 0.0}   # clamped like XgoLink
    clock.t = 0.5
    assert link.read()["imu"]["rotation"]["roll"] == pytest.approx(20.0)
    clock.t = 1.6                                                 # quiet for > 1 s
    link.sync()
    assert link.watchdog.tripped == 1
    clock.t = 2.2
    link.sync()
    assert link.board.roll == 0.0


def test_camera_view_turns_the_picture_against_the_lean() -> None:
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    frame = np.zeros((200, 200, 3), np.uint8)
    cv2.line(frame, (100, 20), (100, 180), (255, 255, 255), 3)    # a vertical bar
    board = SimXgo()
    board.attitude(["r"], [10])
    board.advance(1.0)
    seen = cv2.cvtColor(sim3d.camera_view(frame, board), cv2.COLOR_BGR2GRAY)
    vx, vy, _, _ = cv2.fitLine(cv2.findNonZero((seen > 128).astype(np.uint8)),
                               cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    if vy > 0:
        vx, vy = -vx, -vy                                         # point it up the picture
    angle = math.degrees(math.atan2(vx, -vy))                     # + = clockwise on screen
    assert angle == pytest.approx(-10.0, abs=1.0)
    assert sim3d.seen_angle(0.0, board) == pytest.approx(-10.0)


def test_drawing() -> None:
    pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    view = DogView()
    board = SimXgo()
    level = view.render(board, "level")
    assert (level.shape[1], level.shape[0]) == view.frame_size
    xy, z = view.project([board.x, board.y, sim3d.STAND_Z * 0.6], view._camera(
        np.array([board.x, board.y, sim3d.STAND_Z * 0.6])))
    assert xy[0] == pytest.approx([view.w / 2, view.h / 2], abs=0.5) and z[0] > 0
    board.attitude(["r"], [20])
    board.advance(1.0)
    leaning = view.render(board, "level")
    front = (slice(10, 160), slice(view.w + 10, view.w + 210))   # the front inset
    assert np.abs(leaning[front].astype(int) - level[front].astype(int)).sum() > 10_000
    for hip, knee, foot in sim3d.leg_points(board):               # legs keep their length
        assert np.linalg.norm(knee - hip) == pytest.approx(sim3d.THIGH, abs=0.01)
        assert np.linalg.norm(foot - knee) == pytest.approx(sim3d.SHIN, abs=0.01)
        assert foot[2] == pytest.approx(0.0, abs=0.01)            # feet stay on the floor
