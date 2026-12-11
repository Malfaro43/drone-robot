"""The dog copies the drone's tilt (no hardware)."""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from mirror_tilt import TiltMirror, run  # noqa: E402


def settle(mirror, roll, pitch, steps=30):
    out = None
    for _ in range(steps):
        out = mirror.step(roll, pitch)
    return out


def test_mapping_clamps_flips_and_ignores_noise() -> None:
    assert settle(TiltMirror(), 12, -6) == (12.0, -6.0)
    assert settle(TiltMirror(), 45, 30) == (20.0, 10.0)            # dog limits
    assert settle(TiltMirror(), 0.6, -0.8) == (0.0, 0.0)           # dead band
    assert settle(TiltMirror(flip_roll=True, flip_pitch=True), 5, 4) == (-5.0, -4.0)
    assert settle(TiltMirror(gain=0.5), 10, 8) == (5.0, 4.0)
    assert settle(TiltMirror(pitch=False), 10, 8) == (10.0, 0.0)


def test_mapping_is_smoothed() -> None:
    mirror = TiltMirror(smoothing=0.5)
    assert mirror.step(10, 0) == (5.0, 0.0)
    assert mirror.step(10, 0) == (7.5, 0.0)


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += max(s, 0.1)


class FakeDrone:
    def __init__(self, readings):
        self.readings = readings          # list of (roll, pitch) or None, one per tick

    def read(self, now):
        i = int(round(now * 10))
        return self.readings[min(i, len(self.readings) - 1)]


class FakeDog:
    def __init__(self):
        self.sent = []

    def tilt(self, roll, pitch):
        self.sent.append((roll, pitch))
        return {"ok": True}


def test_quiet_drone_levels_the_dog_and_exit_levels_it() -> None:
    clock, dog, said = Clock(), FakeDog(), []
    drone = FakeDrone([(10, 0)] * 10 + [None] * 5 + [(10, 0)] * 10)
    run(drone, dog, TiltMirror(smoothing=1.0), stop_after=2.4, clock=clock,
        sleep=clock.sleep, say=said.append)
    assert (10.0, 0.0) in dog.sent[:10]
    assert dog.sent[11:15] == [(0.0, 0.0)] * 4                 # drone quiet: level
    assert dog.sent[-1] == (0.0, 0.0)                          # stopped: level
    assert any("levelled until" in s for s in said)
    assert any("back" in s for s in said)
    assert said[-1] == "Dog levelled."


def test_dog_problems_are_reported_once() -> None:
    clock, said = Clock(), []

    class Refusing(FakeDog):
        def tilt(self, roll, pitch):
            super().tilt(roll, pitch)
            return {"ok": False, "error": "The dog isn't connected yet."}

    run(FakeDrone([(5, 0)]), Refusing(), TiltMirror(), stop_after=1.0, clock=clock,
        sleep=clock.sleep, say=said.append)
    assert sum("didn't take it" in s for s in said) == 1


def test_drone_is_read_only() -> None:
    source = (Path(__file__).resolve().parent / "mirror_tilt.py").read_text()
    assert "guard(Tello(host, retry_count=2), READ_ONLY" in source
