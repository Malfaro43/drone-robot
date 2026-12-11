"""
The dog copies the drone's tilt: lean the drone by hand and the dog leans the same way.

Purpose:
    Reads the drone's roll and pitch (its state stream, about 10 a second) and sends
    them to the dog as a body tilt. The dog's feet stay planted (xgolib ``attitude``):
    it leans side to side and front to back in place, it never walks.

Safety:
    - The drone can't fly: it's wrapped in the read-only guard, so only SDK mode and
      queries reach it. You hold and tilt it by hand.
    - Tilt is clamped to the dog's limits (±20° roll, ±10° pitch).
    - No drone readings for 1 s: the dog is levelled until they come back.
    - Ctrl+C levels the dog. If this laptop stops sending, the Pi levels it after 1 s.

Needs the dog's server running (``python3 main.py stream`` on the Pi; "Start the dog"
in the robot console).

CLI:
    python scripts/dog/mirror_tilt.py                  # router layout
    python scripts/dog/mirror_tilt.py --flip-roll      # if the dog leans the other way
    python scripts/dog/mirror_tilt.py --gain 0.5 --no-pitch
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

if str(Path(__file__).resolve().parents[2]) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))  # repo root

from tello_xgo_bridge import network  # noqa: E402
from tello_xgo_bridge.xgo_link import PITCH_MAX, ROLL_MAX, XgoLink  # noqa: E402

RATE_HZ = 10.0          # dog commands per second (the Pi's watchdog needs > 1 per second)
STALE_S = 1.0           # drone readings older than this: level the dog
KEEPALIVE_S = 5.0       # a read-only query this often keeps the drone in SDK mode
SAY_EVERY_S = 2.0       # how often to print the current tilt
DEADBAND_DEG = 1.0      # ignore tilts smaller than this (sensor noise, a resting hand)
SMOOTHING = 0.5         # 0 = frozen, 1 = no smoothing


@dataclass
class TiltMirror:
    """Turn drone roll/pitch into a dog tilt: flip, scale, dead band, smooth, clamp."""

    gain: float = 1.0
    flip_roll: bool = False
    flip_pitch: bool = False
    pitch: bool = True
    smoothing: float = SMOOTHING
    deadband: float = DEADBAND_DEG
    _roll: float = 0.0
    _pitch: float = 0.0

    def _shape(self, value: float, flip: bool, limit: float) -> float:
        value = -value if flip else value
        if abs(value) < self.deadband:
            value = 0.0
        return max(-limit, min(limit, value * self.gain))

    def step(self, roll: float, pitch: float) -> tuple:
        """Next dog ``(roll, pitch)`` in degrees for one drone reading."""

        want_roll = self._shape(roll, self.flip_roll, ROLL_MAX)
        want_pitch = self._shape(pitch, self.flip_pitch, PITCH_MAX) if self.pitch else 0.0
        self._roll += (want_roll - self._roll) * self.smoothing
        self._pitch += (want_pitch - self._pitch) * self.smoothing
        return round(self._roll, 1), round(self._pitch, 1)

    def reset(self) -> None:
        self._roll = self._pitch = 0.0


class DroneTilt:
    """The drone's roll/pitch from its state stream, read-only, with freshness."""

    def __init__(self, host: str) -> None:
        from djitellopy import Tello

        from tello_xgo_bridge.readonly import READ_ONLY, guard

        self.drone = guard(Tello(host, retry_count=2), READ_ONLY, "mirror_tilt")
        self._state: Optional[dict] = None
        self._seen = 0.0
        self._keepalive = 0.0

    def connect(self) -> None:
        self.drone.connect()          # "command", then waits for the first state packet

    def read(self, now: float) -> Optional[tuple]:
        """``(roll, pitch)``, or None if the drone has gone quiet."""

        state = self.drone.get_current_state()
        if state is not self._state:  # djitellopy stores a new dict for every packet
            self._state, self._seen = state, now
        if now - self._keepalive > KEEPALIVE_S:
            self._keepalive = now
            try:
                self.drone.send_command_without_return("battery?")
            except OSError:
                pass
        if not state or now - self._seen > STALE_S:
            return None
        return float(state.get("roll", 0)), float(state.get("pitch", 0))

    def close(self) -> None:
        try:
            self.drone.end()
        except Exception:
            pass


def run(drone, dog, mirror: TiltMirror, stop_after: Optional[float] = None,
        clock=time.monotonic, sleep=time.sleep, say=print) -> None:
    """Mirror until Ctrl+C (or ``stop_after`` seconds, for tests)."""

    start = clock()
    said_at, last_problem, quiet = -1e9, "", False
    period = 1.0 / RATE_HZ
    try:
        while stop_after is None or clock() - start < stop_after:
            now = clock()
            reading = drone.read(now)
            if reading is None:
                if not quiet:
                    say("No readings from the drone: dog levelled until they come back.")
                quiet = True
                mirror.reset()
                target = (0.0, 0.0)
            else:
                if quiet:
                    say("Drone readings are back.")
                quiet = False
                target = mirror.step(*reading)
            reply = dog.tilt(*target)
            problem = "" if reply.get("ok") else str(reply.get("error", "no reply"))
            if problem and problem != last_problem:
                say(f"The dog didn't take it: {problem}")
            elif last_problem and not problem:
                say("The dog is following again.")
            last_problem = problem
            if reading is not None and now - said_at >= SAY_EVERY_S:
                said_at = now
                say(f"drone roll {reading[0]:+4.0f}° pitch {reading[1]:+4.0f}°   "
                    f"dog roll {target[0]:+5.1f}° pitch {target[1]:+5.1f}°")
            sleep(max(0.0, period - (clock() - now)))
    finally:
        for _ in range(3):                    # make sure the level command lands
            if dog.tilt(0.0, 0.0).get("ok"):
                break
            sleep(0.1)
        say("Dog levelled.")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="The dog leans the way you tilt the drone.")
    p.add_argument("--gain", type=float, default=1.0,
                   help="dog degrees per drone degree (default 1)")
    p.add_argument("--no-pitch", action="store_true", help="side to side only")
    p.add_argument("--flip-roll", action="store_true", help="dog leans the other way side to side")
    p.add_argument("--flip-pitch", action="store_true", help="dog leans the other way front to back")
    network.add_args(p)
    args = p.parse_args(argv)
    net = network.from_args(args)

    dog = XgoLink(net.pi_url, timeout_s=1.0)
    stats = dog.read()
    if not stats.get("ok"):
        print(f"The dog's server isn't answering at {net.pi_url}. Start the dog first "
              f"({stats.get('error', 'no reply')}).")
        return 1
    drone = DroneTilt(net.drone)
    try:
        drone.connect()
    except Exception as exc:
        drone.close()
        print(f"The drone didn't answer at {net.drone} ({exc}).")
        return 1
    mirror = TiltMirror(gain=args.gain, flip_roll=args.flip_roll,
                        flip_pitch=args.flip_pitch, pitch=not args.no_pitch)
    print("Tilt the drone by hand: the dog leans the same way. Ctrl+C to stop.", flush=True)
    try:
        run(drone, dog, mirror)
    except KeyboardInterrupt:
        pass
    finally:
        drone.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
