"""The camera page's video reader keeps going through lost packets and gaps (no hardware)."""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import pytest

av = pytest.importorskip("av")

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tello_camera_stream import TelloVideo  # noqa: E402


DECODED: list = []


class Frame:
    def __init__(self, n):
        self.n = n

    def to_ndarray(self, format):
        assert format == "bgr24"            # OpenCV wants BGR, PyAV defaults to RGB
        DECODED.append(self.n)
        return self.n


class Packet:
    def __init__(self, n):
        self.n = n

    def decode(self):
        if self.n == "bad":
            raise av.InvalidDataError(1094995529, "Invalid data found when processing input")
        return [Frame(self.n)]


class Container:
    """Yields packets, then ends the way PyAV does when the drone goes quiet."""

    def __init__(self, items, end=OSError("timed out")):
        self.items, self.end, self.closed = items, end, False
        self.streams = type("S", (), {"video": ["v"]})()

    def demux(self, stream):
        for item in self.items:
            yield Packet(item)
        if self.end:
            raise self.end

    def close(self):
        self.closed = True


def newest_after(video, last, timeout=3.0):
    """Newest frame once ``last`` has been decoded (only the newest is kept)."""
    seen, frame, deadline = 0, None, time.monotonic() + timeout
    while frame != last and time.monotonic() < deadline:
        seen, frame = video.wait_next(seen, 0.1)
    return frame


def test_skips_bad_packets_and_restarts_after_a_gap() -> None:
    opened = [Container([1, "bad", 2]), Container([3, 4])]
    gate = threading.Event()

    def opener():
        if opened:
            return opened.pop(0)
        gate.wait(5)                          # nothing more to show: idle until closed
        raise OSError("closed")

    restarts, said = [], []
    DECODED.clear()
    video = TelloVideo(lambda: restarts.append(1), opener=opener, say=said.append).start()
    try:
        newest = newest_after(video, 4)
    finally:
        gate.set()
        video.close()
    assert newest == 4
    assert DECODED == [1, 2, 3, 4]            # the bad packet was skipped, not fatal
    assert restarts                           # streamon re-sent after the first gap
    assert said[0].startswith("Drone video stopped (timed out)")
    assert "Drone video is back." in said


def test_failed_opens_report_once() -> None:
    calls = []

    def opener():
        calls.append(1)
        raise OSError("no video")

    said = []
    video = TelloVideo(lambda: None, opener=opener, say=said.append).start()
    time.sleep(1.3)                           # a few attempts, 0.5 s apart
    video.close()
    assert len(calls) >= 2
    assert said == ["Drone video stopped (no video); restarting it ..."]


def test_stats_report_frame_rate_and_restarts() -> None:
    gate = threading.Event()
    opened = [Container(list(range(1, 6)), end=None)]

    def opener():
        if opened:
            return opened.pop(0)
        gate.wait(5)
        raise OSError("closed")

    video = TelloVideo(lambda: None, opener=opener, say=lambda _m: None)
    assert video.stats() == {"fps": 0.0, "age_s": None, "frames": 0, "restarts": 0}
    video.start()
    try:
        assert newest_after(video, 5) == 5
        stats = video.stats()
    finally:
        gate.set()
        video.close()
    assert stats["frames"] == 5 and stats["age_s"] is not None and stats["age_s"] < 3


def test_hot_drone_is_reported_once(capsys) -> None:
    from tello_camera_stream import HOT_C, TelloTelemetryPoller

    poller = TelloTelemetryPoller.__new__(TelloTelemetryPoller)   # no thread, no drone
    poller._hot = False
    for t in (HOT_C - 10, HOT_C + 2, HOT_C + 5, HOT_C - 1, HOT_C + 3, HOT_C - 20, HOT_C):
        poller._check_heat(t)
    said = capsys.readouterr().out
    assert said.count("Drone is very hot") == 2    # once, then again after it cooled down


def test_video_quality_is_router_safe_by_default() -> None:
    from tello_camera_stream import video_quality

    router = {"setbitrate": "2", "setresolution": "low", "setfps": "middle"}
    assert video_quality(None, None, None, host="192.168.8.189") == router
    assert video_quality(None, None, None, host="192.168.10.1") == {}      # own Wi-Fi: as is
    assert video_quality("4", "720p", None, host="192.168.8.189") == {
        "setbitrate": "4", "setresolution": "high", "setfps": "middle"}  # flags win
