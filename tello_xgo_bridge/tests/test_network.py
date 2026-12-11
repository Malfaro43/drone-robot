"""Tests for where the bridge looks for the drone and the dog (no hardware)."""

from __future__ import annotations

import argparse
import sys
import types
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tello_xgo_bridge import network
from tello_xgo_bridge.robot_bridge import TelloXgoBridge
from tello_xgo_bridge.tello_link import TelloLink


def parse(argv: list[str], **kw) -> network.Network:
    p = argparse.ArgumentParser()
    network.add_args(p, **kw)
    return network.from_args(p.parse_args(argv))


def test_default_is_the_router_lan() -> None:
    net = network.resolve()
    assert net == network.LAYOUTS["router"]
    assert net.drone == "192.168.8.189"
    assert net.pi_url == "http://192.168.8.228:8080"


def test_direct_layout_is_the_drone_wifi_plus_tailscale() -> None:
    net = parse(["--net", "direct"])
    assert net.drone == "192.168.10.1"
    assert net.pi_url == "http://100.74.30.90:8080"


def test_split_layout_is_drone_wifi_plus_dog_on_the_router_cable() -> None:
    net = parse(["--net", "split"])
    assert net.drone == "192.168.10.1"                       # drone's own Wi-Fi (video)
    assert net.pi_url == network.LAYOUTS["router"].pi_url    # dog still on the router
    assert set(network.LABELS) == set(network.LAYOUTS)       # every layout has a name


def test_flags_override_the_layout() -> None:
    net = parse(["--net", "direct", "--drone", "192.168.8.50", "--pi", "http://10.0.0.9:9000/"])
    assert net == network.Network("192.168.8.50", "http://10.0.0.9:9000")


@pytest.mark.parametrize("given, url", [
    ("192.168.8.230", "http://192.168.8.230:8080"),
    ("192.168.8.230:9000", "http://192.168.8.230:9000"),
    ("http://192.168.8.230", "http://192.168.8.230:8080"),
    ("https://dog.example:443/", "https://dog.example:443"),
])
def test_pi_accepts_a_bare_address(given: str, url: str) -> None:
    assert network.resolve(pi=given).pi_url == url


def test_scripts_can_leave_out_a_robot() -> None:
    p = argparse.ArgumentParser()
    network.add_args(p, drone=False)
    with pytest.raises(SystemExit):
        p.parse_args(["--drone", "1.2.3.4"])
    net = network.from_args(p.parse_args(["--pi", "1.2.3.4"]))
    assert net.drone == network.LAYOUTS["router"].drone   # untouched default


def test_a_script_can_pick_its_own_default_layout() -> None:
    assert parse([], default="direct") == network.LAYOUTS["direct"]
    assert parse(["--net", "router"], default="direct") == network.LAYOUTS["router"]


def test_unknown_layout_is_refused() -> None:
    with pytest.raises(SystemExit):
        parse(["--net", "school"])
    with pytest.raises(ValueError):
        network.resolve("school")


def test_tello_link_connects_to_its_host(monkeypatch: pytest.MonkeyPatch) -> None:
    """djitellopy files replies under the sender's address, so Tello() with the default
    192.168.10.1 never hears a drone at 192.168.8.189: open() must pass the host."""
    made: list[str] = []

    class FakeTello:
        def __init__(self, host: str = "192.168.10.1") -> None:
            made.append(host)

        def send_command_with_return(self, command: str, timeout: int = 7) -> str:
            return "ok"

        def connect(self) -> None:
            pass

        def set_speed(self, speed: int) -> None:
            pass

    monkeypatch.setitem(sys.modules, "djitellopy", types.SimpleNamespace(Tello=FakeTello))
    TelloLink("192.168.8.189").open()
    TelloLink().open()
    assert made == ["192.168.8.189", network.LAYOUTS["router"].drone]


def test_read_only_drone_refuses_everything_that_moves() -> None:
    from tello_xgo_bridge.readonly import READ_ONLY, WITH_VIDEO, MotionRefused, guard

    class Drone:
        def __init__(self) -> None:
            self.sent: list[str] = []

        def send_command_with_return(self, command: str, timeout: int = 7) -> str:
            self.sent.append(command)
            return "ok"

    moves = ["takeoff", "land", "go 20 0 0 30", "rc 0 0 0 0", "motoron", "emergency",
             "up 20", "cw 90", "flip l", "throwfly", "ap GL x", "EXT mled l r 2.5 hi"]
    video = ["streamon", "streamoff", "setbitrate 2", "setresolution low", "setfps middle"]
    for allow, extra in ((READ_ONLY, []), (WITH_VIDEO, video)):
        drone = guard(Drone(), allow)
        for cmd in moves + (video if allow is READ_ONLY else ["setbitrate 9", "setfps 30"]):
            with pytest.raises(MotionRefused):
                drone.send_command_with_return(cmd)
        for cmd in ["command", "battery?", "wifi?", "EXT led 0 255 0", *extra]:
            drone.send_command_with_return(cmd)
        assert drone.sent == ["command", "battery?", "wifi?", "EXT led 0 255 0", *extra]


def test_camera_page_wraps_the_drone_read_only() -> None:
    source = (ROOT / "tello_camera_stream.py").read_text()
    assert "guard(Tello(host), WITH_VIDEO" in source
    assert "get_frame_read" not in source     # its own TelloVideo reader, which recovers


def test_bridge_defaults_and_overrides() -> None:
    bridge = TelloXgoBridge()
    assert bridge.tello.host == network.LAYOUTS["router"].drone
    assert bridge.xgo.base_url == network.LAYOUTS["router"].pi_url
    bridge = TelloXgoBridge(pi_url="http://100.74.30.90:8080", tello_host="192.168.10.1")
    assert (bridge.tello.host, bridge.xgo.base_url) == ("192.168.10.1", "http://100.74.30.90:8080")
    net = network.LAYOUTS["direct"]
    bridge = TelloXgoBridge.from_network(net)
    assert (bridge.tello.host, bridge.xgo.base_url) == (net.drone, net.pi_url)
