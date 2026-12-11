"""
Where the drone and the dog are on the network.

Purpose:
    One place for the two robots' addresses, so the bridge and every script agree.
    Scripts call ``add_args`` to get ``--net`` / ``--drone`` / ``--pi`` and
    ``from_args`` to turn those into a ``Network``.

Layouts:
    - ``router`` (default, since 1 Dec 2026): laptop, dog and drone all join the
      GL.iNet travel router, one LAN ``192.168.8.0/24`` with no internet. The drone
      is in station mode (SDK ``ap <ssid> <password>``); its video came through there
      on 7 Dec 2026, so both cameras can run on the router. No Tailscale and no ``routes apply`` needed.
    - ``direct``: the laptop joins the drone's own ``TELLO-…`` / ``RMTT-…`` Wi-Fi
      (drone at ``192.168.10.1``, camera works); the dog is reached over Tailscale,
      which needs a second connection with internet (see ``README.md``).
    - ``split``: fallback if station-mode video is unreliable. The drone is back on its own Wi-Fi and the laptop's Wi-Fi joins it; the dog stays on the travel
      router and the laptop reaches it with a USB Ethernet cable in the router's LAN
      port. Two separate subnets (``192.168.10.0/24`` on Wi-Fi, ``192.168.8.0/24`` on
      the cable), so the Mac routes each robot out the right port by itself.

    The router hands out addresses by DHCP, so they can change after a reboot.
    When one stops answering, find the robot by MAC in the router's client list
    (``http://192.168.8.1``) and pass ``--drone`` / ``--pi``. The XGO repo's
    ``docs/NETWORKING.md`` has the MACs and the full write-up.

Exports:
    - Network: ``drone`` host and ``pi_url``.
    - LAYOUTS, DEFAULT_LAYOUT, resolve, add_args, from_args.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from urllib.parse import urlsplit

PI_PORT = 8080  # the Pi's `python3 main.py stream` server


@dataclass(frozen=True)
class Network:
    """Addresses for one session.

    :param drone: Host the Tello SDK UDP commands go to (port 8889).
    :param pi_url: Base URL of the dog's HTTP server, no trailing slash.
    """

    drone: str
    pi_url: str


LAYOUTS: dict[str, Network] = {
    "router": Network(drone="192.168.8.189", pi_url=f"http://192.168.8.228:{PI_PORT}"),
    "direct": Network(drone="192.168.10.1", pi_url=f"http://100.74.30.90:{PI_PORT}"),
    "split": Network(drone="192.168.10.1", pi_url=f"http://192.168.8.228:{PI_PORT}"),
}
DEFAULT_LAYOUT = "router"
# Short names for people (the robot console shows these).
LABELS = {"router": "Travel router", "direct": "Drone's own Wi-Fi",
          "split": "Drone Wi-Fi + cable"}


def normalise_pi_url(text: str) -> str:
    """Accept ``192.168.8.228``, ``host:port`` or a full URL; return ``scheme://host:port``.

    :param text: What the user typed.
    :returns: URL with a scheme and a port and no trailing slash.
    """

    text = text.strip().rstrip("/")
    if "://" not in text:
        text = "http://" + text
    if urlsplit(text).port is None:
        text = f"{text}:{PI_PORT}"
    return text


def resolve(layout: str | None = None, drone: str | None = None,
            pi: str | None = None) -> Network:
    """Pick a layout, then apply any explicit addresses on top.

    :param layout: Key of ``LAYOUTS``; ``None`` means ``DEFAULT_LAYOUT``.
    :param drone: Drone host overriding the layout's.
    :param pi: Dog address or URL overriding the layout's.
    :raises ValueError: Unknown layout.
    """

    name = layout or DEFAULT_LAYOUT
    if name not in LAYOUTS:
        raise ValueError(f"unknown network layout {name!r}; choose from {', '.join(LAYOUTS)}")
    base = LAYOUTS[name]
    return Network(drone=(drone or base.drone).strip(),
                   pi_url=normalise_pi_url(pi) if pi else base.pi_url)


def add_args(parser: argparse.ArgumentParser, drone: bool = True, dog: bool = True,
             default: str | None = None) -> None:
    """Add ``--net`` plus ``--drone`` and/or ``--pi`` to a script's parser.

    :param parser: The script's parser.
    :param drone: The script talks to the drone.
    :param dog: The script talks to the dog.
    :param default: This script's layout when ``--net`` is left out (``None`` =
        ``DEFAULT_LAYOUT``), e.g. ``"direct"`` for the camera, which needs AP mode.
    """

    layouts = "; ".join(f"{k}: drone {v.drone}, dog {v.pi_url}" for k, v in LAYOUTS.items())
    parser.add_argument("--net", choices=sorted(LAYOUTS), default=default,
                        help=f"network layout (default {default or DEFAULT_LAYOUT}). {layouts}")
    if drone:
        parser.add_argument("--drone", metavar="HOST",
                            help="drone address, overriding --net (e.g. 192.168.8.189)")
    if dog:
        parser.add_argument("--pi", metavar="URL",
                            help="dog's web server, overriding --net (e.g. 192.168.8.228 or "
                                 f"http://100.74.30.90:{PI_PORT})")


def from_args(args: argparse.Namespace) -> Network:
    """``Network`` for parsed ``add_args`` options (missing ones fall back to the layout).

    :param args: Parsed arguments.
    """

    return resolve(getattr(args, "net", None), getattr(args, "drone", None),
                   getattr(args, "pi", None))
