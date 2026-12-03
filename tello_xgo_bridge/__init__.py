"""
Laptop bridge: one Python object for the Tello and the XGO.

First-day orientation / Purpose:
    Your laptop sits between the drone and the dog. ``TelloXgoBridge`` is the
    single import you use in homework code: it exposes ``.tello`` and ``.xgo``
    as peers. Each peer has ``read()`` for facts and ``write()`` for one
    instruction. You do not call ``djitellopy`` or ``urllib`` from homework;
    this package hides them.

    Where the robots are lives in ``network.py``. By default (``router``) the
    laptop, dog and drone share the travel router's LAN, so one Wi-Fi reaches
    both. The older ``direct`` layout (drone's own Wi-Fi + Tailscale dog) needs
    two network paths and the ``routes`` helper; see ``README.md``.

Core loop / mental model:
    1. Laptop, Pi and drone on the travel router (``README.md``).
    2. On the Pi: ``python3 main.py stream`` so ``:8080`` serves ``/stats`` and ``/command``.
    3. In Python on the laptop::

           bridge = TelloXgoBridge()   # or pi_url=..., tello_host=...
           bridge.open()
           bridge.tello.read()
           bridge.xgo.write(walk=0, yaw=0)
           bridge.close()

    4. Do not run ``tello_camera_stream.py`` at the same time (one Tello controller).

Key terms / vocabulary:
    - Bridge: This laptop process, not the drone radio and not the router.
    - ``pi_url``: Base URL for the dog's HTTP server (``http://192.168.8.228:8080``
      on the router, the ``100.x`` Tailscale IP in the ``direct`` layout).
    - ``tello_host``: The drone's address (``192.168.8.189`` / ``192.168.10.1``).
    - ``read`` / ``write``: Shared verbs on both peers; payloads differ by robot.
    - Route split (``direct`` only): drone traffic on Wi-Fi, internet on Ethernet.

Important invariants / boundaries:
    - Gait hardware is on the Pi. ``xgo.write`` POSTs JSON; it does not load ``xgolib`` on Windows.
    - Camera MJPEG is **not** relayed here (YAGNI).
    - Route tools live in ``tello_xgo_bridge.routes``; they are not re-exported here.

Read order:
    1. ``README.md`` — interface first, then the network lesson.
    2. ``robot_bridge.py`` — ``TelloXgoBridge`` session.
    3. ``network.py`` — the two layouts and the ``--net/--drone/--pi`` options.
    4. ``tello_link.py`` / ``xgo_link.py`` — per-robot I/O.
    5. ``routes/`` — only for the ``direct`` layout.

Exports:
    - TelloXgoBridge: Public session with ``.tello`` and ``.xgo``.
    - network: Addresses module (``network.from_args(args)`` in scripts).
"""

from . import network
from .robot_bridge import TelloXgoBridge

__all__ = ["TelloXgoBridge", "network"]
