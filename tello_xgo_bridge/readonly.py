"""
A drone that physically cannot move: an allowlist guard for no-flight tools.

Purpose:
    Tools that only talk to the drone (``scripts/comm_check.py``, the camera page
    ``tello_camera_stream.py``) wrap their ``djitellopy.Tello`` with ``guard``. Every
    SDK command then passes an allowlist before it is sent; anything else (takeoff,
    land, go, rc, motoron, emergency, flip ...) raises ``MotionRefused`` and never
    reaches the drone. That makes "this tool can't spin the propellers" true by
    construction, not just by reading today's code.

Exports:
    - MotionRefused, guard, READ_ONLY, WITH_VIDEO.
"""

from __future__ import annotations

import re
from typing import Any

# SDK mode, read queries ("battery?", "wifi?"...), and the top LED of the expansion board.
READ_ONLY = re.compile(r"^(command|[a-z]+\?|EXT led \d{1,3} \d{1,3} \d{1,3})$")
# ... plus turning the camera stream on and off, and its quality (bitrate 0-5 Mbps,
# 480p/720p, 5/15/30 fps): a lower bitrate keeps the drone's Wi-Fi from overflowing.
WITH_VIDEO = re.compile(r"^(command|streamon|streamoff|[a-z]+\?|EXT led \d{1,3} \d{1,3} \d{1,3}"
                        r"|setbitrate [0-5]|setresolution (low|high)|setfps (low|middle|high))$")


class MotionRefused(RuntimeError):
    """A command outside the allowlist was about to be sent to the drone."""


def guard(drone: Any, allow: re.Pattern = READ_ONLY, who: str = "this tool") -> Any:
    """Make ``drone`` refuse every SDK command ``allow`` doesn't match.

    djitellopy routes every command (``connect``, ``takeoff``, ``send_rc_control`` ...)
    through these two methods, so guarding them covers all of its helpers.

    :param drone: A ``djitellopy.Tello`` (or a test double).
    :param allow: Pattern a whole command must match.
    :param who: Name used in the error message.
    :returns: The same drone, guarded.
    """

    for name in ("send_command_with_return", "send_command_without_return"):
        original = getattr(drone, name, None)
        if original is None:
            continue

        def safe(command, *args, _original=original, **kwargs):
            if not allow.match(str(command).strip()):
                raise MotionRefused(f"{who} refuses to send {command!r} to the drone")
            return _original(command, *args, **kwargs)

        setattr(drone, name, safe)
    return drone
