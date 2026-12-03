"""Communication check: can this laptop talk to the dog and the drone? Nothing moves.

Runs in stages and says what to fix at the first thing that's wrong:

  1. laptop   which address the laptop uses toward each robot (same network?), and
              whether this terminal can reach the local network at all;
  2. dog      ping, SSH port 22, web server port 8080, GET /stats (battery, heading), and
              POST /command with a body that has no walk/yaw: the Pi must refuse it with
              400, which proves the command path is live without moving anything;
  3. drone    ping, SDK mode ("command"), the state stream (battery, temperature,
              height), and a query ("battery?") for the command round trip;
  4. both     N rounds asking both robots at the same time, with timings.

    .venv/bin/python scripts/comm_check.py                  # both robots, router layout
    .venv/bin/python scripts/comm_check.py --no-drone       # dog only
    .venv/bin/python scripts/comm_check.py --no-dog         # drone only
    .venv/bin/python scripts/comm_check.py --net direct     # drone's own Wi-Fi + Tailscale dog
    .venv/bin/python scripts/comm_check.py --pi 192.168.8.231 --drone 192.168.8.190
    .venv/bin/python scripts/comm_check.py --led --rounds 20   # drone top LED green/red per round

No motion, by construction:
  - the drone is wrapped so it can only send "command", read queries ending in "?" and
    "EXT led ..." (the top LED); anything else (takeoff, go, rc, motoron ...) raises
    before it is sent. It never takes off and the motors never start.
  - the dog only gets GET /stats and one POST /command without walk/yaw, which the Pi
    rejects before it reaches the motors. Starting `main.py stream` on the Pi does stand
    the dog up; that is a separate step (docs/HARDWARE_DAY.md step 1), not this script.

On macOS run it from Apple Terminal: a terminal without the Local Network permission
(Ghostty here) silently loses traffic to both robots even though ping works. From any
other terminal, `scripts/in_terminal.sh scripts/comm_check.py` opens it in Apple Terminal.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import platform
import re
import socket
import statistics
import subprocess
import sys
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from urllib.parse import urlsplit

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))  # repo root

from tello_xgo_bridge import network  # noqa: E402

HTTP_TIMEOUT = 3.0
PROBE_BODY = {"probe": "comm_check: no walk/yaw, the Pi must refuse this"}
# The only SDK commands this script may send. No takeoff, go, rc, motoron, emergency ...
SAFE_DRONE_COMMAND = re.compile(r"^(command|[a-z]+\?|EXT led \d{1,3} \d{1,3} \d{1,3})$")
GREEN, RED, OFF = (0, 255, 0), (255, 0, 0), (0, 0, 0)


class MotionRefused(RuntimeError):
    """A command outside the read-only allowlist was about to be sent to the drone."""


@dataclass
class Check:
    name: str
    ok: bool | None          # True pass, False fail, None information only
    detail: str = ""
    hint: str = ""
    robot: str = ""          # laptop / dog / drone / both (filled in by Report.add)


@dataclass
class Report:
    checks: list[Check] = field(default_factory=list)
    section: str = ""
    # Machine-readable facts per robot, for --json (the robot console's status cards).
    facts: dict = field(default_factory=lambda: {"laptop": {}, "dog": {}, "drone": {}})

    def add(self, check: Check, say=print) -> Check:
        check.robot = check.robot or self.section
        self.checks.append(check)
        mark = {True: " ok ", False: "FAIL", None: "info"}[check.ok]
        say(f"  {mark}  {check.name}" + (f": {check.detail}" if check.detail else ""))
        if check.hint and check.ok is not True:
            say(f"        -> {check.hint}")
        return check

    @property
    def failed(self) -> bool:
        return any(c.ok is False for c in self.checks)

    def as_json(self, net: network.Network, layout: str) -> dict:
        return {"ok": not self.failed, "layout": layout,
                "network": {"drone": net.drone, "pi_url": net.pi_url},
                "robots": self.facts,
                "checks": [{"robot": c.robot, "name": c.name, "ok": c.ok, "detail": c.detail,
                            "hint": c.hint} for c in self.checks]}


# ---- small network helpers -------------------------------------------------------------
def source_address(host: str) -> str | None:
    """The laptop address the OS would use toward ``host`` (a UDP connect sends nothing)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((host, 9))
        return s.getsockname()[0]
    except OSError:
        return None
    finally:
        s.close()


def is_lan_ip(host: str) -> bool:
    """A private, non-loopback IP literal (where 'same /24' is a meaningful check)."""
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return False
    return ip.is_private and not ip.is_loopback


def same_subnet(a: str, b: str, prefix: int = 24) -> bool:
    try:
        return (ipaddress.ip_network(f"{a}/{prefix}", strict=False)
                == ipaddress.ip_network(f"{b}/{prefix}", strict=False))
    except ValueError:
        return False


def ping(host: str) -> float | None:
    """One ICMP echo; milliseconds, or None for no reply."""
    system = platform.system()
    if system == "Windows":
        cmd = ["ping", "-n", "1", "-w", "2000", host]
    elif system == "Darwin":
        cmd = ["ping", "-c", "1", "-t", "2", host]
    else:
        cmd = ["ping", "-c", "1", "-W", "2", host]
    t0 = time.monotonic()
    try:
        done = subprocess.run(cmd, capture_output=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return None
    return 1000 * (time.monotonic() - t0) if done.returncode == 0 else None


def port_open(host: str, port: int, timeout: float = 2.0) -> bool | None:
    """True open, False refused (host up, nothing listening), None no answer."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except ConnectionRefusedError:
        return False
    except OSError:
        return None


def http(method: str, url: str, body: dict | None = None,
         timeout: float = HTTP_TIMEOUT) -> tuple[int | None, dict | None, float, str]:
    """(status, json or None, ms, error text). Status None = no HTTP answer at all."""
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    t0 = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            status, raw, err = resp.status, resp.read(), ""
    except urllib.error.HTTPError as exc:
        status, raw, err = exc.code, exc.read(), ""
    except (urllib.error.URLError, OSError) as exc:
        return None, None, 1000 * (time.monotonic() - t0), str(getattr(exc, "reason", exc))
    ms = 1000 * (time.monotonic() - t0)
    try:
        return status, json.loads(raw.decode("utf-8")), ms, err
    except ValueError:
        return status, None, ms, "reply wasn't JSON"


LOCAL_NETWORK_HINT = ("The robot answers ping, but macOS is blocking this terminal from the "
                      "local network. Start from Apple Terminal (./robot-console does this), "
                      "or allow the terminal in System Settings > Privacy & Security > "
                      "Local Network.")

JOIN_HINT = {
    "router": "Join the travel router's Wi-Fi, GL-SFT1200-501-5G, or plug into its LAN port.",
    "direct": "Join the drone's own Wi-Fi (TELLO-… or RMTT-…).",
}


# ---- laptop ----------------------------------------------------------------------------
def check_laptop(net: network.Network, want_dog: bool, want_drone: bool, report: Report,
                 say=print, layout: str = network.DEFAULT_LAYOUT) -> None:
    say("Laptop")
    report.section = "laptop"
    join = JOIN_HINT.get(layout, JOIN_HINT[network.DEFAULT_LAYOUT])
    targets = []
    if want_dog:
        targets.append(("dog", urlsplit(net.pi_url).hostname or ""))
    if want_drone:
        targets.append(("drone", net.drone))
    for name, host in targets:
        src = source_address(host)
        report.facts["laptop"][f"address_to_{name}"] = src
        if src is None:
            report.add(Check(f"route to the {name} ({host})", False, "no route",
                             "This laptop isn't on any network that reaches the robots. " + join),
                       say)
        elif is_lan_ip(host) and not same_subnet(src, host):
            report.add(Check(f"route to the {name} ({host})", False,
                             f"laptop is on {src}, not on the {name}'s network",
                             "This laptop is on a different network from the robots. " + join),
                       say)
        else:
            report.add(Check(f"route to the {name} ({host})", True, f"laptop uses {src}"), say)


# ---- dog -------------------------------------------------------------------------------
def check_dog(pi_url: str, report: Report, say=print) -> bool:
    """Returns True when GET /stats works (the rounds can use the dog)."""
    host = urlsplit(pi_url).hostname or ""
    port = urlsplit(pi_url).port or network.PI_PORT
    say(f"Dog ({pi_url})")
    report.section = "dog"
    facts = report.facts["dog"]
    facts.update(checked=True, address=pi_url, reachable=False)
    ping_ms = ping(host)
    facts["ping_ms"] = ping_ms
    report.add(Check("ping", None if ping_ms is None else True,
                     "no reply" if ping_ms is None else f"{ping_ms:.0f} ms",
                     "The dog is off, on another network, or has a new address."), say)
    ssh = port_open(host, 22)
    facts["ssh"] = ssh
    report.add(Check("SSH port 22", None,
                     {True: "open", False: "refused", None: "no answer"}[ssh]), say)
    web = port_open(host, port)
    facts["web_server"] = web
    if web is not True:
        if web is False or ssh:
            hint = ("The dog is on but not started. Use Start the dog in the robot console, "
                    "or on the Pi run python3 main.py stream in scripts/xgo_robot. It stands up.")
        elif ping_ms is not None:
            hint = LOCAL_NETWORK_HINT
        else:
            hint = ("Nothing answers at the dog's address. Check it's on. If the router gave it "
                    "a new address, find D8:3A:DD:62:FA:69 in the client list at "
                    "http://192.168.8.1 and enter it under Addresses (--pi).")
        report.add(Check(f"web server port {port}", False,
                         "refused" if web is False else "no answer", hint), say)
        return False
    report.add(Check(f"web server port {port}", True, "open"), say)

    status, body, ms, err = http("GET", f"{pi_url}/stats")
    if status != 200 or not body or not body.get("ok"):
        why = err or (body or {}).get("error") or f"HTTP {status}"
        report.add(Check("GET /stats", False, why,
                         "The dog is started but can't read its motors. Restart it with "
                         "telemetry on, and check nothing else (like the startup menu) uses "
                         "the motor port: Dog health shows what does."), say)
        return False
    yaw = ((body.get("imu") or {}).get("rotation") or {}).get("yaw")
    battery = body.get("battery_percent")
    facts.update(reachable=True, stats_ms=round(ms), battery=battery, heading=yaw)
    report.add(Check("GET /stats", True, f"{ms:.0f} ms, battery {battery}%, heading {yaw}"), say)
    if isinstance(battery, (int, float)) and 0 < battery < 25:
        report.add(Check("dog battery", None, f"{battery}%", "Charge it before walking."), say)

    status, body, ms, err = http("POST", f"{pi_url}/command", PROBE_BODY)
    facts["command_path"] = status == 400
    if status == 400:
        report.add(Check("POST /command", True, f"{ms:.0f} ms, refused the no-walk/yaw probe as "
                         "it should (nothing moved)"), say)
    elif status in (404, 405, 501):
        report.add(Check("POST /command", False, f"HTTP {status}",
                         "The dog's code is too old to take commands. Update its checkout "
                         "(git pull on the Pi; docs/HARDWARE_DAY.md step 1)."), say)
    elif status == 503:
        report.add(Check("POST /command", False, (body or {}).get("error", "HTTP 503"),
                         "The dog isn't taking commands yet. Give it a few seconds after "
                         "starting; if it stays this way, restart it with telemetry on."), say)
    else:
        report.add(Check("POST /command", False, err or f"unexpected HTTP {status} {body}",
                         "The dog answered in an unexpected way. Check its code version "
                         "before sending real commands."), say)
    return True


# ---- drone -----------------------------------------------------------------------------
def guard(drone):
    """Make ``drone`` refuse every SDK command outside the read-only allowlist."""
    for name in ("send_command_with_return", "send_command_without_return"):
        original = getattr(drone, name, None)
        if original is None:
            continue

        def safe(command, *args, _original=original, **kwargs):
            if not SAFE_DRONE_COMMAND.match(str(command).strip()):
                raise MotionRefused(f"comm_check refuses to send {command!r} to the drone")
            return _original(command, *args, **kwargs)

        setattr(drone, name, safe)
    return drone


def make_tello(host: str):
    from djitellopy import Tello
    import logging
    Tello.LOGGER.setLevel(logging.CRITICAL)   # this script reports failures itself
    return Tello(host, retry_count=1)


def drone_reading(drone) -> dict:
    return {"battery": drone.get_battery(), "temp": drone.get_highest_temperature(),
            "height": drone.get_height(), "tof": drone.get_distance_tof()}


def check_drone(host: str, report: Report, tello_factory=make_tello, say=print):
    """Returns the connected, guarded drone, or None."""
    say(f"Drone ({host})")
    report.section = "drone"
    facts = report.facts["drone"]
    facts.update(checked=True, address=host, reachable=False)
    ping_ms = ping(host)
    facts["ping_ms"] = ping_ms
    report.add(Check("ping", None, "no reply" if ping_ms is None else f"{ping_ms:.0f} ms"), say)
    try:
        drone = guard(tello_factory(host))
    except ImportError:
        report.add(Check("djitellopy", False, "not installed",
                         ".venv/bin/pip install -r requirements.txt"), say)
        return None
    t0 = time.monotonic()
    try:
        drone.connect()
    except MotionRefused:
        raise
    except Exception as exc:
        if ping_ms is not None:     # it's there, but this program hears nothing back
            hint = (LOCAL_NETWORK_HINT + " Also check nothing else is using the drone, "
                    "like the drone camera.")
        else:
            hint = ("No drone at this address. Check it's on. On the travel router it's listed "
                    "as Unknown (48:1C:B9:98:FB:35) at http://192.168.8.1; enter a new address "
                    "under Addresses (--drone). After a reset it's back on its own Wi-Fi: "
                    "switch to Drone's own Wi-Fi (--net direct).")
        detail = ("no reply" if "Did not receive a response" in str(exc) else str(exc))
        report.add(Check('SDK mode ("command")', False, detail, hint), say)
        try:
            drone.end()
        except Exception:
            pass
        return None
    sdk_ms = 1000 * (time.monotonic() - t0)
    report.add(Check('SDK mode ("command")', True, f"{sdk_ms:.0f} ms"), say)
    r = drone_reading(drone)
    facts.update(reachable=True, sdk_ms=round(sdk_ms), **r)
    report.add(Check("state stream", True, f"battery {r['battery']}%, temp {r['temp']}C, "
                     f"height {r['height']} cm, floor distance {r['tof']} cm"), say)
    if isinstance(r["battery"], int) and r["battery"] < 25:
        report.add(Check("drone battery", None, f"{r['battery']}%", "Charge it before flying."),
                   say)
    t0 = time.monotonic()
    try:
        answer = drone.send_read_command("battery?")
        facts["query_ms"] = round(1000 * (time.monotonic() - t0))
        report.add(Check('query "battery?"', True,
                         f"{facts['query_ms']} ms, answer {answer.strip()}"), say)
    except MotionRefused:
        raise
    except Exception as exc:
        report.add(Check('query "battery?"', False, str(exc),
                         "The drone connected, then stopped answering: weak Wi-Fi, or another "
                         "program is using it."), say)
    return drone


def set_led(drone, rgb, state: dict, say=print) -> None:
    if state.get("led_broken"):
        return
    try:
        drone.send_expansion_command("led {} {} {}".format(*rgb))
    except MotionRefused:
        raise
    except Exception as exc:
        state["led_broken"] = True
        say(f"  (LED command failed: {exc}; continuing without the LED)")


# ---- both at once ----------------------------------------------------------------------
def one_round(pool, pi_url: str | None, drone) -> dict:
    """Ask both robots at the same time. Each entry: (ok, ms, detail)."""

    def dog():
        status, body, ms, err = http("GET", f"{pi_url}/stats")
        ok = status == 200 and bool(body) and bool(body.get("ok"))
        return ok, ms, "" if ok else (err or (body or {}).get("error") or f"HTTP {status}")

    def drone_q():
        t0 = time.monotonic()
        try:
            answer = drone.send_read_command("battery?").strip()
            return True, 1000 * (time.monotonic() - t0), f"battery {answer}%"
        except MotionRefused:
            raise
        except Exception as exc:
            return False, 1000 * (time.monotonic() - t0), str(exc)

    jobs = {}
    if pi_url:
        jobs["dog"] = pool.submit(dog)
    if drone is not None:
        jobs["drone"] = pool.submit(drone_q)
    return {k: f.result() for k, f in jobs.items()}


def run_rounds(rounds: int, interval: float, pi_url: str | None, drone, led: bool,
               report: Report, say=print, sleep=time.sleep) -> None:
    who = " + ".join(n for n, on in (("dog", pi_url), ("drone", drone is not None)) if on)
    say(f"Both at once ({who}), {rounds} rounds")
    report.section = "both"
    times: dict[str, list[float]] = {}
    passed = 0
    led_state: dict = {}
    with ThreadPoolExecutor(max_workers=2) as pool:
        for n in range(1, rounds + 1):
            result = one_round(pool, pi_url, drone)
            ok = all(r[0] for r in result.values())
            passed += ok
            parts = []
            for name, (r_ok, ms, detail) in result.items():
                if r_ok:
                    times.setdefault(name, []).append(ms)
                    parts.append(f"{name} {ms:.0f} ms")
                else:
                    parts.append(f"{name} FAILED ({detail})")
            say(f"    round {n}: " + ", ".join(parts) + ("" if ok else "   <-- failed"))
            if led and drone is not None:
                set_led(drone, GREEN if ok else RED, led_state, say)
            if n < rounds:
                sleep(interval)
    if led and drone is not None:
        set_led(drone, OFF, led_state, say)
    for name, v in times.items():
        report.facts[name]["round_ms_median"] = round(statistics.median(v))
    timing = "; ".join(f"{k} median {statistics.median(v):.0f} ms, max {max(v):.0f} ms"
                       for k, v in times.items())
    report.add(Check("rounds", passed == rounds, f"{passed}/{rounds} OK" +
                     (f" ({timing})" if timing else ""),
                     "Some rounds got no answer: weak Wi-Fi, or a robot was busy or "
                     "restarting. Run more rounds to see how often."), say)


# ---- main ------------------------------------------------------------------------------
def main(argv=None, tello_factory=make_tello, say=print) -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--no-dog", action="store_true", help="drone only")
    p.add_argument("--no-drone", action="store_true", help="dog only")
    p.add_argument("--rounds", type=int, default=5, help="rounds asking both at once (default 5)")
    p.add_argument("--interval", type=float, default=0.5, help="seconds between rounds")
    p.add_argument("--led", action="store_true",
                   help="drone top LED green/red per round (TT expansion board)")
    p.add_argument("--json", action="store_true",
                   help="print one JSON report instead of text (for the robot console)")
    network.add_args(p)
    args = p.parse_args(argv)
    if args.no_dog and args.no_drone:
        p.error("nothing to check with both --no-dog and --no-drone")
    if args.rounds < 0:
        p.error("--rounds can't be negative")
    net = network.from_args(args)
    layout = args.net or network.DEFAULT_LAYOUT
    if args.json:
        out, say = say, (lambda *a, **k: None)

    say(f"Network layout: {layout} (drone {net.drone}, dog {net.pi_url}). Nothing will move.")
    report = Report()
    check_laptop(net, not args.no_dog, not args.no_drone, report, say, layout)

    dog_ok = check_dog(net.pi_url, report, say) if not args.no_dog else False
    drone = None
    try:
        if not args.no_drone:
            drone = check_drone(net.drone, report, tello_factory, say)
        usable_dog = net.pi_url if dog_ok else None
        if args.rounds and (usable_dog or drone is not None):
            run_rounds(args.rounds, args.interval, usable_dog, drone, args.led, report, say)
    except KeyboardInterrupt:
        say("\nStopped.")
        return 130
    finally:
        if drone is not None:
            try:
                drone.end()
            except Exception:
                pass

    fails = [c for c in report.checks if c.ok is False]
    if args.json:
        out(json.dumps(report.as_json(net, layout)))
        return 1 if fails else 0
    say("")
    if fails:
        say(f"RESULT: FAIL ({len(fails)} problem{'s' * (len(fails) > 1)}). First to fix: "
            f"{fails[0].name}" + (f" -> {fails[0].hint}" if fails[0].hint else ""))
        return 1
    say("RESULT: PASS. The laptop reaches " +
        " and ".join(n for n, skip in (("the dog", args.no_dog), ("the drone", args.no_drone))
                     if not skip) + ".")
    return 0


if __name__ == "__main__":
    sys.exit(main())
