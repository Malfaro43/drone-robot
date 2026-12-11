# Dog route follower (`scripts/dog/`)

Walks the XGO dog along the route in the drone's `map.json`, steering it from the laptop through `tello_xgo_bridge` (`xgo.write(walk, yaw)` speed commands, `xgo.read()` for the gyro heading). Nothing is installed on the dog beyond the bridge's `POST /command` handler.

For each leg the dog turns on the spot until the gyro says it faces the next waypoint, then walks for distance ÷ calibrated speed, steering back onto the line if it veers. Before moving it stands still for 5 s to measure gyro drift (subtracted afterwards), then makes a short left turn to learn which way the gyro counts.

```bash
.venv/bin/python scripts/dog/follow_route.py map.json --sim                      # simulated dog
.venv/bin/python scripts/dog/follow_route.py map.json --pi http://100.74.30.90:8080 \
    --start 0,30 --walk-speed-cm 6.5                                          # real dog
.venv/bin/python -m unittest discover -s scripts/dog
```

`--start` is where the dog stands, in cm from pad A (+x the way pad A's rocket points, +y left), facing +x.

## Stops the dog when

- the route isn't marked `route_checked` (unless `--allow-unchecked`);
- the gyro drifts more than 4°/s standing still, or the test turn barely moves it;
- the heading can't be read, a command is refused, `--max-seconds` runs out, or Ctrl+C.

## Before the first real walk

- **Measure the walking speed.** `--walk-speed-cm` is cm/s at walk value 8 and has never been measured. Every 10% it's off puts the dog roughly 10% of the distance off.
- **Update the Pi.** The dog only stops by itself if the laptop goes quiet when the Pi runs the XGO repo's new `POST /command` handler (1 s watchdog). The follower resends its command every 0.25 s while the dog moves. Stay by the dog anyway.
- The minimum turn speed that actually moves the legs (`MIN_TURN = 6`) is assumed, not measured.
- Route waypoint 1 is pad A, where the drone lands. `scripts/run_mission.py` skips it (the dog stands beside the pad) and asks you to lift the drone off first.

## Simulated dog (`sim_dog.py`)

Same `read`/`write` interface as the bridge's `XgoLink`. Uses the measured start-up delay (~0.6 s) and turn rates (~19°/s at 20, ~32°/s at 40); the walking speed (0.8 cm/s per walk unit), veer and gyro drift are guesses you can change.

## Dog copies the drone's tilt (`mirror_tilt.py`)

Hold the drone and tilt it: the dog leans the same way, feet planted (xgolib `attitude`, `POST /command` `{"tilt": {"roll": deg, "pitch": deg}}`). The drone is read-only (it can't fly); the dog never walks. Tilt is clamped to the dog's ±20° roll and ±10° pitch, small wobbles under 1° are ignored, and the dog is levelled on Ctrl+C, when the drone's readings stop for 1 s, and by the Pi's watchdog if the laptop goes quiet. Needs the dog's server running (and the Pi's `remote_command.py` with tilt support).

```bash
.venv/bin/python scripts/dog/mirror_tilt.py                 # router layout
.venv/bin/python scripts/dog/mirror_tilt.py --flip-roll     # if it leans the opposite way
.venv/bin/python scripts/dog/mirror_tilt.py --no-pitch --gain 0.5
```

Which way is positive on each robot hasn't been checked on hardware: if the dog leans away from the drone's tilt, use `--flip-roll` / `--flip-pitch`.
