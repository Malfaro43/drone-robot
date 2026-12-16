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

## Dog follows hand gestures (`hand_gestures.py`)

The dog watches its own camera (the Pi's `/stream`) and reacts to one hand, read by MediaPipe's gesture model:

| Gesture | Dog |
|---|---|
| Open palm | leans side to side as far as your hand tilts, up to its 20° limit (feet planted) |
| Thumb up / down | nose up / down 10° (its limit) |
| Fist | stops and stands level, at once |
| No hand for 0.7 s | stands level |
| Pointing up / victory, only with `--walk` in `--sim` or `--dry-run` | walks forward / back slowly (speed 8) |

A gesture must be seen for 0.3 s before the dog acts on it. Every command is a lean clamped to ±20° roll and ±10° pitch.

**The real dog only leans in place.** It never walks, turns or steps sideways: `--walk` is refused unless you add `--sim` or `--dry-run`, and every command to the dog goes through `InPlaceDog`, which drops anything with walking or turning in it. Ctrl+C, the console's Stop, or the page's Stop button all stop and level the dog; the Pi's watchdog does the same if the laptop goes quiet.

**The page** (http://127.0.0.1:8790/, opens by itself; `--no-ui` to skip it) shows the dog's camera with the hand it sees, what the dog should be doing on a 3D model, what the dog itself reports (roll, pitch, battery, or why it can't be read) and a Stop button. With `--sim` the same page uses this Mac's camera and only the 3D dog moves.

A palm counts when MediaPipe says so or when all four fingers are straight (tips well past their middle joints, which doesn't depend on how the hand is turned): the model's own label fades as a palm tilts. The dog's camera leans with it, so the script adds the dog's own lean back to the hand angle it sees, reading a new angle only once the body has been still for 0.45 s so a late picture can't make it wobble. If the lean runs away to one side and stays there, the roll sign is the other way round: use `--flip-roll`. Which sign of xgolib roll and pitch is "right" and "nose up" hasn't been checked on hardware (`ROLL_SIGN`, `PITCH_UP_SIGN`).

```bash
.venv/bin/python scripts/dog/hand_gestures.py                        # the dog, router layout
.venv/bin/python scripts/dog/hand_gestures.py --sim --walk            # Mac camera, 3D dog only
.venv/bin/python scripts/dog/hand_gestures.py --dry-run --source webcam   # no dog
```

Start the dog with **Camera only** on (the console's default for "Start the dog"): otherwise the Pi draws its YOLO boxes and labels into the picture the gestures are read from.

The model (`models/gesture_recognizer.task`, 8 MB) downloads on first use: run it once on a Wi-Fi with internet before joining the router.

**Checking the recogniser:** `gesture_eval.py --download 30` fetches 30 labelled photos per gesture from HaGRID (CC BY-SA 4.0, into `data/hagrid/`, not committed) and reports what the dog would do for each, plus how well the hand angle follows rotated palms. On that sample (2026-12-14): our gestures read correctly 183/210; palms rotated ±20-40° are still read as palms 230/232 (MediaPipe's label alone: 94/232); other hand shapes trigger an action 68/360, nearly all a lean from "four" or a relaxed open hand (a walk 1/360); the hand angle is within 0.8° (median) of the true rotation.

## Simulated dog in 3D (`sim3d.py`)

A 3D XGO Lite in an OpenCV window (no browser, works offline). `SimLink` has the same `read`/`write`/`tilt`/`stop` as `XgoLink`, and every command goes through the Pi's own `pi_xgo_bridge.remote_command` (parser, range checks, 1 s watchdog) into `SimXgo`, a model of the motion board: the body leans at `ATT_RATE` (a guess), walking and turning use the speeds in `sim_dog.py`, and a stopped dog waits 0.6 s before its legs move. In the scenarios its camera leans with the body, so `hand_gestures`' lean correction is exercised; live (`--sim`) the picture comes from the Mac's camera and stays level. The page and the window show the dog from where you'd stand, plus a front view (lean) and a side view (nose).

```bash
.venv/bin/python scripts/dog/hand_gestures.py --sim          # your webcam drives the 3D dog (page)
.venv/bin/python scripts/dog/sim3d.py                        # the scenarios, in a window
.venv/bin/python scripts/dog/sim3d.py --record out/          # one .mp4 per scenario
.venv/bin/python scripts/dog/sim3d.py --list
```

**The 3D test suite** is the list `SCENARIOS` in `sim3d.py`: scripted hands go through the real `GestureController` into the simulated dog, and each step checks where the dog ended up (palm at 15° leans it 15°, thumb up raises the nose 10°, pointing up walks only with `--walk`, a fist stops it at once, an unsure "pointing up" never walks, the watchdog levels and stops it when the laptop goes quiet, and a wrong roll sign runs away to the limit until `--flip-roll`). `test_sim3d.py` runs every scenario under pytest, and `sim3d.py` plays the same ones on screen. Body sizes and `ATT_RATE` are approximate; the roll/pitch signs are the unchecked ones from `hand_gestures`.
