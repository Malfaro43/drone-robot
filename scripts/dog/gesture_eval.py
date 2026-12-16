"""
Check the hand-gesture recogniser on labelled photos before trying it on the dog.

Purpose:
    Runs ``hand_gestures.GestureReader`` over a folder of labelled hand photos and
    reports, per gesture, how often the hand is found, how often it's read correctly,
    and which dog action it would trigger (``--walk`` table included). Then rotates
    the open-palm photos and checks that the measured hand angle follows the rotation
    (that angle drives the lean).

    The photos come from HaGRID (HAnd Gesture Recognition Image Dataset, CC BY-SA 4.0),
    via the Hugging Face copy ``cj-mills/hagrid-classification-512p-no-gesture-150k``:
    one folder per HaGRID gesture (``palm/``, ``fist/``, ``like/`` ...).

CLI:
    python scripts/dog/gesture_eval.py --download 30        # 30 photos per gesture (internet)
    python scripts/dog/gesture_eval.py                      # evaluate data/hagrid/
    python scripts/dog/gesture_eval.py some/folder --no-rotation
"""

from __future__ import annotations

import argparse
import collections
import json
import sys
import time
import urllib.parse
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from hand_gestures import ACTIONS, MIN_SCORE, REPO, WALK_ACTIONS, GestureReader  # noqa: E402

DATA = REPO / "data" / "hagrid"
DATASET = "cj-mills/hagrid-classification-512p-no-gesture-150k"
ROWS_API = "https://datasets-server.huggingface.co/filter"
HAGRID = ["call", "dislike", "fist", "four", "like", "mute", "no_gesture", "ok", "one", "palm",
          "peace", "peace_inverted", "rock", "stop", "stop_inverted", "three", "three2",
          "two_up", "two_up_inverted"]
# HaGRID gesture -> MediaPipe gesture it should be read as. Anything else should be
# read as no gesture we act on.
EXPECT = {"palm": "Open_Palm", "stop": "Open_Palm", "fist": "Closed_Fist", "like": "Thumb_Up",
          "dislike": "Thumb_Down", "peace": "Victory", "one": "Pointing_Up"}
ROTATIONS = (-40, -20, 20, 40)     # degrees clockwise on screen


def download(out: Path, per: int, say=print) -> None:
    """Fetch ``per`` photos of every HaGRID gesture into ``out/<gesture>/``."""

    for label, name in enumerate(HAGRID):
        folder = out / name
        folder.mkdir(parents=True, exist_ok=True)
        if len(list(folder.glob("*.jpg"))) >= per:
            continue
        query = urllib.parse.urlencode({"dataset": DATASET, "config": "default", "split": "train",
                                        "where": f'"label"={label}', "offset": 500, "length": per})
        for attempt in range(6):           # the free API often answers 503 at first
            try:
                with urllib.request.urlopen(f"{ROWS_API}?{query}", timeout=60) as resp:
                    rows = json.load(resp)["rows"]
                for row in rows:
                    with urllib.request.urlopen(row["row"]["image"]["src"], timeout=60) as img:
                        (folder / f"{row['row_idx']}.jpg").write_bytes(img.read())
                say(f"{name}: {len(rows)}")
                break
            except (OSError, KeyError, ValueError) as exc:
                time.sleep(5 * (attempt + 1))
                if attempt == 5:
                    say(f"{name}: gave up ({exc})")


def action_for(gesture: str, score: float) -> str:
    """The dog action a single reading would ask for (``--walk`` included)."""

    action = dict(ACTIONS, **WALK_ACTIONS).get(gesture)
    return action.name if action and score >= action.min_score else "-"


def evaluate(folder: Path, reader: GestureReader, say=print) -> dict:
    """Per-gesture counts: photos, hands found, read correctly, actions triggered."""

    import cv2

    report = {}
    for sub in sorted(p for p in folder.iterdir() if p.is_dir()):
        photos = sorted(sub.glob("*.jpg"))
        if not photos:
            continue
        want = EXPECT.get(sub.name)
        found = right = 0
        actions = collections.Counter()
        for path in photos:
            reading = reader.read(cv2.imread(str(path)))
            if reading is None:
                actions["no hand"] += 1
                continue
            found += 1
            got = reading.gesture if reading.score >= MIN_SCORE else "None"
            right += got == want if want else got not in EXPECT.values()
            actions[action_for(reading.gesture, reading.score)] += 1
        report[sub.name] = {"photos": len(photos), "found": found, "right": right,
                            "want": want or "(nothing)", "actions": dict(actions)}
    return report


def print_report(report: dict, say=print) -> None:
    say(f"{'HaGRID gesture':16} {'should be':12} {'hand':>5} {'right':>6}   dog would")
    for name, r in report.items():
        acts = ", ".join(f"{a} {n}" for a, n in sorted(r["actions"].items(), key=lambda x: -x[1]))
        say(f"{name:16} {r['want']:12} {r['found'] / r['photos']:5.0%} "
            f"{r['right'] / r['photos']:6.0%}   {acts}")
    mapped = [r for n, r in report.items() if n in EXPECT]
    others = [r for n, r in report.items() if n not in EXPECT]
    if mapped:
        say(f"\nOur gestures read correctly: {sum(r['right'] for r in mapped)}"
            f"/{sum(r['photos'] for r in mapped)}")
    if others:
        walks = sum(n for r in others for a, n in r["actions"].items() if a.startswith("walk"))
        moves = sum(n for r in others for a, n in r["actions"].items() if a not in ("-", "no hand"))
        total = sum(r["photos"] for r in others)
        say(f"Other hand shapes that would trigger an action: {moves}/{total} "
            f"(a walk: {walks}/{total})")


def rotation_check(folder: Path, reader: GestureReader, say=print) -> dict:
    """Rotate open-palm photos and compare the measured angle change with the rotation."""

    import cv2

    errors, kept, total = [], 0, 0
    other = collections.Counter()      # rotated palms read as a different command
    for path in sorted((folder / "palm").glob("*.jpg")) + sorted((folder / "stop").glob("*.jpg")):
        image = cv2.imread(str(path))
        base = reader.read(image)
        if base is None:
            continue
        h, w = image.shape[:2]
        for deg in ROTATIONS:
            m = cv2.getRotationMatrix2D((w / 2, h / 2), -deg, 1.0)   # OpenCV: + = anticlockwise
            turned = cv2.warpAffine(image, m, (w, h), borderMode=cv2.BORDER_REPLICATE)
            reading = reader.read(turned)
            total += 1
            if reading is None:
                continue
            delta = (reading.angle - base.angle + 180) % 360 - 180
            errors.append(abs(delta - deg))
            kept += reading.gesture == "Open_Palm" and reading.score >= MIN_SCORE
            action = action_for(reading.gesture, reading.score)
            if action not in ("-", "lean"):
                other[action] += 1
    if not errors:
        say("Rotation check: no open-palm photos with a hand found.")
        return {}
    errors.sort()
    result = {"rotated": total, "hand_found": len(errors), "still_open_palm": kept,
              "other_actions": dict(other),
              "median_error": errors[len(errors) // 2], "worst_error": errors[-1]}
    say(f"\nRotated open palms ({', '.join(f'{d:+d}°' for d in ROTATIONS)}): hand found "
        f"{len(errors)}/{total}, still read as open palm {kept}/{total}; angle error median "
        f"{result['median_error']:.1f}°, worst {result['worst_error']:.1f}°")
    say("Rotated palms read as another command: "
        + (", ".join(f"{a} {n}" for a, n in other.most_common()) or "none"))
    return result


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="Check the gesture recogniser on labelled photos.")
    p.add_argument("folder", nargs="?", type=Path, default=DATA,
                   help=f"one subfolder per HaGRID gesture (default {DATA.relative_to(REPO)})")
    p.add_argument("--download", type=int, metavar="N",
                   help="first fetch N photos per gesture from Hugging Face (needs internet)")
    p.add_argument("--no-rotation", action="store_true", help="skip the rotated-palm check")
    args = p.parse_args(argv)
    if args.download:
        download(args.folder, args.download)
    if not args.folder.is_dir():
        print(f"No photos at {args.folder}. Fetch some first: --download 30")
        return 1
    reader = GestureReader(video=False)
    try:
        print_report(evaluate(args.folder, reader))
        if not args.no_rotation:
            rotation_check(args.folder, reader)
    finally:
        reader.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
