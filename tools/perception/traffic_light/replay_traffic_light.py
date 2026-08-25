#!/usr/bin/env python3
"""Score the start-line traffic light detector on recorded bags, with no robot.

Why only the stationary window
------------------------------
The node latches on the first green and then stops looking, so the only frames
that can ever decide anything are the ones before the car moves.  Scoring a
whole bag mixes in hundreds of driving frames that no detector will ever see,
and it makes a detector look broken (or safe) for reasons that cannot happen.
So this finds where motion starts -- mean absolute difference of the lower half
against frame 0 -- and reports the sequence up to that point.

That distinction matters here because some 2026-08-25 bags were started at the
start line and some mid-track.  The mid-track ones have no light in view at all,
and a detector that fires on them is reading scenery.

What a good result looks like
-----------------------------
Red held until the light changes, then green, and **no green at all** in the
bags that never saw a light.  Measured 2026-08-25 over twelve bags:

    114024_practice2   110 stationary frames   R x71 -> G x39
    142716_practice4    35                     G x35  (already green at launch)
    114331_practice3    29                     R x29
    the other nine       -                     no detection (started mid-track)

    python3 tools/perception/traffic_light/replay_traffic_light.py
    python3 tools/perception/traffic_light/replay_traffic_light.py --locate
    python3 tools/perception/traffic_light/replay_traffic_light.py --overlays /tmp/tl

``--locate`` skips the ROI and reports every lamp-shaped blob in the whole
frame.  That is the tool to run on a new day: put the car on the start line,
record a few seconds, and read where the lamp actually lands before trusting the
ROI baked into ``traffic_light_roi.py``.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception import traffic_light_roi as tlr  # noqa: E402

#: Mean absolute grey difference over the lower rows that counts as the car
#: having moved.  The road fills that band, so it changes hard on motion while
#: people walking through the background do not reach it.
MOTION_THRESHOLD = 12.0
MOTION_ROW = 200


def motion_onset(paths: list[Path], limit: int = 500) -> int:
    """First frame where the car has clearly moved, or len(paths)."""

    base = cv2.cvtColor(cv2.imread(str(paths[0])), cv2.COLOR_BGR2GRAY)[MOTION_ROW:, :]
    for index in range(1, min(len(paths), limit)):
        frame = cv2.imread(str(paths[index]))
        if frame is None:
            continue
        grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)[MOTION_ROW:, :]
        if float(np.mean(cv2.absdiff(grey, base))) > MOTION_THRESHOLD:
            return index
    return len(paths)


def run_lengths(sequence: list[str]) -> str:
    runs: list[list] = []
    for value in sequence:
        if runs and runs[-1][0] == value:
            runs[-1][1] += 1
        else:
            runs.append([value, 1])
    return " ".join(f"{value}x{count}" for value, count in runs[:10])


def score_session(session: Path, roi, confirm: int, overlays: Path | None) -> dict | None:
    images = sorted((session / "dataset" / "images").glob("*.jpg"))
    if not images:
        return None
    onset = motion_onset(images)
    sequence, first_green, streak, latched_at = [], None, 0, None
    for index, path in enumerate(images[:onset]):
        frame = cv2.imread(str(path))
        if frame is None:
            continue
        lamp = tlr.detect(frame, roi)
        symbol = "." if lamp is None else ("R" if lamp.colour == "red" else "G")
        sequence.append(symbol)
        if symbol == "G":
            streak += 1
            if first_green is None:
                first_green = index
            if latched_at is None and streak >= confirm:
                latched_at = index
        else:
            streak = 0
        if overlays is not None:
            cv2.imwrite(str(overlays / f"{session.name}_{index:04d}.jpg"),
                        tlr.annotate(frame, lamp, roi, f"f{index}"))
    return {
        "stationary_frames": onset,
        "stationary_seconds": round(onset / 15.0, 1),
        "first_green_frame": first_green,
        "latched_frame": latched_at,
        "red_frames": sequence.count("R"),
        "green_frames": sequence.count("G"),
        "runs": run_lengths(sequence),
    }


def locate_session(session: Path) -> list[dict]:
    """Where the lamp sits, sampled across the stationary window."""

    images = sorted((session / "dataset" / "images").glob("*.jpg"))
    if not images:
        return []
    onset = motion_onset(images)
    step = max(1, onset // 12)
    seen: list[dict] = []
    for index in range(0, onset, step):
        frame = cv2.imread(str(images[index]))
        if frame is None:
            continue
        for lamp in tlr.locate_candidates(frame)[:2]:
            seen.append({"frame": index, "colour": lamp.colour, "area": lamp.area,
                         "cx": lamp.cx, "cy": lamp.cy,
                         "size": f"{lamp.width}x{lamp.height}"})
    return seen


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sessions", nargs="*",
                        help="session directories (default: data/sessions/20260825_*)")
    parser.add_argument("--roi", nargs=4, type=int, metavar=("X0", "Y0", "X1", "Y1"),
                        default=list(tlr.DEFAULT_ROI))
    parser.add_argument("--confirm", type=int, default=2,
                        help="green frames needed to latch (node default: 2)")
    parser.add_argument("--locate", action="store_true",
                        help="report lamp positions in the whole frame instead of scoring")
    parser.add_argument("--overlays", help="directory to write annotated frames into")
    parser.add_argument("--output", help="write the report as JSON")
    args = parser.parse_args()

    if args.sessions:
        sessions = [Path(value).expanduser() for value in args.sessions]
    else:
        sessions = sorted((REPO_ROOT / "data" / "sessions").glob("20260825_*"))
    if not sessions:
        raise SystemExit("no sessions found; extract frames into <session>/dataset/images first")

    overlays = None
    if args.overlays:
        overlays = Path(args.overlays)
        overlays.mkdir(parents=True, exist_ok=True)

    report: dict = {"roi": args.roi, "confirm_frames": args.confirm, "sessions": {}}
    if args.locate:
        print("lamp candidates in the stationary window (whole frame, no ROI)\n")
        for session in sessions:
            found = locate_session(session)
            report["sessions"][session.name] = found
            if not found:
                print(f"{session.name:42s} -")
                continue
            print(f"{session.name:42s} {len(found)} sightings")
            for row in found[:4]:
                print(f"     f{row['frame']:4d} {row['colour']:5s} {row['area']:4d}px "
                      f"{row['size']:>7s} centre=({row['cx']:3d},{row['cy']:3d})")
        print("\nA fixed ROI is only safe where these cluster.  Bags started mid-track"
              "\nshow the lamp low or not at all -- do not let them widen the window.")
    else:
        print(f"ROI x[{args.roi[0]},{args.roi[2]}] y[{args.roi[1]},{args.roi[3]}]  "
              f"confirm={args.confirm}\n")
        for session in sessions:
            stats = score_session(session, tuple(args.roi), args.confirm, overlays)
            if stats is None:
                continue
            report["sessions"][session.name] = stats
            print(f"{session.name:42s} stationary {stats['stationary_frames']:4d}f "
                  f"({stats['stationary_seconds']:4.1f}s)  "
                  f"latch={str(stats['latched_frame']):>5s}  {stats['runs']}")
        print("\nA latch frame in a bag that never saw a light is a false start:"
              "\nten seconds of penalty.  Only the stationary window is scored, because"
              "\nthe node stops looking once it latches.")

    if args.output:
        Path(args.output).write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")
    if overlays is not None:
        print(f"\noverlays -> {overlays}")


if __name__ == "__main__":
    main()
