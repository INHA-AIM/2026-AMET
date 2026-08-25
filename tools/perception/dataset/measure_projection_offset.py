#!/usr/bin/env python3
"""Measure the residual vertical offset of the camera projection.

Why this exists
---------------
The road mask kept looking a little low, and the first fix was a ``+2 deg``
pitch offset applied to road labels only.  That was the wrong knob: the tilt
joint reports 15.181 deg with a spread of 1e-6, so the pitch is *known*.

This tool measures the residual against something with exact truth: a cone base
sits on ``z = 0`` at a known world position, and ``label_refine``'s green mask
segments the rendered cone cleanly including its ground-contact flange.  So the
bottom row of the rendered cone is a direct ground-plane observation.

What it tells you
-----------------
It reports the residual split by distance band, which identifies the cause:

    a pitch error       grows toward the image bottom  (1 + ((v-cy)/f)^2)
    a camera-height error grows as you get closer      (1/d)
    a principal-point error is the same everywhere

The 2026-08-24 run over 262 observations found +4.4 px at the measured pitch.
``camera_projection.ROW_OFFSET_MEASURED_PX`` records that measurement, but it is
**not applied**: the label pipeline absorbs the same residual as an effective
pitch instead, so that labels share a frame with the runtime BEV in
``opencv/bev.py``.  Re-enabling the offset means reverting that angle to the
physical one -- never both at once.

Caveat: cone bases only occupy rows ~123-209, so pitch and principal point are
not fully separable from this data alone.  They agree to well under a pixel over
0.3-4 m, which is the range road labels use.

    python3 tools/perception/dataset/measure_projection_offset.py
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import camera_projection as cp  # noqa: E402
import label_refine  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_WORLD = "71e69ee938032295503bfed557fde18c"


def cone_ground_row(obj: dict, vehicle_pose, pitch_rad: float, row_offset_px: float) -> float | None:
    """Lowest image row of the cone's ground-contact flange."""

    pose = obj["current"]
    half_x, half_y = obj["size"]["x"] / 2.0, obj["size"]["y"] / 2.0
    cos_yaw, sin_yaw = math.cos(pose["yaw"]), math.sin(pose["yaw"])
    rows = []
    for sign_x in (-1, 1):
        for sign_y in (-1, 1):
            world = (
                pose["x"] + sign_x * half_x * cos_yaw - sign_y * half_y * sin_yaw,
                pose["y"] + sign_x * half_x * sin_yaw + sign_y * half_y * cos_yaw,
                0.0,
            )
            pixel = cp.world_to_pixel(world, vehicle_pose, pitch_rad, row_offset_px=row_offset_px)
            if pixel is not None:
                rows.append(pixel[1])
    return max(rows) if rows else None


def collect(session_dir: Path, objects: list[dict], stride: int) -> list[tuple]:
    meta_path = session_dir / "dataset" / "road_layers" / "frame_meta.jsonl"
    images_dir = session_dir / "dataset" / "images"
    if not meta_path.is_file():
        return []
    rows = [json.loads(line) for line in meta_path.open(encoding="utf-8") if line.strip()]
    observations = []
    for row in rows[::stride]:
        candidates = list(images_dir.glob(f"{row['stem']}.*"))
        if not candidates:
            continue
        frame = cv2.imread(str(candidates[0]))
        if frame is None:
            continue
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        pose = tuple(row["vehicle_pose"])
        pitch = float(row["pitch_down_rad"])
        height, width = frame.shape[:2]
        for obj in objects:
            bbox = cp.project_object_bbox(
                dict(obj["current"]), obj["size"], pose, pitch, shape="cone"
            )
            if bbox is None:
                continue
            if bbox[3] > height - 4 or bbox[0] < 3 or bbox[2] > width - 4:
                continue                      # clipped: the flange is not fully visible
            if bbox[3] - bbox[1] < 12:
                continue                      # too small to localise
            refined, _why = label_refine.refine_bbox(
                frame, bbox, hsv=hsv, mask_fn=label_refine.cone_mask
            )
            if refined is None:
                continue
            observations.append((pose, obj, pitch, refined[3], refined[3] - refined[1]))
    return observations


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", default=DEFAULT_WORLD)
    parser.add_argument("--sessions", nargs="*", help="session directories (default: all)")
    parser.add_argument("--stride", type=int, default=25, help="use every Nth frame")
    args = parser.parse_args()

    objects = [
        obj for obj in
        json.loads((REPO_ROOT / "config" / "world" / args.world / "objects.json")
                   .read_text(encoding="utf-8"))["objects"]
        if obj["type"] == "object"
    ]
    if args.sessions:
        sessions = [Path(value).expanduser() for value in args.sessions]
    else:
        sessions = sorted((REPO_ROOT / "data" / "sessions").glob("*"))

    observations: list[tuple] = []
    for session in sessions:
        found = collect(session, objects, args.stride)
        if found:
            print(f"  {session.name}: {len(found)} cone observations")
        observations += found
    if len(observations) < 20:
        raise SystemExit(f"not enough cone observations ({len(observations)}); lower --stride")

    rows = np.array([o[3] for o in observations])
    print(f"\n{len(observations)} observations, bottom rows {rows.min():.0f}..{rows.max():.0f}\n")
    print("  offset_px   median dv   mean|dv|    near      mid       far")
    best = None
    for offset in np.arange(-10.0, 4.01, 0.5):
        deltas, bands = [], {"near": [], "mid": [], "far": []}
        for pose, obj, pitch, observed, box_height in observations:
            predicted = cone_ground_row(obj, pose, pitch, offset)
            if predicted is None:
                continue
            delta = predicted - observed
            deltas.append(delta)
            bands["near" if box_height > 60 else "mid" if box_height > 28 else "far"].append(delta)
        deltas = np.array(deltas)
        score = float(np.mean(np.abs(deltas)))
        if best is None or score < best[0]:
            best = (score, float(offset), float(np.median(deltas)))
        band_text = "  ".join(
            f"{np.median(values):+7.2f}" if values else "      -" for values in bands.values()
        )
        marker = "  <- current" if abs(offset - cp.ROW_OFFSET_MEASURED_PX) < 0.25 else ""
        print(f"  {offset:+8.1f}   {np.median(deltas):+8.2f}   {score:7.2f}   {band_text}{marker}")

    print(f"\nbest row offset = {best[1]:+.1f} px (mean |dv| {best[0]:.2f} px)")
    print(f"camera_projection.ROW_OFFSET_MEASURED_PX = {cp.ROW_OFFSET_MEASURED_PX:+.1f}")
    print("\nIf near/mid/far disagree by more than ~1 px the cause is not a constant")
    print("offset: growing toward 'near' means camera height, growing toward 'far'")
    print("means pitch.  Fix the parameter that is actually wrong, not this one.")


if __name__ == "__main__":
    main()
