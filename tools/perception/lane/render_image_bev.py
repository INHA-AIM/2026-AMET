#!/usr/bin/env python3
"""Warp the camera image itself into BEV so the IPM can be judged by eye.

Why the image and not the mask
------------------------------
A mask hides calibration error: a segmented road looks like a road whatever the
projection does to it.  The raw image does not.  Under a correct IPM the lane
markings run parallel, the road holds one width at every distance, and a
straight stretch comes out straight.  Under a wrong one the road opens into a V,
or the width drifts with distance, and both are obvious at a glance.

The rulers make it checkable rather than impressionistic: horizontal lines every
0.5 m, and a bar the width of the real track (0.70 m) drawn at 0.5, 1.0 and
1.5 m.  If the road edges sit on the ends of all three bars, the projection is
right at those distances.

Calibration comes from ``config/<profile>/road_sem.yaml``, never from constants
here -- the vehicle file is the one fitted on the real track and verified by
eye, and it says not to mix simulator values in.  ``--compare-sim`` puts the
simulator's numbers beside it, which is the fastest way to see why: on
20260825_113518_practice1 the sim IPM measures the 0.70 m road as 1.04 m.

    python3 tools/perception/lane/render_image_bev.py \\
        --session data/sessions/20260825_113518_practice1 --every 12 --compare-sim
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception.road_sem_core import (  # noqa: E402
    BevGeometry,
    bev_visibility,
    build_metric_bev_map,
)

#: The simulator IPM, kept only so --compare-sim can show what it does to a real
#: frame.  Never use these to process vehicle data.
SIM_CALIBRATION = {
    "fx": 201.38989331333283, "fy": 201.38989331333283,
    "cx": 240.0, "cy": 180.0,
    "camera_x_m": 0.107583, "camera_z_m": 0.138362,
    "pitch_down_deg": 17.0, "crop_top_px": 72,
}
ROAD_WIDTH_M = 0.70
RULER_DISTANCES_M = (0.5, 1.0, 1.5)
SCALE = 200            # px per metre


def vehicle_bev_calibration(profile: str = "vehicle") -> dict:
    """IPM parameters from config, never the simulator's."""

    import yaml

    path = REPO_ROOT / "config" / profile / "road_sem.yaml"
    if not path.is_file():
        raise SystemExit(f"missing {path}; pass --profile for a different one")
    values = yaml.safe_load(path.read_text(encoding="utf-8"))["amet_road_sem"]["ros__parameters"]
    return {
        "fx": float(values["bev_fx"]), "fy": float(values["bev_fy"]),
        "cx": float(values["bev_cx"]), "cy": float(values["bev_cy"]),
        "camera_x_m": float(values["bev_camera_x_m"]),
        "camera_z_m": float(values["bev_camera_z_m"]),
        "pitch_down_deg": float(values["bev_pitch_down_deg"]),
        "crop_top_px": int(values.get("crop_top_px", 72)),
    }


def make(calibration: dict, half_width: float, far: float):
    geometry = BevGeometry(resolution_m=1.0 / SCALE, x_max_m=far,
                           y_min_m=-half_width, y_max_m=half_width)
    maps = build_metric_bev_map(
        calibration["fx"], calibration["fy"], calibration["cx"], calibration["cy"],
        calibration["camera_x_m"], calibration["camera_z_m"],
        math.radians(calibration["pitch_down_deg"]),
        geometry=geometry, distortion_gain=0.0)
    return geometry, maps


def warp(image: np.ndarray, geometry, maps, label: str) -> np.ndarray:
    """BEV of the colour image, with metre lines and road-width bars."""

    view = cv2.remap(image, maps[0], maps[1], interpolation=cv2.INTER_LINEAR,
                     borderMode=cv2.BORDER_CONSTANT, borderValue=(20, 20, 24))
    # Rows run far-to-near and columns left-to-right already, so no flip here.
    view[~bev_visibility(maps[0])] = (20, 20, 24)
    height, width = view.shape[:2]

    def to_px(x, y):
        return (int(round((geometry.y_max_m - y) / geometry.resolution_m)),
                int(round((geometry.x_max_m - x) / geometry.resolution_m)))

    for metre in np.arange(0.5, geometry.x_max_m + 1e-9, 0.5):
        _column, row = to_px(metre, 0.0)
        if 0 <= row < height:
            cv2.line(view, (0, row), (width, row), (70, 70, 80), 1)
            cv2.putText(view, f"{metre:.1f}m", (3, row - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.36, (150, 150, 165), 1, cv2.LINE_AA)
    centre_column, _row = to_px(0.0, 0.0)
    cv2.line(view, (centre_column, 0), (centre_column, height), (70, 70, 80), 1)

    # A bar exactly one track wide, at several distances.
    for distance in RULER_DISTANCES_M:
        if distance > geometry.x_max_m:
            continue
        left, right = to_px(distance, ROAD_WIDTH_M / 2), to_px(distance, -ROAD_WIDTH_M / 2)
        cv2.line(view, left, right, (0, 215, 255), 2)
        for end in (left, right):
            cv2.line(view, (end[0], end[1] - 6), (end[0], end[1] + 6), (0, 215, 255), 2)

    view = cv2.copyMakeBorder(view, 22, 0, 0, 0, cv2.BORDER_CONSTANT, value=(24, 24, 24))
    cv2.putText(view, label, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                (230, 230, 230), 1, cv2.LINE_AA)
    return view


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", required=True)
    parser.add_argument("--profile", default="vehicle")
    parser.add_argument("--every", type=float, default=12.0, help="seconds between frames")
    parser.add_argument("--times", nargs="*", type=float)
    parser.add_argument("--half-width", type=float, default=0.85)
    parser.add_argument("--far", type=float, default=2.00)
    parser.add_argument("--compare-sim", action="store_true",
                        help="also warp with the simulator IPM, for contrast")
    parser.add_argument("--out", default="data/captures/image_bev.png")
    args = parser.parse_args()

    from rosbags.highlevel import AnyReader

    session = Path(args.session)
    frames = []
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        for connection, stamp, raw in reader.messages(
                connections=[c for c in reader.connections
                             if c.topic == "/camera/image_raw/compressed"]):
            message = reader.deserialize(raw, connection.msgtype)
            frames.append(((stamp - start) / 1e9, bytes(message.data)))
    if not frames:
        raise SystemExit(f"{session.name}: no camera frames")

    if args.times:
        chosen = [min(frames, key=lambda row: abs(row[0] - t)) for t in args.times]
    else:
        chosen, next_at = [], frames[0][0]
        for row in frames:
            if row[0] >= next_at:
                chosen.append(row)
                next_at = row[0] + args.every

    calibration = vehicle_bev_calibration(args.profile)
    print(f"IPM from config/{args.profile}/road_sem.yaml: fx={calibration['fx']:.1f} "
          f"cx={calibration['cx']:.1f} pitch={calibration['pitch_down_deg']:.1f} deg "
          f"height={calibration['camera_z_m']:.4f} m")
    geometry, maps = make(calibration, args.half_width, args.far)
    sim = make(SIM_CALIBRATION, args.half_width, args.far) if args.compare_sim else None

    tiles = []
    for seconds, payload in chosen:
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        camera = cv2.copyMakeBorder(image, 22, 0, 0, 0, cv2.BORDER_CONSTANT,
                                    value=(24, 24, 24))
        cv2.putText(camera, f"t={seconds:6.1f}s  camera", (5, 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (230, 230, 230), 1, cv2.LINE_AA)
        parts = [camera, warp(image, geometry, maps,
                              f"vehicle IPM  pitch {calibration['pitch_down_deg']:.1f}")]
        if sim is not None:
            parts.append(warp(image, sim[0], sim[1], "sim IPM (do not use)"))
        height = max(p.shape[0] for p in parts)
        parts = [cv2.copyMakeBorder(p, 0, height - p.shape[0], 0, 0,
                                    cv2.BORDER_CONSTANT, value=(24, 24, 24))
                 for p in parts]
        tiles.append(cv2.copyMakeBorder(np.hstack(parts), 2, 2, 2, 2,
                                        cv2.BORDER_CONSTANT, value=(85, 85, 85)))

    legend = np.full((26, max(t.shape[1] for t in tiles), 3), 24, np.uint8)
    cv2.line(legend, (10, 13), (34, 13), (0, 215, 255), 2)
    cv2.putText(legend, f"bar = {ROAD_WIDTH_M:.2f} m, the real track width."
                        "  Road edges should meet the bar ends at every distance.",
                (42, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (215, 215, 215), 1, cv2.LINE_AA)
    width = legend.shape[1]
    tiles = [cv2.copyMakeBorder(t, 0, 0, 0, width - t.shape[1], cv2.BORDER_CONSTANT,
                                value=(24, 24, 24)) for t in tiles]
    out = REPO_ROOT / args.out if not Path(args.out).is_absolute() else Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), np.vstack([legend] + tiles))
    print(f"{len(tiles)} tiles -> {out}")


if __name__ == "__main__":
    main()
