#!/usr/bin/env python3
"""Show what the BEV window costs: the same frame at two half-widths.

Why look at this
----------------
The deployed window spans y +-0.50 m while the road is 0.700-0.875 m wide, so
whenever the car sits off-centre the mask runs into the window edge rather than
the road edge.  Measured on 20260826_023842, that happens in 66.5% of frames.
The estimator then reports the middle of a clipped span, which is the middle of
the window, not the middle of the road -- and it cannot report a corner whose
centre lies outside +-0.50 m at all.

Widening is not free of its own trap.  The camera's horizontal field of view is
87 deg, so it sees only +-x*tan(43.5 deg) at distance x: +-0.38 m at 0.4 m,
+-0.76 m at 0.8 m.  Cells beyond that are outside the image, and ``mask_to_bev``
fills them with borderValue 0 -- "not road".  A wider window therefore
manufactures a wall along the frustum edge unless those cells are tracked as
*unknown* instead.  Both boundaries are drawn here so the two can be told apart:

    cyan   the window edge -- a limit we chose, and can change
    orange the field-of-view edge -- a limit the lens imposes

    python3 tools/perception/lane/compare_bev_window.py \\
        --session data/sessions/20260825_113518_practice1 --worst 6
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
sys.path.insert(0, str(Path(__file__).resolve().parent))

from amet_perception.road_sem_core import (  # noqa: E402
    BevGeometry,
    build_metric_bev_map,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
)
import sweep_mask_center as smc  # noqa: E402

def vehicle_bev_calibration(profile: str = "vehicle") -> dict:
    """IPM parameters from config, never the simulator's.

    ``config/vehicle/road_sem.yaml`` carries the calibration that was fitted on
    the real track and verified by eye, and it says in as many words not to mix
    the simulator values in.  Hardcoding fx = 201.39 / cx = 240 / pitch = 17 here
    would do exactly that: fx is 30% low, and 17 deg makes the real road measure
    0.562 m against a 0.70 m spec.  Reading the file keeps every tool on the same
    numbers the node runs with, and makes a recalibration land everywhere at once.
    """

    import yaml

    path = REPO_ROOT / "config" / profile / "road_sem.yaml"
    if not path.is_file():
        raise SystemExit(f"missing {path}; pass --profile for a different one")
    values = yaml.safe_load(path.read_text(encoding="utf-8"))["amet_road_sem"]["ros__parameters"]
    return {
        "fx": float(values["bev_fx"]),
        "fy": float(values["bev_fy"]),
        "cx": float(values["bev_cx"]),
        "cy": float(values["bev_cy"]),
        "camera_x_m": float(values["bev_camera_x_m"]),
        "camera_z_m": float(values["bev_camera_z_m"]),
        "pitch_down_deg": float(values["bev_pitch_down_deg"]),
        "crop_top_px": int(values.get("crop_top_px", 72)),
    }
#: 87 deg horizontal field of view for the 480x360 publish image.
FOV_HALF_RAD = math.radians(43.5)
LOOKAHEAD_M = 0.80
SCALE = 190          # px per metre in the top-down panels
NARROW, WIDE = 0.50, 0.85


def semantic_array(result) -> np.ndarray:
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def make_maps(half_width: float, calibration: dict):
    geometry = BevGeometry(resolution_m=0.01, y_min_m=-half_width, y_max_m=half_width)
    return geometry, build_metric_bev_map(
        calibration["fx"], calibration["fy"], calibration["cx"], calibration["cy"],
        calibration["camera_x_m"], calibration["camera_z_m"],
        math.radians(calibration["pitch_down_deg"]),
        geometry=geometry, distortion_gain=0.0)


def panel(grid: np.ndarray, geometry, height_px: int, title: str):
    """Top-down view of one window, with both boundaries and the estimate."""

    resolution = geometry.resolution_m
    x_min, x_max = geometry.x_min_m, geometry.x_max_m
    y_max = geometry.y_max_m
    width_px = int(2 * y_max * SCALE) + 20
    canvas = np.full((height_px, width_px, 3), 26, np.uint8)

    def to_px(x, y):
        return (int(10 + (y_max - y) * SCALE),
                int(height_px - 10 - (x - x_min) * SCALE))

    ys = geometry.y_min_m + (np.arange(grid.shape[0]) + 0.5) * resolution
    xs = x_min + (np.arange(grid.shape[1]) + 0.5) * resolution
    for y_index in range(grid.shape[0]):
        row = grid[y_index]
        if not row.any():
            continue
        columns = np.flatnonzero(row)
        splits = np.split(columns, np.flatnonzero(np.diff(columns) > 1) + 1)
        for run in splits:
            start, end = to_px(xs[run[0]], ys[y_index]), to_px(xs[run[-1]], ys[y_index])
            cv2.line(canvas, start, end, (55, 110, 55), 2)

    # distance rings
    for metre in np.arange(0.5, x_max + 1e-6, 0.5):
        _c, r = to_px(metre, 0.0)
        cv2.line(canvas, (0, r), (width_px, r), (58, 58, 64), 1)
        cv2.putText(canvas, f"{metre:.1f}", (3, r - 3), cv2.FONT_HERSHEY_SIMPLEX,
                    0.3, (110, 110, 120), 1, cv2.LINE_AA)

    # the field of view: a limit the lens imposes
    for sign in (-1, 1):
        points = [to_px(x, sign * x * math.tan(FOV_HALF_RAD))
                  for x in np.linspace(x_min, x_max, 40)]
        for index in range(1, len(points)):
            cv2.line(canvas, points[index - 1], points[index], (60, 150, 240), 1)
    # the window: a limit we chose
    cv2.rectangle(canvas, to_px(x_max, y_max), to_px(x_min, geometry.y_min_m),
                  (230, 230, 60), 1)

    # the sample band and the estimate
    estimate = smc.row_mid(grid, ys, xs, LOOKAHEAD_M, 2.0)
    for edge in (LOOKAHEAD_M - smc.BAND_M, LOOKAHEAD_M + smc.BAND_M):
        _c, r = to_px(edge, 0.0)
        cv2.line(canvas, (0, r), (width_px, r), (150, 150, 160), 1)
    clipped = ""
    if not math.isnan(estimate):
        cv2.drawMarker(canvas, to_px(LOOKAHEAD_M, estimate), (60, 90, 255),
                       cv2.MARKER_CROSS, 14, 2)
        band = np.abs(xs - LOOKAHEAD_M) <= smc.BAND_M
        rows = np.flatnonzero(grid[:, band].any(axis=1))
        if rows.size:
            touch_left = rows.max() >= grid.shape[0] - 1
            touch_right = rows.min() <= 0
            clipped = ("  CLIPPED " + ("L" if touch_left else "") +
                       ("R" if touch_right else "")) if (touch_left or touch_right) else ""
    cv2.drawMarker(canvas, to_px(0.0, 0.0), (255, 255, 255),
                   cv2.MARKER_TRIANGLE_UP, 11, 2)
    label = (f"{title}  y={estimate*100:+.0f}cm" if not math.isnan(estimate)
             else f"{title}  no estimate")
    canvas = cv2.copyMakeBorder(canvas, 20, 0, 0, 0, cv2.BORDER_CONSTANT, value=(26, 26, 26))
    cv2.putText(canvas, label + clipped, (5, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                (80, 80, 255) if clipped else (225, 225, 225), 1, cv2.LINE_AA)
    return canvas, estimate


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", required=True)
    parser.add_argument("--model",
                        default="models/road_segmentation/v4_real_mix/best_ncnn_model")
    parser.add_argument("--worst", type=int, default=6,
                        help="frames where the two windows disagree most")
    parser.add_argument("--stride", type=int, default=3)
    parser.add_argument("--profile", default="vehicle",
                        help="which config/<profile>/road_sem.yaml the IPM comes from")
    parser.add_argument("--out", default="data/captures/bev_window_compare.png")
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
    frames = frames[::max(1, args.stride)]
    print(f"{session.name}: {len(frames)} frames sampled")

    calibration = vehicle_bev_calibration(args.profile)
    crop_top = calibration["crop_top_px"]
    print(f"IPM from config/{args.profile}/road_sem.yaml: "
          f"fx={calibration['fx']:.1f} pitch={calibration['pitch_down_deg']:.1f} deg")
    narrow_geometry, narrow_maps = make_maps(NARROW, calibration)
    wide_geometry, wide_maps = make_maps(WIDE, calibration)
    from ultralytics import YOLO
    model = YOLO(str(REPO_ROOT / args.model), task="semantic")

    scored = []
    for index, (seconds, payload) in enumerate(frames):
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        result = model.predict(image[crop_top:], imgsz=[192, 320], verbose=False)[0]
        road = keep_vehicle_connected(restore_crop_mask(semantic_array(result), crop_top))
        narrow = (mask_to_bev(road, *narrow_maps) > 0)[::-1, ::-1].T
        wide = (mask_to_bev(road, *wide_maps) > 0)[::-1, ::-1].T
        n_ys = narrow_geometry.y_min_m + (np.arange(narrow.shape[0]) + 0.5) * 0.01
        w_ys = wide_geometry.y_min_m + (np.arange(wide.shape[0]) + 0.5) * 0.01
        xs = narrow_geometry.x_min_m + (np.arange(narrow.shape[1]) + 0.5) * 0.01
        a = smc.row_mid(narrow, n_ys, xs, LOOKAHEAD_M, 2.0)
        b = smc.row_mid(wide, w_ys, xs, LOOKAHEAD_M, 2.0)
        gap = abs(a - b) if not (math.isnan(a) or math.isnan(b)) else (
            0.0 if math.isnan(a) and math.isnan(b) else 1.0)
        scored.append((gap, seconds, image, narrow, wide))
        if index % 150 == 0:
            print(f"  {index}/{len(frames)}", flush=True)

    scored.sort(key=lambda row: -row[0])
    tiles = []
    for gap, seconds, image, narrow, wide in scored[:args.worst]:
        left, _ = panel(narrow, narrow_geometry, image.shape[0], f"window +-{NARROW:.2f} m")
        right, _ = panel(wide, wide_geometry, image.shape[0], f"window +-{WIDE:.2f} m")
        camera = cv2.copyMakeBorder(image, 20, 0, 0, 0, cv2.BORDER_CONSTANT, value=(26, 26, 26))
        cv2.putText(camera, f"t={seconds:6.2f}s   difference {gap*100:.0f} cm", (5, 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (225, 225, 225), 1, cv2.LINE_AA)
        height = max(camera.shape[0], left.shape[0], right.shape[0])
        parts = [cv2.copyMakeBorder(p, 0, height - p.shape[0], 0, 0,
                                    cv2.BORDER_CONSTANT, value=(26, 26, 26))
                 for p in (camera, left, right)]
        tile = np.hstack(parts)
        tiles.append(cv2.copyMakeBorder(tile, 2, 2, 2, 2, cv2.BORDER_CONSTANT,
                                        value=(90, 90, 90)))

    legend = np.full((26, max(t.shape[1] for t in tiles), 3), 26, np.uint8)
    x = 8
    for text, colour in (("drivable", (55, 110, 55)),
                         ("window edge (ours)", (230, 230, 60)),
                         ("field of view (lens)", (60, 150, 240)),
                         ("estimate at 0.80 m", (60, 90, 255))):
        cv2.line(legend, (x, 13), (x + 18, 13), colour, 3)
        cv2.putText(legend, text, (x + 22, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                    (215, 215, 215), 1, cv2.LINE_AA)
        x += 32 + 8 * len(text)
    width = legend.shape[1]
    tiles = [cv2.copyMakeBorder(t, 0, 0, 0, width - t.shape[1], cv2.BORDER_CONSTANT,
                                value=(26, 26, 26)) for t in tiles]
    out = REPO_ROOT / args.out if not Path(args.out).is_absolute() else Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), np.vstack([legend] + tiles))
    print(f"\n{len(tiles)} tiles -> {out}")


if __name__ == "__main__":
    main()
