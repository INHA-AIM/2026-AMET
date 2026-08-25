#!/usr/bin/env python3
"""Render old-vs-vehicle IPM on straight real-camera frames only."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception.opencv import bev as lane_cv  # noqa: E402
from amet_perception.road_sem_core import (  # noqa: E402
    extract_road_corridor,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    row_bounds,
    row_for_x,
)

CROP_TOP = 72
SAMPLE_X_M = (0.20, 0.35, 0.50, 0.70, 0.95, 1.20)
CALIBRATION_X_M = (0.70, 0.95, 1.20)
VEHICLE_CAMERA = lane_cv.CameraModel(
    fx=261.559, fy=261.559, cx=231.820, cy=169.603,
    pitch_down_rad=np.deg2rad(15.6),
    x_m=0.1076, y_m=0.0, z_m=0.1430,
)


def semantic_array(result) -> np.ndarray:
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, np.uint8)


def bev_pixel(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((lane_cv.BEV_Y_MAX - y) / lane_cv.BEV_RESOLUTION - 0.5)),
        int(round((lane_cv.BEV_X_MAX - x) / lane_cv.BEV_RESOLUTION - 0.5)),
    )


def analyse(frame, road, camera):
    map_x, map_y = lane_cv.build_metric_bev_map(camera)
    bev = mask_to_bev(road, map_x, map_y)
    detector = lane_cv.YellowCenterlineDetector(camera)
    hsv = lane_cv.make_hsv_roi(frame)
    yellow = lane_cv.make_roi_color_mask(hsv, lane_cv.YELLOW_LOW, lane_cv.YELLOW_HIGH)
    lane = detector.process(frame, 1, hsv_roi=hsv, yellow_mask=yellow)
    path = [(float(point.x), float(point.y)) for point in lane.path]
    corridor = extract_road_corridor(
        bev, path, lane_confidence=float(lane.confidence), lane_width_m=0.70
    )
    widths = []
    for x_m in SAMPLE_X_M:
        bounds = row_bounds(bev, row_for_x(x_m))
        widths.append(None if bounds is None else float(bounds[1] - bounds[0]))
    return bev, corridor, widths


def tune_vehicle_camera(roads: list[np.ndarray]):
    """Fit only optical pitch and height; keep measured real intrinsics fixed."""

    best = None
    for pitch_deg in np.arange(13.5, 16.51, 0.10):
        for height_m in np.arange(0.130, 0.1471, 0.001):
            camera = lane_cv.CameraModel(
                fx=VEHICLE_CAMERA.fx, fy=VEHICLE_CAMERA.fy,
                cx=VEHICLE_CAMERA.cx, cy=VEHICLE_CAMERA.cy,
                pitch_down_rad=np.deg2rad(float(pitch_deg)),
                x_m=VEHICLE_CAMERA.x_m, y_m=VEHICLE_CAMERA.y_m,
                z_m=float(height_m),
            )
            map_x, map_y = lane_cv.build_metric_bev_map(camera)
            frame_widths = []
            for road in roads:
                bev = mask_to_bev(road, map_x, map_y)
                widths = []
                for x_m in CALIBRATION_X_M:
                    bounds = row_bounds(bev, row_for_x(x_m))
                    if bounds is not None:
                        widths.append(float(bounds[1] - bounds[0]))
                if len(widths) == len(CALIBRATION_X_M):
                    frame_widths.append(widths)
            if len(frame_widths) != len(roads):
                continue
            values = np.asarray(frame_widths, np.float64)
            width_rmse = float(np.sqrt(np.mean((values - 0.70) ** 2)))
            width_range = float(np.mean(np.ptp(values, axis=1)))
            score = width_rmse + 0.5 * width_range
            if best is None or score < best[0]:
                best = (score, camera, width_rmse, width_range)
    if best is None:
        raise RuntimeError("no valid real-frame IPM calibration candidate")
    return best


def render_bev(bev, corridor, widths, label):
    view = np.zeros((*bev.shape, 3), np.uint8)
    view[bev > 0] = (65, 95, 65)
    for point in corridor.points:
        cv2.circle(view, bev_pixel(point.x, point.y), 4, (0, 255, 0), -1)
    if len(corridor.points) >= 2:
        pixels = np.asarray([bev_pixel(point.x, point.y) for point in corridor.points], np.int32)
        cv2.polylines(view, [pixels], False, (0, 255, 0), 2, cv2.LINE_AA)
    visible = [value for value in widths if value is not None]
    stable = [value for value in widths[3:] if value is not None]
    spread = float(np.ptp(visible)) if len(visible) >= 2 else None
    stable_spread = float(np.ptp(stable)) if len(stable) >= 2 else None
    text = f"{label} | width=" + ",".join("--" if v is None else f"{v:.2f}" for v in widths)
    cv2.rectangle(view, (0, 0), (view.shape[1] - 1, 34), (10, 10, 10), -1)
    cv2.putText(view, text, (3, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.28,
                (255, 255, 255), 1, cv2.LINE_AA)
    stable_text = (
        f"range@0.7-1.2={stable_spread:.3f}m" if stable_spread is not None else
        "range@0.7-1.2=--"
    )
    cv2.putText(view, stable_text,
                (3, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (220, 220, 220), 1, cv2.LINE_AA)
    resized = cv2.resize(view, (195, 360), interpolation=cv2.INTER_NEAREST)
    tile = np.zeros((360, 240, 3), np.uint8)
    tile[:, 22:217] = resized
    return tile, spread, stable_spread


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--tune", action="store_true",
                        help="sweep pitch/height on the supplied real straight frames")
    parser.add_argument("images", nargs="+", type=Path)
    args = parser.parse_args()
    from ultralytics import YOLO
    model = YOLO(args.model, task="semantic")
    args.output.mkdir(parents=True, exist_ok=True)
    old_camera = lane_cv.DEFAULT_CAMERA_MODEL
    loaded = []
    for path in args.images:
        frame = cv2.imread(str(path))
        if frame is None or frame.shape[:2] != (360, 480):
            raise SystemExit(f"expected 480x360 real frame: {path}")
        prediction = model.predict(frame[CROP_TOP:], imgsz=[192, 320], verbose=False)[0]
        road = keep_vehicle_connected(restore_crop_mask(semantic_array(prediction), CROP_TOP))
        loaded.append((path, frame, road))
    tuned = VEHICLE_CAMERA
    tuning = None
    if args.tune:
        score, tuned, rmse, width_range = tune_vehicle_camera(
            [road for _path, _frame, road in loaded]
        )
        tuning = {"score": score, "width_rmse_m": rmse,
                  "mean_width_range_m": width_range}
    panels, report = [], []
    for path, frame, road in loaded:
        old_bev, old_corridor, old_widths = analyse(frame, road, old_camera)
        new_bev, new_corridor, new_widths = analyse(frame, road, tuned)
        raw = frame.copy()
        colour = np.zeros_like(raw)
        colour[road > 0] = (30, 175, 40)
        raw[road > 0] = cv2.addWeighted(frame, 0.5, colour, 0.5, 0)[road > 0]
        cv2.rectangle(raw, (0, 0), (479, 22), (10, 10, 10), -1)
        cv2.putText(raw, path.stem, (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                    (255, 255, 255), 1, cv2.LINE_AA)
        old_tile, old_spread, old_stable = render_bev(
            old_bev, old_corridor, old_widths, "OLD sim-derived"
        )
        new_tile, new_spread, new_stable = render_bev(
            new_bev, new_corridor, new_widths, "NEW vehicle"
        )
        panels.append(np.hstack((raw, old_tile, new_tile)))
        report.append({
            "image": str(path.resolve()),
            "old_widths_m": old_widths, "vehicle_widths_m": new_widths,
            "old_width_range_m": old_spread, "vehicle_width_range_m": new_spread,
            "old_stable_width_range_m": old_stable,
            "vehicle_stable_width_range_m": new_stable,
            "old_corridor_valid": old_corridor.valid,
            "vehicle_corridor_valid": new_corridor.valid,
        })
    cv2.imwrite(str(args.output / "vehicle_ipm_comparison.jpg"), np.vstack(panels))
    (args.output / "metrics.json").write_text(json.dumps({
        "input_policy": "20260825 real vehicle 15-degree joint-state sessions only",
        "vehicle_camera": {
            "fx": tuned.fx, "fy": tuned.fy,
            "cx": tuned.cx, "cy": tuned.cy,
            "pitch_down_deg": float(np.rad2deg(tuned.pitch_down_rad)),
            "camera_z_m": tuned.z_m,
        },
        "tuning": tuning,
        "sample_x_m": SAMPLE_X_M,
        "frames": report,
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
