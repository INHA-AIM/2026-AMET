#!/usr/bin/env python3
"""Evaluate a road semantic model with image and driving-boundary metrics."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception.road_sem_core import (  # noqa: E402
    boundary_error_samples,
    build_metric_bev_map,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    validate_drivable_bev,
)
from road_label_geometry import ROAD_EFFECTIVE_PITCH_DOWN_DEG  # noqa: E402


def semantic_array(result) -> np.ndarray:
    if result.semantic_mask is None:
        raise RuntimeError("model returned no semantic_mask; confirm task='semantic'")
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def paired_mask_path(root: Path, image_path: Path, mask_directory: str) -> Path:
    relative = image_path.resolve().relative_to(root.resolve())
    parts = list(relative.parts)
    try:
        index = parts.index("images")
    except ValueError as exc:
        raise ValueError(f"validation image is not under an images directory: {image_path}") from exc
    parts[index] = mask_directory
    return root.joinpath(*parts).with_suffix(".png")


def legacy_cv_mask(frame: np.ndarray) -> np.ndarray:
    """Current bev.py connected dark-road baseline, kept ROS-independent."""

    road = cv2.inRange(frame, np.array((0, 29, 0), np.uint8), np.array((121, 85, 120), np.uint8))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    road = cv2.morphologyEx(road, cv2.MORPH_CLOSE, kernel, iterations=1)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(road, connectivity=8)
    height, width = road.shape
    seeds = np.unique(labels[int(height * 0.82):, int(width * 0.25):int(width * 0.75)])
    valid = [index for index in seeds if index and stats[index, cv2.CC_STAT_AREA] >= 200]
    connected = np.where(np.isin(labels, valid), 255, 0).astype(np.uint8)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, np.array((0, 76, 90)), np.array((24, 255, 255)))
    yellow[:120] = 0
    yellow_count, yellow_labels, _yellow_stats, _ = cv2.connectedComponentsWithStats(yellow, 8)
    contact = cv2.dilate(connected, kernel, iterations=1)
    touching = np.bincount(yellow_labels[contact > 0], minlength=yellow_count)
    if touching.size:
        touching[0] = 0
    keep = np.zeros(yellow_count, np.uint8)
    keep[np.flatnonzero(touching)] = 255
    return cv2.bitwise_or(connected, keep[yellow_labels])


def accumulate(name: str, pred_full: np.ndarray, target_full: np.ndarray, ignore_full: np.ndarray, maps, stats):
    valid_pixels = ignore_full == 0
    pred_bool, target_bool = pred_full > 0, target_full > 0
    intersection = int(np.count_nonzero(pred_bool & target_bool & valid_pixels))
    union = int(np.count_nonzero((pred_bool | target_bool) & valid_pixels))
    stats[name]["intersection"] += intersection
    stats[name]["union"] += union
    stats[name]["pred_pixels"] += int(np.count_nonzero(pred_bool & valid_pixels))
    stats[name]["target_pixels"] += int(np.count_nonzero(target_bool & valid_pixels))
    pred_bev = mask_to_bev(pred_full, *maps)
    target_bev = mask_to_bev(target_full, *maps)
    plausible, _reason, _detail = validate_drivable_bev(pred_bev)
    stats[name]["plausible"] += int(plausible)
    stats[name]["empty"] += int(not np.any(pred_bev))
    samples = boundary_error_samples(pred_bev, target_bev)
    stats[name]["boundary"].extend(samples)


def summarize(raw: dict, frame_count: int) -> dict:
    union = raw["union"]
    denominator = raw["pred_pixels"] + raw["target_pixels"]
    errors = [abs(item[side]) for item in raw["boundary"] for side in ("left_error_m", "right_error_m")]
    outward = [item[side] for item in raw["boundary"] for side in ("left_outward_m", "right_outward_m")]
    return {
        "iou": raw["intersection"] / union if union else 0.0,
        "dice": 2 * raw["intersection"] / denominator if denominator else 0.0,
        "boundary_abs_p95_m": float(np.percentile(errors, 95)) if errors else None,
        "outward_over_005_rate": (
            sum(value > 0.05 for value in outward) / len(outward) if outward else None
        ),
        "connected_plausible_rate": raw["plausible"] / frame_count if frame_count else 0.0,
        "empty_frames": raw["empty"],
        "boundary_sample_count": len(raw["boundary"]),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--data", required=True)
    parser.add_argument("--reference-model", help="optional PT/NCNN parity reference")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--output", default="road_sem_evaluation.json")
    args = parser.parse_args()

    data_yaml = Path(args.data).expanduser().resolve()
    data = yaml.safe_load(data_yaml.read_text(encoding="utf-8"))
    root = Path(data["path"])
    # Training manifests preserve the host absolute path for provenance.  The
    # same dataset is mounted at /workspace in the ML container, so resolve
    # relative to the supplied YAML when that recorded host path is absent.
    if not root.is_dir():
        root = data_yaml.parent
    build = yaml.safe_load((root / "build_manifest.yaml").read_text(encoding="utf-8"))
    crop_top = int(build["crop_top_px"])
    input_h, input_w = map(int, build["network_input_hw"])
    images = sorted((root / data["val"]).iterdir())
    if args.limit > 0:
        images = images[:args.limit]
    if not images:
        raise SystemExit("validation set is empty")
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit("ultralytics with semantic task support is required") from exc

    model = YOLO(args.model, task="semantic")
    reference = YOLO(args.reference_model, task="semantic") if args.reference_model else None
    maps = build_metric_bev_map(
        201.38989331333283,
        201.38989331333283,
        240.0,
        180.0,
        0.107583,
        0.138362,
        # Same frame as the labels and opencv/bev.py.  This was hard-coded to
        # 15.0 while labels projected at 17.0, so the metric BEV disagreed with
        # the very masks it was scoring.
        math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG),
        distortion_gain=0.0,
    )
    empty_stats = lambda: {
        "intersection": 0, "union": 0, "pred_pixels": 0, "target_pixels": 0,
        "plausible": 0, "empty": 0, "boundary": [],
    }
    stats = {"sem": empty_stats(), "cv": empty_stats()}
    parity_intersection = parity_union = 0

    for image_path in images:
        image = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        target = cv2.imread(
            str(paired_mask_path(root, image_path, "masks")), cv2.IMREAD_GRAYSCALE
        )
        evaluation_path = paired_mask_path(root, image_path, "evaluation_masks")
        target_evaluation = (
            cv2.imread(str(evaluation_path), cv2.IMREAD_GRAYSCALE)
            if evaluation_path.is_file() else None
        )
        if image is None or target is None:
            raise RuntimeError(f"failed to load sample: {image_path}")
        pred = semantic_array(model.predict(image, imgsz=[input_h, input_w], verbose=False)[0])
        pred_full = keep_vehicle_connected(restore_crop_mask(pred, crop_top))
        target_road = np.where(
            (target_evaluation if target_evaluation is not None else target) == 1,
            255,
            0,
        ).astype(np.uint8)
        target_ignore = np.where(target == 255, 255, 0).astype(np.uint8)
        target_full = restore_crop_mask(target_road, crop_top)
        ignore_full = restore_crop_mask(target_ignore, crop_top)
        frame_full = np.zeros((360, 480, 3), np.uint8)
        frame_full[crop_top:] = cv2.resize(image, (480, 360 - crop_top))
        cv_full = legacy_cv_mask(frame_full)
        accumulate("sem", pred_full, target_full, ignore_full, maps, stats)
        accumulate("cv", cv_full, target_full, ignore_full, maps, stats)
        if reference is not None:
            ref = semantic_array(reference.predict(image, imgsz=[input_h, input_w], verbose=False)[0]) > 0
            cur = pred > 0
            parity_intersection += int(np.count_nonzero(ref & cur))
            parity_union += int(np.count_nonzero(ref | cur))

    summary = {
        "model": str(Path(args.model).resolve()),
        "data": str(data_yaml),
        "frames": len(images),
        "sem": summarize(stats["sem"], len(images)),
        "cv": summarize(stats["cv"], len(images)),
    }
    if reference is not None:
        summary["parity"] = {
            "reference_model": str(Path(args.reference_model).resolve()),
            "class_map_iou": parity_intersection / parity_union if parity_union else 1.0,
        }
    sem = summary["sem"]
    summary["gates"] = {
        "boundary_p95_le_003": sem["boundary_abs_p95_m"] is not None and sem["boundary_abs_p95_m"] <= 0.03,
        "outward_over_005_lt_0005": sem["outward_over_005_rate"] is not None and sem["outward_over_005_rate"] < 0.005,
        "connected_ge_099": sem["connected_plausible_rate"] >= 0.99,
        "empty_zero": sem["empty_frames"] == 0,
        "safer_than_cv": (
            sem["outward_over_005_rate"] is not None
            and summary["cv"]["outward_over_005_rate"] is not None
            and sem["outward_over_005_rate"] < summary["cv"]["outward_over_005_rate"]
        ),
    }
    if "parity" in summary:
        summary["gates"]["pt_ncnn_iou_ge_099"] = summary["parity"]["class_map_iou"] >= 0.99
    Path(args.output).write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
