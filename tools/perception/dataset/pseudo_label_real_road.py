#!/usr/bin/env python3
"""Create review-required road source layers from real-camera images.

This is deliberately not an unattended ground-truth generator.  It writes a
model proposal, conservative marking proposals and a triage status.  A frame
is eligible for sim2real training only after a person changes
``human_reviewed`` to true in ``frame_meta.jsonl`` after inspecting/correcting
the PNG layers.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception.road_sem_core import (  # noqa: E402
    build_metric_bev_map,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    row_bounds,
    row_for_x,
    validate_drivable_bev,
)


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}
LAYER_NAMES = ("road_full", "center_marking_yellow", "outer_boundary_white", "ignore")


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def semantic_array(result) -> np.ndarray:
    if result.semantic_mask is None:
        raise RuntimeError("model returned no semantic_mask; confirm task='semantic'")
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def marking_proposals(frame: np.ndarray, road: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Return conservative HSV paint proposals restricted to predicted road."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    yellow = cv2.inRange(hsv, np.array((0, 60, 65)), np.array((52, 255, 255)))
    white = cv2.inRange(hsv, np.array((0, 0, 140)), np.array((180, 80, 255)))
    road_bool = road > 0
    # White paint is only proposed near the road boundary.  Bright objects in
    # the road interior stay out of outer_boundary_white.
    kernel = np.ones((17, 17), np.uint8)
    boundary_band = cv2.subtract(cv2.dilate(road, kernel), cv2.erode(road, kernel)) > 0
    yellow = np.where((yellow > 0) & road_bool, 255, 0).astype(np.uint8)
    white = np.where((white > 0) & road_bool & boundary_band, 255, 0).astype(np.uint8)
    return yellow, white


def temporal_boundary_jump(current: np.ndarray, previous: np.ndarray | None, maps) -> float | None:
    if previous is None:
        return None
    current_bev, previous_bev = mask_to_bev(current, *maps), mask_to_bev(previous, *maps)
    jumps = []
    for x_m in (0.3, 0.5, 0.75, 1.0):
        row = row_for_x(x_m)
        cur, old = row_bounds(current_bev, row), row_bounds(previous_bev, row)
        if cur is None or old is None:
            continue
        jumps.extend((abs(cur[0] - old[0]), abs(cur[1] - old[1])))
    return max(jumps) if jumps else None


def triage(valid: bool, jump_m: float | None, max_jump_m: float) -> tuple[str, str]:
    if not valid:
        return "reject", "connectivity_or_width_gate"
    if jump_m is not None and jump_m > max_jump_m:
        return "review", "temporal_boundary_jump"
    return "accept", "automatic_candidate_only"


def draw_overlay(frame: np.ndarray, layers: dict[str, np.ndarray], status: str, detail: dict) -> np.ndarray:
    colour = np.zeros_like(frame)
    colour[layers["road_full"] > 0] = (50, 170, 60)
    colour[layers["center_marking_yellow"] > 0] = (0, 220, 255)
    colour[layers["outer_boundary_white"] > 0] = (255, 255, 255)
    active = np.any(colour != 0, axis=2)
    output = frame.copy()
    output[active] = cv2.addWeighted(frame, 0.45, colour, 0.55, 0)[active]
    cv2.putText(
        output,
        f"{status} width={detail.get('median_width_m', 'n/a')}",
        (6, 19),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (0, 0, 255) if status == "reject" else (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("images", help="directory containing extracted real-camera frames")
    parser.add_argument("--model", required=True, help="accepted sim best.pt or *_ncnn_model")
    parser.add_argument("--output", required=True, help="output dataset directory")
    parser.add_argument("--crop-top", type=int, default=72)
    parser.add_argument("--input-height", type=int, default=192)
    parser.add_argument("--input-width", type=int, default=320)
    parser.add_argument("--fx", type=float, default=261.559)
    parser.add_argument("--fy", type=float, default=261.559)
    parser.add_argument("--cx", type=float, default=231.820)
    parser.add_argument("--cy", type=float, default=169.603)
    parser.add_argument("--camera-x", type=float, default=0.107583)
    parser.add_argument("--camera-height", type=float, default=0.138362)
    parser.add_argument("--tilt-down-deg", type=float, default=15.0)
    parser.add_argument("--max-temporal-jump-m", type=float, default=0.15)
    parser.add_argument("--overlay-limit", type=int, default=200)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    source = Path(args.images).expanduser().resolve()
    images = sorted(path for path in source.iterdir() if path.suffix.lower() in IMAGE_SUFFIXES)
    if not images:
        raise SystemExit(f"no images found: {source}")
    destination = Path(args.output).expanduser().resolve()
    layer_root = destination / "road_layers"
    if layer_root.exists():
        if not args.force:
            raise SystemExit(f"road layers exist: {layer_root}; pass --force to rebuild them")
        # Preserve detector labels/images that may share the dataset directory.
        shutil.rmtree(layer_root)
    image_output = destination / "images"
    image_output.mkdir(parents=True, exist_ok=True)
    for name in (*LAYER_NAMES, "overlays"):
        (layer_root / name).mkdir(parents=True)

    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit("ultralytics with YOLO26 semantic support is required") from exc
    model = YOLO(args.model, task="semantic")
    maps = build_metric_bev_map(
        args.fx,
        args.fy,
        args.cx,
        args.cy,
        args.camera_x,
        args.camera_height,
        math.radians(args.tilt_down_deg),
    )

    rows, previous = [], None
    status_counts = {"accept": 0, "review": 0, "reject": 0}
    overlay_indices = set(np.linspace(0, len(images) - 1, min(args.overlay_limit, len(images)), dtype=int))
    for index, image_path in enumerate(images):
        frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
        if frame is None or frame.shape[:2] != (360, 480):
            raise SystemExit(f"expected 480x360 image: {image_path} ({None if frame is None else frame.shape})")
        stem = image_path.stem
        image_target = image_output / image_path.name
        if not image_target.exists() and image_path != image_target:
            shutil.copy2(image_path, image_target)
        prediction = model.predict(
            frame[args.crop_top:], imgsz=[args.input_height, args.input_width], verbose=False
        )[0]
        road = keep_vehicle_connected(restore_crop_mask(semantic_array(prediction), args.crop_top))
        road_bev = mask_to_bev(road, *maps)
        valid, gate, detail = validate_drivable_bev(road_bev)
        jump = temporal_boundary_jump(road, previous, maps)
        status, reason = triage(valid, jump, args.max_temporal_jump_m)
        yellow, white = marking_proposals(frame, road)
        layers = {
            "road_full": road,
            "center_marking_yellow": yellow,
            "outer_boundary_white": white,
            "ignore": np.zeros_like(road),
        }
        for name, mask in layers.items():
            cv2.imwrite(str(layer_root / name / f"{stem}.png"), mask)
        if index in overlay_indices or status != "accept":
            cv2.imwrite(
                str(layer_root / "overlays" / f"{stem}.jpg"),
                draw_overlay(frame, layers, status, detail),
            )
        rows.append({
            "stem": stem,
            "source_image": str(image_path),
            "frame_index": index + 1,
            "candidate_status": status,
            "candidate_reason": reason,
            "semantic_gate": gate,
            "temporal_boundary_jump_m": None if jump is None else round(float(jump), 4),
            "human_reviewed": False,
            "review_action": None,
            **detail,
        })
        status_counts[status] += 1
        previous = road

    with (layer_root / "frame_meta.jsonl").open("w", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")
    model_path = Path(args.model).expanduser().resolve()
    schema = {
        "schema_version": 1,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "source": "real camera model-assisted proposal; never ground truth before human review",
        "model": str(model_path),
        "model_sha256": sha256_file(model_path) if model_path.is_file() else None,
        "crop_top_px": args.crop_top,
        "network_input_hw": [args.input_height, args.input_width],
        "layers": list(LAYER_NAMES),
        "review_contract": {
            "eligible": "human_reviewed=true and review_action in [accepted, corrected]",
            "gold": "human_reviewed=true and review_action=gold; never train",
        },
        "status_counts": status_counts,
    }
    (layer_root / "schema.yaml").write_text(
        yaml.safe_dump(schema, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    print(yaml.safe_dump({"frames": len(rows), "status_counts": status_counts, "output": str(layer_root)}, allow_unicode=True, sort_keys=False))


if __name__ == "__main__":
    main()
