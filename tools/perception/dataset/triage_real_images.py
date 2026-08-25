#!/usr/bin/env python3
"""Sort real-track camera frames into pass / review / reject for road labelling.

Real frames carry no pose and no route, so nothing can say in advance whether a
frame *can* hold a road label.  What can be checked is whether the sim road
model, once the camera's colour cast is neutralised, finds a plausible lane in
front of the car -- the same chain ``road_sem_node`` runs.

The colour step matters more than anything else here.  On the physicar-1
frames as downloaded the sim model returns an empty mask on 60.7% of driving
views; after grey-world normalisation that falls to 1.3%.  The real camera runs
AWB with no IR-cut filter, so the road sits at H~141 against the sim's H~107,
and the model has simply never seen that hue.

Three outcomes, and the middle one is not a failure:

    pass    a plausible lane ahead -- label these first
    review  road is visible but the car is not square in the lane, so the width
            check cannot confirm a lane.  Same thing happens on our own
            offset_right and weave_slalom sim sessions; the frames are usable,
            they just need a human to look
    reject  no road found at all, or a signboard stands between camera and road

    python3 tools/perception/dataset/triage_real_images.py \
        --images ../roboflow-personal/physicar-1-originals/images \
        --out ../roboflow-personal/physicar-1-curated \
        --model ../runs/semantic/road_binary_v2/weights/best.pt
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import sys
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from amet_perception.road_sem_core import (  # noqa: E402
    build_metric_bev_map,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    validate_drivable_bev,
)
from road_label_geometry import ROAD_EFFECTIVE_PITCH_DOWN_DEG  # noqa: E402

CROP_TOP = 72
PASS_STATUS = {"ok"}
REJECT_STATUS = {"no_road_found", "sign_blocks_road", "empty", "bad_image"}
#: A labelled box counts as blocking only when it is both large and low in the
#: frame.  Box area alone does not separate junk from good frames: the Roboflow
#: boxes mark the numeral, not the board, so a clear driving view with a sign at
#: the edge scores higher (0.14) than most unusable close-ups (0.005-0.02).
BLOCK_AREA = 0.15
BLOCK_MIN_CY = 0.30
MIN_ROAD_PIXELS = 1500


def grey_world(image: np.ndarray) -> np.ndarray:
    """Neutralise the AWB colour cast by equalising the channel means."""

    values = image.astype(np.float32)
    means = values.reshape(-1, 3).mean(axis=0)
    return np.clip(values * (means.mean() / np.clip(means, 1e-3, None)), 0, 255).astype(np.uint8)


def load_block_boxes(labels_root: Path | None) -> dict[str, list[tuple]]:
    """YOLO boxes keyed by original frame stem, from a Roboflow export."""

    boxes: dict[str, list[tuple]] = {}
    if labels_root is None:
        return boxes
    # Only files inside a labels/ directory -- an export root also holds READMEs.
    for path in sorted(labels_root.rglob("labels/*.txt")):
        stem = re.sub(r"_jpg\.rf\.[0-9a-f]+$", "", path.stem)
        if stem in boxes:
            continue
        found = []
        for line in path.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) >= 5:
                found.append(tuple(float(value) for value in parts[1:5]))
        boxes[stem] = found
    return boxes


def semantic_array(result) -> np.ndarray:
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def overlay(image: np.ndarray, road: np.ndarray, caption: str) -> np.ndarray:
    output = image.copy()
    colour = np.zeros_like(image)
    colour[road > 0] = (50, 170, 60)
    active = np.any(colour != 0, axis=2)
    output[active] = cv2.addWeighted(image, 0.5, colour, 0.5, 0)[active]
    binary = (road > 0).astype(np.uint8) * 255
    output[cv2.subtract(binary, cv2.erode(binary, np.ones((3, 3), np.uint8))) > 0] = (0, 0, 255)
    output = cv2.copyMakeBorder(output, 18, 2, 2, 2, cv2.BORDER_CONSTANT, value=(35, 35, 35))
    cv2.putText(output, caption, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1,
                cv2.LINE_AA)
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--images", required=True, help="directory of native-resolution frames")
    parser.add_argument("--out", required=True)
    parser.add_argument("--model", required=True)
    parser.add_argument("--box-labels", help="optional Roboflow labels root, for the blocking rule")
    parser.add_argument("--no-overlays", action="store_true")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    images = sorted(p for p in Path(args.images).iterdir()
                    if p.suffix.lower() in {".jpg", ".jpeg", ".png"})
    if not images:
        raise SystemExit(f"no images under {args.images}")
    destination = Path(args.out)
    if destination.exists():
        if not args.force:
            raise SystemExit(f"output exists: {destination}; pass --force to rebuild")
        shutil.rmtree(destination)
    for name in ("pass", "review", "reject"):
        (destination / name).mkdir(parents=True)
    if not args.no_overlays:
        (destination / "overlays").mkdir(parents=True)

    boxes = load_block_boxes(Path(args.box_labels) if args.box_labels else None)
    from ultralytics import YOLO
    model = YOLO(args.model, task="semantic")
    maps = build_metric_bev_map(
        201.38989331333283, 201.38989331333283, 240.0, 180.0,
        0.107583, 0.138362, math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG), distortion_gain=0.0,
    )

    status: dict[str, str] = {}
    for path in images:
        # Key and file name on the FULL stem "<image_id>__<original>".  The
        # original frame names are not unique across the project -- 34 of the
        # 2264 collide -- and keying on them silently dropped those frames.
        stem = path.stem
        image = cv2.imread(str(path))
        road = np.zeros((360, 480), np.uint8)
        if image is None or image.shape[:2] != (360, 480):
            status[stem] = "bad_image"
        elif any(w * h > BLOCK_AREA and cy > BLOCK_MIN_CY
                 for _cx, cy, w, h in boxes.get(stem.split("__", 1)[-1], [])):
            status[stem] = "sign_blocks_road"
        else:
            result = model.predict(grey_world(image)[CROP_TOP:], imgsz=[192, 320], verbose=False)[0]
            road = keep_vehicle_connected(restore_crop_mask(semantic_array(result), CROP_TOP))
            if int((road > 0).sum()) < MIN_ROAD_PIXELS:
                status[stem] = "no_road_found"
            else:
                ok, reason, _detail = validate_drivable_bev(mask_to_bev(road, *maps))
                status[stem] = "ok" if ok else reason
        bucket = ("pass" if status[stem] in PASS_STATUS
                  else "reject" if status[stem] in REJECT_STATUS else "review")
        if image is not None:
            cv2.imwrite(str(destination / bucket / f"{stem}.jpg"), image)
            if not args.no_overlays:
                cv2.imwrite(str(destination / "overlays" / f"{stem}.jpg"),
                            overlay(image, road, f"{bucket} | {stem} | {status[stem]}"))

    counts = Counter(status.values())
    buckets = Counter(
        "pass" if s in PASS_STATUS else "reject" if s in REJECT_STATUS else "review"
        for s in status.values()
    )
    (destination / "triage.json").write_text(json.dumps({
        "images": str(Path(args.images).resolve()),
        "model": str(Path(args.model).resolve()),
        "selector": "grey-world -> semantic model -> keep_vehicle_connected -> validate_drivable_bev",
        "buckets": dict(buckets),
        "status_counts": dict(counts),
        "status": status,
    }, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")

    print(f"{len(images)} frames")
    for name in ("pass", "review", "reject"):
        print(f"   {name:7s} {buckets.get(name, 0):5d}")
    print("   status:", dict(counts.most_common()))
    print(f"\nwrote {destination}")
    print("Move frames between the folders by hand; triage.json keeps the original call.")


if __name__ == "__main__":
    main()
