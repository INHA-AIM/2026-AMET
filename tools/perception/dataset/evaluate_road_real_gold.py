#!/usr/bin/env python3
"""Score a road model against hand-labelled real frames it has never seen.

Why a separate evaluator
------------------------
``evaluate_road_sem.py`` scores against the auto-generated sim labels, so it
answers "did the model reproduce its own labels".  On the real track there are
no projected labels at all, and the only trustworthy reference is a small set of
frames a person drew by hand and that were kept out of training -- the Roboflow
``valid`` split.  Twenty frames is enough for a pixel metric because each frame
is ~130k pixels; what twenty frames cannot measure is a per-frame failure rate.

Keep that split out of training.  The moment it is trained on, or used to pick
the checkpoint, the number stops meaning anything -- and this number is the only
honest read on whether sim2real worked.

Scoring skips the top ``--crop-top`` rows because the model never receives them.

Measured 2026-08-25 on 18 gold frames of the indoor practice track:

    road_binary_v2       (sim only)          IoU 0.042   raw
    road_binary_v2       (sim only)          IoU 0.554   grey-world normalised
    road_sim2real_v1     (+37 real frames)   IoU 0.966   raw

    python3 tools/perception/dataset/evaluate_road_real_gold.py \
        --gold ../roboflow-personal/amet-real-road-seed-v1/valid \
        --model ../runs/semantic/road_sim2real_v1/weights/last.pt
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
sys.path.insert(0, str(Path(__file__).resolve().parent))

from amet_perception.road_sem_core import (  # noqa: E402
    keep_vehicle_connected,
    restore_crop_mask,
)

DEFAULT_CROP_TOP = 72


def grey_world(image: np.ndarray) -> np.ndarray:
    """Neutralise an AWB colour cast by equalising the channel means."""

    values = image.astype(np.float32)
    means = values.reshape(-1, 3).mean(axis=0)
    return np.clip(values * (means.mean() / np.clip(means, 1e-3, None)), 0, 255).astype(np.uint8)


def semantic_array(result) -> np.ndarray:
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def score(prediction: np.ndarray, truth: np.ndarray, crop_top: int) -> dict:
    predicted = (prediction > 0)[crop_top:]
    actual = (truth > 0)[crop_top:]
    intersection = int((predicted & actual).sum())
    union = int((predicted | actual).sum())
    return {
        "iou": intersection / union if union else 1.0,
        "recall": intersection / actual.sum() if actual.sum() else float("nan"),
        "precision": intersection / predicted.sum() if predicted.sum() else float("nan"),
        # road claimed on pixels that are not road: the failure that leaves the track
        "false_positive_rate": int((predicted & ~actual).sum()) / max(int((~actual).sum()), 1),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--gold", required=True, help="Roboflow export valid/ directory")
    parser.add_argument("--model", required=True, help=".pt or a *_ncnn_model directory")
    parser.add_argument("--crop-top", type=int, default=DEFAULT_CROP_TOP)
    parser.add_argument("--grey-world", action="store_true",
                        help="also score with the colour cast neutralised")
    parser.add_argument("--connected", action="store_true", default=True,
                        help="apply the runtime connectivity guard (default on)")
    parser.add_argument("--output")
    args = parser.parse_args()

    images = sorted(Path(args.gold).glob("*.jpg"))
    if not images:
        raise SystemExit(f"no gold frames under {args.gold}")

    from ultralytics import YOLO
    model = YOLO(args.model, task="semantic")

    variants = [("raw", lambda image: image)]
    if args.grey_world:
        variants.append(("grey-world", grey_world))

    report = {"model": str(Path(args.model).resolve()), "gold": str(Path(args.gold).resolve()),
              "frames": len(images), "variants": {}}
    for label, prepare in variants:
        rows = []
        for image_path in images:
            truth = cv2.imread(str(image_path.with_name(image_path.stem + "_mask.png")),
                               cv2.IMREAD_UNCHANGED)
            image = cv2.imread(str(image_path))
            if truth is None or image is None:
                continue
            if truth.ndim == 3:
                truth = truth[:, :, 0]
            result = model.predict(prepare(image)[args.crop_top:], imgsz=[192, 320], verbose=False)[0]
            road = restore_crop_mask(semantic_array(result), args.crop_top)
            if args.connected:
                road = keep_vehicle_connected(road)
            rows.append({"stem": image_path.stem, **score(road, truth, args.crop_top)})
        if not rows:
            continue
        iou = np.array([r["iou"] for r in rows])
        summary = {
            "iou_mean": round(float(np.nanmean(iou)), 4),
            "iou_median": round(float(np.nanmedian(iou)), 4),
            "iou_p10": round(float(np.nanpercentile(iou, 10)), 4),
            "recall_mean": round(float(np.nanmean([r["recall"] for r in rows])), 4),
            "precision_mean": round(float(np.nanmean([r["precision"] for r in rows])), 4),
            "false_positive_rate_mean":
                round(float(np.nanmean([r["false_positive_rate"] for r in rows])), 4),
            "worst": sorted(rows, key=lambda r: r["iou"])[:5],
        }
        report["variants"][label] = summary
        print(f"{label:11s} IoU mean {summary['iou_mean']:.3f} median {summary['iou_median']:.3f} "
              f"p10 {summary['iou_p10']:.3f} | recall {summary['recall_mean']:.3f} "
              f"| precision {summary['precision_mean']:.3f} "
              f"| FP-on-nonroad {summary['false_positive_rate_mean']:.3f}")
    if args.output:
        Path(args.output).write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")
    print(f"\n{len(images)} gold frames. These must never enter training or checkpoint selection.")


if __name__ == "__main__":
    main()
