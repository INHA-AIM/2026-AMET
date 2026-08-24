#!/usr/bin/env python3
"""Validate a road semantic model on bag sessions it has never seen.

Why this exists next to ``evaluate_road_sem.py``
------------------------------------------------
``evaluate_road_sem.py`` scores the model against the **auto-generated labels**
on the held-out split.  That number cannot tell you whether the labels are right,
only whether the model reproduced them -- and the training runbook already
records that trap costing a whole training round (traffic-light labels were
uniformly wrong and mAP looked fine because train and val were wrong together).

So this scores the prediction against **evidence in the rendered frame** instead:
grass is never drivable, asphalt inside the predicted span should be predicted.
Those checks need no labels at all, so they work on the 2026-08-23 sessions,
which have detector labels but no road labels and were never part of road
training.

It also reports the BEV width check, but see the caveat printed with it.

    python3 tools/perception/dataset/validate_road_sem_on_bags.py \
        --model ../runs/semantic/road_binary_v2/weights/best.pt
"""

from __future__ import annotations

import argparse
import json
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
    validate_drivable_bev,
)
import road_label_geometry as rg  # noqa: E402
from road_label_geometry import ROAD_EFFECTIVE_PITCH_DOWN_DEG  # noqa: E402

#: Sessions recorded on 2026-08-23.  They carry detector labels but no road
#: labels, so no frame of them entered road training or its held-out split.
UNSEEN_PREFIX = "20260823_"
CROP_TOP = 72

#: Row of the horizon for the effective projection pitch.  Ground cannot appear
#: above it, so any road predicted there is impossible by geometry -- no label
#: needed to call it wrong.  A few rows of margin absorb the mask's own
#: quantisation at the vanishing line.
HORIZON_ROW = 180.0 - 201.38989331333283 * math.tan(math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG))
HORIZON_MARGIN_PX = 6


def semantic_array(result) -> np.ndarray:
    if result.semantic_mask is None:
        raise RuntimeError("model returned no semantic_mask; confirm task='semantic'")
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def evidence_scores(frame: np.ndarray, road: np.ndarray) -> dict | None:
    """Score one prediction against what the frame shows, with no labels."""

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    grass = cv2.inRange(hsv, rg.GRASS_LOW, rg.GRASS_HIGH) > 0
    asphalt = cv2.inRange(frame, rg.ROAD_BGR_LOW, rg.ROAD_BGR_HIGH) > 0
    paint = (cv2.inRange(hsv, rg.WHITE_LOW, rg.WHITE_HIGH) > 0) | \
            (cv2.inRange(hsv, rg.YELLOW_LOW, rg.YELLOW_HIGH) > 0)
    predicted = road > 0
    if predicted.sum() < 300:
        return None
    rows = np.flatnonzero(predicted.any(axis=1))
    span = np.zeros_like(predicted)
    span[rows.min():rows.max() + 1] = True
    drivable = (asphalt | paint) & span
    sky_limit = int(HORIZON_ROW - HORIZON_MARGIN_PX)
    above_horizon = int(predicted[:max(sky_limit, 0)].sum())
    return {
        # geometrically impossible: ground cannot project above the horizon
        "above_horizon_px": above_horizon,
        # road predicted on the verge: the failure that drives the car off track
        "grass_in_pred": float((predicted & grass).sum()) / predicted.sum(),
        # drivable surface the model missed, within its own vertical span
        "surface_recall": float((predicted & drivable).sum()) / max(drivable.sum(), 1),
        "pred_pixels": int(predicted.sum()),
    }


def run_session(model, session: Path, stride: int, bev_map, limit: int) -> dict:
    images = sorted((session / "dataset" / "images").glob("*.jpg"))
    if not images:
        return {}
    # Sample in short contiguous bursts rather than every Nth frame: spread for
    # coverage, adjacent within a burst so frame-to-frame stability is real.
    burst = 5
    picked = []
    for start in range(0, len(images), stride * burst):
        picked.extend(images[start:start + burst])
        if len(picked) >= limit:
            break
    picked = picked[:limit]
    grass, recall, widths, above = [], [], [], []
    reasons: dict[str, int] = {}
    worst_grass, worst_recall, worst_above = [], [], []
    empty = 0
    plausible = 0
    stability = []
    previous = None
    previous_index = None
    for path in picked:
        frame = cv2.imread(str(path))
        if frame is None:
            continue
        result = model.predict(frame[CROP_TOP:], imgsz=[192, 320], verbose=False)[0]
        road = restore_crop_mask(semantic_array(result), CROP_TOP)
        scored = evidence_scores(frame, road)
        if scored is None:
            empty += 1
            previous, previous_index = None, None
            continue
        grass.append(scored["grass_in_pred"])
        recall.append(scored["surface_recall"])
        above.append(scored["above_horizon_px"])
        worst_above.append((scored["above_horizon_px"], path.stem))
        worst_grass.append((scored["grass_in_pred"], path.stem))
        worst_recall.append((scored["surface_recall"], path.stem))
        # Exactly the runtime chain in road_sem_node: connectivity guard, metric
        # BEV, then the drivable check that decides sem output vs CV fallback.
        # Its accept rate is what actually determines whether this model is used.
        bev = mask_to_bev(keep_vehicle_connected(road), *bev_map)
        ok, reason, detail = validate_drivable_bev(bev)
        plausible += int(ok)
        reasons[reason] = reasons.get(reason, 0) + 1
        if "median_width_m" in detail:
            widths.append(detail["median_width_m"])
        # frame-to-frame agreement, only for genuinely adjacent frames
        index = int(path.stem.rsplit("_", 1)[1])
        if previous is not None and previous_index == index - 1:
            a, b = previous > 0, road > 0
            union = np.count_nonzero(a | b)
            if union:
                stability.append(np.count_nonzero(a & b) / union)
        previous, previous_index = road, index
    scored_count = len(grass)
    if not scored_count:
        return {}
    return {
        "frames_scored": scored_count,
        "empty_frames": empty,
        "grass_in_pred_median": round(float(np.median(grass)), 5),
        "grass_in_pred_p95": round(float(np.percentile(grass, 95)), 5),
        "grass_in_pred_max": round(float(np.max(grass)), 5),
        "surface_recall_median": round(float(np.median(recall)), 4),
        "surface_recall_p05": round(float(np.percentile(recall, 5)), 4),
        "above_horizon_frames": int(sum(v > 50 for v in above)),
        "above_horizon_px_p95": int(np.percentile(above, 95)) if above else 0,
        "above_horizon_px_max": int(max(above)) if above else 0,
        "bev_width_median_m": round(float(np.median(widths)), 3) if widths else None,
        "runtime_accept_rate": round(plausible / scored_count, 4),
        "runtime_reject_reasons": dict(sorted(reasons.items(), key=lambda kv: -kv[1])),
        "frame_to_frame_iou_median": (
            round(float(np.median(stability)), 4) if stability else None),
        "frame_to_frame_iou_p05": (
            round(float(np.percentile(stability, 5)), 4) if stability else None),
        "stability_pairs": len(stability),
        "worst_above_horizon_frames": [
            {"stem": stem, "above_horizon_px": value}
            for value, stem in sorted(worst_above, reverse=True)[:5] if value > 50
        ],
        "worst_grass_frames": [
            {"stem": stem, "grass_in_pred": round(value, 5)}
            for value, stem in sorted(worst_grass, reverse=True)[:5]
        ],
        "worst_recall_frames": [
            {"stem": stem, "surface_recall": round(value, 4)}
            for value, stem in sorted(worst_recall)[:5]
        ],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", required=True)
    parser.add_argument("--stride", type=int, default=6)
    parser.add_argument("--limit", type=int, default=220, help="frames per session")
    parser.add_argument("--sessions", nargs="*", help="default: the unseen 2026-08-23 sessions")
    parser.add_argument("--include-trained", action="store_true",
                        help="also score sessions the model was trained on, for contrast")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    from ultralytics import YOLO
    model = YOLO(args.model, task="semantic")

    root = REPO_ROOT / "data" / "sessions"
    if args.sessions:
        sessions = [Path(value).expanduser() for value in args.sessions]
    else:
        sessions = sorted(p for p in root.glob("*") if p.name.startswith(UNSEEN_PREFIX))
        if args.include_trained:
            sessions += sorted(p for p in root.glob("*") if not p.name.startswith(UNSEEN_PREFIX))
    # Same intrinsics/extrinsics as evaluate_road_sem.py, so the BEV window and
    # the empirical effective pitch match what the runtime and the gates use.
    bev_map = build_metric_bev_map(
        201.38989331333283, 201.38989331333283, 240.0, 180.0,
        0.107583, 0.138362,
        math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG),
        distortion_gain=0.0,
    )

    report = {"model": str(Path(args.model).resolve()), "sessions": {}}
    for session in sessions:
        stats = run_session(model, session, args.stride, bev_map, args.limit)
        if stats:
            report["sessions"][session.name] = stats
            seen = "trained" if not session.name.startswith(UNSEEN_PREFIX) else "UNSEEN"
            print(f"{session.name:42s} [{seen:7s}] "
                  f"grass_in_pred med {stats['grass_in_pred_median']*100:6.3f}% "
                  f"p95 {stats['grass_in_pred_p95']*100:6.3f}%  "
                  f"surface_recall med {stats['surface_recall_median']*100:5.1f}% "
                  f"p05 {stats['surface_recall_p05']*100:5.1f}%  "
                  f"empty {stats['empty_frames']:3d}  "
                  f"f2f_IoU {stats['frame_to_frame_iou_median']}  "
                  f"bev_w {stats['bev_width_median_m']}  "
                  f"sky_frames {stats['above_horizon_frames']:3d}  "
                  f"runtime_accept {stats['runtime_accept_rate']*100:5.1f}%")
    if args.output:
        Path(args.output).write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")
    print("\nBEV width caveat: BevGeometry spans y = -0.50..+0.50 m, so a road that is"
          "\n0.70-0.875 m wide is clipped whenever the car is offset from the centreline."
          "\nThat is why the auto-labels themselves score 'implausible_width' on 42% of"
          "\nthe offset_right split.  Read bev_plausible_rate as a BEV-window statistic,"
          "\nnot as a model defect.")


if __name__ == "__main__":
    main()
