#!/usr/bin/env python3
"""경로가 프레임 사이에 얼마나 튀는지 잰다.

발행되는 경로는 **매 프레임 독립**으로 계산된다. 마스크가 한 프레임 흔들리면
경로도 같이 흔들리고, 판제는 그걸 그대로 조향에 넣는다. 얼마나 튀는지 모르면
문턱값을 정할 수 없으므로 먼저 잰다.

무게중심만 쓴 신호도 같이 재서 **어느 쪽이 더 조용한지** 비교한다.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from bag_reader import open_bag  # noqa: E402

LOOKAHEADS_M = (0.30, 0.50, 0.80)


def lateral_at(points, x_m):
    """경로에서 전방 x_m 지점의 좌우 오프셋. 구간 밖이면 None."""
    if not points or len(points) < 2:
        return None
    xs = [p.x for p in points]
    ys = [p.y for p in points]
    if not (min(xs) <= x_m <= max(xs)):
        return None
    return float(np.interp(x_m, xs, ys))


def summarise(series):
    arr = np.asarray([v if v is not None else math.nan for v in series], dtype=np.float64)
    finite = np.isfinite(arr)
    out = {"n": int(arr.size), "valid_pct": round(100.0 * finite.sum() / max(arr.size, 1), 1)}
    # 튐은 **연속한 두 유효 프레임 사이**에서만 뜻이 있다. 끊긴 구간을 건너뛰고
    # 이은 차이는 튐이 아니라 공백이므로 세지 않는다.
    jumps = [abs(arr[i] - arr[i - 1])
             for i in range(1, arr.size) if finite[i] and finite[i - 1]]
    if not jumps:
        return out | {"jump_med_mm": None, "jump_p95_mm": None, "jump_max_mm": None}
    jumps = np.asarray(jumps) * 1000.0
    out |= {
        "pairs": int(jumps.size),
        "jump_med_mm": round(float(np.median(jumps)), 1),
        "jump_p95_mm": round(float(np.percentile(jumps, 95)), 1),
        "jump_p99_mm": round(float(np.percentile(jumps, 99)), 1),
        "jump_max_mm": round(float(jumps.max()), 1),
    }
    for threshold in (30, 50, 80, 120, 200):
        out[f"over_{threshold}mm_pct"] = round(100.0 * float((jumps > threshold).mean()), 2)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--model", required=True, type=Path)
    ap.add_argument("--fx", type=float, default=261.559)
    ap.add_argument("--fy", type=float, default=261.559)
    ap.add_argument("--cx", type=float, default=231.820)
    ap.add_argument("--cy", type=float, default=169.603)
    ap.add_argument("--pitch", type=float, default=15.0)
    ap.add_argument("--height", type=float, default=0.1382)
    ap.add_argument("--json", type=Path, default=None)
    ap.add_argument("--dump", type=Path, default=None,
                    help="프레임별 곡선과 무게중심 표본을 저장한다. 추론을 다시 "
                         "돌리지 않고 문턱값을 쓸어보기 위한 것이다.")
    ap.add_argument("--stabilise", action="store_true",
                    help="안정화기를 켠 상태로 잰다 (끈 결과와 비교용)")
    args = ap.parse_args()

    import warnings
    warnings.filterwarnings("ignore")
    from ultralytics import YOLO
    from amet_perception import path_stability
    from amet_perception import road_boundary
    from amet_perception.opencv import bev

    bev.FX, bev.FY, bev.CX, bev.CY = args.fx, args.fy, args.cx, args.cy
    bev.CAMERA_PITCH_DOWN_DEG = args.pitch
    bev.CAMERA_PITCH_DOWN_RAD = math.radians(args.pitch)
    bev.R_BASE_FROM_OPTICAL = bev.build_optical_to_base_rotation()
    bev.CAMERA_Z = args.height
    bev.CAMERA_POSITION = np.array([bev.CAMERA_X, bev.CAMERA_Y, args.height], dtype=np.float64)

    model = YOLO(str(args.model), task="semantic")
    stabiliser = path_stability.PathStabiliser() if args.stabilise else None
    dumped = [] if args.dump else None
    status_counts = {}
    centre_series = {d: [] for d in LOOKAHEADS_M}
    centroid_series = {d: [] for d in LOOKAHEADS_M}
    degraded = 0
    frames = 0

    with open_bag(str(args.bag)) as handle:
        for _topic, message, _ns in handle.messages(["/camera/image_raw/compressed"]):
            import cv2
            frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                continue
            frames += 1
            prediction = model.predict(frame, imgsz=(192, 320), verbose=False)[0]
            raw = prediction.semantic_mask.data
            mask = (raw.cpu().numpy() if hasattr(raw, "cpu") else np.asarray(raw)).squeeze()
            mask = (mask > 0).astype(np.uint8) * 255

            result, detail = road_boundary.build_lane_result_from_corridor(mask)
            if detail.get("degraded"):
                degraded += 1
            if stabiliser is not None:
                reference = road_boundary.extract_centroid_samples(mask)
                x_range = detail.get("x_range")
                corrected, corrected_range, status = stabiliser.update(
                    detail.get("coefficients"),
                    tuple(x_range) if x_range else None, reference)
                status_counts[status] = status_counts.get(status, 0) + 1
                if status == "corrected" and corrected is not None:
                    result = road_boundary.build_paths_from_curve(
                        corrected, corrected_range)
            if dumped is not None:
                dumped.append({
                    "coefficients": detail.get("coefficients"),
                    "x_range": detail.get("x_range"),
                    "centroid": [[p.x, p.y]
                                 for p in road_boundary.extract_centroid_samples(mask)],
                })
            centre = result.center.path if result.center.valid else None
            for d in LOOKAHEADS_M:
                centre_series[d].append(lateral_at(centre, d) if centre else None)

            # 같은 프레임을 무게중심만으로 — 비교 대상이다.
            samples = road_boundary.extract_centroid_samples(mask)
            coefficients, x_range, _ = road_boundary.fit_corridor_centre(
                [(samples, 0.0, "centroid")], min_span_m=0.20)
            for d in LOOKAHEADS_M:
                if coefficients is None or not (x_range[0] <= d <= x_range[1]):
                    centroid_series[d].append(None)
                else:
                    centroid_series[d].append(float(np.polyval(coefficients, d)))

    # 두 신호는 **같은 양**을 재고 있다 — road_full 의 무게중심은 도로 중앙이고
    # center 선도 도로 중앙이다. 그러니 얼마나 어긋나는지가 곧 문턱값의 근거다.
    agreement = {}
    for d in LOOKAHEADS_M:
        both = [(a, b) for a, b in zip(centre_series[d], centroid_series[d])
                if a is not None and b is not None]
        if not both:
            agreement[f"{d:.2f}m"] = {"pairs": 0}
            continue
        diff = np.asarray([a - b for a, b in both]) * 1000.0
        agreement[f"{d:.2f}m"] = {
            "pairs": len(both),
            "bias_mm": round(float(np.mean(diff)), 1),
            "abs_med_mm": round(float(np.median(np.abs(diff))), 1),
            "abs_p95_mm": round(float(np.percentile(np.abs(diff), 95)), 1),
            "abs_max_mm": round(float(np.abs(diff).max()), 1),
        }
        # 이 문턱을 넘으면 차선 쪽을 버리고 무게중심을 쓴다 — 몇 %나 버리게 되나.
        for gate in (60, 100, 150, 200):
            agreement[f"{d:.2f}m"][f"reject_over_{gate}mm_pct"] = round(
                100.0 * float((np.abs(diff) > gate).mean()), 2)

    # **차분** 비교. 무게중심은 치우쳐 있지만 그 치우침은 한 프레임 사이에 거의
    # 변하지 않는다 — 그러니 차분을 보면 치우침이 상쇄되고 "도로가 실제로 얼마나
    # 움직였나" 만 남는다. 차선이 그보다 훨씬 크게 움직였다면 그건 튄 것이다.
    differential = {}
    for d in LOOKAHEADS_M:
        a = centre_series[d]
        b = centroid_series[d]
        rows = [(a[i] - a[i - 1], b[i] - b[i - 1]) for i in range(1, len(a))
                if None not in (a[i], a[i - 1], b[i], b[i - 1])]
        if not rows:
            differential[f"{d:.2f}m"] = {"pairs": 0}
            continue
        dc = np.asarray([r[0] for r in rows]) * 1000.0
        dg = np.asarray([r[1] for r in rows]) * 1000.0
        excess = np.abs(dc - dg)
        entry = {
            "pairs": len(rows),
            "excess_med_mm": round(float(np.median(excess)), 1),
            "excess_p95_mm": round(float(np.percentile(excess, 95)), 1),
            "excess_max_mm": round(float(excess.max()), 1),
        }
        for gate in (30, 50, 80, 120):
            flagged = excess > gate
            entry[f"gate_{gate}mm_flag_pct"] = round(100.0 * float(flagged.mean()), 2)
            # 걸러낸 프레임의 차선 이동량 — 진짜 튐이라면 여기가 크게 나온다.
            if flagged.any():
                entry[f"gate_{gate}mm_centre_move_med_mm"] = round(
                    float(np.median(np.abs(dc[flagged]))), 1)
                entry[f"gate_{gate}mm_centroid_move_med_mm"] = round(
                    float(np.median(np.abs(dg[flagged]))), 1)
        differential[f"{d:.2f}m"] = entry

    report = {
        "bag": str(args.bag), "frames": frames,
        "agreement_centre_vs_centroid": agreement,
        "differential": differential,
        "degraded_pct": round(100.0 * degraded / max(frames, 1), 1),
        "stabiliser": {k: round(100.0 * v / max(frames, 1), 1)
                       for k, v in sorted(status_counts.items())} or None,
        "centre": {f"{d:.2f}m": summarise(centre_series[d]) for d in LOOKAHEADS_M},
        "centroid_only": {f"{d:.2f}m": summarise(centroid_series[d]) for d in LOOKAHEADS_M},
    }
    print(json.dumps(report, indent=2, ensure_ascii=False))
    if args.dump:
        args.dump.write_text(json.dumps(dumped), encoding="utf-8")
        print(f"{len(dumped)} 프레임 -> {args.dump}")
    if args.json:
        args.json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main() or 0)
