#!/usr/bin/env python3
"""안정화기 문턱값을 실차 bag 으로 쓸어본다.

추론을 다시 돌리지 않는다 — `measure_path_jitter.py --dump` 이 저장해 둔
프레임별 곡선과 무게중심 표본을 읽어 문턱값만 바꿔 가며 다시 센다.
한 bag 추론이 1 분인데 이 스윕은 몇 초다.

```bash
python3 tools/perception/dataset/measure_path_jitter.py \\
    --bag data/sessions/<세션>/bag --model <ncnn> --dump /tmp/<세션>.json
python3 tools/perception/dataset/sweep_stabiliser.py /tmp/<세션>.json
```
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src" / "amet_perception"))
from amet_perception import path_stability  # noqa: E402

LOOKAHEADS_M = (0.30, 0.50, 0.80)
GATES_M = (0.04, 0.05, 0.08, 0.12)


class _Point:
    """MetricPoint 대신 쓰는 최소 표현. ROS 없이 돌리기 위한 것이다."""
    __slots__ = ("x", "y")

    def __init__(self, x, y):
        self.x, self.y = x, y


def run(frames, enabled=True, **kwargs):
    stabiliser = path_stability.PathStabiliser(**kwargs) if enabled else None
    lateral = {d: [] for d in LOOKAHEADS_M}
    counts = {}
    for frame in frames:
        coefficients, x_range = frame["coefficients"], frame["x_range"]
        reference = [_Point(x, y) for x, y in frame["centroid"]]
        if stabiliser is not None:
            corrected, corrected_range, status = stabiliser.update(
                coefficients, tuple(x_range) if x_range else None, reference)
            counts[status] = counts.get(status, 0) + 1
            if status == "corrected" and corrected is not None:
                coefficients, x_range = corrected, corrected_range
        for d in LOOKAHEADS_M:
            inside = coefficients and x_range and x_range[0] <= d <= x_range[1]
            lateral[d].append(float(np.polyval(coefficients, d)) if inside else None)
    return lateral, counts


def jump_stats(values):
    arr = np.asarray([v if v is not None else math.nan for v in values], dtype=np.float64)
    ok = np.isfinite(arr)
    # 끊긴 구간을 건너뛰고 이은 차이는 튐이 아니라 공백이다 — 세지 않는다.
    jumps = np.asarray([abs(arr[i] - arr[i - 1]) for i in range(1, arr.size)
                        if ok[i] and ok[i - 1]]) * 1000.0
    if not jumps.size:
        return None
    return {
        "p95": round(float(np.percentile(jumps, 95)), 1),
        "p99": round(float(np.percentile(jumps, 99)), 1),
        "max": round(float(jumps.max()), 1),
        "over50": round(100.0 * float((jumps > 50).mean()), 2),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dumps", nargs="+", type=Path)
    ap.add_argument("--gates", type=float, nargs="*", default=list(GATES_M))
    args = ap.parse_args()

    for dump in args.dumps:
        frames = json.loads(dump.read_text(encoding="utf-8"))
        print(f"\n===== {dump.stem} ({len(frames)} 프레임) =====")
        print(f"{'설정':<14}{'전방':>6}{'p95':>8}{'p99':>8}{'max':>9}{'>50mm':>8}   보정")
        rows = [("끔", dict(enabled=False))]
        rows += [(f"gate {int(g * 1000)}mm", dict(gate_m=g)) for g in args.gates]
        for label, kwargs in rows:
            lateral, counts = run(frames, **kwargs)
            touched = counts.get("corrected", 0) + counts.get("forced", 0)
            share = f"{100.0 * touched / max(len(frames), 1):.1f}%" if counts else "-"
            for index, d in enumerate(LOOKAHEADS_M):
                stat = jump_stats(lateral[d])
                if stat is None:
                    continue
                print(f"{label if not index else '':<14}{d:>6.2f}"
                      f"{stat['p95']:>8}{stat['p99']:>8}{stat['max']:>9}"
                      f"{stat['over50']:>8}   {share if not index else ''}")


if __name__ == "__main__":
    sys.exit(main() or 0)
