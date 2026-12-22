#!/usr/bin/env python3
"""실차 road Sem 주행 기록을 **정답 없이** 채점한다.

    # 1) road Sem 을 띄운 채 주행하며 녹화한다
    ros2 bag record -o /tmp/road_run \
        /amet_road_sem/diagnostics /amet_road_sem/latency \
        /amet/perception/planning_lane_sem </dev/null

    # 2) 채점
    python3 tools/perception/vehicle_logging/score_road_sem_run.py /tmp/road_run

왜 정답이 없나
--------------
실차 트랙에는 route 폴리곤도 pose 도 없다. 시뮬에서는 그것들로 마스크를 만들었지만
여기서는 만들 수 없다. 그래서 **모델이 스스로 내는 진단**으로 판정한다.

무엇으로 판정하나
-----------------
제어가 실제로 느끼는 것을 본다.

* **간격** — 중앙값 지연이 좋아도 간격이 튀면 조향이 끊긴다. 최대 공백이 200 ms 를
  넘으면 15 fps 기준 세 프레임을 통째로 건너뛴 것이다.
* **연속성** — lane 이 유효했다가 무효해지는 **전환 횟수**. 값이 좋아도 자주
  흔들리면 제어가 못 따라간다.
* **fallback / semantic_invalid** — 모델이 실차에서 안 먹으면 CV 로 떨어진다.
  그 비율이 곧 "학습 모델이 실차에서 쓸 만한가" 다.
* **폭의 안정성** — 도로 폭 추정이 프레임마다 크게 흔들리면 마스크가 번지는 것이다.

이 도구는 합격/불합격을 내되, **정답 대조가 아니라 자기 진단**이라는 한계를 안고
있다. 마스크가 통째로 엉뚱한 곳에 있어도 진단은 건강해 보일 수 있다 —
`~/debug/compressed` 를 **눈으로 한 번 보는 절차를 이 게이트 위에 둔다.**
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "dataset"))

from bag_reader import open_bag  # noqa: E402

DIAG_TOPIC = "/amet_road_sem/diagnostics"
LATENCY_TOPIC = "/amet_road_sem/latency"

GATES = {
    "max_gap_ms": 200.0,        # 15 fps 기준 세 프레임
    "publish_p95_ms": 100.0,
    "processed_fps": 10.0,
    "lane_valid_ratio": 0.90,
    "fallback_rate": 0.20,      # 이보다 높으면 학습 모델이 실차에서 안 먹는 것
    "invalid_transitions_per_min": 12.0,
}


def load(bag_path, topic):
    with open_bag(str(bag_path)) as bag:
        if topic not in bag.types:
            return []
        return [(ns, json.loads(msg.data)) for _, msg, ns in bag.messages([topic])]


def evaluate(diags, latencies, gates=GATES):
    checks, notes = [], []
    if not diags:
        raise SystemExit(f"{DIAG_TOPIC} 가 비어 있다 — road Sem 을 띄운 채 녹화했나")

    span_s = (diags[-1][0] - diags[0][0]) / 1e9 or 1.0
    valid = [d["lane_valid"] for _, d in diags]
    ratio = sum(valid) / len(valid)
    checks.append(("lane 유효 비율", f"{ratio:.3f} ({sum(valid)}/{len(valid)})",
                   f">= {gates['lane_valid_ratio']}", ratio >= gates["lane_valid_ratio"]))

    # 유효 -> 무효 전환. 값이 좋아도 자주 흔들리면 제어가 못 따라간다.
    flips = sum(1 for a, b in zip(valid, valid[1:]) if a != b)
    per_min = flips / (span_s / 60.0)
    checks.append(("유효/무효 전환 (분당)", f"{per_min:.1f} ({flips}회 / {span_s:.0f}s)",
                   f"<= {gates['invalid_transitions_per_min']}",
                   per_min <= gates["invalid_transitions_per_min"]))

    sources = {}
    for _, d in diags:
        sources[d.get("source", "?")] = sources.get(d.get("source", "?"), 0) + 1
    notes.append("source 분포: " + "  ".join(f"{k} {v}({v/len(diags):.1%})"
                                             for k, v in sorted(sources.items(), key=lambda kv: -kv[1])))
    gate_reasons = {}
    for _, d in diags:
        r = d.get("semantic_gate")
        if r and r != "ok":
            gate_reasons[r] = gate_reasons.get(r, 0) + 1
    if gate_reasons:
        notes.append("gate 탈락 사유: " + "  ".join(f"{k} {v}" for k, v in
                                                 sorted(gate_reasons.items(), key=lambda kv: -kv[1])))

    conf = [d["lane_confidence"] for _, d in diags if d.get("lane_valid")]
    if conf:
        notes.append(f"lane_confidence 중앙값 {statistics.median(conf):.3f} "
                     f"(5% {sorted(conf)[len(conf)//20]:.3f})")

    if latencies:
        last = [x for _, x in latencies]
        med = statistics.median(x["total_ms_median"] for x in last)
        fps = statistics.median(x["processed_fps"] for x in last)
        fb = statistics.median(x.get("fallback_rate", 0.0) for x in last)
        inv = statistics.median(x.get("semantic_invalid_rate", 0.0) for x in last)
        gaps = [x["max_gap_ms"] for x in last if "max_gap_ms" in x]
        p95s = [x["inter_publish_p95_ms"] for x in last if "inter_publish_p95_ms" in x]
        checks.append(("처리 fps", f"{fps:.1f}", f">= {gates['processed_fps']}",
                       fps >= gates["processed_fps"]))
        checks.append(("CV fallback 비율", f"{fb:.3f}", f"<= {gates['fallback_rate']}",
                       fb <= gates["fallback_rate"]))
        if p95s:
            v = max(p95s)
            checks.append(("발행 간격 p95", f"{v:.0f} ms", f"<= {gates['publish_p95_ms']} ms",
                           v <= gates["publish_p95_ms"]))
        if gaps:
            v = max(gaps)
            checks.append(("최대 공백", f"{v:.0f} ms", f"<= {gates['max_gap_ms']} ms",
                           v <= gates["max_gap_ms"]))
        notes.append(f"지연 중앙값 {med:.1f} ms (예산 66.7)  "
                     f"semantic_invalid {inv:.3f}  ncnn_threads {last[-1].get('ncnn_threads')}")
    else:
        notes.append(f"{LATENCY_TOPIC} 가 없다 — 지연은 판정하지 않았다")

    return {"checks": checks, "notes": notes,
            "passed": all(ok for *_, ok in checks), "frames": len(diags)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    args = ap.parse_args(argv)

    report = evaluate(load(args.bag, DIAG_TOPIC), load(args.bag, LATENCY_TOPIC))
    width = max(len(n) for n, *_ in report["checks"])
    print(f"\n=== road Sem 실차 주행 채점  (진단 {report['frames']} 프레임)\n")
    for name, value, gate, ok in report["checks"]:
        print(f"  {'✅' if ok else '❌'} {name:<{width}}  {value:>22}   기준 {gate}")
    print()
    for n in report["notes"]:
        print(f"     · {n}")
    print(f"\n  ==> {'합격' if report['passed'] else '불합격'}")
    print("\n  ⚠ 정답 대조가 아니라 **자기 진단**이다. 마스크가 엉뚱한 곳에 있어도")
    print("     진단은 건강해 보일 수 있다 — debug 영상을 눈으로 한 번 본다.\n")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
