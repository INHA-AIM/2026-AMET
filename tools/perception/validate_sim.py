#!/usr/bin/env python3
"""검출기를 **통합 상태로** 시뮬에서 검증하고 합격/불합격을 낸다.

    # 1) 시뮬에서 검출기를 띄운 채 한 바퀴 녹화한다 (s2-runbook 6)
    ros2 launch amet_bringup detector.launch.py profile:=sim \
        model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model
    TAG=v15_validate \
    EXTRA_TOPICS="/amet/perception/state /amet_detector/latency /traffic_light/green_flag" \
      ./tools/perception/data_collection/record_session.sh

    # 2) 판정한다 (ROS 없이 학습 PC 에서도 돈다)
    python3 tools/perception/validate_sim.py data/sessions/<세션>/bag

    # 두 모델 비교
    python3 tools/perception/validate_sim.py A/bag B/bag --label v12 --label v15

왜 val mAP 로는 부족한가
------------------------
mAP 는 **모델**을 재고 이 도구는 **파이프라인**을 잰다. mAP 가 0.97 이어도 다음은
전부 통과 못 할 수 있고, 실제로 그중 셋은 과거에 한 번씩 우리를 물었다:

* 방위 **부호**가 뒤집혀도 mAP 는 그대로다 — 조향이 반대로 나가는데.
* NCNN 스레드 과다로 지연이 15 배가 돼도 mAP 는 그대로다 (s2-runbook 6.6).
* 거리 추정은 박스 높이/지면 가정에서 나오므로 mAP 와 아예 무관하다.
* 빨강에서 ``green_flag`` 가 한 번이라도 뜨면 10 초 패널티다. val 에는 이 개념이 없다.

정답을 어디서 얻나
------------------
녹화한 bag 안에 ``/sim_truth_publisher/*`` 가 같이 들어 있다. 검출기 출력과 **같은
레코더가 같은 시계로** 기록했으므로 추가 실행 없이 대조할 수 있다.

시각 정합은 ``/amet/perception/state`` 의 ``header.stamp``(촬영 시점의 시뮬 시계)를
기준으로 한다 — bag 수신 시각을 쓰면 검출 지연(30~50 ms)만큼 늦은 정답과 비교하게
되고, 회전 중에는 그것만으로 방위가 밀린다(generate_labels 의 ``--pose-lag-ms`` 와
같은 함정이다).
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / "dataset"))

import camera_projection as cp  # noqa: E402
import generate_labels as gl  # noqa: E402
from bag_reader import open_bag  # noqa: E402

STATE_TOPIC = "/amet/perception/state"
LATENCY_TOPIC = "/amet_detector/latency"
GREEN_FLAG_TOPIC = "/traffic_light/green_flag"
OBJECTS_TOPIC = "/sim_truth_publisher/objects"
LIGHTS_TOPIC = "/sim_truth_publisher/traffic_lights"
POSE_TOPIC = "/sim_truth_publisher/vehicle_pose"
JOINT_TOPIC = "/joint_states"
CAMERA_TOPIC = "/camera/image_raw/compressed"

TRAFFIC_NAMES = {0: "UNKNOWN", 1: "RED", 2: "YELLOW", 3: "GREEN"}

#: 판정 임계. 근거는 문서 참조 — 여기서 바꾸면 그 근거도 같이 고친다.
GATES = {
    "latency_median_ms": 66.7,   # 15 fps 프레임 예산
    "latency_p95_ms": 100.0,     # p95 는 예산을 넘어도 되지만 한도가 있다
    "dropped": 0,                # 한 장이라도 흘리면 추론이 못 따라가는 것
    "processed_fps": 13.0,       # 카메라 15 fps 대비
    "bearing_abs_err_rad": 0.09, # 5 도. 콘 회피 판단에 쓰는 값이다
    "range_abs_err_m": 0.60,
    "cone_recall_near": 0.95,    # 3 m 이내
    "false_go": 0,               # 절대 0. 10 초 패널티
}

#: 정답 콘이 "보인다"고 볼 조건. detector 의 min_box_px_cone 과 맞춘다.
MIN_CONE_BOX_PX = 12.0
#: 방위·거리 정확도는 **가까운 콘**에서만 잰다. 판단에 쓰는 것이 그것이다.
NEAR_RANGE_M = 3.0
#: 차량 pose 가 이보다 오래되면 그 프레임은 버린다. pose 는 20 Hz 로 나오므로
#: 보간 후 이 값을 넘는 것은 토픽이 끊긴 구간뿐이다.
MAX_POSE_GAP_MS = 60.0
#: 물체 정답은 **5 Hz** 다(주기 200 ms). 그런데 콘은 세션 중 움직이지 않으므로
#: 오래된 메시지를 써도 무해하다 — 움직이는 것은 차량뿐이고 그건 pose 로 따로 잡는다.
#: 60 ms 로 잡았다가 1477 프레임 중 620 개를 통째로 버린 적이 있다.
#: (콘을 실제로 옮기는 세션이면 아래 :func:`cones_moved` 가 경고한다.)
MAX_OBJECT_GAP_MS = 300.0


# ── bag 읽기 ────────────────────────────────────────────────────────────

def load_records(bag_path):
    """bag 에서 필요한 토픽을 모아 **시뮬 시각(ns) 기준**으로 정렬해 돌려준다."""
    topics = [STATE_TOPIC, LATENCY_TOPIC, GREEN_FLAG_TOPIC, OBJECTS_TOPIC,
              LIGHTS_TOPIC, POSE_TOPIC, JOINT_TOPIC, CAMERA_TOPIC]
    required = [STATE_TOPIC, LATENCY_TOPIC, GREEN_FLAG_TOPIC, OBJECTS_TOPIC,
                LIGHTS_TOPIC, POSE_TOPIC, JOINT_TOPIC]
    raw = {t: [] for t in topics}
    with open_bag(str(bag_path)) as bag:
        present = set(bag.types)
        missing = [t for t in required if t not in present]
        if missing:
            raise SystemExit(
                f"{bag_path}: 필수 토픽이 없다 {missing}\n"
                "검출기를 띄우고 EXTRA_TOPICS 를 지정해 녹화해야 한다 "
                "(validate_sim.py 맨 위 예시).")
        for topic, msg, bag_ns in bag.messages([t for t in topics if t in present]):
            raw[topic].append((bag_ns, msg))

    empty = [t for t in required if not raw[t]]
    if empty:
        raise SystemExit(f"{bag_path}: 필수 토픽에 메시지가 없다 {empty}")

    # header 가 있는 토픽으로 bag 시각 -> 시뮬 시각 사상을 만든다. header 가 없는
    # std_msgs/String 정답 토픽도 이걸로 옮겨야 같은 시계에서 비교된다.
    to_sim = gl.build_bag_to_sim(raw[POSE_TOPIC] + raw[CAMERA_TOPIC]) or (lambda ns: ns)
    return {topic: gl.retime(items, to_sim) for topic, items in raw.items()}


def _payload(msg):
    """``std_msgs/String`` 의 JSON 본문."""
    return json.loads(msg.data)


def _stamp_ns(msg):
    return int(msg.stamp.sec) * 1_000_000_000 + int(msg.stamp.nanosec)


def _nearest(items, stamp_ns):
    """``(sim_ns, msg)`` 정렬 목록에서 가장 가까운 것과 간격(ms)."""
    if not items:
        return None, float("inf")
    keys = [t for t, _ in items]
    i = bisect.bisect_left(keys, stamp_ns)
    best = min((c for c in (i - 1, i) if 0 <= c < len(items)),
               key=lambda c: abs(keys[c] - stamp_ns))
    return items[best][1], abs(keys[best] - stamp_ns) / 1e6


# ── 정답 기하 ───────────────────────────────────────────────────────────

def truth_cones(objects_msg, vehicle_pose, pitch_down_rad, min_box_px=MIN_CONE_BOX_PX):
    """지금 카메라에 **보이는** 콘들을 ``(bearing_rad, range_m, box_h_px)`` 로.

    bearing 은 검출기와 **같은 정의**로 낸다 — 투영 픽셀 열에서
    ``-atan2(u - cx, fx)``. 광학 좌표에서 직접 각을 내면 왜곡 보정만큼 어긋나서,
    검출기가 절대 낼 수 없는 값과 비교하게 된다.

    range 는 카메라에서 콘 밑면까지의 **수평** 거리다. 검출기의
    ``_range_from_ground`` 가 재는 것이 그것이다.
    """
    out = []
    for obj in _payload(objects_msg).get("objects", []):
        if not obj.get("name", "").startswith("cone"):
            continue
        pose, size = obj["pose"], obj["size"]
        bbox = cp.project_object_bbox(pose, size, vehicle_pose, pitch_down_rad, shape="cone")
        if bbox is None:
            continue
        x1, y1, x2, y2 = bbox
        u = (x1 + x2) / 2.0
        box_h = y2 - y1
        if not (0.0 <= u <= cp.IMAGE_WIDTH) or box_h < min_box_px:
            continue
        base = cp.world_to_base((pose["x"], pose["y"], pose["z"]), vehicle_pose)
        cam = cp.camera_position_for_pitch(pitch_down_rad)
        out.append((
            -math.atan2(u - cp.CX, cp.FX),
            math.hypot(base[0] - cam[0], base[1] - cam[1]),
            box_h,
        ))
    return sorted(out, key=lambda c: c[1])


def cones_moved(items, tol_m=0.05):
    """세션 중 콘이 움직였나. 움직였다면 물체 정답의 시각 지연이 오차가 된다."""
    first = None
    for _, msg in items:
        here = {o["name"]: (o["pose"]["x"], o["pose"]["y"])
                for o in _payload(msg).get("objects", []) if o.get("name", "").startswith("cone")}
        if first is None:
            first = here
            continue
        for name, (x, y) in here.items():
            if name in first and math.hypot(x - first[name][0], y - first[name][1]) > tol_m:
                return True
    return False


def truth_light_state(lights_msg):
    """정답 신호등 색. 여러 개면 ``red`` 가 있는 쪽을 택한다(보수적)."""
    states = [l.get("state", "").upper() for l in _payload(lights_msg).get("lights", [])]
    for want in ("RED", "YELLOW", "GREEN"):
        if want in states:
            return want
    return "UNKNOWN"


# ── 판정 ────────────────────────────────────────────────────────────────

def evaluate(records, gates=GATES):
    """레코드를 훑어 항목별 수치와 합격 여부를 낸다."""
    checks, notes = [], []

    # 1) 지연 — 검출기가 스스로 보고한 값을 그대로 쓴다
    lat = [_payload(m) for _, m in records.get(LATENCY_TOPIC, [])]
    if lat:
        med = statistics.median(d["total_ms_median"] for d in lat)
        p95 = max(d["total_ms_p95"] for d in lat)
        dropped = sum(d.get("dropped_in_callback", 0) for d in lat)
        fps = statistics.median(d.get("processed_fps", 0.0) for d in lat)
        last = lat[-1]
        checks += [
            ("지연 중앙값", f"{med:.1f} ms", f"<= {gates['latency_median_ms']} ms",
             med <= gates["latency_median_ms"]),
            ("지연 p95", f"{p95:.1f} ms", f"<= {gates['latency_p95_ms']} ms",
             p95 <= gates["latency_p95_ms"]),
            ("흘린 프레임", f"{dropped}", f"== {gates['dropped']}", dropped == gates["dropped"]),
            ("처리 fps", f"{fps:.1f}", f">= {gates['processed_fps']}",
             fps >= gates["processed_fps"]),
        ]
        notes.append(f"ncnn_threads={last.get('ncnn_threads')} "
                     f"omp={last.get('omp_wait_policy')} infer={last.get('infer_ms')} ms")
    else:
        notes.append(f"{LATENCY_TOPIC} 가 없다 — 지연은 판정하지 않았다")

    # 2) 콘 — 정답 기하와 프레임별 대조
    bearing_err, bearing_err_mirrored = [], []
    #: 거리 오차는 **구간별로** 모은다. 지면 가정 거리는 박스 아랫변이 지평선에
    #: 가까워질수록 발산하므로 (light_sweep 세션에서 중앙값 22.5 m 가 나왔다)
    #: 전체 중앙값 하나로 재면 판정이 무의미하다. 판정은 3 m 이내만 한다.
    range_bins = {"<=1.5 m": [], "1.5~3 m": [], "3~5 m": [], "> 5 m": []}
    near_seen = near_hit = 0
    far_seen = far_hit = 0
    ghosts = frames = skipped = 0

    for _, state in records.get(STATE_TOPIC, []):
        stamp = _stamp_ns(state)
        objects, gap_o = _nearest(records[OBJECTS_TOPIC], stamp)
        joint, _ = _nearest(records.get(JOINT_TOPIC, []), stamp)
        if objects is None or gap_o > MAX_OBJECT_GAP_MS or joint is None:
            skipped += 1
            continue
        pose, gap_p = gl.interpolate_vehicle_pose(records[POSE_TOPIC], stamp)
        tilt = gl.extract_tilt_rad(joint)
        if pose is None or gap_p > MAX_POSE_GAP_MS or tilt is None:
            skipped += 1
            continue
        frames += 1

        cones = truth_cones(objects, pose, cp.tilt_joint_to_pitch_down_rad(tilt))
        near = [c for c in cones if c[1] <= NEAR_RANGE_M]
        if near:
            near_seen += 1
            near_hit += bool(state.cone_detected)
        elif cones:
            far_seen += 1
            far_hit += bool(state.cone_detected)

        if state.cone_detected:
            if not cones:
                ghosts += 1
                continue
            # **연관**: 보고된 방위에 가장 가까운 정답 콘을 짝짓는다. "가장 가까운 콘"
            # 으로 고정하면, 비슷한 거리의 콘이 양옆에 있을 때 짝이 어긋나 부호가
            # 틀린 것처럼 보인다 (실제로 v12 에서 10.8% 가 그렇게 나왔다).
            match = min(cones, key=lambda c: abs(state.cone_bearing_rad - c[0]))
            bearing_err.append(abs(state.cone_bearing_rad - match[0]))
            true_r = match[1]
            key = ("<=1.5 m" if true_r <= 1.5 else "1.5~3 m" if true_r <= NEAR_RANGE_M
                   else "3~5 m" if true_r <= 5.0 else "> 5 m")
            range_bins[key].append(abs(state.cone_range_m - true_r))
            # 부호는 **뒤집어 보고 더 나은지**로 판정한다. 이건 짝짓기와 무관하게
            # 명확하다 — 부호가 뒤집혔다면 거울상이 압도적으로 잘 맞는다.
            mirror = min(cones, key=lambda c: abs(-state.cone_bearing_rad - c[0]))
            bearing_err_mirrored.append(abs(-state.cone_bearing_rad - mirror[0]))

    if bearing_err and bearing_err_mirrored:
        asis = statistics.median(bearing_err)
        mirrored = statistics.median(bearing_err_mirrored)
        ok = asis < mirrored
        checks.append(("방위 부호", f"그대로 {math.degrees(asis):.2f} / 뒤집어 {math.degrees(mirrored):.2f} deg",
                       "그대로가 작을 것", ok))
        if not ok:
            notes.append("⚠ 부호가 뒤집혀 있다. detector_node._bearing_rad 의 부호를 본다. "
                         "조향이 반대로 나간다 — 다른 항목보다 먼저 고친다.")

    if bearing_err:
        med = statistics.median(bearing_err)
        checks.append(("방위 오차 중앙값", f"{math.degrees(med):.2f} deg",
                       f"<= {math.degrees(gates['bearing_abs_err_rad']):.1f} deg",
                       med <= gates["bearing_abs_err_rad"]))
    near_range = range_bins["<=1.5 m"] + range_bins["1.5~3 m"]
    if near_range:
        med = statistics.median(near_range)
        # 거리 오차는 **판정하지 않고 보고만 한다.** 2026-08-24 에 이걸 게이트로 썼다가
        # v15 를 오진했다: 자율주행 랩에서 "1.5~3 m 편향 +1.3 m" 가 나와 모델 회귀로
        # 결론냈는데, 확대 오버레이를 보니 **v15 박스가 콘에 정확히 맞고 우리 정답
        # 투영이 어긋나 있었다.** 이 도구의 정답은 generate_labels 가 쓰는 카메라 지연
        # 보정을 적용하지 않고, 그 세션에서 가로로 ~6.6 px 상수 오프셋도 남아 있었다.
        # 투영이 보정되기 전까지 이 숫자로 모델을 판정하면 안 된다.
        notes.append(f"거리 오차 중앙값 ({NEAR_RANGE_M} m 이내) {med:.2f} m — "
                     f"**참고용, 판정에 쓰지 않는다** (정답 투영 미보정)")
    binned = "  ".join(f"{k} {statistics.median(v):.2f} m (n={len(v)})"
                       for k, v in range_bins.items() if v)
    if binned:
        notes.append("거리 오차 구간별: " + binned)
    if near_seen:
        r = near_hit / near_seen
        checks.append((f"콘 recall ({NEAR_RANGE_M} m 이내)", f"{r:.3f} ({near_hit}/{near_seen})",
                       f">= {gates['cone_recall_near']}", r >= gates["cone_recall_near"]))
    if far_seen:
        notes.append(f"먼 콘만 보이는 프레임 recall {far_hit / far_seen:.3f} "
                     f"({far_hit}/{far_seen}) — 참고용, 판정에 쓰지 않는다")
    if frames:
        notes.append(f"유령 검출(정답 콘 0 인데 검출) {ghosts}/{frames} = {ghosts / frames:.3f}")
    if skipped:
        notes.append(f"정답 매칭 실패로 건너뛴 프레임 {skipped}")
    if records.get(OBJECTS_TOPIC) and cones_moved(records[OBJECTS_TOPIC]):
        notes.append("⚠ 세션 중 콘이 움직였다. 물체 정답이 5 Hz 라 방위·거리 오차에 "
                     "지연분이 섞인다 — 정지 배치 세션으로 다시 재는 편이 낫다.")

    # 3) 신호등 — 거짓 GO 는 무조건 0 이어야 한다
    false_go = 0
    go_examples = []
    for _, state in records.get(STATE_TOPIC, []):
        stamp = _stamp_ns(state)
        lights, gap = _nearest(records.get(LIGHTS_TOPIC, []), stamp)
        if lights is None or gap > MAX_OBJECT_GAP_MS:
            continue
        truth = truth_light_state(lights)
        if state.traffic_confirmed and state.traffic_state == 3 and truth == "RED":
            false_go += 1
            if len(go_examples) < 3:
                go_examples.append(f"t={stamp / 1e9:.2f}s conf={state.traffic_confidence:.2f}")
    checks.append(("거짓 GO (정답 RED 인데 GREEN 확정)", f"{false_go}",
                   f"== {gates['false_go']}", false_go == gates["false_go"]))
    if go_examples:
        notes.append("거짓 GO 예: " + ", ".join(go_examples))

    # 4) green_flag 래치 — 한 번 서면 유지돼야 한다
    flags = [(t, bool(m.data)) for t, m in records.get(GREEN_FLAG_TOPIC, [])]
    if flags:
        rising = [t for i, (t, v) in enumerate(flags) if v and (i == 0 or not flags[i - 1][1])]
        falling = [t for i, (t, v) in enumerate(flags) if not v and i and flags[i - 1][1]]
        checks.append(("green_flag 래치 (풀림 없음)", f"상승 {len(rising)} / 하강 {len(falling)}",
                       "하강 0", not falling))
        if rising:
            # 첫 GREEN 이 아니라 **깃발 직전의 GREEN 전이**를 찾는다. light_sweep 처럼
            # 색을 여러 번 돌리는 세션에서는 첫 GREEN 이 한참 전이라 음수가 나온다.
            truth_seq = [(t, truth_light_state(m)) for t, m in records.get(LIGHTS_TOPIC, [])]
            # 정답이 녹화 시작부터 GREEN 이면 **판정할 수 없다.** 깃발이 지난 주행에서
            # 넘어온 것인지 이 주행에서 정상적으로 선 것인지 구분할 근거가 없다.
            # 불합격으로 처리했다가 v15 자율주행 랩(신호등 초록 고정)을 오진했다.
            if not [t for t, c in truth_seq if c != "GREEN" and t <= rising[0]]:
                notes.append(
                    "green_flag 이월 여부는 **판정하지 않았다** — 정답이 녹화 시작부터 "
                    "GREEN 이라 구분할 근거가 없다. 출발선 세션은 **빨강에서 시작**해 "
                    "빨강 → 초록 전이를 담아야 이 항목이 의미를 갖는다.")
            else:
                transitions = [t for i, (t, c) in enumerate(truth_seq)
                               if c == "GREEN" and (i == 0 or truth_seq[i - 1][1] != "GREEN")]
                before = [t for t in transitions if t <= rising[0]]
                checks.append(("green_flag 이월 없음 (지난 주행의 래치)",
                               "깃발이 정답 GREEN 뒤" if before else "깃발이 먼저 — 이월됨",
                               "정답 GREEN 이후", bool(before)))
                if before:
                    notes.append(f"정답 GREEN -> green_flag 까지 {(rising[0] - before[-1]) / 1e6:.0f} ms")
                else:
                    notes.append(
                        "⚠ 지난 주행의 래치가 넘어왔다. green_flag 는 TRANSIENT_LOCAL 이라 늦게 "
                        "붙는 구독자가 **옛 true** 를 즉시 받는다 — 빨간불에 출발한다. "
                        "주행마다 검출기를 재시작하거나 "
                        "`ros2 topic pub --once /amet_detector/reset_green_flag std_msgs/msg/Empty {}` 를 친다.")
    else:
        notes.append(f"{GREEN_FLAG_TOPIC} 가 없다 — 래치는 판정하지 않았다")

    return {"checks": checks, "notes": notes,
            "passed": all(ok for *_, ok in checks), "frames": frames}


def format_report(report, label):
    width = max((len(name) for name, *_ in report["checks"]), default=10)
    lines = [f"\n=== {label}  (대조 프레임 {report['frames']})", ""]
    for name, value, gate, ok in report["checks"]:
        lines.append(f"  {'✅' if ok else '❌'} {name:<{width}}  {value:>22}   기준 {gate}")
    if report["notes"]:
        lines += [""] + [f"     · {n}" for n in report["notes"]]
    lines += ["", f"  ==> {'합격' if report['passed'] else '불합격'}"]
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", nargs="+", type=Path)
    ap.add_argument("--label", action="append", default=[], help="bag 마다 하나씩")
    ap.add_argument("--json", type=Path, help="결과를 JSON 으로도 저장")
    args = ap.parse_args(argv)

    results, ok = {}, True
    for i, bag in enumerate(args.bag):
        label = args.label[i] if i < len(args.label) else bag.parent.name
        report = evaluate(load_records(bag))
        print(format_report(report, label))
        results[label] = report
        ok &= report["passed"]

    if args.json:
        args.json.write_text(json.dumps(
            {k: {"passed": v["passed"], "frames": v["frames"],
                 "checks": [{"name": n, "value": s, "gate": g, "ok": o} for n, s, g, o in v["checks"]],
                 "notes": v["notes"]} for k, v in results.items()},
            ensure_ascii=False, indent=2), encoding="utf-8")
        print(f"\n{args.json} 저장")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
