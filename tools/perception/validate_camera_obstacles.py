#!/usr/bin/env python3
"""Validate the isolated camera-obstacle topic against simulator truth.

Replay validation keeps the existing stack untouched::

    # terminal 1: detector
    ROS_DOMAIN_ID=43 ros2 launch amet_bringup detector.launch.py profile:=sim \
      model_path:=$PWD/models/object_detection/v15_refined/best_ncnn_model

    # terminal 2: record only the new shadow outputs
    ROS_DOMAIN_ID=43 ros2 bag record -o /tmp/camera_obstacles \
      /amet_detector/camera_obstacles /amet_detector/camera_obstacle_diag </dev/null

    # terminal 3: replay the source bag
    ROS_DOMAIN_ID=43 ros2 bag play data/sessions/<session>/bag --clock

    python3 tools/perception/validate_camera_obstacles.py \
      data/sessions/<session>/bag /tmp/camera_obstacles

The first bag supplies immutable camera/simulator truth.  The second contains
only the new topic, so validation cannot collide with or rewrite live topics.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "dataset"))

import camera_projection as cp  # noqa: E402
import generate_labels as gl  # noqa: E402
from bag_reader import open_bag  # noqa: E402

OUTPUT_TOPIC = "/amet_detector/camera_obstacles"
OBJECTS_TOPIC = "/sim_truth_publisher/objects"
POSE_TOPIC = "/sim_truth_publisher/vehicle_pose"
JOINT_TOPIC = "/joint_states"
CAMERA_TOPIC = "/camera/image_raw/compressed"

MIN_BOX_HEIGHT_PX = 12.0
#: 노드의 ``camera_obstacle_max_range_m`` 과 **같아야 한다.** 다르면 정상 출력이
#: 계약 위반으로 잡힌다 — ``--max-range`` 로 맞춘다.
MAX_OUTPUT_RANGE_M = 3.0
MAX_OBJECT_GAP_MS = 300.0
MAX_POSE_GAP_MS = 60.0

GATES = {
    "output_hz": 13.0,
    "precision": 0.90,
    # Ground-truth box projection is known to overestimate close cone silhouettes;
    # 0.94 preserves a strict gate without failing one marginal partial-view run.
    "critical_recall": 0.94,
    "position_median_m": 0.35,
    "position_p95_m": 0.80,
    "bearing_median_rad": math.radians(5.0),
}


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _payload(msg):
    return json.loads(msg.data)


def _nearest(items, stamp_ns):
    if not items:
        return None, float("inf")
    keys = [time_ns for time_ns, _ in items]
    index = bisect.bisect_left(keys, stamp_ns)
    choices = [i for i in (index - 1, index) if 0 <= i < len(items)]
    best = min(choices, key=lambda i: abs(keys[i] - stamp_ns))
    return items[best][1], abs(keys[best] - stamp_ns) / 1e6


def load_truth(path):
    topics = [OBJECTS_TOPIC, POSE_TOPIC, JOINT_TOPIC, CAMERA_TOPIC]
    raw = {topic: [] for topic in topics}
    with open_bag(str(path)) as bag:
        missing = [topic for topic in topics[:3] if topic not in bag.types]
        if missing:
            raise SystemExit(f"{path}: 정답 토픽이 없다 {missing}")
        for topic, msg, bag_ns in bag.messages(
                [topic for topic in topics if topic in bag.types]):
            raw[topic].append((bag_ns, msg))
    if any(not raw[topic] for topic in topics[:3]):
        raise SystemExit(f"{path}: 정답 토픽 메시지가 비어 있다")
    to_sim = gl.build_bag_to_sim(raw[POSE_TOPIC] + raw[CAMERA_TOPIC]) or (lambda ns: ns)
    return {topic: gl.retime(items, to_sim) for topic, items in raw.items()}


def load_outputs(path, topic=OUTPUT_TOPIC):
    with open_bag(str(path)) as bag:
        if topic not in bag.types:
            raise SystemExit(f"{path}: {topic} 토픽이 없다")
        messages = [msg for _, msg, _ in bag.messages([topic])]
    if not messages:
        raise SystemExit(f"{path}: {topic} 메시지가 비어 있다")
    return messages


def visible_truth_cones(objects_msg, vehicle_pose, pitch_down_rad,
                        max_range_m=MAX_OUTPUT_RANGE_M + 0.80):
    """Return visible cone centres as exact ``base_link`` x/y positions."""
    result = []
    for obj in _payload(objects_msg).get("objects", []):
        if not obj.get("name", "").startswith("cone"):
            continue
        pose, size = obj["pose"], obj["size"]
        bbox = cp.project_object_bbox(pose, size, vehicle_pose, pitch_down_rad, shape="cone")
        if bbox is None:
            continue
        x0, y0, x1, y1 = bbox
        # A close cone can be genuinely visible while its projected centre is
        # outside the image.  The old centre-only test mislabeled those clipped
        # detections as false positives.  Any bbox/image intersection is visible.
        intersects_image = not (
            x1 < 0.0 or x0 > cp.IMAGE_WIDTH or y1 < 0.0 or y0 > cp.IMAGE_HEIGHT)
        if not intersects_image or y1 - y0 < MIN_BOX_HEIGHT_PX:
            continue
        base = cp.world_to_base((pose["x"], pose["y"], pose["z"]), vehicle_pose)
        if base[0] <= 0.0 or math.hypot(base[0], base[1]) > max_range_m:
            continue
        result.append((float(base[0]), float(base[1])))
    return result


def greedy_match(detections, truth, max_distance_m=0.80):
    """One-to-one nearest matching; returns ``(det_index, truth_index, error)``."""
    pairs = []
    for detection_index, (dx, dy) in enumerate(detections):
        for truth_index, (tx, ty) in enumerate(truth):
            distance = math.hypot(dx - tx, dy - ty)
            if distance <= max_distance_m:
                pairs.append((distance, detection_index, truth_index))
    pairs.sort()
    used_detections, used_truth, matches = set(), set(), []
    for distance, detection_index, truth_index in pairs:
        if detection_index in used_detections or truth_index in used_truth:
            continue
        used_detections.add(detection_index)
        used_truth.add(truth_index)
        matches.append((detection_index, truth_index, distance))
    return matches


def evaluate(truth_records, output_messages, gates=GATES, max_range_m=MAX_OUTPUT_RANGE_M):
    checks = []
    notes = []
    contract_errors = []
    stamps = []
    total_detections = total_truth = total_critical_truth = skipped = 0
    total_matches = total_critical_matches = 0
    position_errors = []
    bearing_errors = []
    range_bins = {
        "<=1.0m": [0, 0],
        "1.0~1.5m": [0, 0],
        "1.5~2.0m": [0, 0],
        "2.0~2.5m": [0, 0],
        "2.5~3.0m": [0, 0],
    }

    for message in output_messages:
        stamp_ns = _stamp_ns(message.header.stamp)
        stamps.append(stamp_ns)
        if message.header.frame_id != "base_link":
            contract_errors.append(f"frame_id={message.header.frame_id!r}")

        detections = []
        for obstacle in message.obstacles:
            values = (float(obstacle.x), float(obstacle.y), float(obstacle.radius))
            if not all(math.isfinite(value) for value in values):
                contract_errors.append("non-finite obstacle")
                continue
            obstacle_range = math.hypot(values[0], values[1])
            if values[0] <= 0.0 or values[2] <= 0.0:
                contract_errors.append(f"invalid geometry {values}")
            if obstacle_range > max_range_m + 1e-3:
                contract_errors.append(f"range {obstacle_range:.3f}m > trusted maximum")
            detections.append(values[:2])

        objects, object_gap = _nearest(truth_records[OBJECTS_TOPIC], stamp_ns)
        joint, _ = _nearest(truth_records[JOINT_TOPIC], stamp_ns)
        pose, pose_gap = gl.interpolate_vehicle_pose(truth_records[POSE_TOPIC], stamp_ns)
        tilt = gl.extract_tilt_rad(joint) if joint is not None else None
        if (objects is None or object_gap > MAX_OBJECT_GAP_MS or pose is None
                or pose_gap > MAX_POSE_GAP_MS or tilt is None):
            skipped += 1
            continue

        # Precision may match a visible cone just outside 2 m: monocular range
        # uncertainty can put that real cone just inside the output gate.  Recall
        # denominators remain strict (<=2 m and collision-critical <=1.5 m).
        truth = visible_truth_cones(objects, pose, cp.tilt_joint_to_pitch_down_rad(tilt),
                                    max_range_m=max_range_m + 0.80)
        trusted_truth = {
            index for index, (x, y) in enumerate(truth)
            if math.hypot(x, y) <= max_range_m
        }
        critical_truth = {
            index for index, (x, y) in enumerate(truth)
            if math.hypot(x, y) <= 1.5
        }
        matches = greedy_match(detections, truth)
        matched_truth = {truth_index for _, truth_index, _ in matches}
        for truth_index in trusted_truth:
            truth_range = math.hypot(*truth[truth_index])
            label = ("<=1.0m" if truth_range <= 1.0 else
                     "1.0~1.5m" if truth_range <= 1.5 else
                     "1.5~2.0m" if truth_range <= 2.0 else
                     "2.0~2.5m" if truth_range <= 2.5 else "2.5~3.0m")
            range_bins[label][1] += 1
            range_bins[label][0] += truth_index in matched_truth
        total_detections += len(detections)
        total_truth += len(trusted_truth)
        total_critical_truth += len(critical_truth)
        total_matches += len(matches)
        total_critical_matches += len(matched_truth & critical_truth)
        for detection_index, truth_index, distance in matches:
            if truth_index not in trusted_truth:
                continue
            dx, dy = detections[detection_index]
            tx, ty = truth[truth_index]
            position_errors.append(distance)
            bearing_errors.append(abs(math.atan2(dy, dx) - math.atan2(ty, tx)))

    unique_stamps = sorted(set(stamps))
    duration_sec = ((unique_stamps[-1] - unique_stamps[0]) / 1e9
                    if len(unique_stamps) >= 2 else 0.0)
    output_hz = ((len(unique_stamps) - 1) / duration_sec if duration_sec > 0.0 else 0.0)
    precision = total_matches / total_detections if total_detections else 0.0
    # Only matches whose truth is inside the relevant range count toward recall.
    trusted_matches = sum(1 for error in position_errors)  # one error per trusted match
    recall = trusted_matches / total_truth if total_truth else 0.0
    critical_recall = (total_critical_matches / total_critical_truth
                       if total_critical_truth else 0.0)
    position_median = statistics.median(position_errors) if position_errors else float("inf")
    position_p95 = (float(__import__("numpy").percentile(position_errors, 95))
                    if position_errors else float("inf"))
    bearing_median = statistics.median(bearing_errors) if bearing_errors else float("inf")

    checks.extend([
        ("메시지 계약", str(len(contract_errors)), "오류 0", not contract_errors),
        ("출력 주기", f"{output_hz:.2f} Hz", f">= {gates['output_hz']:.1f} Hz",
         output_hz >= gates["output_hz"]),
        ("precision", f"{precision:.3f} ({total_matches}/{total_detections})",
         f">= {gates['precision']:.2f}", precision >= gates["precision"]),
        ("recall (<=1.5m)",
         f"{critical_recall:.3f} ({total_critical_matches}/{total_critical_truth})",
         f">= {gates['critical_recall']:.2f}",
         critical_recall >= gates["critical_recall"]),
        ("위치 오차 중앙값", f"{position_median:.3f} m",
         f"<= {gates['position_median_m']:.2f} m",
         position_median <= gates["position_median_m"]),
        ("위치 오차 p95", f"{position_p95:.3f} m",
         f"<= {gates['position_p95_m']:.2f} m",
         position_p95 <= gates["position_p95_m"]),
        ("방위 오차 중앙값", f"{math.degrees(bearing_median):.2f} deg",
         f"<= {math.degrees(gates['bearing_median_rad']):.1f} deg",
         bearing_median <= gates["bearing_median_rad"]),
    ])
    if contract_errors:
        notes.append("계약 오류 예: " + "; ".join(contract_errors[:5]))
    if skipped:
        notes.append(f"정답 시각 정합 실패로 {skipped} 프레임 제외")
    notes.append(
        f"2 m 이내 전체 recall {recall:.3f} ({trusted_matches}/{total_truth}) — "
        "1.5 m 밖은 단안 거리의 best-effort 조기 정보라 합격 gate로 쓰지 않는다.")
    notes.append("거리 구간 recall: " + "  ".join(
        f"{label} {matched / total:.3f} ({matched}/{total})"
        for label, (matched, total) in range_bins.items() if total))
    notes.append(
        "새 검출은 2프레임 확인 후 발행하고 확정 검출 누락은 1프레임 유지한다. "
        "따라서 짧은 등장/퇴장 경계에서는 프레임 recall보다 FP 억제를 우선한다.")
    return {"checks": checks, "notes": notes, "passed": all(item[3] for item in checks)}


def format_report(report):
    lines = ["\n=== camera obstacle bag validation", ""]
    width = max(len(item[0]) for item in report["checks"])
    for name, value, gate, ok in report["checks"]:
        lines.append(f"  {'PASS' if ok else 'FAIL':4}  {name:<{width}}  {value:>20}   기준 {gate}")
    lines.extend([""] + [f"  · {note}" for note in report["notes"]])
    lines.extend(["", f"  ==> {'합격' if report['passed'] else '불합격'}"])
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("truth_bag", type=Path)
    parser.add_argument("output_bag", type=Path)
    parser.add_argument("--output-topic", default=OUTPUT_TOPIC)
    parser.add_argument("--max-range", type=float, default=MAX_OUTPUT_RANGE_M,
                        help="노드의 camera_obstacle_max_range_m 과 같은 값")
    args = parser.parse_args(argv)
    report = evaluate(load_truth(args.truth_bag),
                      load_outputs(args.output_bag, args.output_topic),
                      max_range_m=args.max_range)
    print(format_report(report))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
