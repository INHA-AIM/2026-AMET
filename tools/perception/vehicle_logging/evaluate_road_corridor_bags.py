#!/usr/bin/env python3
"""Evaluate compact RoadCorridor extraction directly on target-pitch bags."""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

from amet_perception.opencv import bev as lane_cv  # noqa: E402
from amet_perception.road_sem_core import (  # noqa: E402
    extract_road_corridor,
    Pose2D,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    row_bounds,
    row_for_x,
    stabilize_road_corridor,
    validate_drivable_bev,
    yellow_path_corridor_bev,
)
from bag_reader import open_bag  # noqa: E402

TARGET_SESSIONS = (
    "20260825_170602",
    "20260825_171039",
    "20260825_171204",
    "20260825_171345",
)
CAMERA_TOPIC = "/camera/image_raw/compressed"
CROP_TOP = 72
VEHICLE_CAMERA = lane_cv.CameraModel(
    fx=261.559, fy=261.559, cx=231.820, cy=169.603,
    pitch_down_rad=np.deg2rad(15.6),
    x_m=0.1076, y_m=0.0, z_m=0.1430,
)
ROAD_WIDTH_M = 0.70


def semantic_array(result) -> np.ndarray:
    if result.semantic_mask is None:
        raise RuntimeError("model returned no semantic class map")
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def selected_indices(total: int, bursts: int, burst_length: int) -> set[int]:
    if total <= bursts * burst_length:
        return set(range(total))
    half = burst_length // 2
    centres = np.linspace(half + 5, total - half - 6, bursts).astype(int)
    return {
        index
        for centre in centres
        for index in range(centre - half, centre - half + burst_length)
        if 0 <= index < total
    }


def bev_pixel(x: float, y: float) -> tuple[int, int]:
    row = int(round((lane_cv.BEV_X_MAX - x) / lane_cv.BEV_RESOLUTION - 0.5))
    column = int(round((lane_cv.BEV_Y_MAX - y) / lane_cv.BEV_RESOLUTION - 0.5))
    return column, row


def render_overlay(frame, road_mask, bev, corridor, title):
    overlay = frame.copy()
    green = np.zeros_like(frame)
    green[road_mask > 0] = (20, 175, 35)
    active = road_mask > 0
    overlay[active] = cv2.addWeighted(frame, 0.45, green, 0.55, 0)[active]

    bev_view = cv2.cvtColor(bev, cv2.COLOR_GRAY2BGR)
    bev_view[bev > 0] = (55, 90, 55)
    points = corridor.points
    for index, point in enumerate(points):
        if len(points) == 1:
            tangent = np.array((1.0, 0.0))
        elif index == 0:
            tangent = np.array((points[1].x - point.x, points[1].y - point.y))
        elif index + 1 == len(points):
            tangent = np.array((point.x - points[index - 1].x, point.y - points[index - 1].y))
        else:
            tangent = np.array((points[index + 1].x - points[index - 1].x,
                                points[index + 1].y - points[index - 1].y))
        tangent /= max(np.linalg.norm(tangent), 1.0e-9)
        normal = np.array((-tangent[1], tangent[0]))
        centre = np.array((point.x, point.y))
        left = centre + normal * point.left_clearance_m
        right = centre - normal * point.right_clearance_m
        cv2.line(bev_view, bev_pixel(*left), bev_pixel(*right), (255, 120, 30), 1)
        cv2.circle(bev_view, bev_pixel(point.x, point.y), 3, (0, 255, 0), -1)
    if corridor.surface_target_valid:
        cv2.circle(bev_view, bev_pixel(*corridor.surface_target), 5, (0, 0, 255), -1)
    inset = cv2.resize(bev_view, (140, 259), interpolation=cv2.INTER_NEAREST)
    overlay[92:351, 335:475] = inset
    cv2.rectangle(overlay, (334, 91), (476, 352), (255, 255, 255), 1)
    cv2.putText(overlay, title, (5, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.43,
                (255, 255, 255), 1, cv2.LINE_AA)
    return overlay


def make_sheet(paths: list[Path], output: Path, columns: int = 3) -> None:
    images = [cv2.imread(str(path)) for path in paths]
    images = [image for image in images if image is not None]
    if not images:
        return
    tile_w, tile_h = 480, 360
    rows = (len(images) + columns - 1) // columns
    sheet = np.zeros((rows * tile_h, columns * tile_w, 3), np.uint8)
    for index, image in enumerate(images):
        row, column = divmod(index, columns)
        sheet[row * tile_h:(row + 1) * tile_h,
              column * tile_w:(column + 1) * tile_w] = image
    cv2.imwrite(str(output), sheet)


def compensate_points(points: np.ndarray, from_pose: Pose2D, to_pose: Pose2D) -> np.ndarray:
    rotation = np.array([
        [np.cos(from_pose.yaw_rad), -np.sin(from_pose.yaw_rad)],
        [np.sin(from_pose.yaw_rad), np.cos(from_pose.yaw_rad)],
    ])
    inverse = np.array([
        [np.cos(to_pose.yaw_rad), np.sin(to_pose.yaw_rad)],
        [-np.sin(to_pose.yaw_rad), np.cos(to_pose.yaw_rad)],
    ])
    world = points @ rotation.T + np.array((from_pose.x, from_pose.y))
    return (world - np.array((to_pose.x, to_pose.y))) @ inverse.T


def session_camera_count(session: Path) -> int:
    images = session / "dataset" / "images"
    if images.is_dir():
        return len(list(images.glob("*.jpg")))
    with open_bag(session / "bag") as bag:
        return sum(1 for _ in bag.messages([CAMERA_TOPIC]))


def evaluate_session(model, session: Path, output: Path, bursts: int, burst_length: int):
    total = session_camera_count(session)
    wanted = selected_indices(total, bursts, burst_length)
    edge = min(15, max(0, total // 10))
    sample_for_sheet = set(np.linspace(edge, total - edge - 1, 6).astype(int))
    detector = lane_cv.YellowCenterlineDetector(VEHICLE_CAMERA)
    map_x, map_y = lane_cv.build_metric_bev_map(VEHICLE_CAMERA)
    session_output = output / "overlays" / session.name
    session_output.mkdir(parents=True, exist_ok=True)
    valid_count = surface_count = fallback_count = longest_invalid = current_invalid = 0
    eligible_count = eligible_valid_count = 0
    post_times, extract_times, jumps = [], [], []
    previous_points = None
    previous_corridor = None
    previous_pose = None
    current_pose = None
    previous_index = None
    saved: list[Path] = []
    scored = 0
    with open_bag(session / "bag") as bag:
        frame_index = -1
        for topic, message, _stamp in bag.messages([CAMERA_TOPIC, "/odom"]):
            if topic == "/odom":
                q = message.pose.pose.orientation
                current_pose = Pose2D(
                    float(message.pose.pose.position.x),
                    float(message.pose.pose.position.y),
                    float(np.arctan2(
                        2.0 * (q.w * q.z + q.x * q.y),
                        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                    )),
                )
                continue
            frame_index += 1
            if frame_index not in wanted and frame_index not in sample_for_sheet:
                continue
            frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None or frame.shape[:2] != (360, 480):
                continue
            if previous_index is not None and frame_index != previous_index + 1:
                detector = lane_cv.YellowCenterlineDetector(VEHICLE_CAMERA)
                previous_points = None
                previous_corridor = None
                previous_pose = None
            prediction = model.predict(
                frame[CROP_TOP:], imgsz=[192, 320], verbose=False
            )[0]
            post_started = time.perf_counter()
            road_mask = keep_vehicle_connected(
                restore_crop_mask(semantic_array(prediction), CROP_TOP)
            )
            bev = mask_to_bev(road_mask, map_x, map_y)
            semantic_valid, _reason, _detail = validate_drivable_bev(bev)
            hsv = lane_cv.make_hsv_roi(frame)
            yellow = lane_cv.make_roi_color_mask(
                hsv, lane_cv.YELLOW_LOW, lane_cv.YELLOW_HIGH
            )
            lane = detector.process(
                frame, frame_index, hsv_roi=hsv, yellow_mask=yellow
            )
            path = [(float(point.x), float(point.y)) for point in lane.path]
            extract_started = time.perf_counter()
            corridor = extract_road_corridor(
                bev, path, lane_confidence=float(lane.confidence),
                lane_width_m=ROAD_WIDTH_M,
            )
            used_bev = bev
            source = "semantic"
            if (not semantic_valid or not corridor.valid) and lane.valid and len(path) >= 2:
                fallback_bev = yellow_path_corridor_bev(path, lane_width_m=ROAD_WIDTH_M)
                fallback = extract_road_corridor(
                    fallback_bev, path, lane_confidence=float(lane.confidence),
                    cv_fallback=True, lane_width_m=ROAD_WIDTH_M,
                )
                if fallback.valid:
                    corridor, used_bev, source = fallback, fallback_bev, "yellow_fallback"
                    fallback_count += 1
            corridor = stabilize_road_corridor(
                corridor, previous_corridor, current_pose, previous_pose, alpha=0.7
            )
            extract_times.append((time.perf_counter() - extract_started) * 1.0e3)
            post_times.append((time.perf_counter() - post_started) * 1.0e3)
            scored += 1
            valid_count += int(corridor.valid)
            surface_count += int(corridor.surface_target_valid)
            road_support_count = sum(
                (bounds := row_bounds(bev, row_for_x(x_m))) is not None and
                bounds[1] - bounds[0] >= 0.30
                for x_m in (0.20, 0.35, 0.50, 0.70, 0.95, 1.20)
            )
            forward_eligible = road_support_count >= 4
            eligible_count += int(forward_eligible)
            eligible_valid_count += int(forward_eligible and corridor.valid)
            if corridor.valid:
                current_invalid = 0
            else:
                current_invalid += 1
                longest_invalid = max(longest_invalid, current_invalid)
            current_points = np.asarray([(p.x, p.y) for p in corridor.points])
            jump = None
            if (previous_points is not None and previous_index == frame_index - 1 and
                    len(previous_points) and len(current_points)):
                count = min(len(previous_points), len(current_points))
                reference = previous_points[:count]
                if previous_pose is not None and current_pose is not None:
                    pose_jump = np.hypot(
                        current_pose.x - previous_pose.x, current_pose.y - previous_pose.y
                    )
                    yaw_jump = abs(np.arctan2(
                        np.sin(current_pose.yaw_rad - previous_pose.yaw_rad),
                        np.cos(current_pose.yaw_rad - previous_pose.yaw_rad),
                    ))
                    if pose_jump > 0.50 or yaw_jump > 0.70:
                        reference = None
                    else:
                        reference = compensate_points(reference, previous_pose, current_pose)
                if reference is None:
                    values = np.empty(0)
                else:
                    values = np.linalg.norm(current_points[:count] - reference, axis=1)
                jumps.extend(values.tolist())
                jump = float(np.max(values)) if values.size else None
            previous_points, previous_index = current_points, frame_index
            previous_corridor, previous_pose = (
                (corridor, current_pose) if corridor.valid else (None, None)
            )
            should_save = frame_index in sample_for_sheet or not corridor.valid or (jump or 0.0) > 0.05
            if should_save and len(saved) < 24:
                title = (f"{session.name} f={frame_index} {source} "
                         f"valid={int(corridor.valid)} n={len(corridor.points)} "
                         f"conf={corridor.confidence:.2f} jump={jump or 0.0:.3f}m")
                path_out = session_output / f"frame_{frame_index:06d}.jpg"
                cv2.imwrite(str(path_out), render_overlay(frame, road_mask, used_bev, corridor, title))
                saved.append(path_out)
    return {
        "session": session.name,
        "total_camera_frames": total,
        "frames_scored": scored,
        "corridor_valid_rate": valid_count / max(scored, 1),
        "surface_target_valid_rate": surface_count / max(scored, 1),
        "forward_eligible_frames": eligible_count,
        "forward_eligible_valid_rate": eligible_valid_count / max(eligible_count, 1),
        "fallback_rate": fallback_count / max(scored, 1),
        "longest_invalid_frames": longest_invalid,
        "point_jump_p95_m": float(np.percentile(jumps, 95)) if jumps else None,
        "point_jump_max_m": float(np.max(jumps)) if jumps else None,
        "corridor_post_ms_p50": float(np.percentile(post_times, 50)) if post_times else None,
        "corridor_post_ms_p95": float(np.percentile(post_times, 95)) if post_times else None,
        "corridor_extract_ms_p50": float(np.percentile(extract_times, 50)) if extract_times else None,
        "corridor_extract_ms_p95": float(np.percentile(extract_times, 95)) if extract_times else None,
        "overlay_paths": [str(path.relative_to(output)) for path in saved],
    }, saved[:6]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--bursts", type=int, default=5)
    parser.add_argument("--burst-length", type=int, default=20)
    parser.add_argument("--sessions", nargs="*", default=list(TARGET_SESSIONS))
    args = parser.parse_args()
    if args.bursts <= 0 or args.burst_length <= 0:
        raise SystemExit("--bursts and --burst-length must be positive")
    from ultralytics import YOLO
    model = YOLO(args.model, task="semantic")
    output = Path(args.output).expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    reports, sheet_paths = [], []
    for name in args.sessions:
        session = Path(name)
        if not session.is_dir():
            session = REPO_ROOT / "data" / "sessions" / name
        if not (session / "bag").is_dir():
            raise SystemExit(f"bag session missing: {session}")
        report, saved = evaluate_session(
            model, session, output, args.bursts, args.burst_length
        )
        reports.append(report)
        sheet_paths.extend(saved)
        print(json.dumps(report, ensure_ascii=False))
    scored = sum(item["frames_scored"] for item in reports)
    summary = {
        "schema_version": 1,
        "branch_required": "race",
        "model": str(Path(args.model).resolve()),
        "target_camera_tilt_down_deg": 15.0,
        "vehicle_ipm": {
            "fx": VEHICLE_CAMERA.fx, "fy": VEHICLE_CAMERA.fy,
            "cx": VEHICLE_CAMERA.cx, "cy": VEHICLE_CAMERA.cy,
            "effective_pitch_down_deg": float(np.rad2deg(VEHICLE_CAMERA.pitch_down_rad)),
            "camera_x_m": VEHICLE_CAMERA.x_m, "camera_z_m": VEHICLE_CAMERA.z_m,
            "road_width_m": ROAD_WIDTH_M,
            "source": "vehicle effective intrinsics + 20260825 joint_states",
        },
        "excluded_zero_degree_sessions": [
            "20260825_142020_practice1", "20260825_142259_practice2",
            "20260825_142506_practice3",
        ],
        "sampling": {"bursts": args.bursts, "burst_length": args.burst_length},
        "frames_scored": scored,
        "weighted_corridor_valid_rate": sum(
            item["corridor_valid_rate"] * item["frames_scored"] for item in reports
        ) / max(scored, 1),
        "sessions": reports,
    }
    eligible = sum(item["forward_eligible_frames"] for item in reports)
    eligible_valid = sum(
        item["forward_eligible_valid_rate"] * item["forward_eligible_frames"]
        for item in reports
    )
    summary["weighted_forward_eligible_valid_rate"] = eligible_valid / max(eligible, 1)
    summary["gates"] = {
        "raw_corridor_valid_ge_095": summary["weighted_corridor_valid_rate"] >= 0.95,
        "forward_eligible_valid_ge_095": summary["weighted_forward_eligible_valid_rate"] >= 0.95,
        "longest_invalid_le_3": max(item["longest_invalid_frames"] for item in reports) <= 3,
        "each_session_jump_p95_le_005": all(
            item["point_jump_p95_m"] is not None and item["point_jump_p95_m"] <= 0.05
            for item in reports
        ),
        "each_session_extract_p95_le_1ms": all(
            item["corridor_extract_ms_p95"] is not None and
            item["corridor_extract_ms_p95"] <= 1.0
            for item in reports
        ),
    }
    (output / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    make_sheet(sheet_paths, output / "corridor_review_sheet.jpg")
    print(json.dumps({key: value for key, value in summary.items() if key != "sessions"},
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
