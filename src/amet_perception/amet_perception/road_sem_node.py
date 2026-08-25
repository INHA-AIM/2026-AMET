"""Shadow-safe binary road Sem + existing HSV centerline ROS node."""

from __future__ import annotations

import json
import math
import os
import time
from contextlib import suppress

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from amet_msgs.msg import LanePoint, RoadCorridor

from amet_perception import cpu_budget
from amet_perception import road_boundary
from amet_perception.opencv import bev as lane_cv
from amet_perception.road_sem_core import (
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
    Pose2D,
    semantic_boundary_points,
    stabilize_road_corridor,
    propagate_road_corridor,
    validate_drivable_bev,
)


class RoadSemNode(Node):
    def __init__(self) -> None:
        super().__init__("amet_road_sem")
        parameter = self.declare_parameter
        self._model_path = str(parameter("model_path", "").value)
        self._camera_topic = str(parameter("camera_topic", "/camera/image_raw/compressed").value)
        self._output_topic = str(
            parameter("output_topic", "/amet/perception/planning_lane_sem").value
        )
        self._crop_top = int(parameter("crop_top_px", 72).value)
        self._input_height = int(parameter("input_height", 192).value)
        self._input_width = int(parameter("input_width", 320).value)
        self._fallback_enabled = bool(parameter("cv_fallback_enabled", True).value)
        self._publish_debug_enabled = bool(parameter("publish_debug_image", False).value)
        self._publish_planning_output = bool(
            parameter("publish_planning_output", True).value
        )
        self._publish_corridor_output = bool(
            parameter("publish_corridor_output", True).value
        )
        self._corridor_topic = str(
            parameter("corridor_topic", "/amet/perception/road_corridor").value
        )
        self._road_width_m = float(parameter("road_width_m", 0.70).value)
        self._temporal_ema_enabled = bool(
            parameter("corridor_temporal_ema_enabled", True).value
        )
        self._temporal_ema_alpha = float(
            parameter("corridor_temporal_ema_alpha", 0.7).value
        )
        self._temporal_hold_max_frames = int(
            parameter("corridor_temporal_hold_max_frames", 3).value
        )
        self._odom_topic = str(parameter("odom_topic", "/odom").value)
        self._log_period = float(parameter("latency_log_period_sec", 5.0).value)
        self._min_width = float(parameter("min_road_width_m", 0.4).value)
        self._max_width = float(parameter("max_road_width_m", 1.1).value)
        self._boundary_source = str(parameter("boundary_source", "white").value).strip().lower()
        # How many of the five white paths the corridor fills.  "three" leaves
        # centre/line1/line2 invalid, which is right for a planner that reads
        # the boundaries; "five" fills them as rigid offsets of the same curve,
        # for a planner that still walks yellow -> centre -> line1/line2 ->
        # boundaries.  Both are the same corridor, so the two can be A/B'd on
        # one drive without changing anything upstream.
        self._corridor_line_mode = str(
            parameter("corridor_line_mode", "three").value).strip().lower()
        self._camera_model = lane_cv.CameraModel(
            fx=float(parameter("bev_fx", lane_cv.FX).value),
            fy=float(parameter("bev_fy", lane_cv.FY).value),
            cx=float(parameter("bev_cx", lane_cv.CX).value),
            cy=float(parameter("bev_cy", lane_cv.CY).value),
            pitch_down_rad=math.radians(float(parameter(
                "bev_pitch_down_deg", float(lane_cv.CAMERA_PITCH_DOWN_DEG)
            ).value)),
            x_m=float(parameter("bev_camera_x_m", lane_cv.CAMERA_X).value),
            y_m=float(parameter("bev_camera_y_m", lane_cv.CAMERA_Y).value),
            z_m=float(parameter("bev_camera_z_m", lane_cv.CAMERA_Z).value),
        )
        if not self._model_path:
            raise SystemExit("model_path is required and must point to an *_ncnn_model directory")
        if not 0 <= self._crop_top < 360:
            raise SystemExit("crop_top_px must be in [0, 359]")
        if self._boundary_source not in {"white", "semantic"}:
            raise SystemExit("boundary_source must be 'white' or 'semantic'")
        if self._corridor_line_mode not in {"three", "five"}:
            raise SystemExit("corridor_line_mode must be 'three' or 'five'")

        threads = int(parameter("ncnn_threads", 2).value)
        available, detail = cpu_budget.effective_cpus()
        if threads <= 0:
            threads = available
        if threads > available:
            self.get_logger().warning(
                f"ncnn_threads={threads} exceeds effective CPUs {available}: {detail}"
            )
        self._set_ncnn_threads(threads)
        self._ncnn_threads = threads

        from ultralytics import YOLO

        self.get_logger().info(f"loading semantic model: {self._model_path}")
        self._model = YOLO(self._model_path, task="semantic")
        warmup = np.zeros((360 - self._crop_top, 480, 3), dtype=np.uint8)
        started = time.perf_counter()
        self._model.predict(
            warmup, imgsz=[self._input_height, self._input_width], verbose=False
        )
        self.get_logger().info(f"semantic warmup complete in {time.perf_counter() - started:.2f}s")
        if os.environ.get("OMP_WAIT_POLICY") != "passive":
            self.get_logger().warning("OMP_WAIT_POLICY is not passive")

        # Path and drivable grid must share one exact vehicle-frame projection.
        # 내참을 **BEV 맵을 만들기 전에** 주입한다. bev.py 의 기본값은 Gazebo 에서
        # 유도한 시뮬 값이라 실차에서 fx 가 30% 틀린다 — 곧은 경계가 V 자로 벌어진다.
        # 설정에 값이 없으면 건드리지 않으므로 기존 동작이 유지된다.
        fx = float(parameter("camera_fx", 0.0).value)
        if fx > 0.0:
            applied = lane_cv.apply_camera_intrinsics(
                fx,
                float(parameter("camera_fy", fx).value),
                float(parameter("camera_cx", lane_cv.CX).value),
                float(parameter("camera_cy", lane_cv.CY).value),
            )
            self.get_logger().info(f"camera intrinsics fx,fy,cx,cy = {applied}")
        else:
            self.get_logger().warning(
                "camera_fx 가 없어 **시뮬 내참**을 쓴다. 실차에서는 지면 투영이 "
                "어긋난다 — config/<profile>/road_sem.yaml 에 실측값을 넣는다.")

        pitch = float(parameter("camera_pitch_down_deg", 0.0).value)
        height = float(parameter("camera_height_m", 0.0).value)
        if pitch > 0.0 or height > 0.0:
            pose = lane_cv.apply_camera_pose(
                pitch if pitch > 0.0 else None,
                height if height > 0.0 else None,
            )
            self.get_logger().info(f"camera pose pitch,height = {pose}")
        # 시맨틱 마스크에서 다섯 경로를 만들어 **그림자 토픽에만** 실어 보낸다.
        # HSV 를 만드는 bev_node 의 /amet/perception/planning_lane 은 건드리지 않는다 —
        # 두 소스를 같은 계약으로 나란히 두고 비교하는 것이 목적이다.
        self._publish_boundary_paths = bool(
            parameter("publish_boundary_paths", True).value
        )

        # Reuse the established map instead of maintaining a second calibration.
        self._map_x, self._map_y = lane_cv.build_metric_bev_map(self._camera_model)
        self._white_map_y = (
            self._map_y - float(lane_cv.ROI_Y_START)
        ).astype(np.float32)
        self._centerline = lane_cv.YellowCenterlineDetector(self._camera_model)
        self._publisher = (
            self.create_publisher(
                lane_cv.PlanningLaneResult, self._output_topic, lane_cv.PLANNING_QOS
            )
            if self._publish_planning_output
            else None
        )
        self._corridor_publisher = (
            self.create_publisher(RoadCorridor, self._corridor_topic, lane_cv.PLANNING_QOS)
            if self._publish_corridor_output
            else None
        )
        self._diagnostics = self.create_publisher(String, "~/diagnostics", 5)
        self._latency = self.create_publisher(String, "~/latency", 5)
        self._debug = (
            self.create_publisher(CompressedImage, "~/debug/compressed", 2)
            if self._publish_debug_enabled
            else None
        )
        self.create_subscription(
            CompressedImage, self._camera_topic, self._on_image, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, self._odom_topic, self._on_odometry, qos_profile_sensor_data)
        self._busy = False
        self._frame_sequence = 0
        self._received = self._dropped = self._processed = self._fallbacks = 0
        self._invalid_semantic = 0
        self._times: list[tuple[float, float, float, float]] = []
        self._publish_gaps_ms: list[float] = []
        self._last_publish_time: float | None = None
        self._last_report = time.monotonic()
        self._odom_pose: Pose2D | None = None
        self._previous_corridor = None
        self._previous_corridor_pose: Pose2D | None = None
        self._previous_corridor_sequence: int | None = None
        self._corridor_hold_frames = 0
        self.get_logger().info(
            f"road Sem ready: {self._camera_topic} -> "
            f"{self._output_topic if self._publisher is not None else 'visualization-only'}; "
            f"crop={self._crop_top}, input={self._input_width}x{self._input_height}, "
            f"threads={threads}, boundary_source={self._boundary_source}"
            f", corridor_line_mode={self._corridor_line_mode}"
            f", bev=(fx={self._camera_model.fx:.3f}, fy={self._camera_model.fy:.3f}, "
            f"cx={self._camera_model.cx:.3f}, cy={self._camera_model.cy:.3f}, "
            f"pitch={math.degrees(self._camera_model.pitch_down_rad):.3f}deg)"
        )

    def _set_ncnn_threads(self, count: int) -> None:
        try:
            import ncnn
        except ImportError:
            self.get_logger().warning("ncnn unavailable; cannot set thread count")
            return
        if getattr(ncnn.Net, "_amet_road_sem_wrapped", False):
            return
        base = ncnn.Net

        class _Net(base):
            _amet_road_sem_wrapped = True

            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.opt.num_threads = count

        ncnn.Net = _Net

    @staticmethod
    def _semantic_array(result) -> np.ndarray:
        if result.semantic_mask is None:
            raise RuntimeError("semantic model returned no class map")
        value = result.semantic_mask.data
        if hasattr(value, "cpu"):
            value = value.cpu().numpy()
        return np.asarray(value, dtype=np.uint8)

    def _on_image(self, message: CompressedImage) -> None:
        self._received += 1
        self._frame_sequence += 1
        if self._busy:
            self._dropped += 1
            return
        self._busy = True
        try:
            self._process(message)
        except Exception as exc:
            self.get_logger().error(f"road Sem frame failed: {exc}")
        finally:
            self._busy = False

    def _on_odometry(self, message: Odometry) -> None:
        orientation = message.pose.pose.orientation
        siny = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cosy = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        self._odom_pose = Pose2D(
            float(message.pose.pose.position.x),
            float(message.pose.pose.position.y),
            float(np.arctan2(siny, cosy)),
        )

    def _process(self, message: CompressedImage) -> None:
        started = time.perf_counter()
        frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None or frame.shape[:2] != (360, 480):
            raise RuntimeError(f"expected 480x360 JPEG, got {None if frame is None else frame.shape}")
        decoded = time.perf_counter()

        hsv_roi = lane_cv.make_hsv_roi(frame)
        yellow = lane_cv.make_roi_color_mask(hsv_roi, lane_cv.YELLOW_LOW, lane_cv.YELLOW_HIGH)
        lane_result = self._centerline.process(
            frame, self._frame_sequence, hsv_roi=hsv_roi, yellow_mask=yellow
        )

        source = "semantic"
        reason = "ok"
        detail = {}
        inference_started = time.perf_counter()
        try:
            crop = frame[self._crop_top:]
            result = self._model.predict(
                crop, imgsz=[self._input_height, self._input_width], verbose=False
            )[0]
            class_map = self._semantic_array(result)
            road_mask = keep_vehicle_connected(restore_crop_mask(class_map, self._crop_top))
            semantic_road_mask = road_mask
            drivable_bev = mask_to_bev(road_mask, self._map_x, self._map_y)
            valid, reason, detail = validate_drivable_bev(
                drivable_bev, self._min_width, self._max_width
            )
        except Exception as exc:
            valid, reason, detail = False, "inference_error", {"error": str(exc)}
            road_mask = np.zeros((360, 480), np.uint8)
            semantic_road_mask = road_mask
            drivable_bev = np.zeros_like(self._map_x, np.uint8)
        inference_done = time.perf_counter()

        if not valid:
            self._invalid_semantic += 1
            if self._fallback_enabled:
                source = "cv_fallback"
                self._fallbacks += 1
                road_mask = lane_cv.make_connected_drivable_mask(frame, yellow)
                drivable_bev = mask_to_bev(road_mask, self._map_x, self._map_y)
            elif self._publisher is not None:
                raise RuntimeError(f"invalid semantic road mask without fallback: {reason}")
            else:
                # Validation mode must show the raw failed prediction instead of
                # silently replacing it with the CV fallback.
                source = "semantic_invalid"

        # The legacy yellow result is a piecewise *line fit*.  A single nearby
        # dash can rotate that fit almost 90 degrees, which saturated steering
        # in the 20260826 full-track run.  Feed one point per connected dash to
        # the shared curve instead; yellow is accepted only when it agrees with
        # semantic road geometry (or forms a sufficiently long degraded path).
        yellow_components = lane_cv.extract_centroids_from_original(
            yellow, camera_model=self._camera_model
        )
        # Grid validation and centre-curve validation answer different
        # questions.  A road can exceed the narrow ±0.5m planning grid during
        # a square turn and still have excellent image-space outer edges.
        # Therefore try the learned surface first; only replace the *grid* with
        # CV at this point.  CV becomes the curve source only if semantic edges
        # themselves cannot form a plausible constrained curve.
        corridor, boundary_detail = road_boundary.build_three_line_corridor(
            semantic_road_mask,
            yellow_components,
            lane_width_m=self._road_width_m,
            cv_fallback=False,
        )
        boundary_detail["mask_source"] = "semantic"
        if not corridor.valid and source == "cv_fallback":
            fallback_corridor, fallback_detail = road_boundary.build_three_line_corridor(
                road_mask,
                yellow_components,
                lane_width_m=self._road_width_m,
                cv_fallback=True,
            )
            if fallback_corridor.valid:
                corridor, boundary_detail = fallback_corridor, fallback_detail
                boundary_detail["mask_source"] = "cv_fallback"

        if self._temporal_ema_enabled:
            consecutive = (
                self._previous_corridor_sequence is not None and
                int(lane_result.frame_sequence) == self._previous_corridor_sequence + 1
            )
            if corridor.valid:
                corridor = stabilize_road_corridor(
                    corridor,
                    self._previous_corridor if consecutive else None,
                    self._odom_pose,
                    self._previous_corridor_pose if consecutive else None,
                    alpha=self._temporal_ema_alpha,
                )
                self._corridor_hold_frames = 0
            elif consecutive and self._corridor_hold_frames < self._temporal_hold_max_frames:
                propagated = propagate_road_corridor(
                    self._previous_corridor,
                    self._odom_pose,
                    self._previous_corridor_pose,
                )
                if propagated is not None:
                    corridor = propagated
                    self._corridor_hold_frames += 1
                    boundary_detail["temporal"] = "odom_hold"
                    boundary_detail["hold_frames"] = self._corridor_hold_frames
            if corridor.valid:
                self._previous_corridor = corridor
                self._previous_corridor_pose = self._odom_pose
                self._previous_corridor_sequence = int(lane_result.frame_sequence)
            else:
                self._previous_corridor = None
                self._previous_corridor_pose = None
                self._previous_corridor_sequence = None
                self._corridor_hold_frames = 0

        if self._corridor_publisher is not None:
            self._corridor_publisher.publish(
                self._make_corridor_message(corridor, message, lane_result.frame_sequence)
            )

        if self._publisher is not None:
            drivable_data = lane_cv.make_planning_drivable_data(drivable_bev)
            if self._publish_boundary_paths:
                # Exactly three paths share one constrained parametric curve:
                # primary path=center, plus the two normal-offset road edges.
                # white_center/line1/line2 are explicitly invalid so planning
                # cannot select one of the old independently jumping fits.
                to_lines = (
                    road_boundary.corridor_to_five_lines
                    if self._corridor_line_mode == "five"
                    else road_boundary.corridor_to_three_lines
                )
                planning_lane_result, boundary_result = to_lines(
                    corridor, lane_result.frame_sequence
                )
            elif self._boundary_source == "white":
                _white_bev, boundary_result = lane_cv.process_white_lanes(
                    hsv_roi,
                    self._map_x,
                    self._white_map_y,
                    drivable_bev,
                )
            else:
                boundary_result = self._make_semantic_lane_result(drivable_bev)
            if not self._publish_boundary_paths:
                planning_lane_result = lane_result
            planning_message = lane_cv.make_planning_lane_message(
                planning_lane_result,
                drivable_data,
                boundary_result,
            )
            self._publisher.publish(planning_message)
        finished = time.perf_counter()
        if self._last_publish_time is not None:
            self._publish_gaps_ms.append((finished - self._last_publish_time) * 1e3)
        self._last_publish_time = finished
        self._processed += 1
        timing = (
            (decoded - started) * 1e3,
            (inference_done - inference_started) * 1e3,
            (finished - inference_done) * 1e3,
            (finished - started) * 1e3,
        )
        self._times.append(timing)
        diagnostic = {
            "frame_sequence": int(lane_result.frame_sequence),
            "source": source,
            "semantic_gate": reason,
            # These legacy keys describe the path actually published to
            # planning.  Keep raw HSV status separately for A/B diagnosis.
            "lane_valid": bool(corridor.valid),
            "lane_confidence": round(float(corridor.confidence), 3),
            "raw_yellow_valid": bool(lane_result.valid),
            "raw_yellow_confidence": round(float(lane_result.confidence), 3),
            "boundary_source": self._boundary_source,
            "corridor_valid": bool(corridor.valid),
            "corridor_point_count": len(corridor.points),
            "corridor_confidence": round(float(corridor.confidence), 3),
            "surface_target_valid": bool(corridor.surface_target_valid),
            **detail,
        }
        if self._publisher is not None:
            diagnostic["boundary_paths_valid"] = sum(
                int(path.valid)
                for path in (
                    boundary_result.left,
                    boundary_result.right,
                    boundary_result.center,
                    boundary_result.line1,
                    boundary_result.line2,
                )
            )
            diagnostic["boundary"] = {
                "left": bool(planning_message.white_left_valid),
                "right": bool(planning_message.white_right_valid),
                "center": bool(planning_message.white_center_valid),
                "line1": bool(planning_message.white_line1_valid),
                "line2": bool(planning_message.white_line2_valid),
                **boundary_detail,
            }
        self._diagnostics.publish(String(data=json.dumps(diagnostic)))
        if self._debug is not None:
            self._publish_debug(frame, road_mask, yellow, lane_result, source, reason, message)
        self._report_if_due()

    @staticmethod
    def _make_corridor_message(corridor, image_message, frame_sequence):
        output = RoadCorridor()
        output.header.stamp = image_message.header.stamp
        output.header.frame_id = "base_link"
        output.frame_sequence = int(frame_sequence)
        output.valid = bool(corridor.valid)
        output.point_count = len(corridor.points)
        output.source_flags = int(corridor.source_flags)
        output.confidence = float(corridor.confidence)
        output.surface_target_valid = bool(corridor.surface_target_valid)
        output.surface_target = LanePoint(
            x=float(corridor.surface_target[0]), y=float(corridor.surface_target[1])
        )
        centres = [LanePoint() for _ in range(6)]
        left = [0.0] * 6
        right = [0.0] * 6
        for index, point in enumerate(corridor.points[:6]):
            centres[index] = LanePoint(x=float(point.x), y=float(point.y))
            left[index] = float(point.left_clearance_m)
            right[index] = float(point.right_clearance_m)
        output.center_points = centres
        output.left_clearance_m = left
        output.right_clearance_m = right
        return output

    @staticmethod
    def _make_semantic_lane_result(drivable_bev):
        """Adapt the road-mask envelope to the established five-path contract."""

        sampled = semantic_boundary_points(drivable_bev)
        boundaries = []
        for side, color in (
            ("left", lane_cv.WHITE_LEFT_COLOR),
            ("right", lane_cv.WHITE_RIGHT_COLOR),
        ):
            points = [
                lane_cv.MetricPoint(x, y)
                for x, y in sampled[side]
            ]
            line, inliers = lane_cv.fit_white_boundary(points)
            if line.valid and inliers:
                boundaries.append((side, line, inliers, color))
        return lane_cv.build_white_lane_result(boundaries)

    def _publish_debug(self, frame, road, yellow, lane_result, source, reason, message) -> None:
        overlay = frame.copy()
        colour = np.zeros_like(frame)
        colour[road > 0] = (30, 180, 40)
        colour[yellow > 0] = (0, 220, 255)
        active = np.any(colour != 0, axis=2)
        overlay[active] = cv2.addWeighted(frame, 0.45, colour, 0.55, 0)[active]
        cv2.putText(
            overlay,
            f"road={source} gate={reason} lane={lane_result.confidence:.2f}",
            (5, 18),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            (255, 255, 255),
            1,
            cv2.LINE_AA,
        )
        ok, encoded = cv2.imencode(".jpg", overlay, (cv2.IMWRITE_JPEG_QUALITY, 80))
        if not ok:
            return
        output = CompressedImage()
        output.header = message.header
        output.format = "jpeg"
        output.data = encoded.tobytes()
        self._debug.publish(output)

    def _report_if_due(self) -> None:
        now = time.monotonic()
        if now - self._last_report < self._log_period or not self._times:
            return
        values = np.asarray(self._times, dtype=np.float64)
        elapsed = now - self._last_report
        summary = {
            "processed_fps": round(len(values) / elapsed, 2),
            "keep_ratio": round(self._processed / max(self._received, 1), 3),
            "decode_ms": round(float(np.median(values[:, 0])), 2),
            "infer_ms": round(float(np.median(values[:, 1])), 2),
            "post_ms": round(float(np.median(values[:, 2])), 2),
            "total_ms_median": round(float(np.median(values[:, 3])), 2),
            "total_ms_p95": round(float(np.percentile(values[:, 3], 95)), 2),
            "fallback_rate": round(self._fallbacks / max(self._processed, 1), 3),
            "semantic_invalid_rate": round(
                self._invalid_semantic / max(self._processed, 1), 3
            ),
            "dropped_callbacks": self._dropped,
            "ncnn_threads": self._ncnn_threads,
        }
        if self._publish_gaps_ms:
            summary["inter_publish_p95_ms"] = round(float(np.percentile(self._publish_gaps_ms, 95)), 2)
            summary["max_gap_ms"] = round(float(np.max(self._publish_gaps_ms)), 2)
        self._latency.publish(String(data=json.dumps(summary)))
        unhealthy = (
            summary["processed_fps"] < 10.0
            or summary.get("inter_publish_p95_ms", 0.0) > 100.0
            or summary.get("max_gap_ms", 0.0) >= 200.0
        )
        # 심각도를 변수에 담아 **한 호출 지점**에서 부르면 rclpy 가
        # "Logger severity cannot be changed between calls" 로 예외를 던진다.
        # 그 예외가 아래 _last_report 갱신 전에 나기 때문에, 한 번 건강 상태가
        # 뒤집히면 **이후 모든 프레임이 계속 실패한다** (실측 18 초에 469 건).
        # 호출 지점을 severity 마다 따로 두고, 보고 실패가 프레임 처리를 죽이지
        # 않도록 격리한다.
        report = json.dumps(summary)
        try:
            if unhealthy:
                self.get_logger().warning(report)
            else:
                self.get_logger().info(report)
        except Exception:
            pass
        self._times.clear()
        self._publish_gaps_ms.clear()
        self._received = self._processed = self._dropped = self._fallbacks = 0
        self._invalid_semantic = 0
        self._last_report = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RoadSemNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        with suppress(KeyboardInterrupt):
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
