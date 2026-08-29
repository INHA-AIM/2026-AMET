"""Shadow-safe binary road Sem + existing HSV centerline ROS node."""

from __future__ import annotations

import json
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
from std_msgs.msg import String

from amet_perception import cpu_budget
from amet_perception import road_boundary
from amet_perception.opencv import bev as lane_cv
from amet_perception.road_sem_core import (
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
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
        self._log_period = float(parameter("latency_log_period_sec", 5.0).value)
        self._min_width = float(parameter("min_road_width_m", 0.4).value)
        self._max_width = float(parameter("max_road_width_m", 1.1).value)
        if not self._model_path:
            raise SystemExit("model_path is required and must point to an *_ncnn_model directory")
        if not 0 <= self._crop_top < 360:
            raise SystemExit("crop_top_px must be in [0, 359]")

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
        # 시맨틱 마스크에서 5개 track role을 만들어 planning 토픽에 실어 보낸다.
        # HSV 를 만드는 bev_node 의 /amet/perception/planning_lane 은 건드리지 않는다 —
        # 두 소스를 같은 계약으로 나란히 두고 비교하는 것이 목적이다.
        self._corridor_width = float(parameter("road_width_m", 0.70).value)
        if not 0.40 <= self._corridor_width <= 1.0:
            raise SystemExit("road_width_m must be in [0.40, 1.0]")
        self._publish_boundary_paths = bool(
            parameter("publish_boundary_paths", True).value
        )

        # Reuse the established map instead of maintaining a second calibration.
        # 실차 보정을 **맵을 만들기 전에** 주입한다. bev.py 기본값은 Gazebo
        # 유도라 fx 가 30% 작고 피치가 실차와 다르다 — 그대로 두면 같은 bag 의
        # 0.8 m 지점 도로 폭이 0.740 m 대신 1.040 m 로 나온다(규격 0.70).
        # ground_to_pixel 과 road_boundary 의 역투영도 같은 전역을 읽으므로,
        # 여기서 한 번 주입하면 경계 추출과 BEV 격자가 같은 좌표계에 놓인다.
        lane_cv.apply_camera_intrinsics(
            float(parameter("bev_fx", lane_cv.FX).value),
            float(parameter("bev_fy", lane_cv.FY).value),
            float(parameter("bev_cx", lane_cv.CX).value),
            float(parameter("bev_cy", lane_cv.CY).value),
        )
        # 가로 폭을 넓히면 도로가 창이 아니라 도로 경계에서 끝나고, 판제가
        # 라이다 장애물을 road 격자로 거를 때 판단할 근거가 생긴다. remap 이
        # 0.021 -> 0.030 ms 라 예산에 영향이 없다.
        lane_cv.apply_bev_extent(
            float(parameter("bev_y_half_width_m", abs(lane_cv.BEV_Y_MAX)).value))
        lane_cv.apply_camera_pose(
            float(parameter("bev_pitch_down_deg",
                            float(lane_cv.CAMERA_PITCH_DOWN_DEG)).value),
            float(parameter("bev_camera_z_m", float(lane_cv.CAMERA_Z)).value),
        )
        self._map_x, self._map_y = lane_cv.build_metric_bev_map()
        self._visible_bev = (self._map_x >= 0.0) & (self._map_y >= float(self._crop_top))
        self._centerline = lane_cv.YellowCenterlineDetector()
        self._publisher = (
            self.create_publisher(
                lane_cv.PlanningLaneResult, self._output_topic, lane_cv.PLANNING_QOS
            )
            if self._publish_planning_output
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
        self._busy = False
        self._frame_sequence = 0
        self._received = self._dropped = self._processed = self._fallbacks = 0
        self._invalid_semantic = 0
        self._times: list[tuple[float, float, float, float]] = []
        self._publish_gaps_ms: list[float] = []
        self._last_publish_time: float | None = None
        self._last_report = time.monotonic()
        self.get_logger().info(
            f"road Sem ready: {self._camera_topic} -> "
            f"{self._output_topic if self._publisher is not None else 'visualization-only'}; "
            f"crop={self._crop_top}, input={self._input_width}x{self._input_height}, threads={threads}, "
            # 보정과 BEV 폭을 배너에 찍는다. 이 값들은 config 에서 오는데 어느
            # config 가 실렸는지는 로그 말고 확인할 방법이 없다 — amet.launch.py 는
            # config/system.yaml 을, road_sem.launch.py 는 config/<profile>/road_sem.yaml
            # 을 준다. 시뮬 기본값(fx 201.4, pitch 21)이 찍히면 실차 보정이 안 실린 것이다.
            f"bev=(fx={lane_cv.FX:.1f}, cx={lane_cv.CX:.1f}, "
            f"pitch={float(lane_cv.CAMERA_PITCH_DOWN_DEG):.1f}deg, "
            f"z={float(lane_cv.CAMERA_POSITION[2]):.4f}m, "
            f"x={lane_cv.BEV_X_MIN:.2f}..{lane_cv.BEV_X_MAX:.2f}m, "
            f"y=+-{abs(lane_cv.BEV_Y_MAX):.2f}m)"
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
            drivable_bev = mask_to_bev(road_mask, self._map_x, self._map_y)
            valid, reason, detail = validate_drivable_bev(
                drivable_bev, self._min_width, self._max_width
            )
        except Exception as exc:
            valid, reason, detail = False, "inference_error", {"error": str(exc)}
            road_mask = np.zeros((360, 480), np.uint8)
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

        if self._publisher is not None:
            drivable_data = lane_cv.make_planning_drivable_data(
                drivable_bev, self._visible_bev)
            track_paths = None
            boundary_detail = {}
            if self._publish_boundary_paths:
                # **BEV가 아니라 이미지 마스크**에서 뽑는다. 이미지 경계를
                # 직접 지면으로 투영해 BEV 격자 양자화로 곡률을 잃지 않는다.
                # 마스크 경계와 **노란 중앙선을 함께** 넣는다. 어느 하나만 관측돼도
                # 폭 0.7 m 가 나머지를 정하므로 다섯이 모두 나오고, 같은 곡선의
                # 평행 이동이라 길이와 곡률이 서로 어긋나지 않는다.
                centre_points = lane_result.path if lane_result.valid else None
                # 5개 track role이 **한 곡선의 강체 오프셋**이다. 역할마다 y = cubic(x)
                # 를 따로 맞추던 예전 방식은 가까운 점선 하나나 세로에 가까운
                # 코너에서 계수가 크게 흔들렸다 — 20260826_023842 에서 heading
                # 이 60 도를 넘은 프레임이 유효 프레임의 9.4%, 최대 99.9 도,
                # 부호가 프레임마다 뒤집혔고 조향 포화가 46% 였다. 공통 근거리
                # track pose 로 시작하는 parametric 곡선은 수직 코너에서도
                # 특이해지지 않으면서, 차량이 중앙에서 벗어난 횡오차는 보존한다.
                corridor, boundary_detail = road_boundary.build_three_line_corridor(
                    road_mask, centre_points, lane_width_m=self._corridor_width)
                corridor_lane, corridor_paths = road_boundary.corridor_to_track_paths(
                    corridor, lane_result.frame_sequence)
                if corridor_lane.valid:
                    # Primary path도 같은 track_center로 바꿔 wire field 간 형상이
                    # 서로 달라지지 않게 한다.
                    lane_result = corridor_lane
                    track_paths = corridor_paths
            planning_message = lane_cv.make_planning_lane_message(
                lane_result, drivable_data, track_paths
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
            "lane_valid": bool(lane_result.valid),
            "lane_confidence": round(float(lane_result.confidence), 3),
            "boundary": {
                "left_track_boundary": bool(planning_message.white_left_valid),
                "left_lane_center": bool(planning_message.white_line1_valid),
                "track_center": bool(planning_message.white_center_valid),
                "right_lane_center": bool(planning_message.white_line2_valid),
                "right_track_boundary": bool(planning_message.white_right_valid),
                **boundary_detail,
            },
            **detail,
        }
        self._diagnostics.publish(String(data=json.dumps(diagnostic)))
        if self._debug is not None:
            self._publish_debug(frame, road_mask, yellow, lane_result, source, reason, message)
        self._report_if_due()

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
