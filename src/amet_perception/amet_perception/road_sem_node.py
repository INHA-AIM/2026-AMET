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
from amet_perception import path_stability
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
        # 시맨틱 마스크에서 다섯 경로를 만들어 **그림자 토픽에만** 실어 보낸다.
        # HSV 를 만드는 bev_node 의 /amet/perception/planning_lane 은 건드리지 않는다 —
        # 두 소스를 같은 계약으로 나란히 두고 비교하는 것이 목적이다.
        self._corridor_width = float(parameter("road_width_m", 0.70).value)
        if not 0.40 <= self._corridor_width <= 1.0:
            raise SystemExit("road_width_m must be in [0.40, 1.0]")
        self._publish_boundary_paths = bool(
            parameter("publish_boundary_paths", True).value
        )

        # 차선 피팅이 갑자기 튈 때 도로 무게중심의 **움직임**으로 잡아 준다.
        # 무게중심을 값으로 바꿔 끼우지는 않는다 — 치우쳐 있어서 계단이 생긴다.
        # 근거와 실측은 path_stability 모듈 머리말에 있다.
        self._stabilise_paths = bool(parameter("stabilise_paths", True).value)
        self._stabiliser = path_stability.PathStabiliser(
            lookahead_m=float(parameter(
                "stabiliser_lookahead_m", path_stability.CHECK_LOOKAHEAD_M).value),
            gate_m=float(parameter(
                "stabiliser_gate_m", path_stability.JUMP_GATE_M).value),
            max_shift_m=float(parameter(
                "stabiliser_max_shift_m", path_stability.MAX_SHIFT_M).value),
            max_consecutive_rejects=int(parameter(
                "stabiliser_max_rejects", path_stability.MAX_CONSECUTIVE_REJECTS).value),
        )

        # Reuse the established map instead of maintaining a second calibration.
        self._map_x, self._map_y = lane_cv.build_metric_bev_map()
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
            f"crop={self._crop_top}, input={self._input_width}x{self._input_height}, threads={threads}"
        )

    def _stabilise(self, white_result, boundary_detail, road_mask):
        """튄 곡선을 직전 곡선 + 무게중심 이동량으로 바꿔 끼운다."""
        coefficients = boundary_detail.get("coefficients")
        x_range = boundary_detail.get("x_range")
        # 무게중심은 **움직임의 기준**으로만 쓴다. road_boundary 가 폴백으로
        # 이미 뽑았을 수도 있지만 그때도 여기서 다시 뽑는 편이 단순하다 —
        # 마스크 한 번 훑는 비용(0.1 ms 미만)이고 경로가 하나로 유지된다.
        reference = road_boundary.extract_centroid_samples(road_mask)
        corrected, corrected_range, status = self._stabiliser.update(
            coefficients, tuple(x_range) if x_range else None, reference)
        boundary_detail["stabiliser"] = status
        if status != "corrected" or corrected is None:
            return white_result, boundary_detail
        # 다섯 경로는 전부 이 곡선 하나에서 나오므로 함께 고쳐진다.
        boundary_detail["coefficients"] = [float(c) for c in corrected]
        return (road_boundary.build_paths_from_curve(corrected, corrected_range),
                boundary_detail)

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
            drivable_data = lane_cv.make_planning_drivable_data(drivable_bev)
            white_result = None
            boundary_detail = {}
            if self._publish_boundary_paths:
                # **BEV 가 아니라 이미지 마스크**에서 뽑는다. BEV 창이 좌우 ±0.5 m
                # 뿐이라 도로가 창을 넘는 구간에서 경계를 못 본다 — 실차 964 행 중
                # 36% 가 그랬다. 이미지에서 직접 지면으로 투영하면 창 제약이 없다.
                # 마스크 경계와 **노란 중앙선을 함께** 넣는다. 어느 하나만 관측돼도
                # 폭 0.7 m 가 나머지를 정하므로 다섯이 모두 나오고, 같은 곡선의
                # 평행 이동이라 길이와 곡률이 서로 어긋나지 않는다.
                centre_points = lane_result.path if lane_result.valid else None
                # 다섯 경로가 **한 곡선의 강체 오프셋**이다. 선마다 y = cubic(x)
                # 를 따로 맞추던 예전 방식은 가까운 점선 하나나 세로에 가까운
                # 코너에서 계수가 크게 흔들렸다 — 20260826_023842 에서 heading
                # 이 60 도를 넘은 프레임이 유효 프레임의 9.4%, 최대 99.9 도,
                # 부호가 프레임마다 뒤집혔고 조향 포화가 46% 였다. P0/P1 을
                # 고정한 parametric 곡선은 수직 코너에서도 특이해지지 않는다.
                corridor, boundary_detail = road_boundary.build_three_line_corridor(
                    road_mask, centre_points, lane_width_m=self._corridor_width)
                corridor_lane, corridor_white = road_boundary.corridor_to_five_lines(
                    corridor, lane_result.frame_sequence)
                if corridor_lane.valid:
                    # 중앙선도 같이 바꾼다. 판제는 기준경로를 yellow 부터
                    # 고르므로, 중앙이 예전 피팅이면 안정된 다섯 경로는 끝내
                    # 선택되지 않는다.
                    lane_result = corridor_lane
                    white_result = corridor_white
            planning_message = lane_cv.make_planning_lane_message(
                lane_result, drivable_data, white_result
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
                "left": bool(planning_message.white_left_valid),
                "right": bool(planning_message.white_right_valid),
                "center": bool(planning_message.white_center_valid),
                "line1": bool(planning_message.white_line1_valid),
                "line2": bool(planning_message.white_line2_valid),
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
