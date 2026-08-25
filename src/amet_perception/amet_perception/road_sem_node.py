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
from amet_perception import road_sem_view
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
        self._web_gui_enabled = bool(parameter("web_gui_enabled", False).value)
        self._web_gui_port = int(parameter("web_gui_port", lane_cv.WEB_GUI_PORT).value)
        # 오버레이 렌더 + JPEG 인코딩은 실측 프레임당 +6.5 ms 다(2 ms -> 8.5 ms).
        # 15 fps 전부 그리면 total p95 가 프레임 예산 66.7 ms 를 넘본다. N 프레임마다
        # 한 장만 그려서 사람이 보기엔 충분한 rate 를 유지하면서 비용을 1/N 로 줄인다.
        self._debug_frame_interval = int(parameter("debug_frame_interval", 1).value)
        if self._debug_frame_interval < 1:
            raise SystemExit("debug_frame_interval must be >= 1")
        # 발행한 PlanningLaneResult(drivable 격자 + white_* 경로)를 오른쪽에 같이
        # 그린다. 카메라 오버레이는 메시지 **이전**의 마스크라 판제가 받는 값을
        # 보여주지 못한다. 끄면 예전처럼 마스크만 나온다.
        self._show_planning_panel = bool(
            parameter("debug_show_planning_panel", True).value
        )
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

        # 다섯 경로(white_left/right/center/line1/line2)를 **시맨틱 마스크에서** 만든다.
        # 계약과 판제는 그대로다 — 근거만 HSV 흰선에서 학습 마스크로 바뀐다.
        # 끄면 예전처럼 다섯 경로가 전부 invalid 로 나간다.
        self._publish_boundary_paths = bool(
            parameter("publish_boundary_paths", True).value
        )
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
        self._web_viewer = None
        if self._web_gui_enabled:
            try:
                self._web_viewer = lane_cv.BevWebViewer(
                    lane_cv.WEB_GUI_HOST,
                    self._web_gui_port,
                )
                self.get_logger().info(
                    "road Sem web GUI ready: "
                    f"http://0.0.0.0:{self._web_gui_port}/myapp/ "
                    f"(every {self._debug_frame_interval} frame(s))"
                )
            except OSError as exc:
                self.get_logger().warning(
                    f"cannot start road Sem web GUI on port {self._web_gui_port}: "
                    f"{exc}; continuing without web visualization"
                )
        self._debug_render_enabled = self._debug is not None or self._web_viewer is not None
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

        # 발행자가 없으면(검증 모드) 아래 diagnostic 이 planning_message 를 읽다가
        # NameError 로 매 프레임 죽는다. 시각화도 이 값을 쓰므로 먼저 정의해 둔다.
        planning_message = None
        boundary_detail = {}
        if self._publisher is not None:
            drivable_data = lane_cv.make_planning_drivable_data(drivable_bev)
            white_result = None
            if self._publish_boundary_paths:
                # 마스크가 gate 를 못 넘었으면(drivable_bev 가 비었으면) 경로도 내지
                # 않는다. 못 믿는 마스크에서 뽑은 경계를 판제에 주면 안 된다.
                white_result, boundary_detail = road_boundary.build_lane_result(
                    drivable_bev
                )
            planning_message = lane_cv.make_planning_lane_message(
                lane_result, drivable_data, white_result
            )
            self._publisher.publish(planning_message)
        diagnostic = {
            "frame_sequence": int(lane_result.frame_sequence),
            "source": source,
            "semantic_gate": reason,
            "lane_valid": bool(lane_result.valid),
            "lane_confidence": round(float(lane_result.confidence), 3),
            "boundary": {
                "left": bool(getattr(planning_message, "white_left_valid", False)),
                "right": bool(getattr(planning_message, "white_right_valid", False)),
                "center": bool(getattr(planning_message, "white_center_valid", False)),
                "line1": bool(getattr(planning_message, "white_line1_valid", False)),
                "line2": bool(getattr(planning_message, "white_line2_valid", False)),
                **boundary_detail,
            },
            **detail,
        }
        self._diagnostics.publish(String(data=json.dumps(diagnostic)))
        if (
            self._debug_render_enabled
            and self._frame_sequence % self._debug_frame_interval == 0
        ):
            self._publish_debug(
                frame,
                road_mask,
                yellow,
                lane_result,
                source,
                reason,
                message,
                planning_message,
            )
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
        self._report_if_due()

    def _publish_debug(
        self,
        frame,
        road,
        yellow,
        lane_result,
        source,
        reason,
        message,
        planning_message=None,
    ) -> None:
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
        if self._show_planning_panel:
            # 왼쪽은 마스크(인지가 본 것), 오른쪽은 발행한 메시지(판제가 받는 것).
            # 둘을 나란히 놓으면 마스크는 좋은데 경로가 invalid 인 경우를 바로 안다.
            overlay = np.hstack(
                (overlay, road_sem_view.render_planning_message_bev(planning_message))
            )
        ok, encoded = cv2.imencode(".jpg", overlay, (cv2.IMWRITE_JPEG_QUALITY, 80))
        if not ok:
            return
        output = CompressedImage()
        output.header = message.header
        output.format = "jpeg"
        output.data = encoded.tobytes()
        if self._debug is not None:
            self._debug.publish(output)
        if self._web_viewer is not None:
            self._web_viewer.publish_jpeg(output.data)

    def close(self) -> None:
        if self._web_viewer is not None:
            self._web_viewer.close()
            self._web_viewer = None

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
        # 뒤집히면 **이후 모든 프레임이 계속 실패한다** (실측 10 초에 135 건).
        # 호출 지점을 severity 마다 따로 둔다.
        report = json.dumps(summary)
        try:
            if unhealthy:
                self.get_logger().warning(report)
            else:
                self.get_logger().info(report)
        except Exception:
            # 보고 실패가 프레임 처리를 죽여선 안 된다. 아래 초기화까지 못 가면
            # 다음 프레임에서 같은 실패가 다시 나고, 그대로 영원히 반복된다.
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
            node.close()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
