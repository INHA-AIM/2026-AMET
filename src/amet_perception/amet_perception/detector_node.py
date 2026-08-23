"""학습한 YOLO 검출기를 실제로 돌려 ``PerceptionState`` 를 채운다.

    ros2 run amet_perception detector_node --ros-args \
        -p model_path:=/opt/amet/detect-cones_v9_ncnn_model \
        -p fx:=261.559 -p cx:=231.820

무엇을 하는가
--------------
``/camera/image_raw/compressed`` 를 받아 콘과 신호등을 찾고, 판제가 소비하는
``amet_msgs/PerceptionState`` 로 내보낸다. **도로(road)는 채우지 않는다** — 그쪽은
``opencv/bev.py`` 담당이고 이 노드는 물체만 본다.

  cone_bearing_rad   가장 가까운 콘의 방위 (좌측 +)
  cone_range_m       박스 높이에서 환산. **LiDAR 가 있으면 그쪽이 정확하다**
  traffic_state      박스를 잘라 적/녹 우세로 판정 (학습 라벨에는 색이 없다)

지연 측정
---------
``~/latency`` 로 전처리/추론/후처리 시간을 내보낸다. 프레임 예산이 66.7 ms 이므로
**실차에서 이 값을 먼저 본다.** 로그에도 5 초마다 요약을 남긴다.

내참은 파라미터다
------------------
시뮬은 ``fx=201.39, cx=240``, 실차는 ``fx=261.559, cx=231.820`` 이다. 같은 픽셀이
다른 각도·거리를 뜻하므로 **반드시 환경에 맞게 준다.** 기본값은 실차다.
"""

import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from amet_msgs.msg import PerceptionState

#: 학습 라벨의 클래스 순서 (classes.txt 와 같아야 한다).
CLASS_CONE, CLASS_LIGHT = 0, 1

#: 물체의 실제 높이 (m). collision 박스 기준 — 모델이 그 규약으로 학습됐다.
CONE_HEIGHT_M = 0.38
LIGHT_HEIGHT_M = 0.1415


class DetectorNode(Node):
    def __init__(self):
        super().__init__("amet_detector")
        p = self.declare_parameter
        self._model_path = p("model_path", "").value
        self._imgsz = int(p("imgsz", 320).value)
        self._conf = float(p("conf", 0.35).value)
        self._fx = float(p("fx", 261.559).value)
        self._cx = float(p("cx", 231.820).value)
        self._min_box_px = float(p("min_box_px", 12.0).value)
        self._publish_debug = bool(p("publish_debug_image", False).value)
        self._log_period = float(p("latency_log_period_sec", 5.0).value)

        if not self._model_path:
            raise SystemExit(
                "model_path 파라미터가 필요하다. NCNN 디렉터리 이름은 '_ncnn_model' 로 "
                "끝나야 ultralytics 가 형식을 알아본다."
            )
        # import 를 여기서 하는 이유: ultralytics 로드가 수 초 걸려서, 파라미터가 틀렸을 때
        # 기다리지 않고 바로 실패하는 편이 낫다.
        from ultralytics import YOLO

        self.get_logger().info(f"모델 로드 중: {self._model_path}")
        self._model = YOLO(self._model_path, task="detect")
        self.get_logger().info("모델 로드 완료")

        self._pub = self.create_publisher(PerceptionState, "/amet/perception/state", 10)
        self._pub_latency = self.create_publisher(String, "~/latency", 5)
        self._pub_debug = (self.create_publisher(CompressedImage, "~/debug/compressed", 2)
                           if self._publish_debug else None)
        self.create_subscription(CompressedImage, "/camera/image_raw/compressed",
                                 self._on_image, qos_profile_sensor_data)

        self._times = []
        self._last_log = time.monotonic()
        self._dropped = 0
        self._busy = False

    # ── 기하 ────────────────────────────────────────────────
    def _bearing_rad(self, u_center):
        """픽셀 가로 위치 -> 방위각. 광학 +x 가 차량 -y 이므로 부호를 뒤집는다."""
        return -np.arctan2(u_center - self._cx, self._fx)

    def _range_m(self, box_height_px, real_height_m):
        """박스 높이 -> 거리. 핀홀 근사이고 **LiDAR 보다 부정확하다.**"""
        if box_height_px <= 1.0:
            return float("inf")
        return self._fx * real_height_m / box_height_px

    @staticmethod
    def _lamp_state(crop):
        """박스 안에서 적/녹 우세를 본다. 학습 라벨에 색이 없어 여기서 판정한다.

        신호등은 빨강이 위, 초록이 아래다. 하우징은 거의 검정이라 채도 높은 화소만 센다.
        """
        if crop.size == 0:
            return PerceptionState.TRAFFIC_UNKNOWN, 0.0
        b, g, r = crop[..., 0].astype(int), crop[..., 1].astype(int), crop[..., 2].astype(int)
        red = ((r > 120) & (r - g > 60) & (r - b > 60)).sum()
        green = ((g > 120) & (g - r > 60) & (g - b > 60)).sum()
        total = red + green
        if total < 4:
            return PerceptionState.TRAFFIC_UNKNOWN, 0.0
        if green > red:
            return PerceptionState.TRAFFIC_GREEN, green / total
        return PerceptionState.TRAFFIC_RED, red / total

    # ── 콜백 ────────────────────────────────────────────────
    def _on_image(self, msg):
        # 추론이 프레임 주기보다 길면 큐가 쌓여 지연이 누적된다. 겹치면 버린다.
        if self._busy:
            self._dropped += 1
            return
        self._busy = True
        try:
            self._process(msg)
        except Exception as exc:                      # 노드가 죽지 않게 한다
            self.get_logger().error(f"추론 실패: {exc}")
        finally:
            self._busy = False

    def _process(self, msg):
        import cv2

        t0 = time.perf_counter()
        frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        t1 = time.perf_counter()
        result = self._model.predict(frame, imgsz=self._imgsz, conf=self._conf,
                                     verbose=False)[0]
        t2 = time.perf_counter()

        state = PerceptionState()
        state.stamp = msg.header.stamp
        state.valid = True
        state.traffic_state = PerceptionState.TRAFFIC_UNKNOWN

        best_cone = None
        best_light = None
        for cls, conf, box in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                  result.boxes.xyxy.tolist()):
            height = box[3] - box[1]
            if height < self._min_box_px:
                continue
            cls = int(cls)
            if cls == CLASS_CONE and (best_cone is None or height > best_cone[0]):
                best_cone = (height, conf, box)
            elif cls == CLASS_LIGHT and (best_light is None or height > best_light[0]):
                best_light = (height, conf, box)

        if best_cone is not None:
            height, conf, box = best_cone
            state.cone_detected = True
            state.cone_bearing_rad = float(self._bearing_rad((box[0] + box[2]) / 2.0))
            state.cone_range_m = float(self._range_m(height, CONE_HEIGHT_M))
            state.cone_confidence = float(conf)

        if best_light is not None:
            height, conf, box = best_light
            x0, y0 = max(0, int(box[0])), max(0, int(box[1]))
            x1, y1 = int(box[2]), int(box[3])
            lamp, purity = self._lamp_state(frame[y0:y1, x0:x1])
            state.traffic_state = lamp
            state.traffic_confidence = float(conf * purity)
            # 판제가 GO 를 내기 전에 몇 프레임 연속을 요구할 수 있도록 원자료를 준다.
            state.traffic_confirmed = bool(lamp != PerceptionState.TRAFFIC_UNKNOWN
                                           and conf * purity > 0.5)

        self._pub.publish(state)
        t3 = time.perf_counter()
        self._record((t1 - t0) * 1e3, (t2 - t1) * 1e3, (t3 - t2) * 1e3)

        if self._pub_debug is not None:
            self._publish_debug_image(frame, result, msg.header)

    def _publish_debug_image(self, frame, result, header):
        import cv2

        annotated = frame.copy()
        for cls, conf, box in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                  result.boxes.xyxy.tolist()):
            colour = (0, 200, 0) if int(cls) == CLASS_CONE else (0, 160, 255)
            cv2.rectangle(annotated, (int(box[0]), int(box[1])),
                          (int(box[2]), int(box[3])), colour, 2)
            cv2.putText(annotated, f"{conf:.2f}", (int(box[0]), max(10, int(box[1]) - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1)
        out = CompressedImage()
        out.header = header
        out.format = "jpeg"
        out.data = cv2.imencode(".jpg", annotated)[1].tobytes()
        self._pub_debug.publish(out)

    def _record(self, pre_ms, infer_ms, post_ms):
        total = pre_ms + infer_ms + post_ms
        self._times.append((pre_ms, infer_ms, post_ms, total))
        now = time.monotonic()
        if now - self._last_log < self._log_period:
            return
        a = np.array(self._times)
        self._times = []
        self._last_log = now
        summary = {
            "n": int(len(a)),
            "dropped": int(self._dropped),
            "decode_ms": round(float(np.median(a[:, 0])), 2),
            "infer_ms": round(float(np.median(a[:, 1])), 2),
            "post_ms": round(float(np.median(a[:, 2])), 2),
            "total_ms_median": round(float(np.median(a[:, 3])), 2),
            "total_ms_p95": round(float(np.percentile(a[:, 3], 95)), 2),
            "budget_ms": 66.7,
        }
        self._dropped = 0
        self._pub_latency.publish(String(data=json.dumps(summary)))
        over = summary["total_ms_median"] > 66.7
        log = self.get_logger().warning if over else self.get_logger().info
        log(f"지연 중앙값 {summary['total_ms_median']:.1f} ms "
            f"(추론 {summary['infer_ms']:.1f}) p95 {summary['total_ms_p95']:.1f} "
            f"/ 예산 66.7 ms" + ("  ← 초과" if over else ""))


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
