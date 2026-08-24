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
  cone_range_m       박스 **각폭**에서 환산(6 m 까지 오차 0.26 m). LiDAR 도 있으면 함께 쓴다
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
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from amet_msgs.msg import Obstacle, ObstacleArray, PerceptionState
from amet_perception import (
    camera_obstacles,
    cone_geometry,
    cpu_budget,
    traffic_light_color as tlc,
)

#: 학습 라벨의 클래스 순서 (classes.txt 와 같아야 한다).
CLASS_CONE, CLASS_LIGHT = 0, 1

#: 물체의 실제 높이 (m). collision 박스 기준 — 모델이 그 규약으로 학습됐다.
CONE_HEIGHT_M = 0.38
#: 콘 밑판 지름. 각폭 기반 거리에 쓴다 (visual_geometry.json 의 by_type.object).
CONE_WIDTH_M = 0.18
LIGHT_HEIGHT_M = 0.1415


class DetectorNode(Node):
    def __init__(self):
        super().__init__("amet_detector")
        p = self.declare_parameter
        self._model_path = p("model_path", "").value
        self._imgsz = int(p("imgsz", 320).value)
        # 2026-08-24 val 스윕: recall 은 0.15~0.35 에서 평평하고 0.45 부터 급락한다
        # (콘 0.974→0.950, 먼 콘 0.946→0.886). FP 는 단조 감소. 0.30 이 중간이다.
        self._conf = float(p("conf", 0.30).value)
        # NMS IoU. 0.3~0.7 은 결과가 같고 0.9 는 FP 가 4 배로 뛴다(0.105→0.422/frame).
        self._iou = float(p("nms_iou", 0.50).value)
        # 한 프레임 최대 검출 수. 트랙에 콘 6 개 + 신호등 1 개이므로 넉넉하다.
        # 낮게 잡아 두면 오작동 시 후처리가 폭주하지 않는다.
        self._max_det = int(p("max_det", 20).value)
        self._fx = float(p("fx", 261.559).value)
        self._cx = float(p("cx", 231.820).value)
        self._fy = float(p("fy", self._fx).value)
        self._cy = float(p("cy", 180.0).value)
        # 지면 가정 거리에 필요하다. 틸트는 /joint_states 가 정답이지만, 이 노드는
        # camera_pose_hold 가 자세를 잡아 둔다는 전제로 설정값을 쓴다.
        self._camera_height_m = float(p("camera_height_m", 0.1382).value)
        self._pitch_down_rad = math.radians(float(p("tilt_down_deg", 15.0).value))
        # 클래스마다 실제 높이가 달라 **같은 픽셀이 전혀 다른 거리**다(s2-runbook 6.5).
        # d = fx*H/h 로 12 px 은 cone 6.4 m 이지만 traffic_light 는 2.4 m 다 —
        # 공통 임계를 쓰면 신호등이 2.4 m 밖에서 검출돼도 버려진다.
        # 값은 filter_labels 의 학습 거리 한계에 맞춘다.
        # **검출 보고 임계**. 낮게 둔다 — 어디까지 검출되는지 진단으로 보려면 자르면 안 된다.
        # 신뢰 여부는 아래 두 게이트가 따로 판단한다.
        self._min_box_px = {
            CLASS_CONE: float(p("min_box_px_cone", 12.0).value),      # 6.4 m
            CLASS_LIGHT: float(p("min_box_px_light", 4.0).value),     # 7.1 m — 보고만
        }
        # **색을 믿을 최소 크기.** 정답 대조(n=1972): 25~40 px 96.5%, 15~25 px 35.8%.
        # 이보다 작으면 신호등이 보인다는 것만 알리고 색은 UNKNOWN 으로 둔다.
        self._color_min_px = float(p("traffic_color_min_px", 25.0).value)
        # **확정(래치)에 요구하는 최소 크기.** 잘못된 GO 는 10 초 패널티다.
        self._confirm_min_px = float(p("traffic_confirm_min_px", 30.0).value)
        # 신호등 색 판정 임계. **시뮬 기준값**이라 실차에서 반드시 다시 잡는다
        # (traffic_light_color 모듈 주석 참고).
        self._lamp_sat = int(p("lamp_min_saturation", tlc.LED_MIN_SATURATION).value)
        self._lamp_val = int(p("lamp_min_value", tlc.LED_MIN_VALUE).value)
        self._light_filter = tlc.StateFilter(int(p("traffic_confirm_frames", 3).value))
        self._latch_green = bool(p("latch_green_flag", True).value)
        self._green_flag = False
        # ── 부가 출력 ────────────────────────────────────────
        # 카메라 원점은 base_link 원점보다 앞에 있다. 빼먹으면 장애물이 그만큼
        # 가깝게 보고돼 판제가 필요 없는 회피를 한다.
        # 값은 camera_projection.camera_position_for_pitch(15deg) 의 x 다.
        self._camera_x_offset_m = float(p("camera_x_offset_m", 0.1076).value)
        # ObstacleArray 로 내보낼 최대 거리. **거리값을 믿을 수 있는 구간까지만** 낸다
        # — 3 m 밖에서는 지면 가정이 발산한다(s2-runbook 12.4). 충돌 판정 계약에
        # 못 믿는 좌표를 넣지 않는다.
        # 각폭 기반 거리는 6 m 까지 오차 0.26 m 로 버틴다. 예전 3 m 제한은 지면 가정의
        # 한계였지 검출의 한계가 아니었다 — 콘 검출 recall 자체는 4 m 에서 0.968 이다.
        self._range_max_m = float(p("range_max_m", 6.0).value)
        self._obstacle_max_range_m = float(p("obstacle_max_range_m", 3.0).value)
        # **측정값이 아니라 클래스 상수다.** bbox 로는 물리 폭을 못 잰다 — 각폭에
        # 거리를 곱해야 하는데 그 거리가 3 m 밖에서 못 믿는 값이다. LiDAR 는 클러스터
        # 폭을 실제로 재서 cone_diameter_min/max 로 거르지만 우리는 그 검증이 없다.
        # **실차에서 반드시 다시 잡는다.** 시뮬 bag 으로는 이 값을 정할 수 없다 —
        # 우리 정답 투영 자체에 미해결 오차가 있어(s2-runbook 12.4) 위치 정확도의
        # 절대값을 재지 못한다. 실차에서는 LiDAR 장애물과 대조하면 잴 수 있다.
        self._obstacle_radius_m = float(p("obstacle_radius_m", 0.15).value)
        self._publish_obstacles = bool(p("publish_obstacles", False).value)
        self._publish_cone_bearings = bool(p("publish_cone_bearings", True).value)
        self._publish_debug = bool(p("publish_debug_image", False).value)
        self._log_period = float(p("latency_log_period_sec", 5.0).value)

        # Camera obstacle output is deliberately isolated from the LiDAR /obstacles
        # topic and the shared PerceptionState contract.  It uses the same
        # ObstacleArray geometry so a later selector/fusion adapter can consume
        # either source without changing planning code.
        self._publish_camera_obstacles = bool(p("publish_camera_obstacles", True).value)
        self._camera_obstacle_topic = str(
            p("camera_obstacle_topic", "/amet_detector/camera_obstacles").value)
        self._camera_x_m = float(p("camera_x_m", 0.1076).value)
        self._camera_y_m = float(p("camera_y_m", 0.0).value)
        self._physical_cone_radius_m = float(p("physical_cone_radius_m", 0.09).value)
        self._camera_obstacle_radius_m = float(p("camera_obstacle_radius_m", 0.17).value)
        self._camera_obstacle_max_range_m = float(
            p("camera_obstacle_max_range_m", 2.0).value)
        # "ground" = 박스 아랫변을 지면과 교차. "width" = 각폭에서 방사 거리.
        # 실차 전에 같은 bag·같은 검증기로 비교해서 고른다.
        self._camera_obstacle_range_mode = str(
            p("camera_obstacle_range_mode", "ground").value)
        self._camera_obstacle_filter = camera_obstacles.CameraObstacleFilter(
            confirm_frames=int(p("camera_obstacle_confirm_frames", 2).value),
            hold_frames=int(p("camera_obstacle_hold_frames", 1).value),
            match_distance_m=float(p("camera_obstacle_match_distance_m", 0.35).value),
        )

        if not self._model_path:
            raise SystemExit(
                "model_path 파라미터가 필요하다. NCNN 디렉터리 이름은 '_ncnn_model' 로 "
                "끝나야 ultralytics 가 형식을 알아본다."
            )
        # NCNN 스레드 수를 **로드 전에** 정해야 한다. 로드 후에 바꾸면 conv 층이
        # "opt.num_threads changed, convolution gemm will use load-time value" 를 내고
        # 무시한다. ultralytics 는 이 옵션을 노출하지 않으므로 Net 생성을 감싼다.
        #
        # 왜 중요한가: NCNN 기본값은 머신의 코어 수에서 나오는데, **가용 코어보다 많으면
        # 오히려 느려진다.** 2026-08-24 실측(20코어 머신, taskset 으로 4코어 제한):
        #
        #     스레드 10 (기본) / 코어 4  ->  66 ms
        #     스레드  4       / 코어 4  ->   7.3 ms      9배
        #
        # Pi 5 는 4 코어라 기본값이 맞을 수 있지만, 판제·제어가 같이 도는 상황에서는
        # 검출기를 2~3 스레드로 낮춰 여유를 주는 편이 나을 수 있다. 그래서 파라미터다.
        # 0 이면 **실제 가용 코어를 직접 세서** 맞춘다. 차량에서는 PhysiCar 스택·판제·제어가
        # 같이 돌고 컨테이너 제한도 있어서 os.cpu_count() 를 믿을 수 없다.
        threads = int(p("ncnn_threads", 0).value)
        budget, detail = cpu_budget.effective_cpus()
        if threads <= 0:
            threads = budget
            self.get_logger().info(f"NCNN 스레드 자동 = {threads}  (근거 {detail})")
        elif threads > budget:
            self.get_logger().warning(
                f"ncnn_threads={threads} 가 가용 코어 {budget} 보다 많다 — 스핀 대기로 "
                f"수 배 느려질 수 있다(근거 {detail}). 0 으로 두면 자동으로 맞춘다.")
        self._set_ncnn_threads(threads)
        self._ncnn_threads = threads
        self._cpu_detail = detail

        # import 를 여기서 하는 이유: ultralytics 로드가 수 초 걸려서, 파라미터가 틀렸을 때
        # 기다리지 않고 바로 실패하는 편이 낫다.
        from ultralytics import YOLO

        self.get_logger().info(f"모델 로드 중: {self._model_path}")
        self._model = YOLO(self._model_path, task="detect")
        self.get_logger().info("모델 로드 완료")
        # 첫 추론이 11.5 초 걸린다(시뮬 실측). 도전 1 회에 그 공백은 치명적이므로
        # 구독을 시작하기 전에 더미 프레임으로 미리 돌려 둔다.
        warm = time.perf_counter()
        self._model.predict(np.zeros((360, 480, 3), np.uint8),
                            imgsz=self._imgsz, verbose=False)
        self.get_logger().info(f"워밍업 완료 ({time.perf_counter() - warm:.1f}초)")
        policy = os.environ.get("OMP_WAIT_POLICY")
        if policy != "passive":
            self.get_logger().warning(
                "OMP_WAIT_POLICY 가 passive 가 아니다"
                f"(현재 {policy or 'unset'}). 스레드가 코어보다 많을 때 스핀 대기로 "
                "10 배 가까이 느려진다 — launch 파일이 설정하지만 ros2 run 으로 직접 "
                "띄우면 빠진다.")

        self._pub = self.create_publisher(PerceptionState, "/amet/perception/state", 10)
        self._pub_latency = self.create_publisher(String, "~/latency", 5)
        # 판제가 쓰는 단발 출발 신호. 원태 노드와 **같은 토픽 이름**이라 어느 쪽이 돌든
        # 소비자 코드가 그대로다. 래치되므로 늦게 붙어도 놓치지 않게 TRANSIENT_LOCAL.
        self._pub_green = self.create_publisher(
            Bool, "/traffic_light/green_flag",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self._pub_green.publish(Bool(data=False))
        # 래치는 **프로세스 안에서만** 풀린다. TRANSIENT_LOCAL 이라 늦게 붙는 구독자는
        # 마지막 표본을 즉시 받는데, 검출기를 재시작하지 않고 두 번째 주행을 하면
        # 그 표본이 지난 주행의 ``true`` 다 — 빨간불인데 판제가 출발한다(10 초 패널티).
        # 2026-08-23 light_sweep 세션 bag 에 실제로 그렇게 찍혔다: 정답이 111 초 내내
        # RED 인데 green_flag 는 t=0 에 true 하나뿐이었다.
        # 가장 안전한 절차는 **주행마다 검출기를 재시작**하는 것이고, 이 토픽은
        # 재시작 없이 연속 검증할 때 쓰는 명시적 안전망이다.
        self.create_subscription(Empty, "~/reset_green_flag", self._on_reset_green, 1)
        # 실차에서 임계를 다시 잡고 **검출 거리 상한을 보려면** 근거가 필요하다.
        self._pub_diag = self.create_publisher(String, "~/traffic_diag", 5)
        self._pub_camera_obstacles = (
            self.create_publisher(ObstacleArray, self._camera_obstacle_topic, 10)
            if self._publish_camera_obstacles else None)
        self._pub_camera_obstacle_diag = (
            self.create_publisher(String, "~/camera_obstacle_diag", 5)
            if self._publish_camera_obstacles else None)
        self._pub_debug = (self.create_publisher(CompressedImage, "~/debug/compressed", 2)
                           if self._publish_debug else None)
        self.create_subscription(CompressedImage, "/camera/image_raw/compressed",
                                 self._on_image, qos_profile_sensor_data)

        self._times = []
        self._last_log = time.monotonic()
        self._dropped = 0
        self._received = 0
        self._busy = False

    def _set_ncnn_threads(self, count):
        """``ncnn.Net`` 이 만들어질 때 ``opt.num_threads`` 를 강제한다.

        ultralytics 가 ``pyncnn.Net()`` 을 기본 옵션으로 만들고 바로 로드하므로,
        생성자를 감싸는 것이 로드 전에 개입할 수 있는 유일한 지점이다.
        """
        try:
            import ncnn
        except ImportError:
            self.get_logger().warning("ncnn 이 없어 스레드 수를 설정하지 못한다")
            return
        if getattr(ncnn.Net, "_amet_wrapped", False):
            return
        base = ncnn.Net

        class _Net(base):
            _amet_wrapped = True

            def __init__(self, *args, **kwargs):
                super().__init__(*args, **kwargs)
                self.opt.num_threads = count

        ncnn.Net = _Net
        self.get_logger().info(f"NCNN 스레드 {count} 로 고정")

    # ── 기하 ────────────────────────────────────────────────
    def _bearing_rad(self, u_center):
        """픽셀 가로 위치 -> 방위각. 광학 +x 가 차량 -y 이므로 부호를 뒤집는다."""
        return -np.arctan2(u_center - self._cx, self._fx)

    def _range_from_height(self, box_height_px, real_height_m):
        """박스 **높이**로 거리를 낸다. 근거리에서 체계적으로 짧게 나온다.

        3D 박스의 앞아래 꼭짓점이 근거리에서 크게 아래로 투영돼 박스가 실제보다
        높아지기 때문이다. 비교용으로만 남긴다 — 기본은 :meth:`_range_from_ground`.
        """
        if box_height_px <= 1.0:
            return float("inf")
        return self._fx * real_height_m / box_height_px

    def _ground_point(self, u_px, box_bottom_px):
        """박스 아랫변 중심의 지면 교점을 ``(전방 x, 좌측 y)`` 로 (카메라 기준).

        식은 :mod:`amet_perception.cone_geometry` 에 있다 — 이 좌표가 판제의 충돌
        판정에 쓰이므로 노드 밖에서 검사할 수 있게 떼어 두었다.
        """
        return cone_geometry.ground_point(
            u_px, box_bottom_px, fx=self._fx, fy=self._fy, cx=self._cx, cy=self._cy,
            camera_height_m=self._camera_height_m, pitch_down_rad=self._pitch_down_rad)

    def _range_from_width(self, u_left_px, u_right_px):
        """박스 **각폭**에서 방사 거리를 낸다. 지면 가정을 쓰지 않는다.

        랩 실측에서 지면 가정보다 3 m 밖에서 압도적으로 정확했다 (4.5~6 m 구간
        절대 오차 중앙값 10.71 m -> 0.18 m). 식과 근거는
        :func:`amet_perception.cone_geometry.range_from_angular_width` 참고.
        """
        return cone_geometry.range_from_angular_width(
            u_left_px, u_right_px, fx=self._fx, cx=self._cx,
            physical_width_m=CONE_WIDTH_M)

    def _cone_range_m(self, box):
        """콘까지의 거리. **각폭 기반**을 쓰고, 못 내면 박스 높이로 떨어진다."""
        width = self._range_from_width(box[0], box[2])
        if math.isfinite(width):
            return width
        return self._range_from_height(box[3] - box[1], CONE_HEIGHT_M)

    def _range_from_ground(self, box_bottom_px):
        """박스 **아랫변이 지면에 닿는다**고 보고 **전방 거리**를 낸다.

        시뮬 실측(s2-runbook 6.3)에서 박스 높이 방식보다 **3.5 배 정확했다**
        (거리 오차 중앙값 0.84 m -> 0.24 m).

        방사 거리가 아니라 전방 거리다. 위치가 필요하면 :meth:`_ground_point` 를
        쓴다 — 식은 :mod:`amet_perception.cone_geometry` 하나에 모아 두었다.
        """
        return cone_geometry.forward_range(
            box_bottom_px, fy=self._fy, cy=self._cy,
            camera_height_m=self._camera_height_m, pitch_down_rad=self._pitch_down_rad)

    # ── 콜백 ────────────────────────────────────────────────
    def _on_image(self, msg):
        # 추론이 프레임 주기보다 길면 큐가 쌓여 지연이 누적된다. 겹치면 버린다.
        self._received += 1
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
                                     iou=self._iou, max_det=self._max_det,
                                     verbose=False)[0]
        t2 = time.perf_counter()

        state = PerceptionState()
        state.stamp = msg.header.stamp
        state.valid = True
        state.traffic_state = PerceptionState.TRAFFIC_UNKNOWN

        best_cone = None
        best_light = None
        cone_boxes = []
        for cls, conf, box in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                  result.boxes.xyxy.tolist()):
            height = box[3] - box[1]
            cls = int(cls)
            if height < self._min_box_px.get(cls, 12.0):
                continue
            if cls == CLASS_CONE and (best_cone is None or height > best_cone[0]):
                best_cone = (height, conf, box)
            if cls == CLASS_CONE:
                cone_boxes.append((conf, box))
            elif cls == CLASS_LIGHT and (best_light is None or height > best_light[0]):
                best_light = (height, conf, box)

        # 정렬은 여기서 하지 않는다. CameraObstacleFilter 가 **각폭 기반 거리**로
        # 가까운 순으로 낸다 — 지면 가정을 쓸 때는 거리순 정렬이 못 미더워
        # 박스 높이로 정렬했지만(쌍 단위 일치율 74.6% vs 95.5%), 각폭 거리는
        # 3 m 까지 p90 0.34 m 라 거리순이 더 낫다.

        if best_cone is not None:
            height, conf, box = best_cone
            state.cone_detected = True
            state.cone_bearing_rad = float(self._bearing_rad((box[0] + box[2]) / 2.0))
            state.cone_range_m = float(self._cone_range_m(box))
            state.cone_confidence = float(conf)

        if self._pub_camera_obstacles is not None:
            self._publish_camera_obstacle_array(msg, cone_boxes, frame.shape[1])

        diag = {"visible": best_light is not None}
        if best_light is not None:
            height, conf, box = best_light
            x0, y0 = max(0, int(box[0])), max(0, int(box[1]))
            x1, y1 = int(box[2]), int(box[3])
            diag.update(box_h_px=round(height, 1),
                        est_range_m=round(self._range_from_height(height, LIGHT_HEIGHT_M), 2),
                        det_conf=round(float(conf), 3))
            if height >= self._color_min_px:
                lamp, purity, detail = tlc.classify_detail(
                    frame[y0:y1, x0:x1],
                    min_saturation=self._lamp_sat, min_value=self._lamp_val)
                state.traffic_state = lamp
                state.traffic_confidence = float(conf * purity)
                diag.update(detail)
                diag["color_gate"] = "pass"
            else:
                # 보이기는 하는데 색을 믿을 크기가 아니다. 판제 입장에서 "안 보임" 과
                # 다르므로 진단에 남긴다 — PerceptionState 로는 구분이 안 된다.
                lamp = tlc.UNKNOWN
                diag["color_gate"] = f"too_small(<{self._color_min_px:.0f}px)"
                diag["reason"] = "box_below_color_gate"
        else:
            lamp = tlc.UNKNOWN
            diag["reason"] = "no_light_detected"

        # 확정은 연속 프레임을 요구한다. 신호등이 안 보이면 UNKNOWN 이 들어가 초기화된다.
        confirmed = self._light_filter.update(lamp)
        big_enough = (best_light is not None
                      and best_light[0] >= self._confirm_min_px)
        state.traffic_confirmed = bool(confirmed != tlc.UNKNOWN
                                       and confirmed == state.traffic_state
                                       and big_enough)
        diag["state"] = tlc.NAMES[state.traffic_state]
        diag["confirmed"] = bool(state.traffic_confirmed)

        # 래치: 한 번 GREEN 이 확정되면 유지한다. 되돌릴 수 없으므로 조건이 가장 엄격하다
        # — 색 신뢰 크기 + 확정 크기 + 연속 프레임을 모두 통과해야 한다.
        if (self._latch_green and not self._green_flag
                and state.traffic_confirmed
                and state.traffic_state == PerceptionState.TRAFFIC_GREEN):
            self._green_flag = True
            self._pub_green.publish(Bool(data=True))
            self.get_logger().info(
                f"GREEN 확정 — 출발 신호 발행 (박스 {best_light[0]:.0f}px, "
                f"conf {state.traffic_confidence:.2f})")
        diag["green_flag"] = self._green_flag
        self._pub_diag.publish(String(data=json.dumps(diag)))

        self._pub.publish(state)
        t3 = time.perf_counter()
        self._record((t1 - t0) * 1e3, (t2 - t1) * 1e3, (t3 - t2) * 1e3)

        if self._pub_debug is not None:
            self._publish_debug_image(frame, result, msg.header)

    def _publish_camera_obstacle_array(self, image_msg, cone_boxes, image_width_px):
        """Publish all trusted cones without touching the live LiDAR topic."""
        candidates = []
        rejected = {}
        for confidence, box in cone_boxes:
            obstacle, reason = camera_obstacles.project_cone_bbox(
                box,
                confidence,
                fx=self._fx,
                fy=self._fy,
                cx=self._cx,
                cy=self._cy,
                camera_height_m=self._camera_height_m,
                pitch_down_rad=self._pitch_down_rad,
                camera_x_m=self._camera_x_m,
                camera_y_m=self._camera_y_m,
                physical_cone_radius_m=self._physical_cone_radius_m,
                obstacle_radius_m=self._camera_obstacle_radius_m,
                min_box_height_px=self._min_box_px[CLASS_CONE],
                max_center_range_m=self._camera_obstacle_max_range_m,
                range_mode=self._camera_obstacle_range_mode,
                image_width_px=float(image_width_px),
            )
            if obstacle is None:
                rejected[reason] = rejected.get(reason, 0) + 1
            else:
                candidates.append(obstacle)

        published = self._camera_obstacle_filter.update(candidates)
        output = ObstacleArray()
        output.header.stamp = image_msg.header.stamp
        output.header.frame_id = "base_link"
        for item in published:
            obstacle = Obstacle()
            obstacle.x = float(item.x)
            obstacle.y = float(item.y)
            obstacle.radius = float(item.radius)
            output.obstacles.append(obstacle)
        self._pub_camera_obstacles.publish(output)

        detail = {
            "source": "camera_v15",
            "frame_id": "base_link",
            "output_range_limit_m": self._camera_obstacle_max_range_m,
            "raw_cones": len(cone_boxes),
            "accepted_candidates": len(candidates),
            "rejected": rejected,
            "obstacles": [
                {
                    "x": round(item.x, 3),
                    "y": round(item.y, 3),
                    "range_m": round(item.range_m, 3),
                    "bearing_rad": round(item.bearing_rad, 4),
                    "confidence": round(item.confidence, 3),
                    "held": item.missed_frames > 0,
                }
                for item in published
            ],
        }
        self._pub_camera_obstacle_diag.publish(String(data=json.dumps(detail)))

    def _on_reset_green(self, _msg):
        """출발 래치를 푼다. 주행 사이에 검출기를 재시작하지 않을 때 쓴다."""
        self._green_flag = False
        self._pub_green.publish(Bool(data=False))
        self.get_logger().warning("출발 래치 초기화 — green_flag=false")

    def _publish_debug_image(self, frame, result, header):
        """**거리 제한 없이 모든 검출**을 그린다 — 인식 상한을 눈으로 확인하려면 자르면 안 된다.

        박스마다 크기(px)와 추정 거리를 찍는다. 게이트를 통과한 것은 굵은 실선,
        통과 못 한 것(너무 작아 판단에 쓰지 않는 것)은 가는 선이다 —
        "검출은 되는데 안 쓰는" 구간이 어디부터인지 바로 보인다.
        """
        import cv2

        annotated = frame.copy()
        for cls, conf, box in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                                  result.boxes.xyxy.tolist()):
            cls = int(cls)
            height = box[3] - box[1]
            used = height >= self._min_box_px.get(cls, 12.0)
            if cls == CLASS_CONE:
                colour, real = (80, 220, 80), CONE_HEIGHT_M
                name = "cone"
            else:
                colour, real = (60, 170, 255), LIGHT_HEIGHT_M
                name = "light"
            if not used:
                colour = tuple(c // 2 for c in colour)      # 게이트 미통과는 어둡게
            ground = self._range_from_ground(box[3])
            dist = ground if math.isfinite(ground) else self._range_from_height(height, real)
            cv2.rectangle(annotated, (int(box[0]), int(box[1])),
                          (int(box[2]), int(box[3])), colour, 2 if used else 1)
            cv2.putText(annotated, f"{name} {conf:.2f} {height:.0f}px {dist:.1f}m",
                        (int(box[0]), max(9, int(box[1]) - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.32, colour, 1, cv2.LINE_AA)
        cv2.putText(annotated,
                    f"green_flag={self._green_flag}  color>={self._color_min_px:.0f}px",
                    (4, frame.shape[0] - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (0, 255, 255), 1, cv2.LINE_AA)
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
        elapsed = max(now - (self._last_log - self._log_period), 1e-6)
        summary = {
            "n": int(len(a)),
            # 실제로 처리한 비율이 유일하게 믿을 수 있는 지표다. sensor_data QoS 는
            # 콜백이 막힌 동안 **미들웨어가 조용히 버려서** dropped 가 0 으로 나온다
            # (시뮬 실측: 627 프레임 중 65 개만 처리했는데 dropped 0).
            "processed_fps": round(len(a) / elapsed, 2),
            "camera_fps": 15.0,
            "keep_ratio": round(len(a) / max(self._received, 1), 3),
            "dropped_in_callback": int(self._dropped),
            "decode_ms": round(float(np.median(a[:, 0])), 2),
            "infer_ms": round(float(np.median(a[:, 1])), 2),
            "post_ms": round(float(np.median(a[:, 2])), 2),
            "total_ms_median": round(float(np.median(a[:, 3])), 2),
            "total_ms_p95": round(float(np.percentile(a[:, 3], 95)), 2),
            "budget_ms": 66.7,
            "ncnn_threads": self._ncnn_threads,
            "omp_wait_policy": os.environ.get("OMP_WAIT_POLICY", "(unset=active)"),
        }
        self._dropped = self._received = 0
        self._pub_latency.publish(String(data=json.dumps(summary)))
        over = summary["processed_fps"] < 14.0
        log = self.get_logger().warning if over else self.get_logger().info
        log(f"처리 {summary['processed_fps']:.1f} fps / 카메라 15 fps "
            f"(유지율 {summary['keep_ratio']:.0%})  지연 중앙값 "
            f"{summary['total_ms_median']:.1f} ms (추론 {summary['infer_ms']:.1f})"
            + ("  ← 프레임을 못 따라간다" if over else ""))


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
