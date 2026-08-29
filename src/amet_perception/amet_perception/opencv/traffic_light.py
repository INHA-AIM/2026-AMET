import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool


# ============================================================
# Camera
# ============================================================

CAMERA_TOPIC = "/camera/image_raw/compressed"


# ============================================================
# ROI
#
# 안승현의 traffic_light_roi.py ROI_PRESETS["current"] 와 같은 박스 —
# 08-25 실측 램프 위치에 맞춘 가장 좁은 창(오검이 제일 적다). 예전엔
# x>=300 전체 높이를 다 봐서 관중석·트랙 마커까지 들어왔다.
# ============================================================

ROI_X0 = 360
ROI_Y0 = 85
ROI_X1 = 470
ROI_Y1 = 165


# ============================================================
# HSV Threshold
# ============================================================

# RED 1
# H : 0 ~ 8
# S : 170 ~ 255
# V : 156 ~ 255

RED1_LOW = np.array(
    [0, 170, 156],
    dtype=np.uint8
)

RED1_HIGH = np.array(
    [8, 255, 255],
    dtype=np.uint8
)


# RED 2
# H : 170 ~ 179
# S : 170 ~ 255
# V : 156 ~ 255

RED2_LOW = np.array(
    [170, 170, 156],
    dtype=np.uint8
)

RED2_HIGH = np.array(
    [179, 255, 255],
    dtype=np.uint8
)


# GREEN
#
# 20260826_121721 4:00-4:12(빨강->초록 전환 4:08), 안승현 ROI 박스 안에서
# 직접 측정. 빨강/초록 둘 다 밝은 픽셀 대다수는 H 20~35(배경·바닥·전환 중
# 애매한 색)라서 H 하한만으로는 못 가른다 — 그 구간을 공유한다. 갈리는 건
# 꼬리: 초록일 때만 H>=55 이면서 V>=210 인 픽셀이 유의미하게 나온다(빨강은
# 같은 H 대역에서 V 가 208을 못 넘었다).
#
# **예전 범위(H 20~78, S 152~255, V 205~255)를 fallback 으로 OR 하지 말 것**
# — 그 범위가 정확히 빨강(호박색으로 찍힘)을 초록으로 오검출시키던 범위다.
# 같은 bag 의 빨간불 구간(3600-3718) 60프레임 전부에서 재현 확인함.
#
# H : 55 ~ 110
# S : 20 ~ 255 (이 대역 픽셀은 채도가 낮다 — S로는 못 거른다)
# V : 210 ~ 255

GREEN_LOW = np.array(
    [55, 20, 210],
    dtype=np.uint8
)

GREEN_HIGH = np.array(
    [110, 255, 255],
    dtype=np.uint8
)


# ============================================================
# Pixel Threshold
#
# GREEN: 20260826_121721 4:00-4:12 실측 — 좁은 ROI 박스 안이라 신호가 원래
# 작다(초록 확정 구간 중앙값 116px, 가장 약한 프레임 0~9px). 기존 50은 그
# 약한 프레임들을 놓친다. 10으로 낮췄다 — 같은 구간에서 빨강은 전부 0px 라
# 여유는 충분하다.
# ============================================================

RED_PIXEL_THRESHOLD = 50
GREEN_PIXEL_THRESHOLD = 10


# ============================================================
# GREEN Confirm
#
# GREEN 최초 1프레임 검출 시 즉시 출발
# ============================================================

GREEN_CONFIRM_FRAMES = 1

# GREEN 확정 후에는 카메라 연산을 즉시 중단하고, True만 5초 동안
# 기존 카메라 주기와 같은 15 Hz로 발행한 뒤 노드를 종료한다.
GREEN_FLAG_PUBLISH_DURATION_SEC = 5.0
GREEN_FLAG_PUBLISH_PERIOD_SEC = 1.0 / 15.0


# ============================================================
# Traffic Light Detector
# ============================================================

class TrafficLightDetector(Node):

    def __init__(self):

        super().__init__("traffic_light_detector")

        # ROI 를 파라미터로 연다. 기본값은 안승현의 현재 박스와 같다.
        # 실차에서는 출발 위치와 신호등 위치가 고정이라 이 창 하나로 충분하지만,
        # 그 위치가 카메라 화각 안 어디에 오는지는 그날 재봐야 한다.
        #   ros2 run amet_perception traffic_light_node --ros-args -p roi_x0:=330 -p roi_y0:=60 -p roi_x1:=480 -p roi_y1:=210
        self._roi_x0 = int(self.declare_parameter("roi_x0", ROI_X0).value)
        self._roi_y0 = int(self.declare_parameter("roi_y0", ROI_Y0).value)
        self._roi_x1 = int(self.declare_parameter("roi_x1", ROI_X1).value)
        self._roi_y1 = int(self.declare_parameter("roi_y1", ROI_Y1).value)

        # GREEN 연속 검출 횟수
        self.green_count = 0

        # 최종 출발 flag
        self.green_flag = False

        # 첫 GREEN 검출 시각
        self.first_green_time = None

        # 첫 GREEN -> FLAG True까지 걸린 시간
        self.flag_delay = None

        # delay를 한 번만 출력하기 위한 변수
        self.delay_printed = False

        # GREEN 확정 후 True만 발행하는 경량 타이머
        self.green_publish_deadline = None
        self.green_publish_timer = None


        # ----------------------------------------------------
        # Camera Subscriber
        # ----------------------------------------------------

        self.camera_sub = self.create_subscription(
            CompressedImage,
            CAMERA_TOPIC,
            self.camera_callback,
            qos_profile_sensor_data
        )


        # ----------------------------------------------------
        # GREEN Flag Publisher
        #
        # False : 출발 전
        # True  : 출발 가능
        # ----------------------------------------------------

        green_flag_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.green_pub = self.create_publisher(
            Bool,
            "/traffic_light/green_flag",
            green_flag_qos
        )
        # 판제가 늦게 시작해도 현재 출발 상태를 즉시 받을 수 있게
        # transient-local 표본으로 저장한다.
        self.green_pub.publish(Bool(data=False))


    def publish_green_true(self):

        flag_msg = Bool()
        flag_msg.data = True
        self.green_pub.publish(flag_msg)


    def start_green_flag_broadcast(self):
        """Stop camera work, publish True for five seconds, then exit."""

        if self.green_publish_timer is not None:
            return

        now = time.perf_counter()
        self.green_publish_deadline = (
            now + GREEN_FLAG_PUBLISH_DURATION_SEC
        )

        # 확정된 첫 프레임에서 기다리지 않고 즉시 True를 한 번 보낸다.
        self.publish_green_true()

        # 이후에는 카메라 메시지 자체를 받지 않으므로 JPEG 디코딩, HSV,
        # 픽셀 계수 및 디버그 시각화 연산이 모두 중단된다.
        if self.camera_sub is not None:
            self.destroy_subscription(self.camera_sub)
            self.camera_sub = None

        self.green_publish_timer = self.create_timer(
            GREEN_FLAG_PUBLISH_PERIOD_SEC,
            self.green_flag_timer_callback
        )


    def green_flag_timer_callback(self):

        if (
            self.green_publish_deadline is not None
            and time.perf_counter() < self.green_publish_deadline
        ):
            self.publish_green_true()
            return

        timer = self.green_publish_timer
        self.green_publish_timer = None
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)

        self.get_logger().info(
            "GREEN flag published for 5 seconds; shutting down"
        )

        # 노드 프로세스까지 종료해 이후 CPU 자원 사용을 없앤다.
        if rclpy.ok():
            rclpy.shutdown()


    # ========================================================
    # Camera Callback
    # ========================================================

    def camera_callback(self, msg):

        # ====================================================
        # GREEN 확정 이후
        #
        # HSV 연산은 더 이상 수행하지 않고
        # True flag만 계속 publish
        # ====================================================

        if self.green_flag:
            return


        # ====================================================
        # CompressedImage -> OpenCV BGR
        # ====================================================

        np_arr = np.frombuffer(
            msg.data,
            dtype=np.uint8
        )

        frame = cv2.imdecode(
            np_arr,
            cv2.IMREAD_COLOR
        )

        if frame is None:
            return


        height, width = frame.shape[:2]


        # ====================================================
        # ROI Check
        # ====================================================

        if width <= self._roi_x0 or height <= self._roi_y0:
            return


        # ====================================================
        # ROI — 안승현의 박스와 같은 창(x0,y0)-(x1,y1)
        # ====================================================

        roi = frame[
            self._roi_y0:self._roi_y1,
            self._roi_x0:self._roi_x1
        ]


        # ====================================================
        # BGR -> HSV
        # ====================================================

        hsv = cv2.cvtColor(
            roi,
            cv2.COLOR_BGR2HSV
        )


        # ====================================================
        # RED Mask
        # ====================================================

        red_mask1 = cv2.inRange(
            hsv,
            RED1_LOW,
            RED1_HIGH
        )

        red_mask2 = cv2.inRange(
            hsv,
            RED2_LOW,
            RED2_HIGH
        )

        red_mask = cv2.bitwise_or(
            red_mask1,
            red_mask2
        )


        # ====================================================
        # GREEN Mask
        # ====================================================

        green_mask = cv2.inRange(
            hsv,
            GREEN_LOW,
            GREEN_HIGH
        )


        # ====================================================
        # Pixel Count
        # ====================================================

        red_pixels = cv2.countNonZero(
            red_mask
        )

        green_pixels = cv2.countNonZero(
            green_mask
        )


        # ====================================================
        # Current State
        # ====================================================

        if red_pixels >= RED_PIXEL_THRESHOLD:

            state = "RED"

        elif green_pixels >= GREEN_PIXEL_THRESHOLD:

            state = "GREEN"

        else:

            state = "UNKNOWN"


        # ====================================================
        # GREEN Confirm
        #
        # RED를 먼저 볼 필요 없음.
        #
        # 처음 GREEN이 검출된 프레임에 바로 FLAG=True
        # ====================================================

        if state == "GREEN":

            # 첫 GREEN frame
            if self.green_count == 0:

                self.first_green_time = (
                    time.perf_counter()
                )

            self.green_count += 1


        else:

            # GREEN 연속성이 끊기면 초기화
            self.green_count = 0

            self.first_green_time = None


        # ====================================================
        # GREEN 연속 N frame 확인
        # ====================================================

        if (
            self.green_count
            >= GREEN_CONFIRM_FRAMES
        ):

            self.green_flag = True

            if self.first_green_time is not None:

                self.flag_delay = (
                    time.perf_counter()
                    - self.first_green_time
                )

            print(
                f"\rRED={red_pixels:5d} | "
                f"GREEN={green_pixels:5d} | "
                f"FLAG=True"
            )

            if self.flag_delay is not None:
                print(
                    f"GREEN FLAG DELAY: "
                    f"{self.flag_delay:.4f} sec "
                    f"({self.flag_delay * 1000:.1f} ms)"
                )
                self.delay_printed = True

            self.start_green_flag_broadcast()
            return


        # ====================================================
        # Publish Green Flag
        # ====================================================

        flag_msg = Bool()

        flag_msg.data = self.green_flag

        self.green_pub.publish(
            flag_msg
        )


        # ====================================================
        # Console Output
        #
        # 각 색 픽셀 수 + flag만 출력
        # ====================================================

        print(
            f"\r"
            f"RED={red_pixels:5d} | "
            f"GREEN={green_pixels:5d} | "
            f"FLAG={self.green_flag}",
            end="",
            flush=True
        )


        # ====================================================
        # FLAG True 순간 delay 출력
        # ====================================================

        if (
            self.green_flag
            and
            self.flag_delay is not None
            and
            not self.delay_printed
        ):

            print()

            print(
                f"GREEN FLAG DELAY: "
                f"{self.flag_delay:.4f} sec "
                f"({self.flag_delay * 1000:.1f} ms)"
            )

            self.delay_printed = True


        # ====================================================
        # Debug Visualization
        # ====================================================

        debug = frame.copy()


        # ROI 박스 표시
        cv2.rectangle(
            debug,
            (self._roi_x0, self._roi_y0),
            (self._roi_x1, self._roi_y1),
            (255, 255, 255),
            2
        )


        # 상태별 표시 색
        if state == "RED":

            state_color = (0, 0, 255)

        elif state == "GREEN":

            state_color = (0, 255, 0)

        else:

            state_color = (255, 255, 255)


        cv2.putText(
            debug,
            state,
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            state_color,
            2,
            cv2.LINE_AA
        )


        cv2.imshow(
            "Traffic Light Detector",
            debug
        )

        cv2.waitKey(1)


# ============================================================
# Main
# ============================================================

def main(args=None):

    rclpy.init(args=args)

    node = TrafficLightDetector()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        print()

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()

        cv2.destroyAllWindows()


if __name__ == "__main__":

    main()
