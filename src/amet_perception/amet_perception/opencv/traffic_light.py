import time

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool


# ============================================================
# Camera
# ============================================================

CAMERA_TOPIC = "/camera/image_raw/compressed"


# ============================================================
# ROI
#
# x = 0 ~ 299   : 제거
# x = 300 ~ 끝  : 사용
# ============================================================

ROI_X_START = 300


# ============================================================
# HSV Threshold
# ============================================================

# ------------------------------------------------------------
# RED 1
#
# H : 0 ~ 14
# S : 170 ~ 255
# V : 156 ~ 255
# ------------------------------------------------------------

RED1_LOW = np.array(
    [0, 170, 156],
    dtype=np.uint8
)

RED1_HIGH = np.array(
    [14, 255, 255],
    dtype=np.uint8
)


# ------------------------------------------------------------
# RED 2
#
# OpenCV HSV의 Hue는 0~179이고,
# RED는 0 경계를 걸치므로 반대쪽 범위도 사용
#
# H : 170 ~ 179
# S : 170 ~ 255
# V : 156 ~ 255
# ------------------------------------------------------------

RED2_LOW = np.array(
    [170, 170, 156],
    dtype=np.uint8
)

RED2_HIGH = np.array(
    [179, 255, 255],
    dtype=np.uint8
)


# ------------------------------------------------------------
# GREEN
#
# H : 51 ~ 70
# S : 141 ~ 255
# V : 197 ~ 255
# ------------------------------------------------------------

GREEN_LOW = np.array(
    [51, 141, 197],
    dtype=np.uint8
)

GREEN_HIGH = np.array(
    [70, 255, 255],
    dtype=np.uint8
)


# ============================================================
# Pixel Threshold
#
# 아직 임시값.
# 실제 RED/GREEN pixel 수를 보고 조정하면 됨.
# ============================================================

RED_PIXEL_THRESHOLD = 50
GREEN_PIXEL_THRESHOLD = 50


# ============================================================
# GREEN Confirm
#
# GREEN이 3프레임 연속 검출되면 출발
# ============================================================

GREEN_CONFIRM_FRAMES = 3


# ============================================================
# Traffic Light Detector
# ============================================================

class TrafficLightDetector(Node):

    def __init__(self):

        super().__init__("traffic_light_detector")


        # ====================================================
        # State
        # ====================================================

        # RED가 한 번이라도 정상적으로 확인되었는지
        self.red_seen = False

        # GREEN 연속 검출 횟수
        self.green_count = 0

        # 최종 출발 flag
        self.green_flag = False

        # 첫 GREEN 검출 시각
        self.first_green_time = None

        # FLAG가 True가 되는 데 걸린 시간
        self.flag_delay = None

        # FLAG가 True가 되는 순간 로그를 한 번만 출력하기 위한 변수
        self.delay_printed = False


        # ====================================================
        # Camera Subscriber
        # ====================================================

        self.camera_sub = self.create_subscription(
            CompressedImage,
            CAMERA_TOPIC,
            self.camera_callback,
            qos_profile_sensor_data
        )


        # ====================================================
        # Green Flag Publisher
        #
        # 판단/제어팀에서 subscribe
        #
        # False : 아직 출발 X
        # True  : 출발 가능
        # ====================================================

        self.green_pub = self.create_publisher(
            Bool,
            "/traffic_light/green_flag",
            10
        )


    # ========================================================
    # Camera Callback
    # ========================================================

    def camera_callback(self, msg):

        # ====================================================
        # GREEN 확정 이후
        #
        # 신호등 HSV 연산은 더 이상 하지 않는다.
        # True flag만 계속 publish
        # ====================================================

        if self.green_flag:

            flag_msg = Bool()
            flag_msg.data = True

            self.green_pub.publish(flag_msg)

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

        if width <= ROI_X_START:
            return


        # ====================================================
        # ROI
        #
        # x = 0 ~ 299 제거
        # x = 300 ~ 끝만 사용
        # ====================================================

        roi = frame[
            :,
            ROI_X_START:width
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
        # State Machine
        #
        # RED 확인
        #    ↓
        # GREEN 연속 3 frame
        #    ↓
        # FLAG = True
        # ====================================================

        if not self.red_seen:

            # ------------------------------------------------
            # RED를 먼저 확인
            # ------------------------------------------------

            if state == "RED":

                self.red_seen = True


        else:

            # ------------------------------------------------
            # RED 확인 후 GREEN 대기
            # ------------------------------------------------

            if state == "GREEN":

                # 첫 GREEN frame의 시각 저장
                if self.green_count == 0:

                    self.first_green_time = (
                        time.perf_counter()
                    )

                self.green_count += 1


            else:

                # GREEN이 연속으로 검출되지 않으면 초기화
                self.green_count = 0
                self.first_green_time = None


            # ------------------------------------------------
            # GREEN 연속 N frame 확인
            # ------------------------------------------------

            if (
                self.green_count
                >= GREEN_CONFIRM_FRAMES
            ):

                self.green_flag = True


                # --------------------------------------------
                # 첫 GREEN 검출부터
                # FLAG=True까지 걸린 시간 측정
                # --------------------------------------------

                if self.first_green_time is not None:

                    self.flag_delay = (
                        time.perf_counter()
                        - self.first_green_time
                    )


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
        # 필요한 값만 출력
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
        # FLAG True가 되는 순간 Delay 출력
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


        # ROI 시작 위치 표시
        cv2.line(
            debug,
            (ROI_X_START, 0),
            (ROI_X_START, height - 1),
            (255, 255, 255),
            2
        )


        # ----------------------------------------------------
        # 현재 검출 상태 표시
        # ----------------------------------------------------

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

    rclpy.init(
        args=args
    )

    node = TrafficLightDetector()

    try:

        rclpy.spin(
            node
        )

    except KeyboardInterrupt:

        print()

    finally:

        node.destroy_node()

        rclpy.shutdown()

        cv2.destroyAllWindows()


if __name__ == "__main__":

    main()