import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool


# ============================================================
# 1. Camera
# ============================================================

CAMERA_TOPIC = "/camera/image_raw/compressed"

IMAGE_WIDTH = 480
IMAGE_HEIGHT = 360


# ============================================================
# 2. ROI
#
# x = 0 ~ 299   : 제거
# x = 300 ~ 479 : 신호등 검출에 사용
# ============================================================

ROI_X_START = 300


# ============================================================
# 3. HSV Threshold
# ============================================================

# ------------------------------------------------------------
# RED 1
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
# OpenCV HSV에서 빨간색은 H=0 경계를 걸치므로
# 170~179 영역도 추가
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
# 4. Pixel Threshold
#
# 일단 테스트용 임시값.
# 실제 시뮬레이터에서 픽셀 수를 보고 최종 조정.
# ============================================================

RED_PIXEL_THRESHOLD = 50
GREEN_PIXEL_THRESHOLD = 50


# GREEN이 몇 프레임 연속 검출되면
# 최종 출발 신호로 인정할지
GREEN_CONFIRM_FRAMES = 3


# ============================================================
# 5. Traffic Light Detector
# ============================================================

class TrafficLightDetector(Node):

    def __init__(self):

        super().__init__("traffic_light_detector")

        # ----------------------------------------------------
        # State
        # ----------------------------------------------------

        # 빨간불을 한 번이라도 정상적으로 확인했는지
        self.red_seen = False

        # GREEN 연속 검출 횟수
        self.green_count = 0

        # 최종 출발 flag
        self.green_flag = False


        # ----------------------------------------------------
        # Camera Subscriber
        # ----------------------------------------------------

        self.subscription = self.create_subscription(
            CompressedImage,
            CAMERA_TOPIC,
            self.camera_callback,
            qos_profile_sensor_data
        )


        # ----------------------------------------------------
        # GREEN flag Publisher
        #
        # 판단/제어에서 subscribe 가능
        #
        # /traffic_light/green_flag
        # False : 아직 출발 금지
        # True  : 출발 가능
        # ----------------------------------------------------

        self.green_pub = self.create_publisher(
            Bool,
            "/traffic_light/green_flag",
            10
        )


        self.get_logger().info(
            "Traffic Light Detector Started"
        )

        self.get_logger().info(
            f"Camera topic: {CAMERA_TOPIC}"
        )

        self.get_logger().info(
            f"ROI: x={ROI_X_START}~{IMAGE_WIDTH - 1}"
        )


    # ========================================================
    # Camera Callback
    # ========================================================

    def camera_callback(self, msg):

        # ====================================================
        # ROS CompressedImage -> OpenCV BGR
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

            self.get_logger().warning(
                "Failed to decode camera image"
            )

            return


        height, width = frame.shape[:2]


        # ====================================================
        # Resolution Check
        # ====================================================

        if width <= ROI_X_START:

            self.get_logger().warning(
                f"Invalid image width: {width}"
            )

            return


        # ====================================================
        # GREEN이 이미 확정되었다면
        #
        # 신호등 HSV 연산은 더 이상 하지 않는다.
        # True flag만 유지해서 publish.
        # ====================================================

        if self.green_flag:

            flag_msg = Bool()
            flag_msg.data = True

            self.green_pub.publish(
                flag_msg
            )

            # 테스트 화면
            debug = frame.copy()

            cv2.putText(
                debug,
                "GREEN CONFIRMED - START",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 255, 0),
                2,
                cv2.LINE_AA
            )

            cv2.imshow(
                "Traffic Light Detector",
                debug
            )

            cv2.waitKey(1)

            return


        # ====================================================
        # ROI
        #
        # 480 x 360 기준
        #
        # x = 0 ~ 299 제거
        # x = 300 ~ 479 사용
        #
        # 결과 크기:
        #
        # 180 x 360
        # ====================================================

        roi = frame[
            0:height,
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
        # RED MASK 1
        # ====================================================

        red_mask1 = cv2.inRange(
            hsv,
            RED1_LOW,
            RED1_HIGH
        )


        # ====================================================
        # RED MASK 2
        # ====================================================

        red_mask2 = cv2.inRange(
            hsv,
            RED2_LOW,
            RED2_HIGH
        )


        # 두 RED 범위 결합
        red_mask = cv2.bitwise_or(
            red_mask1,
            red_mask2
        )


        # ====================================================
        # GREEN MASK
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
        # 현재 Frame의 신호등 상태
        # ====================================================

        if red_pixels >= RED_PIXEL_THRESHOLD:

            state = "RED"

        elif green_pixels >= GREEN_PIXEL_THRESHOLD:

            state = "GREEN"

        else:

            state = "UNKNOWN"


        # ====================================================
        # Start State Machine
        # ====================================================

        # ----------------------------------------------------
        # Step 1.
        # 빨간불이 실제로 있었는지 확인
        # ----------------------------------------------------

        if not self.red_seen:

            if state == "RED":

                self.red_seen = True

                self.get_logger().info(
                    "RED detected"
                )


        # ----------------------------------------------------
        # Step 2.
        # RED 확인 이후 GREEN을 기다림
        # ----------------------------------------------------

        else:

            if state == "GREEN":

                self.green_count += 1

            else:

                # 중간에 GREEN이 끊기면 다시 0부터
                self.green_count = 0


            # ------------------------------------------------
            # GREEN 연속 N frame 확인
            # ------------------------------------------------

            if (
                self.green_count
                >= GREEN_CONFIRM_FRAMES
            ):

                self.green_flag = True

                self.get_logger().info(
                    "GREEN CONFIRMED -> START"
                )


        # ====================================================
        # GREEN Flag Publish
        # ====================================================

        flag_msg = Bool()

        flag_msg.data = self.green_flag

        self.green_pub.publish(
            flag_msg
        )


        # ====================================================
        # Terminal Debug
        # ====================================================

        print(
            f"\r"
            f"STATE={state:7s} | "
            f"RED={red_pixels:5d} | "
            f"GREEN={green_pixels:5d} | "
            f"RED_SEEN={str(self.red_seen):5s} | "
            f"GREEN_COUNT={self.green_count} | "
            f"FLAG={self.green_flag}",
            end="",
            flush=True
        )


        # ====================================================
        # Visualization
        # ====================================================

        debug = frame.copy()


        # ROI 영역 표시
        cv2.rectangle(
            debug,
            (ROI_X_START, 0),
            (width - 1, height - 1),
            (255, 255, 255),
            2
        )


        # ----------------------------------------------------
        # State Color
        # ----------------------------------------------------

        if state == "RED":

            state_color = (
                0,
                0,
                255
            )

        elif state == "GREEN":

            state_color = (
                0,
                255,
                0
            )

        else:

            state_color = (
                255,
                255,
                255
            )


        # ----------------------------------------------------
        # State
        # ----------------------------------------------------

        cv2.putText(
            debug,
            f"STATE: {state}",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            state_color,
            2,
            cv2.LINE_AA
        )


        # ----------------------------------------------------
        # RED Pixel Count
        # ----------------------------------------------------

        cv2.putText(
            debug,
            f"RED: {red_pixels}",
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 255),
            1,
            cv2.LINE_AA
        )


        # ----------------------------------------------------
        # GREEN Pixel Count
        # ----------------------------------------------------

        cv2.putText(
            debug,
            f"GREEN: {green_pixels}",
            (10, 85),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
            cv2.LINE_AA
        )


        # ----------------------------------------------------
        # RED Seen
        # ----------------------------------------------------

        cv2.putText(
            debug,
            f"RED SEEN: {self.red_seen}",
            (10, 110),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
            cv2.LINE_AA
        )


        # ----------------------------------------------------
        # Green Count
        # ----------------------------------------------------

        cv2.putText(
            debug,
            (
                f"GREEN COUNT: "
                f"{self.green_count}/"
                f"{GREEN_CONFIRM_FRAMES}"
            ),
            (10, 135),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (255, 255, 255),
            1,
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

        print(
            "Stopped by Ctrl+C"
        )

    finally:

        node.destroy_node()

        rclpy.shutdown()

        cv2.destroyAllWindows()


if __name__ == "__main__":

    main()