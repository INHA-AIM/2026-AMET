"""Second traffic-light reading, publishing beside 원태's node rather than over it.

``opencv/traffic_light.py`` owns ``/traffic_light/green_flag``.  This node
publishes to ``/traffic_light/green_flag_roi`` by default so both can run at
once and be compared on the same drive without either one moving the car by
surprise.  Point ``green_flag_topic`` at the real topic only after the two have
been watched side by side and only with 원태's node stopped.

    # compare, nothing downstream changes
    ros2 launch amet_bringup traffic_light_roi.launch.py
    ros2 topic echo /traffic_light/green_flag_roi
    ros2 run rqt_image_view rqt_image_view /traffic_light/debug_roi/compressed

    # drive on this one instead (원태's node must not be running)
    ros2 launch amet_bringup traffic_light_roi.launch.py \
        green_flag_topic:=/traffic_light/green_flag

The detection itself is in ``traffic_light_roi.py`` with the measurements it
came from.  Everything here is latch and plumbing.
"""

from __future__ import annotations

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

from amet_perception import traffic_light_roi as tlr

CAMERA_TOPIC = "/camera/image_raw/compressed"

# 판제(amet_planning_control)의 구독이 TRANSIENT_LOCAL 이라 이 QoS 가 아니면
# DDS 가 "incompatible QoS" 로 조용히 버린다 — 이 노드가 GREEN 을 정확히
# 잡아도 판제는 영원히 못 받는다(2026-08-26 통합 테스트로 실측). green_flag_topic
# 을 /traffic_light/green_flag 로 돌려 쓸 때만 의미가 있지만, 비교용 기본
# 토픽에서도 같은 QoS 를 쓰는 게 나중에 그대로 바꿔 꽂을 때 안전하다.
GREEN_FLAG_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

#: Frames of green needed before the flag latches.  The colour, shape and ROI
#: gates together produced no false green on any of the twelve 2026-08-25 bags,
#: so 1 is defensible; 2 costs 67 ms and covers a single-frame glitch.  A red
#: start is a ten second penalty, so the default buys the insurance.
DEFAULT_CONFIRM_FRAMES = 2

#: Once latched the light is irrelevant, so the camera subscription is dropped
#: and the flag is simply republished for a while in case a listener came up
#: late.  Matches the shape of 원태's node so the two behave alike downstream.
FLAG_HOLD_SEC = 5.0
FLAG_PERIOD_SEC = 1.0 / 15.0


class TrafficLightRoiNode(Node):

    def __init__(self) -> None:
        super().__init__("traffic_light_roi")

        # 창은 이름으로 고른다.  기본 current 는 08-25 실측 램프 위치에 맞춘
        # 가장 좁은 창이고 오검이 제일 적다.  새 세팅에서 램프가 창을 벗어나
        # 인식이 안 되면 roi_preset:=wide 로 넓힌다 — 좌표를 외울 필요 없이.
        # roi 를 직접 주면 그쪽이 이긴다(창을 새로 재서 고정할 때).
        preset = str(self.declare_parameter("roi_preset", "current").value)
        if preset not in tlr.ROI_PRESETS:
            raise ValueError(
                f"roi_preset must be one of {sorted(tlr.ROI_PRESETS)}, got {preset}")
        # 기본값은 빈 리스트가 아니라 넓이 0 인 상자다. rclpy 는 빈 리스트를
        # BYTE_ARRAY 로 추론하고 나중에 정수 넷을 주면 거부한다 — 기본값에
        # 정수를 넣어야 INTEGER_ARRAY 로 잡힌다.
        roi = self.declare_parameter("roi", [0, 0, 0, 0]).value
        if any(int(value) for value in roi):
            if len(roi) != 4:
                raise ValueError(f"roi must be [x0, y0, x1, y1], got {roi}")
            self._roi = tuple(int(value) for value in roi)
            preset = "custom"
        else:
            self._roi = tlr.ROI_PRESETS[preset]
        self._roi_preset = preset

        # 초록 구간도 이름으로 고른다. 기본은 실측값이고, 원태가 손으로 딴
        # 값(wontae)이 옵션이다 — 둘 다 08-25 bag 에서 같은 시각에 latch 한다.
        hsv_preset = str(self.declare_parameter("hsv_preset", "measured").value)
        if hsv_preset not in tlr.GREEN_PRESETS:
            raise ValueError(
                f"hsv_preset must be one of {sorted(tlr.GREEN_PRESETS)}, got {hsv_preset}")
        self._green_ranges = tlr.GREEN_PRESETS[hsv_preset]
        self._hsv_preset = hsv_preset
        self._confirm_frames = int(
            self.declare_parameter("confirm_frames", DEFAULT_CONFIRM_FRAMES).value)
        self._publish_debug = bool(self.declare_parameter("publish_debug", True).value)
        flag_topic = str(
            self.declare_parameter("green_flag_topic", "/traffic_light/green_flag_roi").value)

        self._green_streak = 0
        self._latched = False
        self._hold_until = None
        self._hold_timer = None
        self._frames = 0
        self._first_green_stamp = None

        self._flag_pub = self.create_publisher(Bool, flag_topic, GREEN_FLAG_QOS)
        self._debug_pub = (
            self.create_publisher(CompressedImage, "/traffic_light/debug_roi/compressed", 1)
            if self._publish_debug else None)
        self._camera_sub = self.create_subscription(
            CompressedImage, CAMERA_TOPIC, self._on_frame, qos_profile_sensor_data)

        self.get_logger().info(
            f"roi={self._roi} ({self._roi_preset}) hsv={self._hsv_preset} "
            f"confirm_frames={self._confirm_frames} -> {flag_topic}"
            + ("" if flag_topic == "/traffic_light/green_flag"
               else "  (comparison topic; not the one the planner reads)"))

    # -- camera ---------------------------------------------------------------

    def _on_frame(self, message: CompressedImage) -> None:
        frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn("camera frame did not decode", throttle_duration_sec=5.0)
            return
        self._frames += 1
        lamp = tlr.detect(frame, self._roi, self._green_ranges)

        if lamp is not None and lamp.colour == "green":
            if self._green_streak == 0:
                self._first_green_stamp = self.get_clock().now()
            self._green_streak += 1
        else:
            self._green_streak = 0
            self._first_green_stamp = None

        # 트랙에서 직접 불을 비춰 보며 확인할 때 스크롤 없이 한 줄로 계속 보이게
        # 한다 — roi가 안 맞으면 lamp가 계속 none으로 찍혀서 바로 알 수 있다.
        lamp_text = (
            f"{lamp.colour} area={lamp.area} cx={lamp.cx} cy={lamp.cy}"
            if lamp is not None else "none"
        )
        print(
            f"\rroi={self._roi} f{self._frames} lamp={lamp_text} "
            f"streak={self._green_streak}/{self._confirm_frames} "
            f"latched={self._latched}",
            end="", flush=True,
        )

        if not self._latched and self._green_streak >= self._confirm_frames:
            print()
            self._latch()
        elif not self._latched:
            flag = Bool()
            flag.data = False
            self._flag_pub.publish(flag)

        if self._debug_pub is not None:
            state = "GO" if self._latched else f"wait {self._green_streak}/{self._confirm_frames}"
            self._publish_debug_image(
                tlr.annotate(frame, lamp, self._roi, f"f{self._frames} {state}"))

    def _publish_debug_image(self, image: np.ndarray) -> None:
        ok, buffer = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return
        message = CompressedImage()
        message.header.stamp = self.get_clock().now().to_msg()
        message.format = "jpeg"
        message.data = buffer.tobytes()
        self._debug_pub.publish(message)

    # -- latch ----------------------------------------------------------------

    def _latch(self) -> None:
        """Green confirmed: stop looking, hold the flag true, then shut down."""

        self._latched = True
        delay_ms = None
        if self._first_green_stamp is not None:
            delay_ms = (self.get_clock().now() - self._first_green_stamp).nanoseconds / 1e6
        self.get_logger().info(
            f"GREEN latched at frame {self._frames}"
            + (f" ({delay_ms:.0f} ms after the first green frame)" if delay_ms else ""))

        self._publish_true()
        # Dropping the subscription is what stops the decode, HSV and blob work;
        # after this the node costs one small publish per tick.
        if self._camera_sub is not None:
            self.destroy_subscription(self._camera_sub)
            self._camera_sub = None
        self._hold_until = self.get_clock().now().nanoseconds / 1e9 + FLAG_HOLD_SEC
        self._hold_timer = self.create_timer(FLAG_PERIOD_SEC, self._on_hold_tick)

    def _publish_true(self) -> None:
        flag = Bool()
        flag.data = True
        self._flag_pub.publish(flag)

    def _on_hold_tick(self) -> None:
        self._publish_true()
        if self.get_clock().now().nanoseconds / 1e9 >= self._hold_until:
            self.get_logger().info("flag held; shutting down")
            self._hold_timer.cancel()
            rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TrafficLightRoiNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
