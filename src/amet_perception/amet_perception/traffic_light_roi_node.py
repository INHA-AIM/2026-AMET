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
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Bool

from amet_perception import traffic_light_roi as tlr

CAMERA_TOPIC = "/camera/image_raw/compressed"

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

#: 판단·제어(``amet_planning_control``)는 출발 신호를
#: ``rclcpp::QoS(1).reliable().transient_local()`` 로 구독한다. 여기서 기본
#: QoS(volatile)로 발행하면 DURABILITY 불일치로 초록 신호가 한 건도 전달되지
#: 않아 차가 영원히 출발하지 않는다. ``opencv/traffic_light.py`` 와 같은
#: 표준을 쓴다.
FLAG_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class TrafficLightRoiNode(Node):

    def __init__(self) -> None:
        super().__init__("traffic_light_roi")

        roi = self.declare_parameter("roi", list(tlr.DEFAULT_ROI)).value
        if len(roi) != 4:
            raise ValueError(f"roi must be [x0, y0, x1, y1], got {roi}")
        self._roi = tuple(int(value) for value in roi)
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

        self._flag_pub = self.create_publisher(Bool, flag_topic, FLAG_QOS)
        self._debug_pub = (
            self.create_publisher(CompressedImage, "/traffic_light/debug_roi/compressed", 1)
            if self._publish_debug else None)
        self._camera_sub = self.create_subscription(
            CompressedImage, CAMERA_TOPIC, self._on_frame, qos_profile_sensor_data)

        self.get_logger().info(
            f"roi={self._roi} confirm_frames={self._confirm_frames} -> {flag_topic}"
            + ("" if flag_topic == "/traffic_light/green_flag"
               else "  (comparison topic; not the one the planner reads)"))

    # -- camera ---------------------------------------------------------------

    def _on_frame(self, message: CompressedImage) -> None:
        frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warn("camera frame did not decode", throttle_duration_sec=5.0)
            return
        self._frames += 1
        lamp = tlr.detect(frame, self._roi)

        if lamp is not None and lamp.colour == "green":
            if self._green_streak == 0:
                self._first_green_stamp = self.get_clock().now()
            self._green_streak += 1
        else:
            self._green_streak = 0
            self._first_green_stamp = None

        if not self._latched and self._green_streak >= self._confirm_frames:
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
