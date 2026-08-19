"""Safe placeholder for the replaceable perception implementation."""

from amet_msgs.msg import PerceptionState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan


class PerceptionNode(Node):
    """Publish the stable perception contract without choosing an algorithm."""

    def __init__(self) -> None:
        super().__init__("amet_perception")
        camera_topic = self.declare_parameter(
            "camera_topic", "/camera/image_raw/compressed"
        ).value
        scan_topic = self.declare_parameter("scan_topic", "/scan_filtered").value
        odom_topic = self.declare_parameter("odom_topic", "/odom").value
        output_topic = self.declare_parameter(
            "output_topic", "/amet/perception/state"
        ).value
        rate = float(self.declare_parameter("publish_rate_hz", 10.0).value)
        self._timeout = float(
            self.declare_parameter("sensor_timeout_sec", 0.5).value
        )
        self._placeholder_valid = bool(
            self.declare_parameter("placeholder_valid", False).value
        )
        self._last_camera_ns = 0

        self.create_subscription(
            CompressedImage, camera_topic, self._on_camera, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, odom_topic, self._on_odom, 10)
        self._publisher = self.create_publisher(PerceptionState, output_topic, 10)
        self.create_timer(1.0 / rate, self._publish)

    def _on_camera(self, _message: CompressedImage) -> None:
        self._last_camera_ns = self.get_clock().now().nanoseconds

    def _on_scan(self, _message: LaserScan) -> None:
        pass

    def _on_odom(self, _message: Odometry) -> None:
        pass

    def _publish(self) -> None:
        now = self.get_clock().now()
        camera_age = (now.nanoseconds - self._last_camera_ns) / 1e9
        camera_fresh = self._last_camera_ns > 0 and camera_age <= self._timeout

        state = PerceptionState()
        state.stamp = now.to_msg()
        state.valid = self._placeholder_valid and camera_fresh
        state.traffic_state = PerceptionState.TRAFFIC_UNKNOWN
        self._publisher.publish(state)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
