"""Deterministic synthetic sensor publishers for integration testing."""

import math

from amet_msgs.msg import LanePoint, PlanningLaneResult
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan


class MockSensors(Node):
    """Publish minimum valid messages on the configured competition inputs."""

    def __init__(self) -> None:
        super().__init__("amet_mock_sensors")
        camera_topic = self.declare_parameter(
            "camera_topic", "/camera/image_raw/compressed"
        ).value
        scan_topic = self.declare_parameter("scan_topic", "/scan_filtered").value
        odom_topic = self.declare_parameter("odom_topic", "/odom").value
        planning_lane_topic = self.declare_parameter(
            "planning_lane_topic", "/amet/perception/planning_lane"
        ).value
        rate = float(self.declare_parameter("publish_rate_hz", 10.0).value)
        self._stop_after = float(
            self.declare_parameter("stop_after_sec", 0.0).value
        )
        self._started_ns = self.get_clock().now().nanoseconds

        self._camera = self.create_publisher(
            CompressedImage, camera_topic, qos_profile_sensor_data
        )
        self._scan = self.create_publisher(
            LaserScan, scan_topic, qos_profile_sensor_data
        )
        self._odom = self.create_publisher(Odometry, odom_topic, 10)
        self._planning_lane = self.create_publisher(
            PlanningLaneResult, planning_lane_topic, 10
        )
        self._frame_sequence = 0
        self.create_timer(1.0 / rate, self._publish)

    def _publish(self) -> None:
        elapsed = (self.get_clock().now().nanoseconds - self._started_ns) / 1e9
        if self._stop_after > 0.0 and elapsed >= self._stop_after:
            return

        stamp = self.get_clock().now().to_msg()

        image = CompressedImage()
        image.header.stamp = stamp
        image.header.frame_id = "camera_link"
        image.format = "jpeg"
        image.data = [0xFF, 0xD8, 0xFF, 0xD9]
        self._camera.publish(image)

        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = "laser"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180.0
        scan.range_min = 0.05
        scan.range_max = 12.0
        scan.ranges = [5.0] * 361
        self._scan.publish(scan)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.orientation.w = 1.0
        self._odom.publish(odom)

        self._frame_sequence += 1
        lane = PlanningLaneResult()
        lane.valid = True
        lane.frame_sequence = self._frame_sequence
        lane.confidence = 0.99
        lane.heading_rad = 0.0
        lane.has_corner = False
        lane.distance_to_corner_m = 0.0
        # Straight corridor with the same five paths used in test_lane_pick.cpp.
        def straight(offset):
            return [LanePoint(x=0.20 + 0.10 * i, y=offset) for i in range(11)]

        lane.path = straight(0.0)
        lane.white_left_valid = lane.white_right_valid = True
        lane.white_line1_valid = lane.white_line2_valid = True
        lane.white_left_path = straight(0.36)
        lane.white_right_path = straight(-0.36)
        lane.white_line1_path = straight(0.18)
        lane.white_line2_path = straight(-0.18)
        self._planning_lane.publish(lane)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockSensors()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
