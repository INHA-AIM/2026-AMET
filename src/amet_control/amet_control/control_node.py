"""Safe gateway from the planner command to the official command topic."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from amet_control.limits import clamp_value


def clamp_command(command: Twist, max_speed: float, max_steering: float) -> Twist:
    """Clamp the command to configured symmetric limits."""
    result = Twist()
    result.linear.x = clamp_value(command.linear.x, max_speed)
    result.angular.z = clamp_value(command.angular.z, max_steering)
    return result


class ControlNode(Node):
    """Publish clamped commands and a stop command on stale input."""

    def __init__(self) -> None:
        super().__init__("amet_control")
        input_topic = self.declare_parameter(
            "input_topic", "/amet/planning/cmd_vel"
        ).value
        output_topic = self.declare_parameter("output_topic", "/cmd_vel").value
        rate = float(self.declare_parameter("publish_rate_hz", 20.0).value)
        self._timeout = float(
            self.declare_parameter("input_timeout_sec", 0.5).value
        )
        self._max_speed = float(
            self.declare_parameter("max_speed_mps", 0.5).value
        )
        self._max_steering = float(
            self.declare_parameter("max_steering_rate_rps", 1.0).value
        )
        self._enable_motion = bool(
            self.declare_parameter("enable_motion", False).value
        )
        self._last_command = Twist()
        self._last_command_ns = 0

        self.create_subscription(Twist, input_topic, self._on_command, 10)
        self._publisher = self.create_publisher(Twist, output_topic, 10)
        self.create_timer(1.0 / rate, self._publish)

    def _on_command(self, command: Twist) -> None:
        self._last_command = command
        self._last_command_ns = self.get_clock().now().nanoseconds

    def _publish(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        fresh = (
            self._last_command_ns > 0
            and (now_ns - self._last_command_ns) / 1e9 <= self._timeout
        )
        if not self._enable_motion or not fresh:
            self._publisher.publish(Twist())
            return
        self._publisher.publish(
            clamp_command(
                self._last_command, self._max_speed, self._max_steering
            )
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
