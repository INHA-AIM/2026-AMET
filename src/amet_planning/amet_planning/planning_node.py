"""Minimal planner that converts the public perception contract to Twist."""

from amet_msgs.msg import PerceptionState
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from amet_planning.logic import calculate_motion


def calculate_command(
    state: PerceptionState,
    enabled: bool,
    target_speed: float,
    lateral_gain: float,
    heading_gain: float,
) -> Twist:
    """Return a safe command for a fresh state; callers handle freshness."""
    speed, steering = calculate_motion(
        valid=state.valid,
        enabled=enabled,
        lateral_error=state.road_lateral_error_m,
        heading_error=state.road_heading_error_rad,
        target_speed=target_speed,
        lateral_gain=lateral_gain,
        heading_gain=heading_gain,
    )
    command = Twist()
    command.linear.x = speed
    command.angular.z = steering
    return command


class PlanningNode(Node):
    """Publish commands at a fixed rate and stop on invalid or stale input."""

    def __init__(self) -> None:
        super().__init__("amet_planning")
        input_topic = self.declare_parameter(
            "input_topic", "/amet/perception/state"
        ).value
        output_topic = self.declare_parameter(
            "output_topic", "/amet/planning/cmd_vel"
        ).value
        rate = float(self.declare_parameter("publish_rate_hz", 10.0).value)
        self._timeout = float(
            self.declare_parameter("input_timeout_sec", 0.5).value
        )
        self._target_speed = float(
            self.declare_parameter("target_speed_mps", 0.2).value
        )
        self._lateral_gain = float(
            self.declare_parameter("lateral_gain", 0.8).value
        )
        self._heading_gain = float(
            self.declare_parameter("heading_gain", 1.0).value
        )
        self._enable_motion = bool(
            self.declare_parameter("enable_motion", False).value
        )
        self._last_state = None
        self._last_state_ns = 0

        self.create_subscription(
            PerceptionState, input_topic, self._on_state, 10
        )
        self._publisher = self.create_publisher(Twist, output_topic, 10)
        self.create_timer(1.0 / rate, self._publish)

    def _on_state(self, state: PerceptionState) -> None:
        self._last_state = state
        self._last_state_ns = self.get_clock().now().nanoseconds

    def _publish(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        fresh = (
            self._last_state is not None
            and (now_ns - self._last_state_ns) / 1e9 <= self._timeout
        )
        if not fresh:
            self._publisher.publish(Twist())
            return

        command = calculate_command(
            self._last_state,
            self._enable_motion,
            self._target_speed,
            self._lateral_gain,
            self._heading_gain,
        )
        self._publisher.publish(command)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
