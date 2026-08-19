"""Probe the complete mock pipeline and fail if any contract is not observed."""

import time

from amet_msgs.msg import PerceptionState
from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


class EndToEndProbe(Node):
    """Observe valid state and moving commands on both command boundaries."""

    def __init__(self) -> None:
        super().__init__("amet_e2e_probe")
        self.seen_state = False
        self.seen_plan = False
        self.seen_control = False
        self.seen_invalid_after_motion = False
        self.seen_plan_stop_after_motion = False
        self.seen_control_stop_after_motion = False
        self.create_subscription(
            PerceptionState,
            "/amet/perception/state",
            self._on_state,
            10,
        )
        self.create_subscription(
            Twist, "/amet/planning/cmd_vel", self._on_plan, 10
        )
        self.create_subscription(Twist, "/cmd_vel", self._on_control, 10)

    def _on_state(self, state: PerceptionState) -> None:
        self.seen_state = self.seen_state or state.valid
        if self.seen_control and not state.valid:
            self.seen_invalid_after_motion = True

    def _on_plan(self, command: Twist) -> None:
        self.seen_plan = self.seen_plan or command.linear.x > 0.0
        if self.seen_control and command.linear.x == 0.0:
            self.seen_plan_stop_after_motion = True

    def _on_control(self, command: Twist) -> None:
        if command.linear.x > 0.0:
            self.seen_control = True
        elif self.seen_control:
            self.seen_control_stop_after_motion = True

    @property
    def complete(self) -> bool:
        return all(
            (
                self.seen_state,
                self.seen_plan,
                self.seen_control,
                self.seen_invalid_after_motion,
                self.seen_plan_stop_after_motion,
                self.seen_control_stop_after_motion,
            )
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EndToEndProbe()
    deadline = time.monotonic() + 20.0
    try:
        while rclpy.ok() and time.monotonic() < deadline and not node.complete:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.complete:
            node.get_logger().error(
                "missing pipeline observations: "
                f"state={node.seen_state}, plan={node.seen_plan}, "
                f"control={node.seen_control}, "
                f"invalid_after_motion={node.seen_invalid_after_motion}, "
                f"plan_stop={node.seen_plan_stop_after_motion}, "
                f"control_stop={node.seen_control_stop_after_motion}"
            )
            raise SystemExit(1)
        node.get_logger().info("mock end-to-end pipeline passed")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
