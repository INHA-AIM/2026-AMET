"""Low-speed simulator controller for validating the planning-lane ROS topic.

This module never publishes the official ``/cmd_vel`` topic.  It publishes the
internal planning command so that ``amet_control`` remains the only safety
gateway to the simulator/vehicle command topic.
"""

import math
import time
from dataclasses import dataclass
from typing import Optional

from amet_msgs.msg import LanePoint, PlanningLaneResult
from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


DEFAULT_OUTPUT_TOPIC = "/amet/planning/cmd_vel"
DEFAULT_INPUT_TOPIC = "/amet/perception/planning_lane"
RESULT_WAIT_TIMEOUT_SEC = 15.0


@dataclass(frozen=True)
class ControlDecision:
    speed_mps: float
    yaw_rate_rps: float
    target: Optional[LanePoint]
    reason: str


def clamp(value, minimum, maximum):
    return max(
        minimum,
        min(maximum, value)
    )


def select_lookahead_point(path, lookahead_m):
    """Return the first forward path point outside the look-ahead radius."""

    if not path:
        return None

    for point in path:
        distance = math.hypot(
            point.x,
            point.y
        )

        if (
            point.x > 0.0
            and distance >= lookahead_m
        ):
            return point

    if path[-1].x > 0.0:
        return path[-1]

    return None


def calculate_control(
    result: PlanningLaneResult,
    enabled,
    cruise_speed_mps,
    corner_speed_mps,
    lookahead_m,
    corner_slow_distance_m,
    minimum_confidence,
    maximum_yaw_rate_rps
):
    """Calculate a bounded Pure Pursuit command from one ROS lane result."""

    if not enabled:
        return ControlDecision(
            0.0,
            0.0,
            None,
            "motion disabled"
        )

    if not result.valid:
        return ControlDecision(
            0.0,
            0.0,
            None,
            "invalid lane result"
        )

    if result.confidence < minimum_confidence:
        return ControlDecision(
            0.0,
            0.0,
            None,
            "low confidence"
        )

    target = select_lookahead_point(
        result.path,
        lookahead_m
    )

    if target is None:
        return ControlDecision(
            0.0,
            0.0,
            None,
            "no forward look-ahead point"
        )

    squared_distance = (
        target.x * target.x
        + target.y * target.y
    )

    if squared_distance < 1e-6:
        return ControlDecision(
            0.0,
            0.0,
            None,
            "look-ahead point too close"
        )

    speed = cruise_speed_mps

    if (
        result.has_corner
        and result.distance_to_corner_m is not None
        and result.distance_to_corner_m
        <= corner_slow_distance_m
    ):
        speed = min(
            speed,
            corner_speed_mps
        )

    # Vehicle-frame Pure Pursuit curvature. +Y is left, so +yaw is left.
    curvature = (
        2.0 * target.y
        / squared_distance
    )
    yaw_rate = clamp(
        speed * curvature,
        -maximum_yaw_rate_rps,
        maximum_yaw_rate_rps
    )

    return ControlDecision(
        speed,
        yaw_rate,
        target,
        "tracking"
    )


def to_twist(decision):
    command = Twist()
    command.linear.x = decision.speed_mps
    command.angular.z = decision.yaw_rate_rps
    return command


def main(args=None):
    rclpy.init(args=args)
    node = Node("amet_lane_validation_controller")

    input_topic = node.declare_parameter(
        "input_topic",
        DEFAULT_INPUT_TOPIC
    ).value
    output_topic = node.declare_parameter(
        "output_topic",
        DEFAULT_OUTPUT_TOPIC
    ).value
    enabled = bool(
        node.declare_parameter(
            "enable_motion",
            False
        ).value
    )
    cruise_speed = float(
        node.declare_parameter(
            "cruise_speed_mps",
            0.10
        ).value
    )
    corner_speed = float(
        node.declare_parameter(
            "corner_speed_mps",
            0.06
        ).value
    )
    lookahead = float(
        node.declare_parameter(
            "lookahead_m",
            0.35
        ).value
    )
    corner_slow_distance = float(
        node.declare_parameter(
            "corner_slow_distance_m",
            0.65
        ).value
    )
    minimum_confidence = float(
        node.declare_parameter(
            "minimum_confidence",
            0.50
        ).value
    )
    maximum_yaw_rate = float(
        node.declare_parameter(
            "maximum_yaw_rate_rps",
            0.60
        ).value
    )
    result_timeout = float(
        node.declare_parameter(
            "result_timeout_sec",
            0.75
        ).value
    )

    latest_result = None
    last_result_at = 0.0

    def on_result(message):
        nonlocal latest_result, last_result_at
        latest_result = message
        last_result_at = time.monotonic()

    subscription = node.create_subscription(
        PlanningLaneResult,
        input_topic,
        on_result,
        10
    )
    publisher = node.create_publisher(
        Twist,
        output_topic,
        10
    )
    stop_command = Twist()
    deadline = (
        time.monotonic()
        + RESULT_WAIT_TIMEOUT_SEC
    )
    last_sequence = 0
    last_report_at = 0.0
    last_no_subscriber_warning_at = 0.0
    last_no_input_warning_at = 0.0
    stopped_for_stale_result = False

    node.get_logger().warning(
        "Validation controller is "
        + ("ENABLED" if enabled else "DISABLED")
        + f"; input={input_topic}, output={output_topic}, "
        + f"cruise={cruise_speed:.2f}m/s"
    )

    if not enabled:
        node.get_logger().warning(
            "Zero commands only. Pass --ros-args "
            "-p enable_motion:=true to move."
        )

    try:
        while rclpy.ok():
            rclpy.spin_once(
                node,
                timeout_sec=0.01
            )
            now = time.monotonic()

            if (
                subscription.get_publisher_count() == 0
                and now - last_no_input_warning_at >= 2.0
            ):
                node.get_logger().error(
                    f"No publisher on {input_topic}. Start bev.py first."
                )
                last_no_input_warning_at = now

            if (
                enabled
                and publisher.get_subscription_count() == 0
                and now - last_no_subscriber_warning_at >= 2.0
            ):
                node.get_logger().error(
                    f"No subscriber on {output_topic}. Start amet_control "
                    "in a separate terminal; nonzero commands cannot reach "
                    "/cmd_vel."
                )
                last_no_subscriber_warning_at = now

            if latest_result is None:
                if now >= deadline:
                    raise RuntimeError(
                        "No planning-lane result received from "
                        f"{input_topic}"
                    )
                continue

            if latest_result.frame_sequence == last_sequence:
                if (
                    now - last_result_at > result_timeout
                    and not stopped_for_stale_result
                ):
                    publisher.publish(stop_command)
                    stopped_for_stale_result = True
                    node.get_logger().warning(
                        "Planning lane stale: published stop command"
                    )

                continue

            result = latest_result
            last_sequence = result.frame_sequence
            stopped_for_stale_result = False
            decision = calculate_control(
                result,
                enabled,
                cruise_speed,
                corner_speed,
                lookahead,
                corner_slow_distance,
                minimum_confidence,
                maximum_yaw_rate
            )
            publisher.publish(
                to_twist(decision)
            )

            if now - last_report_at >= 1.0:
                target_text = "none"

                if decision.target is not None:
                    target_text = (
                        f"({decision.target.x:.2f},"
                        f"{decision.target.y:.2f})"
                    )

                node.get_logger().info(
                    f"seq={result.frame_sequence}, "
                    f"valid={result.valid}, "
                    f"confidence={result.confidence:.2f}, "
                    f"corner={result.has_corner}, "
                    f"target={target_text}, "
                    f"v={decision.speed_mps:.2f}, "
                    f"w={decision.yaw_rate_rps:.2f}, "
                    f"reason={decision.reason}"
                )
                last_report_at = now

    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ROS 2 Jazzy may invalidate the context before raising KeyboardInterrupt.
        # Publish explicitly only while the context is still usable; amet_control
        # independently stops on stale input when the context is already closed.
        if rclpy.ok():
            publisher.publish(stop_command)
            rclpy.spin_once(
                node,
                timeout_sec=0.05
            )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
