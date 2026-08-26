"""초록불 출발 신호와 직진 명령 전달을 검증하는 저속 테스트 노드."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from std_msgs.msg import Bool


class TrafficLightStartTest(Node):
    """초록불 전에는 정지하고, 확정 후 일정 시간 저속 직진한다."""

    def __init__(self):
        super().__init__("traffic_light_start_test")

        self.enable_motion = bool(self.declare_parameter("enable_motion", False).value)
        self.speed_mps = float(self.declare_parameter("straight_speed_mps", 0.10).value)
        self.drive_duration_sec = float(
            self.declare_parameter("drive_duration_sec", 3.0).value
        )
        publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 20.0).value)
        flag_topic = str(
            self.declare_parameter(
                "green_flag_topic", "/traffic_light/green_flag"
            ).value
        )
        output_topic = str(
            self.declare_parameter("output_topic", "/cmd_vel").value
        )

        if self.speed_mps <= 0.0:
            raise ValueError("straight_speed_mps must be positive")
        if self.drive_duration_sec <= 0.0:
            raise ValueError("drive_duration_sec must be positive")
        if publish_rate_hz <= 0.0:
            raise ValueError("publish_rate_hz must be positive")

        flag_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.command_publisher = self.create_publisher(
            Twist, output_topic, command_qos
        )
        self.flag_subscription = self.create_subscription(
            Bool, flag_topic, self._on_green_flag, flag_qos
        )

        self.green_received = False
        self.green_time = None
        self.finished = False
        self.timer = self.create_timer(1.0 / publish_rate_hz, self._on_timer)

        mode = "ENABLED" if self.enable_motion else "DISABLED"
        self.get_logger().warning(
            f"start test {mode}: flag={flag_topic}, output={output_topic}, "
            f"speed={self.speed_mps:.2f}m/s, duration={self.drive_duration_sec:.1f}s"
        )

    def _on_green_flag(self, message):
        if message.data and not self.green_received:
            self.green_received = True
            self.green_time = time.monotonic()
            self.get_logger().info("GREEN received: straight-drive test started")

    def _on_timer(self):
        command = Twist()
        elapsed = None
        if (
            self.enable_motion
            and self.green_received
            and not self.finished
            and self.green_time is not None
        ):
            elapsed = time.monotonic() - self.green_time
            if elapsed < self.drive_duration_sec:
                command.linear.x = self.speed_mps
            else:
                self.finished = True
                self.get_logger().info("drive duration completed: stop command active")

        self.command_publisher.publish(command)

        # 트랙에서 실제로 움직이는지 스크롤 없이 한 줄로 계속 보이게 한다 —
        # enable_motion이 false로 떠 있거나 green_flag를 못 받는 경우를
        # linear.x 값만 보고 바로 구분할 수 있다.
        print(
            f"\renable_motion={self.enable_motion} green={self.green_received} "
            f"finished={self.finished} "
            f"elapsed={f'{elapsed:.1f}s' if elapsed is not None else '-'} "
            f"cmd_vel.linear.x={command.linear.x:.3f}",
            end="", flush=True,
        )

    def publish_stop(self):
        self.command_publisher.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightStartTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
