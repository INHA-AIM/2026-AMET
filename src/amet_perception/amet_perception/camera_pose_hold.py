"""카메라 pan/tilt 서보를 목표 각도로 고정하고 실제 각도를 검증한다.

왜 필요한가
-----------
카메라는 pan-tilt 서보 위에 있어 **외참이 고정이 아니다**. 지면 투영, BEV, 콘 bearing 이
전부 이 각도에 걸리므로 각도가 틀어지면 라벨과 추론이 통째로 어긋난다.

문제는 두 가지다.

1. ``/camera/tilt`` 는 **명령 전용** 토픽이다. 시뮬의 ``ros_gz_bridge`` 가
   ``std_msgs/Float64]gz.msgs.Double`` 로 ROS→gz 단방향만 연결하므로 토픽을 echo 해도
   현재 각도를 알 수 없다. 실제 각도는 ``/joint_states`` 로만 읽힌다
   (시뮬 ``JointStatePublisher`` 가 ``camera_pan_joint``/``camera_tilt_joint`` 를 발행하고,
   ``/joint_states`` 는 실차·시뮬 공통 토픽이다).
2. 월드 리셋이나 차량 재배치 후 서보가 0으로 돌아갈 수 있는데, 명령이 fire-and-forget 이라
   아무도 다시 지령하지 않으면 0으로 남는다. 규정의 stateless 요건과 정면으로 충돌한다.

그래서 이 노드는 주기적으로 재지령하고 ``/joint_states`` 로 검증한다. 정합 여부는
``~/locked`` (``std_msgs/Bool``) 로 발행해 수집·추론이 gate 로 쓸 수 있다.

부호 판별은 :mod:`amet_perception.camera_geometry` 참고.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64

from amet_perception.camera_geometry import Axis, command_for_down_deg

TILT_JOINT = "camera_tilt_joint"
PAN_JOINT = "camera_pan_joint"


class CameraPoseHold(Node):
    def __init__(self):
        super().__init__("camera_pose_hold")

        self.declare_parameter("tilt_down_deg", 15.0)
        self.declare_parameter("pan_right_deg", 0.0)
        self.declare_parameter("command_rate_hz", 2.0)
        self.declare_parameter("tolerance_deg", 1.0)
        # 0.0 이면 실측으로 판별한다. 확정되면 +1.0 또는 -1.0 으로 고정할 수 있다.
        self.declare_parameter("tilt_joint_sign", 0.0)
        self.declare_parameter("pan_joint_sign", 0.0)
        self.declare_parameter("joint_states_topic", "/joint_states")
        self.declare_parameter("tilt_topic", "/camera/tilt")
        self.declare_parameter("pan_topic", "/camera/pan")
        self.declare_parameter("joint_timeout_sec", 3.0)

        tilt_down = float(self.get_parameter("tilt_down_deg").value)
        pan_right = float(self.get_parameter("pan_right_deg").value)

        self.tolerance_rad = math.radians(float(self.get_parameter("tolerance_deg").value))
        self.joint_timeout = float(self.get_parameter("joint_timeout_sec").value)

        self.axes = {
            TILT_JOINT: Axis(
                "tilt", TILT_JOINT, command_for_down_deg(tilt_down),
                float(self.get_parameter("tilt_joint_sign").value),
            ),
            PAN_JOINT: Axis(
                "pan", PAN_JOINT, command_for_down_deg(pan_right),
                float(self.get_parameter("pan_joint_sign").value),
            ),
        }
        self.tilt = self.axes[TILT_JOINT]
        self.pan = self.axes[PAN_JOINT]

        self.pub_tilt = self.create_publisher(Float64, self.get_parameter("tilt_topic").value, 1)
        self.pub_pan = self.create_publisher(Float64, self.get_parameter("pan_topic").value, 1)
        self.pub_locked = self.create_publisher(Bool, "~/locked", 1)

        self.create_subscription(
            JointState,
            self.get_parameter("joint_states_topic").value,
            self._on_joint_states,
            qos_profile_sensor_data,
        )

        self.last_joint_stamp = None
        self.was_locked = None
        self.correction_count = 0

        period = 1.0 / max(float(self.get_parameter("command_rate_hz").value), 0.1)
        self.create_timer(period, self._tick)

        self.get_logger().info(
            f"카메라 자세 고정 시작: tilt {tilt_down:+.1f}deg 아래, pan {pan_right:+.1f}deg 오른쪽 "
            f"(명령 tilt={self.tilt.command:+.4f} pan={self.pan.command:+.4f} rad, "
            f"허용오차 {math.degrees(self.tolerance_rad):.1f}deg)"
        )

    def _on_joint_states(self, msg):
        self.last_joint_stamp = self.get_clock().now()
        for joint_name, axis in self.axes.items():
            if joint_name not in msg.name:
                continue
            index = msg.name.index(joint_name)
            if index >= len(msg.position):
                continue
            resolved = axis.update(msg.position[index], self.tolerance_rad)
            if resolved is not None:
                self.get_logger().warning(
                    f"[{axis.name}] 부호 실측 확정: joint = {resolved:+.0f} x command "
                    f"(명령 {math.degrees(axis.command):+.1f}deg -> joint "
                    f"{math.degrees(axis.observed):+.1f}deg). "
                    f"config 의 {axis.name}_joint_sign 을 {resolved:+.0f} 로 고정하면 "
                    "다음 실행에서 판별 단계를 건너뛴다."
                )

    def _joint_states_fresh(self):
        if self.last_joint_stamp is None:
            return False
        age = (self.get_clock().now() - self.last_joint_stamp).nanoseconds * 1e-9
        return age <= self.joint_timeout

    def _tick(self):
        # 목표를 계속 재지령한다. 월드 리셋으로 서보가 0으로 돌아가도 다음 tick 에 복구된다.
        self.pub_tilt.publish(Float64(data=self.tilt.command))
        self.pub_pan.publish(Float64(data=self.pan.command))

        fresh = self._joint_states_fresh()
        locked = (
            fresh
            and self.tilt.aligned(self.tolerance_rad)
            and self.pan.aligned(self.tolerance_rad)
        )
        self.pub_locked.publish(Bool(data=locked))

        if locked == self.was_locked:
            return
        if locked:
            self.get_logger().info(
                f"카메라 자세 정합 — {self.tilt.describe()}, {self.pan.describe()}. 수집·추론 가능."
            )
        elif not fresh:
            self.get_logger().warning(
                f"{self.get_parameter('joint_states_topic').value} 수신 없음 "
                f"({self.joint_timeout:.1f}s). 실제 각도를 검증할 수 없다."
            )
        else:
            self.correction_count += 1
            self.get_logger().warning(
                f"카메라 자세 이탈 #{self.correction_count} — 재지령 중. "
                f"{self.tilt.describe()}, {self.pan.describe()}"
            )
        self.was_locked = locked


def main(args=None):
    rclpy.init(args=args)
    node = CameraPoseHold()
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
