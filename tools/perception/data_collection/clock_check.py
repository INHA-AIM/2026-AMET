"""카메라와 정답 pose 가 **같은 시계**로 stamp 되는지 녹화 전에 본다.

    python3 tools/perception/data_collection/clock_check.py
    -> "ok ..." / "skip ..." / "fail ..." 한 줄 (종료코드 0/0/1)

왜 필요한가
-----------
`check_bag.py` 가 같은 것을 보지만 **녹화가 끝난 뒤**다. 2026-08-24 에 정답 재발행 노드를
`--params-file config/sim/system.yaml` 없이 띄워 `use_sim_time` 이 기본값 false 로 돌았고,
카메라는 시뮬 시계(3119 s)·정답 pose 는 시스템 시계(1787560227 s)로 찍혔다. 주행 130 초를
녹화한 뒤에야 알았다 — 라벨 생성도 `validate_sim.py` 의 pose 매칭(60 ms 허용)도 전부
실패하는 bag 이다.

두 stamp 의 차이가 초 단위로 벌어지면 서로 다른 시계다. 정상이면 발행 주기 수준(수십 ms)
안에 들어온다.
"""

import sys

# 이보다 벌어지면 같은 시계로 볼 수 없다. 정상은 수십 ms 이고, 시계가 다르면 epoch(1.7e9 s)
# 만큼 벌어진다 — 사이에 애매한 구간이 없어서 임계값이 예민하지 않다.
MAX_SKEW_S = 5.0
SAMPLE_SEC = 8.0

CAMERA_TOPIC = "/camera/image_raw/compressed"
POSE_TOPIC = "/sim_truth_publisher/vehicle_pose"


def verdict(camera_stamp, pose_stamp, max_skew_s=MAX_SKEW_S):
    """두 header stamp(초) -> 'ok|skip|fail <설명>'. 순수 함수."""
    if camera_stamp is None or pose_stamp is None:
        missing = [n for n, v in ((CAMERA_TOPIC, camera_stamp), (POSE_TOPIC, pose_stamp))
                   if v is None]
        return f"skip stamp 를 받지 못했다: {', '.join(missing)}"
    skew = camera_stamp - pose_stamp
    if abs(skew) <= max_skew_s:
        return f"ok 같은 시계 (차이 {skew * 1000:.0f} ms)"
    kind = ("정답이 시스템 시계" if pose_stamp > 1e9 > camera_stamp
            else "카메라가 시스템 시계" if camera_stamp > 1e9 > pose_stamp
            else "두 시계가 어긋남")
    return (f"fail {kind} — 카메라 {camera_stamp:.3f} s / 정답 {pose_stamp:.3f} s "
            f"(차이 {skew:.0f} s)")


def sample():
    """두 토픽의 header stamp 를 한 번씩 받는다. ROS 의존은 여기뿐이다."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CompressedImage
    import time

    def secs(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    class Probe(Node):
        def __init__(self):
            super().__init__("clock_check")
            self.camera = None
            self.pose = None
            self.create_subscription(CompressedImage, CAMERA_TOPIC,
                                     lambda m: setattr(self, "camera", secs(m.header)),
                                     qos_profile_sensor_data)
            self.create_subscription(PoseStamped, POSE_TOPIC,
                                     lambda m: setattr(self, "pose", secs(m.header)), 10)

    rclpy.init()
    node = Probe()
    start = time.time()
    while time.time() - start < SAMPLE_SEC and (node.camera is None or node.pose is None):
        rclpy.spin_once(node, timeout_sec=0.2)
    got = (node.camera, node.pose)
    node.destroy_node()
    rclpy.shutdown()
    return got


def main():
    try:
        camera, pose = sample()
    except Exception as exc:                                  # noqa: BLE001
        print(f"skip 시계 확인을 실행하지 못했다: {exc}")
        return 0
    line = verdict(camera, pose)
    print(line)
    return 1 if line.startswith("fail") else 0


if __name__ == "__main__":
    sys.exit(main())
