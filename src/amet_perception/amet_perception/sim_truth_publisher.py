"""시뮬레이터 정답을 ROS 토픽으로 재발행한다. **시뮬 전용 — 실차에서는 띄우지 않는다.**

왜 필요한가
-----------
자동 라벨 생성은 사진 한 장마다 "그때 차가 어디 있었고, 콘이 어디 있었나" 를 알아야 한다.
그런데 그 정보는 ``/sim/api/*`` HTTP 로만 나와서 **bag 에 들어가지 않는다.**

이 노드가 폴링해서 토픽으로 바꿔주면 카메라·``/joint_states`` 와 **같은 bag, 같은 시계**에
기록된다. 그러면 나중에 bag 하나만 재생해도 라벨을 다시 만들 수 있다.

콘은 ``movable: true`` 라 차가 치면 밀린다. 시작 시점 스냅샷을 재사용하면 충돌 이후 프레임의
라벨이 전부 틀어지므로, 주행 내내 계속 폴링한다.

발행 토픽
---------
``~/vehicle_pose`` (:class:`geometry_msgs.msg.PoseStamped`)
    차량 월드 좌표. header stamp 가 있어 프레임 시각에 맞춰 보간할 수 있다. 기본 20 Hz.

``~/objects`` (:class:`std_msgs.msg.String`, JSON)
    콘·신호등·벽의 이름/종류/pose/크기. 구조가 있어 표준 메시지로 담기 어렵고 **시뮬 전용
    데이터**라 ``amet_msgs`` 를 건드리지 않으려고 JSON 문자열로 둔다. 기본 5 Hz.

``~/world`` (:class:`std_msgs.msg.String`, JSON, latched)
    ``world_id`` 등 월드 식별 정보. 한 번만 받아 latch 한다. **어느 월드에서 모은
    데이터인지** 를 bag 안에 남기기 위한 것 — 연습 월드와 대회 월드를 섞으면 라벨이 무의미해진다.

HTTP 는 별도 스레드에서 돌린다. 타이머 콜백에서 직접 요청하면 응답이 늦을 때 executor 가
통째로 멈춘다.
"""

import json
import threading
import urllib.error
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from amet_perception.sim_truth import (
    SimTruthError,
    parse_objects,
    parse_vehicle_pose,
    summarize_objects,
    yaw_to_quaternion,
)

LATCHED_QOS = QoSProfile(
    depth=1,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


class SimTruthPublisher(Node):
    def __init__(self):
        super().__init__("sim_truth_publisher")

        self.declare_parameter("sim_api_base", "http://localhost/sim/api")
        self.declare_parameter("vehicle_rate_hz", 20.0)
        self.declare_parameter("objects_rate_hz", 5.0)
        self.declare_parameter("request_timeout_sec", 0.5)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("warn_period_sec", 5.0)

        self.base = str(self.get_parameter("sim_api_base").value).rstrip("/")
        self.timeout = float(self.get_parameter("request_timeout_sec").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.warn_period = float(self.get_parameter("warn_period_sec").value)

        self.pub_pose = self.create_publisher(PoseStamped, "~/vehicle_pose", 10)
        self.pub_objects = self.create_publisher(String, "~/objects", 5)
        self.pub_world = self.create_publisher(String, "~/world", LATCHED_QOS)

        self._stop = threading.Event()
        self._threads = []

        self.get_logger().info(f"시뮬 정답 재발행 시작: {self.base}")
        self._publish_world_once()

        self._spawn("vehicle", "/pose", float(self.get_parameter("vehicle_rate_hz").value),
                    self._handle_pose)
        self._spawn("objects", "/objects", float(self.get_parameter("objects_rate_hz").value),
                    self._handle_objects)

    # ---------- HTTP ----------

    def _get_json(self, path):
        url = f"{self.base}{path}"
        with urllib.request.urlopen(url, timeout=self.timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))

    def _spawn(self, name, path, rate_hz, handler):
        period = 1.0 / max(rate_hz, 0.1)
        thread = threading.Thread(
            target=self._poll_loop, args=(name, path, period, handler), daemon=True
        )
        thread.start()
        self._threads.append(thread)

    def _poll_loop(self, name, path, period, handler):
        """주기적으로 한 엔드포인트를 읽어 발행한다. 실패해도 죽지 않고 계속 시도한다."""
        failures = 0
        while not self._stop.is_set():
            try:
                handler(self._get_json(path))
                if failures:
                    self.get_logger().info(f"[{name}] 복구됨 (연속 실패 {failures}회 뒤)")
                    failures = 0
            except (urllib.error.URLError, OSError, json.JSONDecodeError, SimTruthError) as exc:
                failures += 1
                self.get_logger().warning(
                    f"[{name}] {path} 폴링 실패 #{failures}: {exc}",
                    throttle_duration_sec=self.warn_period,
                )
            self._stop.wait(period)

    # ---------- 핸들러 ----------

    def _handle_pose(self, payload):
        x, y, z, yaw = parse_vehicle_pose(payload)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self.pub_pose.publish(msg)

    def _handle_objects(self, payload):
        world, objects = parse_objects(payload)
        self.pub_objects.publish(String(data=json.dumps(
            {"world": world, "objects": objects}, ensure_ascii=False, separators=(",", ":")
        )))

    def _publish_world_once(self):
        """월드 식별 정보를 latch 한다. 실패해도 노드는 계속 돈다."""
        try:
            payload = self._get_json("/world")
        except Exception as exc:  # noqa: BLE001 - 어떤 실패든 치명적이지 않다
            self.get_logger().warning(
                f"/world 조회 실패: {exc}. bag 에 월드 식별 정보가 남지 않는다."
            )
            return
        ident = {k: payload.get(k) for k in ("world", "world_id", "rev", "display", "evaluation")}
        self.pub_world.publish(String(data=json.dumps(ident, ensure_ascii=False)))
        self.get_logger().info(
            f"월드: {ident.get('display')} (world_id {ident.get('world_id')}, "
            f"evaluation {ident.get('evaluation')})"
        )
        try:
            _, objects = parse_objects(self._get_json("/objects"))
            self.get_logger().info(f"물체 구성: {summarize_objects(objects)}")
        except Exception:  # noqa: BLE001 - 로그용 요약일 뿐
            pass

    def destroy_node(self):
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=1.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimTruthPublisher()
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
