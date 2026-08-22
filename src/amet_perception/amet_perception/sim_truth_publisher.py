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
import time
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String

from amet_perception.sim_truth import (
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
        self.declare_parameter("traffic_lights_rate_hz", 5.0)
        self.declare_parameter("request_timeout_sec", 0.5)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("warn_period_sec", 5.0)
        # 실측 폴링률 보고 주기. 0 이면 끈다.
        self.declare_parameter("report_period_sec", 10.0)

        self.base = str(self.get_parameter("sim_api_base").value).rstrip("/")
        self.timeout = float(self.get_parameter("request_timeout_sec").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.warn_period = float(self.get_parameter("warn_period_sec").value)

        self.pub_pose = self.create_publisher(PoseStamped, "~/vehicle_pose", 10)
        self.pub_objects = self.create_publisher(String, "~/objects", 5)
        self.pub_lights = self.create_publisher(String, "~/traffic_lights", 5)
        self.pub_world = self.create_publisher(String, "~/world", LATCHED_QOS)

        self._stop = threading.Event()
        self._threads = []
        self._world_published = False
        self._clock_warned = False
        # 실제 폴링률을 측정해 목표 rate 를 지킬 수 있는지 보고한다.
        # [미검증 U2 — docs/perception-s2-runbook.md §4] 4 vCPU 클라우드에서 20 Hz HTTP
        # 폴링이 유지되는지는 실측 전에는 알 수 없다. 못 따라가면 프레임과 pose 사이
        # 간격이 벌어져 라벨 위치가 밀린다. 로그의 '목표 미달' 표시로 판단한다.
        self._stats = {
            "vehicle": {"ok": 0, "fail": 0, "last_latency": 0.0},
            "objects": {"ok": 0, "fail": 0, "last_latency": 0.0},
            "lights": {"ok": 0, "fail": 0, "last_latency": 0.0},
        }
        self._targets = {
            "vehicle": max(float(self.get_parameter("vehicle_rate_hz").value), 0.1),
            "objects": max(float(self.get_parameter("objects_rate_hz").value), 0.1),
            "lights": max(float(self.get_parameter("traffic_lights_rate_hz").value), 0.1),
        }
        self._last_report = time.monotonic()

        use_sim_time = bool(self.get_parameter("use_sim_time").value)
        self.get_logger().info(
            f"시뮬 정답 재발행 시작: {self.base} (use_sim_time={use_sim_time}). "
            "카메라 프레임과 같은 시계여야 라벨 시간 정합이 맞는다."
        )
        self._publish_world_once()

        self._spawn("vehicle", "/pose", self._targets["vehicle"], self._handle_pose)
        self._spawn("objects", "/objects", self._targets["objects"], self._handle_objects)
        self._spawn("lights", "/traffic_lights", self._targets["lights"], self._handle_lights)

        report_period = float(self.get_parameter("report_period_sec").value)
        if report_period > 0:
            self.create_timer(report_period, self._report)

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
        """주기적으로 한 엔드포인트를 읽어 발행한다.

        **어떤 예외에도 스레드가 죽으면 안 된다.** 죽으면 그 토픽만 조용히 사라져서,
        수집이 끝난 뒤에야 라벨을 만들 수 없다는 걸 알게 된다. 그래서 광범위하게 잡고
        계속 재시도한다.

        로그 억제는 rclpy 의 ``throttle_duration_sec`` 대신 직접 센다. 그 인자가 없는
        배포판에서 ``TypeError`` 가 나면 하필 except 블록 안이라 스레드가 죽는다.
        """
        failures = 0
        last_warn = 0.0
        stats = self._stats[name]
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                handler(self._get_json(path))
                if failures:
                    self.get_logger().info(f"[{name}] 복구됨 (연속 실패 {failures}회 뒤)")
                    failures = 0
                stats["ok"] += 1
                stats["last_latency"] = time.monotonic() - started
            except Exception as exc:  # noqa: BLE001 - 스레드 생존이 최우선
                failures += 1
                stats["fail"] += 1
                now = time.monotonic()
                if now - last_warn >= self.warn_period:
                    last_warn = now
                    self.get_logger().warning(
                        f"[{name}] {path} 폴링 실패 #{failures}: {type(exc).__name__}: {exc}"
                    )
            # 절대시각 기준으로 다음 주기를 잡아 처리 지연이 누적되지 않게 한다.
            remaining = period - (time.monotonic() - started)
            self._stop.wait(max(remaining, 0.0))

    # ---------- 핸들러 ----------

    def _stamp(self):
        """현재 시각. 시계가 아직 안 섰으면 ``None``.

        ``use_sim_time`` 이 켜져 있으면 ``/clock`` 이 오기 전까지 0 을 돌려준다. 그 0 으로
        stamp 를 찍으면 카메라 프레임과 시간 정합이 안 맞는 데이터가 조용히 쌓인다.

        [미검증 U3·U4 — docs/perception-s2-runbook.md §4] 카메라 프레임(gz 브리지)과
        이 stamp 가 실제로 같은 시계인지는 시뮬에서 확인해야 한다. 어긋나면 자동 라벨이
        통째로 무의미해지므로 ``check_bag.py`` 가 이걸 판정한다.
        """
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return None
        return now.to_msg()

    def _handle_pose(self, payload):
        stamp = self._stamp()
        if stamp is None:
            if not self._clock_warned:
                self._clock_warned = True
                self.get_logger().warning(
                    "시계가 아직 0 이다. use_sim_time 이 true 인데 /clock 이 안 오는 상태로 보인다. "
                    "stamp 없는 pose 는 라벨 정합에 쓸 수 없으므로 발행을 보류한다."
                )
            return
        if self._clock_warned:
            self._clock_warned = False
            self.get_logger().info("시계 복구됨. pose 발행 재개.")
        x, y, z, yaw = parse_vehicle_pose(payload)
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg = PoseStamped()
        msg.header.stamp = stamp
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

    def _handle_lights(self, payload):
        """신호등의 **상태(적/녹)** 와 패널 기하를 재발행한다.

        ``/objects`` 에는 신호등의 pose·size 만 있고 **불이 무슨 색인지가 없다.** 빨간불
        출발은 10초 패널티라 색을 아는 것이 핵심인데, 그 정보는 ``/sim/api/traffic_lights``
        에만 있다(``state``: red/yellow/green). 라벨을 색까지 붙이려면 bag 에 이 토픽이
        있어야 한다 — 2026-08-21 수집분에는 없어서 색 라벨을 만들 수 없었다.

        ``panel`` 에는 모델 원점 기준 패널 중심 오프셋(``px``, ``pz``), 기울기(``pitch``),
        램프 반지름(``lamp_r``)이 들어 있다. 라벨 박스를 모델 원점이 아니라 패널 중심에
        맞추는 데 쓴다(``config/world/<id>/collision_offsets.json`` 과 같은 값: pz≈0.072).
        """
        lights = payload.get("lights", payload) if isinstance(payload, dict) else payload
        self.pub_lights.publish(String(data=json.dumps(
            {"lights": lights}, ensure_ascii=False, separators=(",", ":")
        )))

    def _report(self):
        """실측 폴링률을 주기적으로 남긴다.

        목표 rate 를 못 따라가면 라벨의 시간 정합이 나빠지므로, 로그만 보고도
        rate 를 낮춰야 하는지 판단할 수 있어야 한다.
        """
        now = time.monotonic()
        elapsed = now - self._last_report
        self._last_report = now
        if elapsed <= 0:
            return
        parts = []
        for name, stats in self._stats.items():
            achieved = stats["ok"] / elapsed
            target = self._targets[name]
            mark = "" if achieved >= target * 0.8 else "  <-- 목표 미달"
            parts.append(
                f"{name} {achieved:.1f}/{target:.0f}Hz "
                f"(지연 {stats['last_latency'] * 1000:.0f}ms, 실패 {stats['fail']}){mark}"
            )
            stats["ok"] = 0
            stats["fail"] = 0
        self.get_logger().info("폴링률 — " + " | ".join(parts))

        # 시작할 때 실패했으면 계속 재시도한다. 월드 식별 정보가 없으면 나중에
        # 어느 월드에서 모은 bag 인지 알 수 없다.
        if not self._world_published:
            self._publish_world_once()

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
        self._world_published = True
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
