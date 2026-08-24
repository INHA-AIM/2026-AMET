"""validate_sim 의 판정 로직 테스트.

bag 없이 돈다 — 메시지를 흉내 낸 객체를 직접 만들어 넣는다. 판정 임계와 부호
규약은 실차 당일에 이 도구 하나로 결정하게 되므로, 그 로직만큼은 고정해 둔다.
"""

import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

import validate_sim as V  # noqa: E402


def _state(t_s, **kw):
    fields = dict(valid=True, cone_detected=False, cone_bearing_rad=0.0,
                  cone_range_m=0.0, cone_confidence=0.0, traffic_state=0,
                  traffic_confidence=0.0, traffic_confirmed=False)
    fields.update(kw)
    sec = int(t_s)
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=int((t_s - sec) * 1e9)), **fields)


def _string(payload):
    return SimpleNamespace(data=json.dumps(payload))


def _objects(*cones):
    return _string({"objects": [
        {"name": f"cone{i}", "pose": {"x": x, "y": y, "z": 0.19, "yaw": 0.0},
         "size": {"x": 0.18, "y": 0.18, "z": 0.38}}
        for i, (x, y) in enumerate(cones, start=1)]})


def _lights(state):
    return _string({"lights": [{"name": "light1", "x": 1.0, "y": 2.8, "yaw": 1.38,
                                "state": state}]})


def _ns(t_s):
    return int(t_s * 1e9)


PITCH = V.cp.tilt_joint_to_pitch_down_rad(0.0)


# ── 정답 기하 ───────────────────────────────────────────────────────────

def test_bearing_sign_left_is_positive():
    """차량 **왼쪽**(base +y) 의 콘은 방위가 양수다. 이게 뒤집히면 조향이 반대다."""
    left = V.truth_cones(_objects((1.5, 0.4)), (0.0, 0.0, 0.0, 0.0), PITCH)
    right = V.truth_cones(_objects((1.5, -0.4)), (0.0, 0.0, 0.0, 0.0), PITCH)
    assert left and right
    assert left[0][0] > 0.0
    assert right[0][0] < 0.0


def test_cones_sorted_by_range_and_range_is_horizontal():
    cones = V.truth_cones(_objects((3.0, 0.0), (1.5, 0.0)), (0.0, 0.0, 0.0, 0.0), PITCH)
    assert [round(c[1], 1) for c in cones] == [1.4, 2.9]   # 카메라가 앞으로 0.1 m


def test_far_and_offscreen_cones_are_not_visible():
    """작아서 안 보이는 것과 화각 밖은 정답에서 빠진다 — 아니면 recall 이 거짓으로 낮아진다."""
    assert V.truth_cones(_objects((40.0, 0.0)), (0.0, 0.0, 0.0, 0.0), PITCH) == []
    assert V.truth_cones(_objects((1.0, 5.0)), (0.0, 0.0, 0.0, 0.0), PITCH) == []


def test_cones_moved_detects_displacement():
    still = [(_ns(0), _objects((2.0, 0.0))), (_ns(1), _objects((2.0, 0.0)))]
    moved = [(_ns(0), _objects((2.0, 0.0))), (_ns(1), _objects((2.0, 0.5)))]
    assert not V.cones_moved(still)
    assert V.cones_moved(moved)


def test_truth_light_state_prefers_red():
    """여러 등이 보이면 보수적으로 RED 를 택한다 — 거짓 GO 판정을 느슨하게 하지 않는다."""
    both = _string({"lights": [{"state": "green"}, {"state": "red"}]})
    assert V.truth_light_state(both) == "RED"
    assert V.truth_light_state(_lights("green")) == "GREEN"


def test_load_records_rejects_missing_validation_topics():
    """토픽을 빼먹은 bag 이 수치 몇 개만으로 거짓 합격하면 안 된다."""
    class IncompleteBag:
        types = {
            V.STATE_TOPIC: "amet_msgs/msg/PerceptionState",
            V.OBJECTS_TOPIC: "std_msgs/msg/String",
            V.POSE_TOPIC: "geometry_msgs/msg/PoseStamped",
        }

        def messages(self, _topics):
            return iter(())

    class BagContext:
        def __enter__(self):
            return IncompleteBag()

        def __exit__(self, *_args):
            return False

    with mock.patch.object(V, "open_bag", return_value=BagContext()):
        try:
            V.load_records(Path("incomplete-bag"))
        except SystemExit as exc:
            assert V.LATENCY_TOPIC in str(exc)
            assert V.GREEN_FLAG_TOPIC in str(exc)
        else:
            raise AssertionError("필수 검증 토픽 누락을 받아들였다")


# ── 판정 ────────────────────────────────────────────────────────────────

def _records(states, cones=((1.5, 0.4),), light="green", flags=(), duration=4.0):
    times = [t / 10.0 for t in range(int(duration * 10))]
    joint = SimpleNamespace(name=["camera_tilt_joint"], position=[0.0])
    pose = SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    return {
        V.STATE_TOPIC: [(_ns(s.stamp.sec + s.stamp.nanosec / 1e9), s) for s in states],
        V.OBJECTS_TOPIC: [(_ns(t), _objects(*cones)) for t in times],
        # light 가 문자열이면 세션 내내 그 색, 함수면 시각별로 정한다.
        V.LIGHTS_TOPIC: [(_ns(t), _lights(light(t) if callable(light) else light))
                         for t in times],
        V.POSE_TOPIC: [(_ns(t), pose) for t in times],
        V.JOINT_TOPIC: [(_ns(t), joint) for t in times],
        V.GREEN_FLAG_TOPIC: [(_ns(t), SimpleNamespace(data=v)) for t, v in flags],
        V.LATENCY_TOPIC: [],
    }


def _check(report, name):
    return next(c for c in report["checks"] if c[0].startswith(name))


def test_correct_bearing_passes_sign_check():
    truth = V.truth_cones(_objects((1.5, 0.4)), (0.0, 0.0, 0.0, 0.0), PITCH)[0]
    states = [_state(t / 10.0, cone_detected=True, cone_bearing_rad=truth[0],
                     cone_range_m=truth[1]) for t in range(20)]
    report = V.evaluate(_records(states))
    assert _check(report, "방위 부호")[3]
    assert _check(report, "방위 오차")[3]
    assert _check(report, "콘 recall")[3]
    # 거리는 게이트가 아니다 — test_range_is_reported_not_gated 참고
    assert not any(c[0].startswith("거리 오차") for c in report["checks"])


def test_flipped_bearing_fails_sign_check():
    """부호를 뒤집으면 반드시 잡혀야 한다. 이 테스트가 도구의 존재 이유다."""
    truth = V.truth_cones(_objects((1.5, 0.4)), (0.0, 0.0, 0.0, 0.0), PITCH)[0]
    states = [_state(t / 10.0, cone_detected=True, cone_bearing_rad=-truth[0],
                     cone_range_m=truth[1]) for t in range(20)]
    report = V.evaluate(_records(states))
    assert not _check(report, "방위 부호")[3]
    assert not report["passed"]


def test_missed_near_cone_fails_recall():
    states = [_state(t / 10.0, cone_detected=False) for t in range(20)]
    report = V.evaluate(_records(states))
    assert not _check(report, "콘 recall")[3]


def test_false_go_is_caught():
    """정답이 RED 인데 GREEN 확정 — 10 초 패널티. 한 프레임이라도 불합격이어야 한다."""
    states = [_state(0.1, traffic_state=3, traffic_confirmed=True)]
    report = V.evaluate(_records(states, light="red"))
    name, value, _, ok = _check(report, "거짓 GO")
    assert not ok and value == "1"


def test_green_confirmed_on_green_is_not_false_go():
    states = [_state(0.1, traffic_state=3, traffic_confirmed=True)]
    assert _check(V.evaluate(_records(states, light="green")), "거짓 GO")[3]


def test_stale_green_latch_is_caught():
    """지난 주행의 래치가 넘어온 경우. 정답 GREEN 보다 깃발이 먼저 선다."""
    states = [_state(t / 10.0) for t in range(20)]
    records = _records(states, light="red", flags=[(0.0, True)])
    assert not _check(V.evaluate(records), "green_flag 이월")[3]


def test_fresh_green_latch_passes():
    """빨강으로 시작해 초록으로 바뀐 뒤 깃발이 서면 정상이다."""
    states = [_state(t / 10.0) for t in range(20)]
    records = _records(states, light=lambda t: "red" if t < 1.0 else "green",
                       flags=[(0.0, False), (1.5, True)])
    report = V.evaluate(records)
    assert _check(report, "green_flag 이월")[3]
    assert _check(report, "green_flag 래치")[3]


def test_green_latch_not_judged_when_light_is_green_from_the_start():
    """정답이 처음부터 GREEN 이면 이월인지 아닌지 **알 수 없다** — 불합격은 오진이다.

    2026-08-24 v15 자율주행 랩(신호등 초록 고정)을 실제로 그렇게 오진했다.
    """
    states = [_state(t / 10.0) for t in range(20)]
    report = V.evaluate(_records(states, light="green", flags=[(0.0, True)]))
    assert not any(c[0].startswith("green_flag 이월") for c in report["checks"])
    assert any("판정하지 않았다" in n for n in report["notes"])


def test_unlatching_is_caught():
    """한 번 선 깃발이 내려가면 안 된다 — 판제가 출발 도중 멈춘다."""
    states = [_state(t / 10.0) for t in range(20)]
    records = _records(states, light="green", flags=[(0.0, False), (1.0, True), (2.0, False)])
    assert not _check(V.evaluate(records), "green_flag 래치")[3]


def test_latency_gates():
    states = [_state(t / 10.0) for t in range(20)]
    records = _records(states)
    records[V.LATENCY_TOPIC] = [(_ns(1.0), _string(
        {"total_ms_median": 120.0, "total_ms_p95": 200.0,
         "dropped_in_callback": 7, "processed_fps": 6.0}))]
    report = V.evaluate(records)
    for name in ("지연 중앙값", "지연 p95", "흘린 프레임", "처리 fps"):
        assert not _check(report, name)[3], name


def test_range_is_reported_not_gated():
    """거리는 **판정하지 않는다.**

    2026-08-24 에 게이트로 썼다가 v15 를 오진했다 — "1.5~3 m 편향 +1.3 m" 로 모델
    회귀라 결론냈는데, 확대 오버레이를 보니 v15 박스는 콘에 맞고 **우리 정답 투영이**
    어긋나 있었다. 정답이 틀렸을 때 모델을 탓하지 않도록 게이트에서 뺐다.
    """
    truth = V.truth_cones(_objects((1.5, 0.4)), (0.0, 0.0, 0.0, 0.0), PITCH)[0]
    states = [_state(t / 10.0, cone_detected=True, cone_bearing_rad=truth[0],
                     cone_range_m=truth[1] + 5.0) for t in range(20)]
    report = V.evaluate(_records(states))
    assert not any(c[0].startswith("거리 오차") for c in report["checks"])
    assert any("거리 오차 중앙값" in n for n in report["notes"])
    assert report["passed"]


def test_range_error_beyond_3m_is_binned():
    """지면 가정 거리는 원거리에서 발산한다. 구간별로 나눠 보고한다."""
    truth = V.truth_cones(_objects((6.0, 0.0)), (0.0, 0.0, 0.0, 0.0), PITCH)[0]
    assert truth[1] > V.NEAR_RANGE_M
    states = [_state(t / 10.0, cone_detected=True, cone_bearing_rad=truth[0],
                     cone_range_m=truth[1] + 20.0) for t in range(20)]
    report = V.evaluate(_records(states, cones=((6.0, 0.0),)))
    assert not any(c[0].startswith("거리 오차") for c in report["checks"])
    assert any("거리 오차 구간별" in n for n in report["notes"])


if __name__ == "__main__":
    # 학습 PC 에는 pytest 가 없다. 그 환경에서도 돌게 최소 러너를 둔다.
    failed = 0
    for name, fn in sorted(globals().items()):
        if not name.startswith("test_"):
            continue
        try:
            fn()
            print(f"  ok    {name}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL  {name}  {exc}")
    print(f"\n{failed} 실패")
    raise SystemExit(1 if failed else 0)
