"""검출기의 지면 교점 기하 테스트 — ROS 없이 돈다.

``_ground_point`` 는 ``~/obstacles`` 로 나가는 좌표를 만든다. 판제가 이 값으로
충돌을 판정하므로, 부호와 기준점이 틀리면 회피가 통째로 어긋난다.

식은 ``amet_perception.cone_geometry`` 에 있다. 노드를 띄우지 않고 그 모듈만
검사한다 — 복제해 두면 노드가 바뀌어도 테스트가 조용히 통과한다.
"""

import math

from amet_perception.cone_geometry import (
    angular_span_rad,
    forward_range,
    ground_point,
    range_from_angular_width,
)

CAMERA_HEIGHT_M = 0.1382
PITCH_DOWN_RAD = math.radians(15.0)
FX = FY = 201.39
CX, CY = 240.0, 180.0


PARAMS = dict(fx=FX, fy=FY, cx=CX, cy=CY,
              camera_height_m=CAMERA_HEIGHT_M, pitch_down_rad=PITCH_DOWN_RAD)


def gp(u, v):
    return ground_point(u, v, **PARAMS)


def test_straight_ahead_has_no_lateral_offset():
    x, y = gp(CX, 300.0)
    assert x > 0.0
    assert abs(y) < 1e-9


def test_left_of_centre_is_positive_y():
    """화면 **왼쪽**은 차량 좌측(+y)이다. 이게 뒤집히면 회피가 반대로 간다."""
    _, left = gp(CX - 60.0, 300.0)
    _, right = gp(CX + 60.0, 300.0)
    assert left > 0.0
    assert right < 0.0


def test_lower_in_image_is_closer():
    near, _ = gp(CX, 340.0)
    far, _ = gp(CX, 240.0)
    assert near < far


def test_above_horizon_returns_none():
    """지평선 위 광선은 지면과 만나지 않는다. inf 를 좌표로 내보내면 안 된다."""
    horizon_row = CY - FY * math.tan(PITCH_DOWN_RAD)
    assert gp(CX, horizon_row - 5.0) is None


def test_round_trip_against_forward_projection():
    """지면 위 점을 픽셀로 투영했다가 되돌리면 제자리로 와야 한다."""
    for x_m, y_m in ((0.5, 0.0), (1.5, 0.3), (2.5, -0.45), (3.0, 0.8)):
        # 지면 점 -> 광학 좌표 -> 픽셀
        pitch = PITCH_DOWN_RAD
        fwd, lat, down = x_m, -y_m, CAMERA_HEIGHT_M
        z_opt = fwd * math.cos(pitch) + down * math.sin(pitch)
        y_opt = -fwd * math.sin(pitch) + down * math.cos(pitch)
        u = CX + FX * lat / z_opt
        v = CY + FY * y_opt / z_opt
        back = gp(u, v)
        assert back is not None
        assert abs(back[0] - x_m) < 1e-6, (x_m, y_m, back)
        assert abs(back[1] - y_m) < 1e-6, (x_m, y_m, back)


def test_forward_distance_not_radial():
    """``_range_from_ground`` 가 내는 것은 **전방 거리**다.

    방위로 ``x = d*cos(bearing)`` 을 하면 화면 가장자리에서 x 가 짧아진다.
    그 실수를 다시 하지 않도록 차이를 고정해 둔다.
    """
    u = CX + 130.0                      # 방위 약 33 deg
    x, y = gp(u, 300.0)
    d = forward_range(300.0, fy=FY, cy=CY, camera_height_m=CAMERA_HEIGHT_M,
                      pitch_down_rad=PITCH_DOWN_RAD)
    assert abs(x - d) < 1e-9                       # 전방 거리와 같다
    bearing = -math.atan2(u - CX, FX)
    assert abs(d * math.cos(bearing) - x) > 0.1 * x  # cos 를 곱하면 10% 넘게 틀린다


# ── 각폭 기반 거리 ──────────────────────────────────────────

CONE_WIDTH_M = 0.18


def _project_cone(distance_m, bearing_rad):
    """반지름 0.09 m 원기둥의 **접선 두 개**를 픽셀로. 실제 실루엣과 같은 방식이다."""
    half = math.asin((CONE_WIDTH_M / 2.0) / distance_m)
    return (CX + FX * math.tan(bearing_rad - half),
            CX + FX * math.tan(bearing_rad + half))


def test_width_range_round_trip_on_axis():
    for d in (0.5, 1.0, 2.0, 3.0, 5.0):
        u1, u2 = _project_cone(d, 0.0)
        back = range_from_angular_width(u1, u2, fx=FX, cx=CX, physical_width_m=CONE_WIDTH_M)
        assert abs(back - d) < 1e-6, (d, back)


def test_width_range_round_trip_off_axis():
    """화면 가장자리에서도 맞아야 한다.

    같은 콘이 방위 35 deg 에서는 픽셀 폭이 1.5 배로 늘어난다. 그 늘어남을 거리로
    착각하면 가장자리 콘이 가깝게 보고된다.
    """
    for bearing_deg in (-35.0, -20.0, 20.0, 35.0):
        for d in (0.5, 2.0, 5.0):
            u1, u2 = _project_cone(d, math.radians(bearing_deg))
            back = range_from_angular_width(u1, u2, fx=FX, cx=CX,
                                            physical_width_m=CONE_WIDTH_M)
            assert abs(back - d) < 1e-6, (bearing_deg, d, back)


def test_tangent_not_chord():
    """실루엣 끝은 **접선**이라 반각이 asin 이다. tan 을 쓰면 계통적으로 짧다."""
    u1, u2 = _project_cone(0.5, 0.0)
    span = angular_span_rad(u1, u2, fx=FX, cx=CX)
    wrong = (CONE_WIDTH_M / 2.0) / math.tan(span / 2.0)
    assert wrong < 0.5
    assert 0.5 - wrong > 0.005


def test_angular_span_needs_principal_point():
    """두 각의 차라도 ``atan`` 이 비선형이라 cx 가 상쇄되지 않는다."""
    a = angular_span_rad(200.0, 280.0, fx=FX, cx=CX)
    b = angular_span_rad(200.0, 280.0, fx=FX, cx=100.0)
    assert abs(a - b) > 0.1


if __name__ == "__main__":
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