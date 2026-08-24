"""검출기의 지면 교점 기하 테스트 — ROS 없이 돈다.

``_ground_point`` 는 ``~/obstacles`` 로 나가는 좌표를 만든다. 판제가 이 값으로
충돌을 판정하므로, 부호와 기준점이 틀리면 회피가 통째로 어긋난다.

식은 ``amet_perception.cone_geometry`` 에 있다. 노드를 띄우지 않고 그 모듈만
검사한다 — 복제해 두면 노드가 바뀌어도 테스트가 조용히 통과한다.
"""

import math

from amet_perception.cone_geometry import forward_range, ground_point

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
