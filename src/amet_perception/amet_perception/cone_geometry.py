"""검출 박스를 차량 평면 좌표로 옮기는 기하. ROS 에 의존하지 않는다.

박스 **아랫변이 지면에 닿는다**는 가정 하나로 위치가 나온다. 콘도 신호등도 바닥에
서 있으므로 아랫변은 지면 접촉선이고, 그러면 카메라 높이와 틸트만으로 교점이 정해진다.

왜 별도 모듈인가
----------------
여기서 나온 좌표가 ``~/obstacles`` 로 판제에 간다. 부호나 기준점이 틀리면 회피가
통째로 어긋나는데, 노드는 rclpy 를 import 하므로 그 안에 두면 검사하기가 번거롭다.
``camera_geometry`` · ``cpu_budget`` 과 같은 이유로 떼어 둔다.

한계
----
아랫변이 지평선에 가까워질수록 발산한다 — 1 px 이 먼 거리에서 몇 미터다.
**3 m 밖의 값은 쓰지 않는다** (docs/perception-s2-runbook.md 12.4).
"""

import math


def ground_point(u_px, v_px, *, fx, fy, cx, cy, camera_height_m, pitch_down_rad):
    """픽셀의 지면 교점을 ``(전방 x, 좌측 y)`` 로. **카메라 원점 기준**이다.

    base_link 기준으로 쓰려면 카메라 오프셋을 더한다 — 카메라는 base 원점보다
    앞에 있어서, 빼먹으면 장애물이 그만큼 가깝게 보고된다.

    광학 좌표 ``(dx, dy, 1)`` 을 base 로 돌리면 ``(forward, -dx, -down)`` 이고,
    지면까지의 배율은 ``t = camera_height / down`` 이다.

    Returns:
        ``(x, y)`` 또는 광선이 지면과 만나지 않으면(지평선 위) ``None``.
    """
    dx = (u_px - cx) / fx
    dy = (v_px - cy) / fy
    down = math.sin(pitch_down_rad) + dy * math.cos(pitch_down_rad)
    forward = math.cos(pitch_down_rad) - dy * math.sin(pitch_down_rad)
    if down <= 1e-6 or forward <= 0.0:
        return None
    t = camera_height_m / down
    return (t * forward, -t * dx)


def forward_range(v_px, *, fy, cy, camera_height_m, pitch_down_rad):
    """아랫변 행에서 **전방 거리**를 낸다. 방사 거리가 아니다.

    세로 성분만 쓰므로 :func:`ground_point` 의 x 와 같다. 화면 가장자리 물체를
    ``x = d * cos(bearing)`` 으로 풀면 x 가 짧아진다 — 방위 33deg 에서 16% 다.
    위치가 필요하면 :func:`ground_point` 를 쓴다.
    """
    dy = (v_px - cy) / fy
    down = math.sin(pitch_down_rad) + dy * math.cos(pitch_down_rad)
    forward = math.cos(pitch_down_rad) - dy * math.sin(pitch_down_rad)
    if down <= 1e-6 or forward <= 0.0:
        return float("inf")
    return camera_height_m * forward / down


def angular_span_rad(u_left_px, u_right_px, *, fx, cx):
    """박스가 차지하는 **방위 구간의 폭**. 점이 아니라 부채꼴로 쓰라고 낸다.

    2026-08-24 랩 실측: 오차 중앙값 0.46 deg, p90 1.24 deg.

    주점 ``cx`` 를 빼야 한다. 두 각의 차라서 상쇄될 것 같지만 ``atan`` 이 비선형이라
    상쇄되지 않는다 — 같은 박스에 cx 를 240 과 100 으로 넣으면 0.392 와 0.268 rad 로
    갈린다(실제로 그렇게 틀렸다).
    """
    return abs(math.atan2(u_right_px - cx, fx) - math.atan2(u_left_px - cx, fx))


def range_from_angular_width(u_left_px, u_right_px, *, fx, cx, physical_width_m):
    """박스의 **각폭**에서 거리를 낸다. 지면 가정을 쓰지 않는다.

    콘은 회전 대칭이라 어느 방향에서 봐도 실루엣 폭이 밑판 지름이다. 실루엣의 양 끝은
    **접선**이므로 반각은 ``asin(r/d)`` 다 — ``atan`` 이 아니다.

        d = r / sin(span / 2)          (r = 물리 폭 / 2)

    ``tan`` 을 쓰면 0.5 m 에서 1.6% 짧게 나온다. 작아 보이지만 부호가 한쪽으로만
    쏠린 계통 오차다. 위 식은 화면 가장자리에서도 정확하다 — 방위 35 deg 에서
    되돌림 오차 0.000 m 다(같은 물체가 가장자리에서 픽셀 폭이 111 px 대 73 px 로
    달라지는데도 그렇다).

    2026-08-24 랩 실측 — 절대 오차 중앙값 / p90 (m):

        구간        지면 가정        박스 높이       **박스 폭**
        0~1.5     0.13 / 0.38    0.20 / 0.26    0.20 / 0.27
        1.5~3     2.13 / 6.56    0.35 / 0.41    0.32 / 0.39
        3~4.5     9.57 / 37.04   0.49 / 1.27    0.33 / 0.45
        4.5~6    10.71 / 31.22   1.07 / 1.56    0.18 / 0.47
        6+            -          1.17 / 1.43    0.26 / 0.68

    지면 가정은 아랫변이 지평선에 붙으면서 3 m 밖에서 무너지지만 각폭은 6 m 까지
    버틴다. 정답 거리는 물체·차량 pose 에서 직접 나오므로(투영을 거치지 않는다)
    이 비교는 우리 투영 잔차의 영향을 받지 않는다.

    **v15 라벨 덕분에 성립한다.** v12 는 collision 직육면체라 박스 폭이 실제 콘보다
    최대 1.96 배 넓었다. v15 가 원뿔 실루엣으로 바꾸면서 박스 폭이 밑판 0.18 m 와
    대응하게 됐고, 그제서야 각폭에서 거리를 낼 수 있게 됐다.

    카메라가 끄덕여도 가로 각도는 거의 안 변해서 **pitch 오차에도 둔감하다.**
    """
    span = angular_span_rad(u_left_px, u_right_px, fx=fx, cx=cx)
    half = math.sin(span / 2.0)
    if half <= 1e-6:
        return float("inf")
    return (physical_width_m / 2.0) / half
