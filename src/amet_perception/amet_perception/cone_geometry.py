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
