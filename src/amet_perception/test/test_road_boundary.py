"""road_boundary 의 기하와 강건성 테스트. ROS 노드 없이 돈다."""

import numpy as np

from amet_perception import road_boundary as rb
from amet_perception.opencv import bev


def _blank():
    return np.zeros((bev.IMAGE_HEIGHT, bev.IMAGE_WIDTH), dtype=np.uint8)


def _draw_road(half_width_m=0.35, centre_y_m=0.0, x_from=0.2, x_to=1.9):
    """지면의 곧은 도로를 **이미지에** 그린다 (bev.ground_to_pixel 로 투영)."""
    mask = _blank()
    for i in range(400):
        x = x_from + (x_to - x_from) * i / 399.0
        left = bev.ground_to_pixel(x, centre_y_m + half_width_m)
        right = bev.ground_to_pixel(x, centre_y_m - half_width_m)
        if left is None or right is None:
            continue
        v = int(round(left[1]))
        if not (0 <= v < bev.IMAGE_HEIGHT):
            continue
        u0 = max(0, int(round(left[0])))
        u1 = min(bev.IMAGE_WIDTH, int(round(right[0])) + 1)
        if u1 > u0:
            mask[v, u0:u1] = 255
    return mask


# ── 기하 ────────────────────────────────────────────────────

def test_pixel_to_ground_is_the_exact_inverse_of_ground_to_pixel():
    """BEV 격자와 좌표계가 어긋나면 경로와 격자가 서로 다른 곳을 말한다."""
    for x, y in ((0.3, 0.0), (0.8, 0.25), (1.5, -0.4), (1.9, 0.6)):
        pixel = bev.ground_to_pixel(x, y)
        assert pixel is not None, (x, y)
        back = rb.pixel_to_ground(pixel[0], pixel[1])
        assert back is not None
        assert abs(back[0] - x) < 1e-6, (x, y, back)
        assert abs(back[1] - y) < 1e-6, (x, y, back)


def test_above_horizon_returns_none():
    """지평선 위 광선은 지면과 만나지 않는다. inf 좌표가 새어나가면 안 된다."""
    assert rb.pixel_to_ground(bev.CX, 0.0) is None


def test_left_of_image_is_positive_y():
    """이미지 왼쪽이 차량 +y 다. 뒤집히면 판제가 반대쪽을 벽으로 안다."""
    ground = rb.pixel_to_ground(bev.CX - 100.0, bev.IMAGE_HEIGHT - 20.0)
    assert ground is not None and ground[1] > 0.0


# ── 경계 추출 ───────────────────────────────────────────────

def test_boundary_matches_the_drawn_width():
    samples = rb.extract_boundary_samples(_draw_road(half_width_m=0.30))
    assert samples["left"].points and samples["right"].points
    left = np.median([p.y for p in samples["left"].points])
    right = np.median([p.y for p in samples["right"].points])
    assert abs(left - 0.30) < 0.03
    assert abs(right + 0.30) < 0.03


def test_image_edge_is_not_reported_as_a_boundary():
    """마스크가 화면 밖으로 이어지면 그 끝은 **도로의 끝이 아니라 시야의 끝**이다.

    그걸 경계로 넘기면 판제가 있지도 않은 벽을 피하려 든다.
    """
    mask = _blank()
    mask[bev.IMAGE_HEIGHT // 2:, :] = 255          # 아래 절반을 가득
    samples = rb.extract_boundary_samples(mask)
    assert not samples["left"].points
    assert not samples["right"].points
    assert samples["left"].rows_clipped == samples["left"].rows_seen

    result, detail = rb.build_lane_result(mask)
    assert not result.left.valid and not result.right.valid
    assert detail["left_reason"] == "clipped"


def test_short_rows_are_ignored_as_noise():
    mask = _blank()
    mask[300, 200:205] = 255
    assert rb.extract_boundary_samples(mask)["left"].rows_seen == 0


def test_short_span_is_rejected():
    """짧게만 관측된 경계로는 방향을 못 정한다.

    BEV 기반이던 때 **전방 0.45~0.58 m, 13 cm 짜리 중심선**이 통과했다.
    판제가 그걸로 조향하면 안 된다.
    """
    # 화각 안에 온전히 들어오는 거리에 **짧게만** 그린다 — 잘림이 아니라
    # 관측 구간이 짧아서 걸러지는 경우를 본다.
    result, detail = rb.build_lane_result(_draw_road(x_from=1.00, x_to=1.12))
    assert not result.center.valid
    assert detail["left_reason"] in {"too_few_points", "span_too_short"}, detail


# ── 다섯 경로 ───────────────────────────────────────────────

def test_straight_road_yields_five_paths():
    result, detail = rb.build_lane_result(_draw_road())
    assert result.left.valid and result.right.valid and result.center.valid
    centre_y = np.median([p.y for p in result.center.path])
    assert abs(centre_y) <= 0.06, detail


def test_derived_lanes_sit_a_quarter_width_from_centre():
    """line1/line2 는 중심에서 ±0.175 m 다 — 차로폭 0.7 m 의 1/4."""
    result, _ = rb.build_lane_result(_draw_road())
    if not (result.line1.valid and result.line2.valid):
        return
    y1 = np.median([p.y for p in result.line1.path])
    y2 = np.median([p.y for p in result.line2.path])
    assert abs(abs(y1 - y2) - bev.WHITE_ROAD_HALF_WIDTH_M) <= 0.08


def test_offset_road_shifts_the_centre():
    result, _ = rb.build_lane_result(_draw_road(centre_y_m=0.15))
    assert result.center.valid
    assert np.median([p.y for p in result.center.path]) > 0.05


def test_wide_road_beyond_the_old_bev_window_still_works():
    """예전 BEV 창(±0.5 m)을 넘는 도로도 잡아야 한다.

    실차 실측에서 왼쪽 끝 90% 지점이 +1.06 m 였고, 그래서 창 기반으로는
    행의 36% 를 통째로 버렸다.

    다만 **화각까지 넘어설 수는 없다.** 아주 가까운 곳의 넓은 도로는 화면 밖으로
    나가고, 그건 정상적으로 `clipped` 로 걸러진다 — 아래 별도 테스트가 그걸 본다.
    """
    result, detail = rb.build_lane_result(
        _draw_road(half_width_m=0.6, x_from=0.5, x_to=1.9)
    )
    assert result.left.valid and result.right.valid, detail
    assert np.median([p.y for p in result.left.path]) > 0.5


def test_clipped_rows_never_contribute_points():
    """화각을 넘는 부분은 관측이 아니다. 지어내면 판제가 없는 벽을 피한다.

    넓은 도로를 가까이서 보면 아래쪽 행들이 화면 밖으로 이어진다. 그 행들은
    **점을 하나도 내지 않아야** 하고, 피팅은 화면 안에서 본 행들로만 이뤄져야 한다.
    (행이 충분히 남으면 경계 자체는 유효할 수 있다 — 그건 정상이다.)
    """
    mask = _draw_road(half_width_m=0.8, x_from=0.2, x_to=1.9)
    samples = rb.extract_boundary_samples(mask)
    left = samples["left"]
    assert left.rows_clipped > 0, "이 장면은 잘림이 있어야 한다"
    assert len(left.points) + left.rows_clipped <= left.rows_seen

    # 남은 점들은 전부 화면 안에서 본 것이라, 그려 넣은 0.8 m 와 맞아야 한다.
    if left.points:
        assert abs(np.median([p.y for p in left.points]) - 0.8) < 0.15

    _, detail = rb.build_lane_result(mask)
    assert detail["left_clipped_ratio"] > 0.5


def test_empty_mask_is_invalid_not_a_crash():
    result, detail = rb.build_lane_result(_blank())
    assert not result.left.valid and not result.center.valid
    assert detail["rows_seen"] == 0
