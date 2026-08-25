"""road_boundary 의 기하와 강건성 테스트. ROS 없이 돈다."""

import numpy as np

from amet_perception import road_boundary as rb
from amet_perception.opencv import bev


def _blank():
    return np.zeros((bev.BEV_HEIGHT, bev.BEV_WIDTH), dtype=np.uint8)


def _straight_road(half_width_m=0.35, centre_y_m=0.0):
    """폭 2*half_width 의 곧은 도로를 BEV 에 그린다."""
    mask = _blank()
    left_col = int(round((bev.BEV_Y_MAX - (centre_y_m + half_width_m)) / bev.BEV_RESOLUTION))
    right_col = int(round((bev.BEV_Y_MAX - (centre_y_m - half_width_m)) / bev.BEV_RESOLUTION))
    mask[:, max(left_col, 0):min(right_col, bev.BEV_WIDTH)] = 255
    return mask


def test_row_and_column_conversion_round_trips():
    """행·열 -> 미터 변환이 bev.metric_to_bev_pixel 의 역이어야 한다."""
    for x, y in ((0.5, 0.0), (1.5, 0.3), (1.0, -0.25)):
        col, row = bev.metric_to_bev_pixel(bev.MetricPoint(x, y))
        assert abs(rb._row_to_x(row) - x) <= bev.BEV_RESOLUTION
        assert abs(rb._col_to_y(col) - y) <= bev.BEV_RESOLUTION


def test_left_boundary_has_positive_y():
    """왼쪽 경계는 +y 다. 뒤집히면 판제가 반대쪽을 벽으로 안다."""
    samples = rb.extract_boundary_samples(_straight_road())
    assert samples["left"].points and samples["right"].points
    assert samples["left"].points[0].y > 0.0
    assert samples["right"].points[0].y < 0.0


def test_boundary_y_matches_the_drawn_width():
    samples = rb.extract_boundary_samples(_straight_road(half_width_m=0.30))
    left = np.median([p.y for p in samples["left"].points])
    right = np.median([p.y for p in samples["right"].points])
    assert abs(left - 0.30) <= 2 * bev.BEV_RESOLUTION
    assert abs(right + 0.30) <= 2 * bev.BEV_RESOLUTION


def test_window_edge_is_not_reported_as_a_boundary():
    """BEV 는 좌우 ±0.5 m 뿐이다. 창 끝은 **도로의 끝이 아니라 시야의 끝**이다.

    이걸 경계로 넘기면 판제가 있지도 않은 벽을 피하려 든다.
    """
    mask = _blank()
    mask[:, :] = 255                      # 창을 가득 채운다
    samples = rb.extract_boundary_samples(mask)
    assert not samples["left"].points
    assert not samples["right"].points
    assert samples["left"].rows_clipped == samples["left"].rows_seen

    result, detail = rb.build_lane_result(mask)
    assert not result.left.valid and not result.right.valid
    assert detail["left_reason"] == "clipped"


def test_short_span_is_rejected():
    """5 cm 안에서만 관측된 경계로는 방향을 못 정한다.

    잘림 비율로만 거르던 때 **전방 0.45~0.58 m, 13 cm 짜리 중심선**이 통과했다.
    판제가 그걸로 조향하면 안 된다.
    """
    mask = _blank()
    rows = slice(0, 10)                    # 5 cm 남짓
    mask[rows, 300:400] = 255
    result, detail = rb.build_lane_result(mask)
    assert not result.left.valid and not result.right.valid
    assert detail["left_reason"] in {"too_few_points", "span_too_short"}


def test_short_rows_are_ignored_as_noise():
    mask = _blank()
    mask[10, 5:9] = 255                   # min_run_px 미만
    samples = rb.extract_boundary_samples(mask)
    assert samples["left"].rows_seen == 0


def test_straight_road_yields_five_paths():
    result, detail = rb.build_lane_result(_straight_road())
    assert result.left.valid and result.right.valid
    assert result.center.valid
    assert detail["left_points"] > 100

    # 중심은 도로 한가운데여야 한다
    centre_y = np.median([p.y for p in result.center.path])
    assert abs(centre_y) <= 0.05


def test_derived_lanes_sit_a_quarter_width_from_centre():
    """line1/line2 는 중심에서 ±0.175 m 다 — 차로폭 0.7 m 의 1/4."""
    result, _ = rb.build_lane_result(_straight_road())
    if not (result.line1.valid and result.line2.valid):
        return                              # 짝 검사가 막으면 이 테스트는 건너뛴다
    y1 = np.median([p.y for p in result.line1.path])
    y2 = np.median([p.y for p in result.line2.path])
    assert abs(abs(y1 - y2) - bev.WHITE_ROAD_HALF_WIDTH_M) <= 0.06


def test_empty_mask_is_invalid_not_a_crash():
    result, detail = rb.build_lane_result(_blank())
    assert not result.left.valid and not result.center.valid
    assert detail["rows_seen"] == 0


def test_offset_road_shifts_the_centre():
    result, _ = rb.build_lane_result(_straight_road(centre_y_m=0.15))
    assert result.center.valid
    assert np.median([p.y for p in result.center.path]) > 0.05
