"""ROS-free tests for the published-message BEV panel."""

import array
import unittest
from types import SimpleNamespace

import numpy as np

from amet_perception import road_sem_view as view


def make_point(x, y):
    return SimpleNamespace(x=x, y=y)


def make_message(
    drivable_free=False,
    width=185,
    height=100,
    center_valid=False,
    center_path=(),
    left_valid=False,
    left_path=(),
    right_valid=False,
    right_path=(),
):
    """Build a duck-typed PlanningLaneResult with the fields the panel reads."""

    fill = view.DRIVABLE_FREE_VALUE if drivable_free else 100
    data = array.array("b", [fill] * (width * height))
    return SimpleNamespace(
        drivable_resolution_m=0.01,
        drivable_x_min_m=0.15,
        drivable_y_min_m=-0.50,
        drivable_width=width,
        drivable_height=height,
        drivable_data=data,
        white_left_valid=left_valid,
        white_left_heading_rad=0.0,
        white_left_path=list(left_path),
        white_right_valid=right_valid,
        white_right_heading_rad=0.0,
        white_right_path=list(right_path),
        white_center_valid=center_valid,
        white_center_heading_rad=0.25,
        white_center_path=list(center_path),
        white_line1_valid=False,
        white_line1_path=[],
        white_line2_valid=False,
        white_line2_path=[],
    )


def count_color(image, color):
    return int(np.count_nonzero(np.all(image == np.asarray(color), axis=2)))


class MetricToPixelTest(unittest.TestCase):
    def test_forward_is_up(self):
        _, near_row = view.metric_to_pixel(0.3, 0.0)
        _, far_row = view.metric_to_pixel(1.8, 0.0)
        self.assertLess(far_row, near_row)

    def test_left_is_left(self):
        left_column, _ = view.metric_to_pixel(1.0, 0.3)
        right_column, _ = view.metric_to_pixel(1.0, -0.3)
        self.assertLess(left_column, right_column)

    def test_origin_lateral_is_panel_centre(self):
        column, _ = view.metric_to_pixel(1.0, 0.0)
        self.assertEqual(column, view.VIEW_WIDTH_PX // 2)

    def test_view_scale_is_uniform(self):
        # 축척이 축마다 다르면 곡률이 왜곡돼 눈으로 판단할 수 없다.
        column_a, _ = view.metric_to_pixel(1.0, 0.0)
        column_b, _ = view.metric_to_pixel(1.0, 0.5)
        _, row_a = view.metric_to_pixel(1.0, 0.0)
        _, row_b = view.metric_to_pixel(1.5, 0.0)
        self.assertEqual(abs(column_b - column_a), abs(row_b - row_a))


class RenderPanelTest(unittest.TestCase):
    def test_shape_is_fixed(self):
        image = view.render_planning_message_bev(make_message())
        self.assertEqual(
            image.shape, (view.VIEW_HEIGHT_PX, view.VIEW_WIDTH_PX, 3)
        )

    def test_none_message_is_labelled_not_fatal(self):
        image = view.render_planning_message_bev(None)
        self.assertEqual(
            image.shape, (view.VIEW_HEIGHT_PX, view.VIEW_WIDTH_PX, 3)
        )
        self.assertEqual(count_color(image, view.DRIVABLE_COLOR), 0)

    def test_free_grid_is_painted(self):
        blocked = view.render_planning_message_bev(
            make_message(drivable_free=False)
        )
        free = view.render_planning_message_bev(make_message(drivable_free=True))
        self.assertEqual(count_color(blocked, view.DRIVABLE_COLOR), 0)
        self.assertGreater(count_color(free, view.DRIVABLE_COLOR), 1000)

    def test_valid_center_path_is_drawn(self):
        path = [make_point(0.3 + 0.1 * index, 0.0) for index in range(12)]
        drawn = view.render_planning_message_bev(
            make_message(center_valid=True, center_path=path)
        )
        self.assertGreater(count_color(drawn, view.CENTER_COLOR), 20)

    def test_invalid_center_path_is_not_drawn(self):
        # valid 가 False 인 경로를 그리면 판제가 안 쓰는 값을 그린 셈이 된다.
        path = [make_point(0.3 + 0.1 * index, 0.0) for index in range(12)]
        skipped = view.render_planning_message_bev(
            make_message(center_valid=False, center_path=path)
        )
        self.assertEqual(count_color(skipped, view.CENTER_COLOR), 0)

    def test_left_and_right_are_distinguishable(self):
        left = [make_point(0.3 + 0.1 * index, 0.35) for index in range(12)]
        right = [make_point(0.3 + 0.1 * index, -0.35) for index in range(12)]
        image = view.render_planning_message_bev(
            make_message(
                left_valid=True,
                left_path=left,
                right_valid=True,
                right_path=right,
            )
        )
        self.assertGreater(count_color(image, view.LEFT_COLOR), 20)
        self.assertGreater(count_color(image, view.RIGHT_COLOR), 20)

    def test_non_finite_points_are_skipped(self):
        path = [
            make_point(0.5, 0.0),
            make_point(float("nan"), 0.0),
            make_point(1.5, 0.0),
        ]
        image = view.render_planning_message_bev(
            make_message(center_valid=True, center_path=path)
        )
        self.assertGreater(count_color(image, view.CENTER_COLOR), 10)

    def test_mismatched_grid_size_is_ignored(self):
        message = make_message(drivable_free=True)
        message.drivable_width = 7
        image = view.render_planning_message_bev(message)
        self.assertEqual(count_color(image, view.DRIVABLE_COLOR), 0)

    def test_grid_orientation_matches_publisher_encoding(self):
        # index = y_index * width + x_index. 가까운 쪽(x_index 0) 한 열만 열어
        # 패널 아래쪽에 칠해지는지 본다 — 위/아래가 뒤집히면 여기서 잡힌다.
        message = make_message(drivable_free=False)
        width = message.drivable_width
        data = array.array("b", [100] * (width * message.drivable_height))
        for y_index in range(message.drivable_height):
            data[y_index * width + 0] = view.DRIVABLE_FREE_VALUE
        message.drivable_data = data
        image = view.render_planning_message_bev(message)
        painted_rows = np.where(
            np.any(np.all(image == np.asarray(view.DRIVABLE_COLOR), axis=2), axis=1)
        )[0]
        self.assertGreater(painted_rows.size, 0)
        self.assertGreater(painted_rows.min(), view.VIEW_HEIGHT_PX * 0.6)


if __name__ == "__main__":
    unittest.main()
