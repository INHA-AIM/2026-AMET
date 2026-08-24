import math
import unittest

from amet_perception import camera_obstacles
from amet_perception.camera_obstacles import (
    CameraObstacle,
    CameraObstacleFilter,
    project_cone_bbox,
)


class CameraObstacleGeometryTest(unittest.TestCase):
    def _project(self, box, **overrides):
        params = dict(
            fx=200.0,
            fy=200.0,
            cx=240.0,
            cy=180.0,
            camera_height_m=0.14,
            pitch_down_rad=math.radians(15.0),
            camera_x_m=0.10,
            camera_y_m=0.0,
            physical_cone_radius_m=0.09,
            obstacle_radius_m=0.17,
            min_box_height_px=12.0,
            max_center_range_m=3.0,
        )
        params.update(overrides)
        return project_cone_bbox(box, 0.8, **params)

    def test_centre_ray_projects_forward_and_adds_cone_radius(self):
        """지면 가정 경로를 검사한다 — 기본값이 hybrid 라 명시해야 한다."""
        # Construct the lower pixel for a ground point 0.90 m ahead of the camera.
        relative_x = 0.90
        pitch = math.radians(15.0)
        optical_y = -math.sin(pitch) * relative_x + math.cos(pitch) * 0.14
        optical_z = math.cos(pitch) * relative_x + math.sin(pitch) * 0.14
        bottom_v = 180.0 + 200.0 * optical_y / optical_z
        obstacle, reason = self._project((230.0, bottom_v - 40.0, 250.0, bottom_v),
                                        range_mode="ground")

        self.assertEqual("accepted", reason)
        self.assertAlmostEqual(1.09, obstacle.x, places=5)
        self.assertAlmostEqual(0.0, obstacle.y, places=5)
        self.assertAlmostEqual(0.17, obstacle.radius)

    def test_left_image_detection_has_positive_vehicle_y_and_bearing(self):
        obstacle, reason = self._project((170.0, 210.0, 210.0, 250.0))
        self.assertEqual("accepted", reason)
        self.assertGreater(obstacle.y, 0.0)
        self.assertGreater(obstacle.bearing_rad, 0.0)

    def test_rejects_untrusted_range_and_small_box(self):
        obstacle, reason = self._project((230.0, 123.0, 250.0, 135.0), range_mode="ground")
        self.assertIsNone(obstacle)
        self.assertEqual("outside_trusted_range", reason)

        obstacle, reason = self._project((230.0, 220.0, 250.0, 225.0))
        self.assertIsNone(obstacle)
        self.assertEqual("box_too_small", reason)

class CameraObstacleFilterTest(unittest.TestCase):
    @staticmethod
    def _obstacle(x=1.0, y=0.1):
        return CameraObstacle(x=x, y=y, radius=0.17, confidence=0.8)

    def test_requires_confirmation_then_holds_one_miss(self):
        filt = CameraObstacleFilter(confirm_frames=2, hold_frames=1, match_distance_m=0.35)
        self.assertEqual([], filt.update([self._obstacle()]))

        published = filt.update([self._obstacle(1.02, 0.11)])
        self.assertEqual(1, len(published))
        self.assertEqual(0, published[0].missed_frames)

        held = filt.update([])
        self.assertEqual(1, len(held))
        self.assertEqual(1, held[0].missed_frames)
        self.assertEqual([], filt.update([]))

    def test_one_frame_false_positive_is_never_published(self):
        filt = CameraObstacleFilter(confirm_frames=2, hold_frames=1, match_distance_m=0.35)
        self.assertEqual([], filt.update([self._obstacle()]))
        self.assertEqual([], filt.update([]))

    def test_multiple_obstacles_are_sorted_near_to_far(self):
        filt = CameraObstacleFilter(confirm_frames=1)
        published = filt.update([self._obstacle(2.0, 0.0), self._obstacle(0.8, 0.0)])
        self.assertEqual([0.8, 2.0], [item.x for item in published])


if __name__ == "__main__":
    unittest.main()


# ── 각폭(width) 거리 모드 ────────────────────────────────────

WIDTH_KWARGS = dict(
    fx=201.39, fy=201.39, cx=240.0, cy=180.0,
    camera_height_m=0.1382, pitch_down_rad=math.radians(15.0),
    camera_x_m=0.1076, camera_y_m=0.0,
    physical_cone_radius_m=0.09, obstacle_radius_m=0.17,
    min_box_height_px=12.0, max_center_range_m=99.0,
)


def _project_cone_edges(distance_m, bearing_rad, fx=201.39, cx=240.0, radius_m=0.09):
    """반지름 ``radius_m`` 원기둥의 **접선 두 개**를 픽셀 열로. 실루엣과 같은 방식이다."""
    half = math.asin(radius_m / distance_m)
    return (cx + fx * math.tan(bearing_rad - half),
            cx + fx * math.tan(bearing_rad + half))


def test_width_mode_recovers_range_on_and_off_axis():
    """각폭 거리는 화면 가장자리에서도 맞아야 한다.

    같은 콘이 방위 30 deg 에서는 픽셀 폭이 1.3 배로 늘어난다. 그 늘어남을 거리로
    착각하면 가장자리 콘이 가깝게 보고된다.
    """
    for bearing_deg in (0.0, -30.0, 30.0):
        for distance in (0.8, 2.0, 4.0):
            bearing = math.radians(bearing_deg)
            x0, x1 = _project_cone_edges(distance, bearing)
            obstacle, reason = camera_obstacles.project_cone_bbox(
                (x0, 120.0, x1, 200.0), 0.9, range_mode="width", **WIDTH_KWARGS)
            assert obstacle is not None, reason
            # 카메라 원점 기준으로 되돌려 비교한다.
            rel_x = obstacle.x - WIDTH_KWARGS["camera_x_m"]
            rel_y = obstacle.y - WIDTH_KWARGS["camera_y_m"]
            assert abs(math.hypot(rel_x, rel_y) - distance) < 0.02, (bearing_deg, distance)


def test_width_mode_needs_no_footprint_correction():
    """각폭 거리는 **중심까지**다. 발밑->중심 보정을 또 더하면 안 된다."""
    x0, x1 = _project_cone_edges(2.0, 0.0)
    obstacle, _ = camera_obstacles.project_cone_bbox(
        (x0, 120.0, x1, 200.0), 0.9, range_mode="width", **WIDTH_KWARGS)
    rel = obstacle.x - WIDTH_KWARGS["camera_x_m"]
    assert abs(rel - 2.0) < 0.02
    assert abs(rel - (2.0 + WIDTH_KWARGS["physical_cone_radius_m"])) > 0.05


def test_width_mode_still_honours_the_range_gate():
    x0, x1 = _project_cone_edges(5.0, 0.0)
    kwargs = dict(WIDTH_KWARGS, max_center_range_m=3.0)
    obstacle, reason = camera_obstacles.project_cone_bbox(
        (x0, 120.0, x1, 200.0), 0.9, range_mode="width", **kwargs)
    assert obstacle is None
    assert reason == "outside_trusted_range"


def test_degenerate_span_is_rejected_not_infinite():
    """폭 0 인 박스에서 무한대 좌표가 새어나가면 판제가 그대로 먹는다."""
    obstacle, reason = camera_obstacles.project_cone_bbox(
        (240.0, 120.0, 240.0, 200.0), 0.9, range_mode="width", **WIDTH_KWARGS)
    assert obstacle is None
    assert reason in {"box_too_small", "degenerate_span"}


def test_hybrid_falls_back_to_ground_when_the_box_is_clipped():
    """화면 좌우에 닿은 박스는 실루엣이 잘려 각폭이 좁아진다.

    bag 실측에서 1 m 이내 검출의 **60%** 가 그렇게 잘린다(1~2 m 는 0%). 잘린 폭을
    그대로 쓰면 가까운 콘이 멀리 있다고 보고된다 — 회피가 늦는다.
    """
    kwargs = dict(WIDTH_KWARGS, max_center_range_m=99.0)
    # 왼쪽 끝에 붙은 박스
    clipped = (0.0, 150.0, 60.0, 260.0)
    hybrid, _ = camera_obstacles.project_cone_bbox(clipped, 0.9, range_mode="hybrid", **kwargs)
    ground, _ = camera_obstacles.project_cone_bbox(clipped, 0.9, range_mode="ground", **kwargs)
    width, _ = camera_obstacles.project_cone_bbox(clipped, 0.9, range_mode="width", **kwargs)
    assert hybrid is not None and ground is not None and width is not None
    assert abs(hybrid.range_m - ground.range_m) < 1e-9
    assert width.range_m > ground.range_m          # 잘린 폭은 거리를 부풀린다


def test_hybrid_uses_width_when_the_box_is_whole():
    kwargs = dict(WIDTH_KWARGS, max_center_range_m=99.0)
    x0, x1 = _project_cone_edges(2.5, 0.0)
    whole = (x0, 150.0, x1, 200.0)
    hybrid, _ = camera_obstacles.project_cone_bbox(whole, 0.9, range_mode="hybrid", **kwargs)
    width, _ = camera_obstacles.project_cone_bbox(whole, 0.9, range_mode="width", **kwargs)
    assert abs(hybrid.range_m - width.range_m) < 1e-9
