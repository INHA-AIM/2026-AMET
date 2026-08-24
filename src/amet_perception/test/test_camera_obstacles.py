import math
import unittest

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
        # Construct the lower pixel for a ground point 0.90 m ahead of the camera.
        relative_x = 0.90
        pitch = math.radians(15.0)
        optical_y = -math.sin(pitch) * relative_x + math.cos(pitch) * 0.14
        optical_z = math.cos(pitch) * relative_x + math.sin(pitch) * 0.14
        bottom_v = 180.0 + 200.0 * optical_y / optical_z
        obstacle, reason = self._project((230.0, bottom_v - 40.0, 250.0, bottom_v))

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
        obstacle, reason = self._project((230.0, 123.0, 250.0, 135.0))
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
