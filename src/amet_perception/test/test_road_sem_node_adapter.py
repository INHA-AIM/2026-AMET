import unittest
import math

import numpy as np
from sensor_msgs.msg import CompressedImage

from amet_perception.opencv import bev as lane_cv
from amet_perception.road_sem_core import BevGeometry, extract_road_corridor
from amet_perception.road_sem_node import RoadSemNode


class SemanticLaneAdapterTest(unittest.TestCase):
    def test_vehicle_camera_model_round_trips_ground_points(self):
        camera = lane_cv.CameraModel(
            fx=261.559, fy=261.559, cx=231.820, cy=169.603,
            pitch_down_rad=math.radians(15.6),
            x_m=0.1076, y_m=0.0, z_m=0.1430,
        )
        for expected in ((0.50, 0.0), (0.80, 0.20), (1.20, -0.25)):
            pixel = lane_cv.ground_to_pixel(*expected, camera)
            self.assertIsNotNone(pixel)
            recovered = lane_cv.pixel_to_ground(*pixel, camera)
            self.assertIsNotNone(recovered)
            self.assertAlmostEqual(recovered.x, expected[0], places=6)
            self.assertAlmostEqual(recovered.y, expected[1], places=6)

    def test_full_road_corridor_populates_all_five_paths_and_message(self):
        geometry = BevGeometry()
        drivable_bev = np.zeros((geometry.height, geometry.width), np.uint8)
        drivable_bev[:, 40:160] = 255

        boundary_result = RoadSemNode._make_semantic_lane_result(drivable_bev)

        self.assertTrue(boundary_result.left.valid)
        self.assertTrue(boundary_result.right.valid)
        self.assertTrue(boundary_result.center.valid)
        self.assertTrue(boundary_result.line1.valid)
        self.assertTrue(boundary_result.line2.valid)
        self.assertGreater(len(boundary_result.center.path), 2)

        yellow = lane_cv.LaneResult(
            valid=False,
            frame_sequence=17,
            path=[],
            has_corner=False,
            distance_to_corner_m=None,
            incoming_heading_rad=None,
            confidence=0.0,
            raw_centroid_count=0,
            accepted_centroid_count=0,
        )
        message = lane_cv.make_planning_lane_message(
            yellow,
            lane_cv.make_planning_drivable_data(drivable_bev),
            boundary_result,
        )
        self.assertEqual(message.frame_sequence, 17)
        self.assertTrue(message.white_center_valid)
        self.assertTrue(message.white_line1_valid)
        self.assertTrue(message.white_line2_valid)
        self.assertEqual(
            len(message.drivable_data),
            lane_cv.DRIVABLE_WIDTH * lane_cv.DRIVABLE_HEIGHT,
        )

    def test_compact_corridor_message_zero_fills_fixed_slots(self):
        geometry = BevGeometry()
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        bev[:, 40:160] = 255
        corridor = extract_road_corridor(
            bev,
            [(0.0, 0.0), (0.8, 0.0)],
            distances=(0.20, 0.35, 0.50, 0.70),
        )
        image = CompressedImage()
        image.header.stamp.sec = 123

        message = RoadSemNode._make_corridor_message(corridor, image, 42)

        self.assertTrue(message.valid)
        self.assertEqual(message.header.frame_id, "base_link")
        self.assertEqual(message.header.stamp.sec, 123)
        self.assertEqual(message.frame_sequence, 42)
        self.assertEqual(message.point_count, 4)
        self.assertEqual(len(message.center_points), 6)
        self.assertEqual(message.center_points[4].x, 0.0)
        self.assertEqual(message.left_clearance_m[5], 0.0)


if __name__ == "__main__":
    unittest.main()
