import math
import unittest

import cv2
import numpy as np

from amet_perception.road_sem_core import (
    BevGeometry,
    boundary_error_samples,
    build_metric_bev_map,
    extract_road_corridor,
    Pose2D,
    keep_vehicle_connected,
    metric_to_bev_index,
    restore_crop_mask,
    semantic_boundary_points,
    propagate_road_corridor,
    surface_target_from_bev,
    stabilize_road_corridor,
    validate_drivable_bev,
    yellow_path_corridor_bev,
)


class MaskPostprocessTest(unittest.TestCase):
    def test_restore_and_connected_component(self):
        crop = np.zeros((192, 320), np.uint8)
        crop[80:, 80:240] = 1
        full = restore_crop_mask(crop, 72)
        self.assertEqual(full.shape, (360, 480))
        self.assertEqual(np.count_nonzero(full[:72]), 0)
        connected = keep_vehicle_connected(full)
        self.assertGreater(np.count_nonzero(connected), 0)

    def test_disconnected_top_blob_is_removed(self):
        mask = np.zeros((360, 480), np.uint8)
        mask[300:, 100:380] = 255
        mask[50:100, 10:60] = 255
        connected = keep_vehicle_connected(mask)
        self.assertEqual(np.count_nonzero(connected[50:100, 10:60]), 0)

    def test_largest_visible_road_survives_when_vehicle_seed_is_off_track(self):
        mask = np.zeros((360, 480), np.uint8)
        mask[100:220, 40:440] = 255
        connected = keep_vehicle_connected(mask)
        np.testing.assert_array_equal(connected, mask)

    def test_unseeded_noise_still_returns_empty(self):
        mask = np.zeros((360, 480), np.uint8)
        mask[100:105, 40:45] = 255
        connected = keep_vehicle_connected(mask)
        self.assertEqual(np.count_nonzero(connected), 0)


class BevTest(unittest.TestCase):
    def test_map_shape_and_plausible_width(self):
        geometry = BevGeometry()
        map_x, map_y = build_metric_bev_map(
            201.39, 201.39, 240.0, 180.0, 0.1076, 0.1384, math.radians(15.0)
        )
        self.assertEqual(map_x.shape, (geometry.height, geometry.width))
        self.assertEqual(map_y.shape, map_x.shape)
        bev = np.zeros_like(map_x, dtype=np.uint8)
        bev[:, 30:170] = 255
        valid, reason, _ = validate_drivable_bev(bev)
        self.assertTrue(valid, reason)

    def test_boundary_errors_report_outward_expansion(self):
        truth = np.zeros((370, 200), np.uint8)
        pred = np.zeros_like(truth)
        truth[:, 60:140] = 255
        pred[:, 50:150] = 255
        samples = boundary_error_samples(pred, truth)
        self.assertTrue(samples)
        self.assertTrue(all(item["left_outward_m"] > 0 for item in samples))
        self.assertTrue(all(item["right_outward_m"] > 0 for item in samples))

    def test_semantic_boundaries_ignore_interior_cone_hole(self):
        geometry = BevGeometry()
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        bev[:, 40:160] = 255
        bev[100:180, 92:108] = 0

        points = semantic_boundary_points(bev)

        self.assertEqual(len(points["left"]), geometry.height // 2)
        self.assertEqual(len(points["right"]), geometry.height // 2)
        self.assertTrue(all(abs(y - 0.2975) < 1e-9 for _x, y in points["left"]))
        self.assertTrue(all(abs(y + 0.2975) < 1e-9 for _x, y in points["right"]))

    def test_semantic_boundary_at_bev_crop_edge_is_not_reported(self):
        geometry = BevGeometry()
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        bev[:, :140] = 255

        points = semantic_boundary_points(bev)

        self.assertEqual(points["left"], [])
        self.assertGreater(len(points["right"]), 0)

    def test_semantic_boundary_rejects_narrow_fragments(self):
        geometry = BevGeometry()
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        bev[:, 80:110] = 255

        points = semantic_boundary_points(bev)

        self.assertEqual(points, {"left": [], "right": []})


class RoadCorridorTest(unittest.TestCase):
    @staticmethod
    def straight_bev(left_y=0.30, right_y=-0.30):
        geometry = BevGeometry()
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        first = int(round((geometry.y_max_m - left_y) / geometry.resolution_m))
        last = int(round((geometry.y_max_m - right_y) / geometry.resolution_m))
        bev[:, first:last] = 255
        return bev

    def test_straight_corridor_has_six_ordered_metric_points(self):
        bev = self.straight_bev()
        yellow = [(0.0, 0.0), (1.3, 0.0)]

        result = extract_road_corridor(bev, yellow, lane_confidence=1.0)

        self.assertTrue(result.valid)
        self.assertEqual(len(result.points), 6)
        self.assertEqual(result.source_flags, 3)
        self.assertEqual([round(point.x, 2) for point in result.points],
                         [0.20, 0.35, 0.50, 0.70, 0.95, 1.20])
        self.assertTrue(all(abs(point.y) < 0.01 for point in result.points))
        self.assertTrue(all(point.left_clearance_m > 0.28 for point in result.points))
        self.assertTrue(all(point.right_clearance_m > 0.28 for point in result.points))

    def test_large_yellow_disagreement_uses_road_midpoint_and_lowers_confidence(self):
        bev = self.straight_bev()
        centred = extract_road_corridor(bev, [(0.0, 0.0), (1.3, 0.0)])
        shifted = extract_road_corridor(bev, [(0.0, 0.20), (1.3, 0.20)])

        self.assertTrue(shifted.valid)
        self.assertTrue(all(abs(point.y) < 0.01 for point in shifted.points))
        self.assertLess(shifted.confidence, centred.confidence)

    def test_short_yellow_uses_low_confidence_road_only_recovery(self):
        result = extract_road_corridor(
            self.straight_bev(), [(0.0, 0.0), (0.4, 0.0)]
        )

        self.assertTrue(result.valid)
        self.assertEqual(len(result.points), 6)
        self.assertEqual(result.source_flags, 1)
        self.assertLess(result.confidence, 0.5)
        self.assertTrue(result.surface_target_valid)
        self.assertGreater(result.surface_target[0], 0.15)

    def test_no_road_and_no_yellow_remains_invalid(self):
        geometry = BevGeometry()
        result = extract_road_corridor(
            np.zeros((geometry.height, geometry.width), np.uint8), []
        )

        self.assertFalse(result.valid)
        self.assertFalse(result.surface_target_valid)

    def test_surface_target_is_bottom_weighted(self):
        geometry = BevGeometry()
        bev = self.straight_bev()
        # Far half bends left; near rows stay centred.
        far_rows = np.arange(0, int(geometry.height * 0.45))
        bev[far_rows] = 0
        bev[far_rows, 20:140] = 255
        valid, target = surface_target_from_bev(bev)

        self.assertTrue(valid)
        self.assertLess(abs(target[1]), 0.08)

    def test_yellow_band_fallback_generates_valid_low_confidence_corridor(self):
        yellow = [(0.0, 0.0), (0.6, 0.04), (1.3, 0.10)]
        fallback = yellow_path_corridor_bev(yellow, lane_width_m=0.55)
        result = extract_road_corridor(
            fallback, yellow, lane_confidence=0.8, cv_fallback=True
        )

        self.assertTrue(result.valid)
        self.assertEqual(result.source_flags, 7)
        self.assertLess(result.confidence, 0.8)

    def test_temporal_filter_compensates_forward_odometry_before_ema(self):
        current = extract_road_corridor(
            self.straight_bev(left_y=0.38, right_y=-0.22),
            [(0.0, 0.08), (1.3, 0.08)],
        )
        previous = extract_road_corridor(
            self.straight_bev(), [(0.0, 0.0), (1.3, 0.0)]
        )
        filtered = stabilize_road_corridor(
            current, previous,
            Pose2D(0.10, 0.0, 0.0), Pose2D(0.0, 0.0, 0.0), alpha=0.7,
        )

        self.assertTrue(filtered.valid)
        predicted = np.array((previous.points[0].x - 0.10, previous.points[0].y))
        filtered_xy = np.array((filtered.points[0].x, filtered.points[0].y))
        self.assertLessEqual(np.linalg.norm(filtered_xy - predicted), 0.7 * 0.07 + 1e-9)
        self.assertGreater(filtered.points[0].x, predicted[0])
        self.assertLess(filtered.points[0].x, current.points[0].x)
        self.assertLess(filtered.points[0].y, current.points[0].y)

    def test_short_dropout_is_propagated_in_current_vehicle_frame(self):
        previous = extract_road_corridor(
            self.straight_bev(), [(0.0, 0.0), (1.3, 0.0)]
        )

        propagated = propagate_road_corridor(
            previous,
            Pose2D(0.10, 0.0, 0.0),
            Pose2D(0.0, 0.0, 0.0),
        )

        self.assertIsNotNone(propagated)
        self.assertTrue(propagated.valid)
        self.assertAlmostEqual(
            propagated.points[0].x, previous.points[0].x - 0.10, places=6
        )
        self.assertLess(propagated.confidence, previous.confidence)

    def test_dropout_propagation_rejects_an_odom_jump(self):
        previous = extract_road_corridor(
            self.straight_bev(), [(0.0, 0.0), (1.3, 0.0)]
        )
        self.assertIsNone(propagate_road_corridor(
            previous, Pose2D(1.0, 0.0, 0.0), Pose2D(0.0, 0.0, 0.0)
        ))

    def test_curved_road_only_offsets_outer_boundaries_along_local_normal(self):
        geometry = BevGeometry()
        # Extend behind/ahead of the BEV so raster crop edges are not mistaken
        # for physical outer boundaries.
        curve_x = np.linspace(-0.60, 1.60, 400)
        curve_y = 0.18 * curve_x**2
        derivative = 0.36 * curve_x
        normals = np.column_stack((-derivative, np.ones_like(derivative)))
        normals /= np.linalg.norm(normals, axis=1, keepdims=True)
        centre = np.column_stack((curve_x, curve_y))
        left = centre + 0.35 * normals
        right = centre - 0.35 * normals
        polygon = np.vstack((left, right[::-1]))
        rows, columns = metric_to_bev_index(polygon[:, 0], polygon[:, 1], geometry)
        bev = np.zeros((geometry.height, geometry.width), np.uint8)
        cv2.fillPoly(bev, [np.column_stack((columns, rows)).astype(np.int32)], 255)

        result = extract_road_corridor(bev, [])

        self.assertTrue(result.valid)
        self.assertGreaterEqual(len(result.points), 4)
        errors = [
            np.min(np.linalg.norm(centre - np.array((point.x, point.y)), axis=1))
            for point in result.points
        ]
        self.assertLess(max(errors), 0.040)
        self.assertTrue(all(point.left_clearance_m > 0.30 for point in result.points))
        self.assertTrue(all(point.right_clearance_m > 0.30 for point in result.points))


if __name__ == "__main__":
    unittest.main()
