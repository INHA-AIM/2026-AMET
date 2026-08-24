"""Unit tests for canonical road source layers and dataset derivation."""

import math
import unittest

import cv2
import numpy as np

from road_label_geometry import (
    RouteGeometry,
    build_source_layers,
    derive_binary_mask,
    derive_multiclass_mask,
    diversity_key,
    keep_largest_component,
    local_route_segment_indices,
    project_route_bands,
    route_frame_metrics,
    select_boundary_white,
    snap_road_to_visible_boundaries,
    visible_boundary_alignment_errors,
)


def straight_route():
    center = np.array([(x, 0.0) for x in np.linspace(-1.0, 4.0, 51)])
    inner = center + np.array((0.0, 0.35))
    outer = center - np.array((0.0, 0.35))
    return RouteGeometry("test", center, inner, outer)


class ProjectionTest(unittest.TestCase):
    def test_local_arc_excludes_most_of_closed_route(self):
        angles = np.linspace(0.0, 2.0 * math.pi, 121, endpoint=False)
        center = np.column_stack((3.0 * np.cos(angles), 2.0 * np.sin(angles)))
        radial = center / np.linalg.norm(center, axis=1, keepdims=True)
        route = RouteGeometry("loop", center, center - radial * 0.35, center + radial * 0.35)
        selected = local_route_segment_indices(
            route, (3.0, 0.0, 0.0, math.pi / 2.0), behind_m=0.5, ahead_m=2.0
        )
        self.assertGreater(len(selected), 5)
        self.assertLess(len(selected), len(route.center) // 2)

    def test_straight_track_projects_in_front_of_vehicle(self):
        route = straight_route()
        masks = project_route_bands(route, (0.0, 0.0, 0.0, 0.0), math.radians(15.0))
        self.assertEqual(masks["road_geometry"].shape, (360, 480))
        self.assertGreater(np.count_nonzero(masks["road_geometry"]), 1000)
        self.assertEqual(int(masks["road_geometry"][350, 240]), 255)
        self.assertGreater(np.count_nonzero(masks["crop_relevant_road"]), 0)
        self.assertEqual(
            np.count_nonzero(masks["road_geometry"] & masks["untrusted_route_ignore"]), 0
        )
        self.assertGreater(np.count_nonzero(masks["untrusted_route_ignore"]), 0)

    def test_colour_proposals_are_restricted_to_route_bands(self):
        route = straight_route()
        projected = project_route_bands(route, (0.0, 0.0, 0.0, 0.0), math.radians(15.0))
        image = np.zeros((360, 480, 3), dtype=np.uint8)
        image[:] = (80, 60, 45)
        image[projected["center_search"] > 0] = (0, 170, 255)
        image[projected["boundary_search"] > 0] = (235, 235, 235)
        layers = build_source_layers(image, projected)
        self.assertGreater(np.count_nonzero(layers["center_marking_yellow"]), 0)
        self.assertGreater(np.count_nonzero(layers["outer_boundary_white"]), 0)
        for name in ("center_marking_yellow", "outer_boundary_white"):
            self.assertEqual(np.count_nonzero((layers[name] > 0) & (layers["road_full"] == 0)), 0)


class DerivationTest(unittest.TestCase):
    def test_boundary_white_rejects_interior_and_remote_runs(self):
        road = np.zeros((2, 100), np.uint8)
        road[:, 10:91] = 255
        candidates = np.zeros_like(road)
        candidates[:, 7:13] = 255
        candidates[:, 45:55] = 255
        candidates[:, 88:94] = 255
        candidates[:, 97:100] = 255
        selected = select_boundary_white(road, candidates, max_snap_px=12)
        self.assertEqual(np.count_nonzero(selected[:, 7:13]), 12)
        self.assertEqual(np.count_nonzero(selected[:, 88:94]), 12)
        self.assertEqual(np.count_nonzero(selected[:, 45:55]), 0)
        self.assertEqual(np.count_nonzero(selected[:, 97:100]), 0)

    def test_largest_component_removes_remote_island(self):
        mask = np.zeros((40, 60), np.uint8)
        mask[10:40, 15:45] = 255
        mask[2:5, 2:7] = 255
        cleaned = keep_largest_component(mask)
        self.assertEqual(np.count_nonzero(cleaned), 900)
        self.assertEqual(int(cleaned[3, 3]), 0)

    def test_visible_white_edge_trims_small_geometry_overshoot(self):
        road = np.zeros((4, 40), np.uint8)
        road[:, 4:36] = 255
        white = np.zeros_like(road)
        white[:, 8:11] = 255
        white[:, 30:33] = 255
        snapped = snap_road_to_visible_boundaries(road, white, max_snap_px=8)
        self.assertEqual(np.flatnonzero(snapped[2]).tolist(), list(range(8, 33)))

    def test_visible_boundary_metric_reports_both_edges(self):
        road = np.zeros((360, 480), np.uint8)
        road[150:, 80:401] = 255
        white = np.zeros_like(road)
        white[150:, 83:88] = 255
        white[150:, 394:398] = 255
        self.assertEqual(visible_boundary_alignment_errors(road, white), [3, 3, 3, 3, 3, 3])

    def test_interior_white_cannot_move_a_distant_boundary(self):
        road = np.zeros((2, 100), np.uint8)
        road[:, 5:95] = 255
        white = np.zeros_like(road)
        white[:, 45:55] = 255
        snapped = snap_road_to_visible_boundaries(road, white, max_snap_px=10)
        np.testing.assert_array_equal(snapped, road)

    def test_one_horizon_boundary_does_not_collapse_narrow_road(self):
        road = np.zeros((2, 40), np.uint8)
        road[:, 10:31] = 255
        white = np.zeros_like(road)
        white[:, 12:15] = 255
        snapped = snap_road_to_visible_boundaries(road, white, max_snap_px=20)
        self.assertEqual(int(np.flatnonzero(snapped[0]).max()), 30)

    def test_binary_and_multiclass_keep_expected_semantics(self):
        road = np.zeros((8, 8), np.uint8)
        road[1:7, 1:7] = 255
        yellow = np.zeros_like(road)
        yellow[2:6, 3] = 255
        white = np.zeros_like(road)
        white[1:7, 1] = 255
        ignore = np.zeros_like(road)
        ignore[4, 4] = 255

        binary = derive_binary_mask(road, ignore)
        multi = derive_multiclass_mask(road, yellow, white, ignore)
        self.assertEqual(set(np.unique(binary)), {0, 1, 255})
        self.assertEqual(multi[3, 3], 2)
        self.assertEqual(multi[3, 1], 3)
        self.assertEqual(multi[3, 4], 1)
        self.assertEqual(multi[4, 4], 255)
        reconstructed = np.isin(multi, (1, 2, 3))
        expected = (road > 0) & (ignore == 0)
        np.testing.assert_array_equal(reconstructed, expected)


class DiversityTest(unittest.TestCase):
    def test_metrics_and_bins_change_with_lateral_pose(self):
        route = straight_route()
        first = route_frame_metrics(route, (1.0, 0.0, 0.0, 0.0))
        second = route_frame_metrics(route, (1.0, 0.11, 0.0, 0.0))
        self.assertNotEqual(diversity_key(first), diversity_key(second))
        self.assertAlmostEqual(first["heading_error_rad"], 0.0, places=6)
        self.assertAlmostEqual(first["route_progress_m"], 2.0, places=6)


if __name__ == "__main__":
    unittest.main()
