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
    boundary_row_steps,
    fit_road_to_surface,
    rendered_road_surface,
    select_boundary_white,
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
        # The centre dash is painted on the road, so it must lie inside it.
        self.assertEqual(
            np.count_nonzero((layers["center_marking_yellow"] > 0) & (layers["road_full"] == 0)), 0
        )
        # The white edge line is its own layer and is no longer merged in.
        self.assertGreater(
            np.count_nonzero((layers["outer_boundary_white"] > 0) & (layers["road_full"] == 0)), 0
        )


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

    def test_projection_overshoot_onto_grass_is_trimmed(self):
        road = np.zeros((4, 200), np.uint8)
        road[:, 40:161] = 255
        grass = np.zeros_like(road)
        grass[:, :48] = 255               # projection overshoots by 8 px each side
        grass[:, 153:] = 255
        fitted = fit_road_to_surface(road, grass)
        self.assertEqual(np.flatnonzero(fitted[2]).tolist(), list(range(48, 153)))

    def test_nothing_is_trimmed_where_there_is_no_grass(self):
        """A cone or a shadow on the lane is not grass, so it must not trim."""
        road = np.zeros((2, 100), np.uint8)
        road[:, 20:71] = 255
        np.testing.assert_array_equal(fit_road_to_surface(road, np.zeros_like(road)), road)

    def test_trim_is_capped_as_a_fraction_of_road_width(self):
        """A partly wrong segmentation must not eat the lane.

        A row that is *entirely* verge is a different case and is dropped
        outright -- see ``test_a_row_that_is_mostly_grass_is_dropped_entirely``.
        """
        road = np.zeros((2, 400), np.uint8)
        road[:, 100:141] = 255            # 41 px wide -> cap is 0.25 * 41 = 10 px
        grass = np.zeros_like(road)
        grass[:, :120] = 255              # half the span, below the reject fraction
        fitted = fit_road_to_surface(road, grass)
        columns = np.flatnonzero(fitted[0])
        self.assertEqual(int(columns.min()), 110)
        self.assertEqual(int(columns.max()), 140)

    def test_a_row_that_is_mostly_grass_is_dropped_entirely(self):
        """Off-track frames put the whole projected polygon on the verge."""
        road = np.zeros((2, 200), np.uint8)
        road[:, 60:141] = 255
        grass = np.zeros_like(road)
        grass[:, 55:150] = 255            # the projection missed the road entirely
        self.assertEqual(int(fit_road_to_surface(road, grass).sum()), 0)

    def test_a_row_only_overshooting_is_trimmed_not_dropped(self):
        road = np.zeros((2, 200), np.uint8)
        road[:, 60:141] = 255
        grass = np.zeros_like(road)
        grass[:, :68] = 255               # 8 px of overshoot, the rest is road
        fitted = fit_road_to_surface(road, grass)
        self.assertEqual(np.flatnonzero(fitted[0]).tolist(), list(range(68, 141)))

    def test_interior_grass_cannot_split_the_lane(self):
        """Only the outermost columns move, so the centre is never touched."""
        road = np.zeros((2, 200), np.uint8)
        road[:, 60:141] = 255
        grass = np.zeros_like(road)
        grass[:, 95:106] = 255            # a false positive in mid-lane
        np.testing.assert_array_equal(fit_road_to_surface(road, grass), road)

    def test_row_steps_detect_a_one_row_boundary_jump(self):
        """This is the spike the overlays showed; the audit has to see it."""
        smooth = np.zeros((14, 200), np.uint8)
        for row in range(14):
            smooth[row, 80 - 2 * row : 120 + 2 * row] = 255
        self.assertLess(max(boundary_row_steps(smooth)), 0.06)

        spiked = smooth.copy()
        spiked[10, 120:170] = 255
        self.assertGreater(max(boundary_row_steps(spiked)), 0.3)

    def test_row_steps_are_scale_free(self):
        """A far, narrow road and a near, wide one must score the same."""
        def wedge(width, jump):
            mask = np.zeros((10, 600), np.uint8)
            for row in range(9):
                mask[row, 300 - width // 2 : 300 + width // 2] = 255
            mask[9, 300 - width // 2 : 300 + width // 2 + jump] = 255
            return max(boundary_row_steps(mask))
        self.assertAlmostEqual(wedge(90, 20), wedge(450, 100), places=1)

    def test_rendered_surface_marks_grass_and_not_the_road(self):
        image = np.zeros((10, 60, 3), dtype=np.uint8)
        image[:] = (80, 60, 45)                 # asphalt
        image[:, 40:] = (90, 160, 155)          # grass verge
        off_road = rendered_road_surface(image)
        self.assertEqual(int(off_road[5, 20]), 0)
        self.assertEqual(int(off_road[5, 50]), 255)

    def test_visible_boundary_metric_measures_the_raw_projection(self):
        """It must compare against the paint, not against its own output."""
        geometry = np.zeros((360, 480), np.uint8)
        geometry[150:, 80:401] = 255
        paint = np.zeros_like(geometry)
        paint[150:, 83:88] = 255
        paint[150:, 394:398] = 255
        self.assertEqual(visible_boundary_alignment_errors(geometry, paint), [3, 3] * 6)

    def test_visible_boundary_metric_can_actually_fail(self):
        """The old version compared road_full with the mask OR-ed into it."""
        geometry = np.zeros((360, 480), np.uint8)
        geometry[150:, 80:401] = 255
        paint = np.zeros_like(geometry)
        paint[150:, 95:100] = 255
        paint[150:, 382:386] = 255
        self.assertEqual(visible_boundary_alignment_errors(geometry, paint), [15, 15] * 6)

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
