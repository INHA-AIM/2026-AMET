"""Pure-logic tests for the drivable-grid follower.

The cases are the failures measured on the bags, rebuilt as synthetic grids:
a road that runs off to one side, a band too thin to use, a frame with nothing
drivable at all, and an edge hidden by the camera's field of view rather than
closed by the road.
"""

import math
import unittest

import numpy as np

from amet_perception import road_follow_core as rf

RESOLUTION = 0.01
X_MIN, X_MAX = 0.15, 2.00
HALF_WIDTH = 0.85


def axes():
    xs = X_MIN + (np.arange(int(round((X_MAX - X_MIN) / RESOLUTION))) + 0.5) * RESOLUTION
    ys = -HALF_WIDTH + (np.arange(int(round(2 * HALF_WIDTH / RESOLUTION))) + 0.5) * RESOLUTION
    return ys, xs


def straight_road(ys, xs, centre_m=0.0, width_m=0.724):
    """A road of constant width, centred at ``centre_m`` for every x."""

    grid = np.zeros((len(ys), len(xs)), bool)
    inside = np.abs(ys - centre_m) <= width_m / 2.0
    grid[inside, :] = True
    return grid


class RowMidpointTest(unittest.TestCase):

    def test_finds_the_centre_of_a_centred_road(self):
        ys, xs = axes()
        offset = rf.row_midpoint_offset(straight_road(ys, xs), None, ys, xs, 0.80)
        self.assertAlmostEqual(offset, 0.0, delta=0.01)

    def test_follows_the_centre_when_the_road_is_offset(self):
        ys, xs = axes()
        offset = rf.row_midpoint_offset(straight_road(ys, xs, +0.30), None, ys, xs, 0.80)
        self.assertAlmostEqual(offset, 0.30, delta=0.02)

    def test_returns_nan_when_the_band_is_empty(self):
        ys, xs = axes()
        grid = np.zeros((len(ys), len(xs)), bool)
        self.assertTrue(math.isnan(rf.row_midpoint_offset(grid, None, ys, xs, 0.80)))

    def test_hidden_edge_is_rebuilt_from_the_road_width(self):
        """A road that leaves the frustum is not a road that ends there."""

        ys, xs = axes()
        grid = straight_road(ys, xs, +0.30)
        visible = np.ones_like(grid)
        visible[ys > 0.45] = False           # the camera cannot see past +0.45
        grid = grid & visible
        naive = rf.row_midpoint_offset(grid, None, ys, xs, 0.80)
        aware = rf.row_midpoint_offset(grid, visible, ys, xs, 0.80)
        # Clipping pulls the naive midpoint toward the middle of what is visible.
        self.assertLess(naive, 0.25)
        self.assertAlmostEqual(aware, 0.30, delta=0.05)

    def test_both_edges_hidden_contributes_nothing(self):
        ys, xs = axes()
        grid = straight_road(ys, xs)
        visible = np.zeros_like(grid)
        visible[np.abs(ys) < 0.20] = True     # road wider than the visible strip
        self.assertTrue(math.isnan(
            rf.row_midpoint_offset(grid & visible, visible, ys, xs, 0.80)))


class CentroidTest(unittest.TestCase):

    def test_points_at_the_side_the_road_is_on(self):
        ys, xs = axes()
        grid = np.zeros((len(ys), len(xs)), bool)
        grid[ys > 0.40, :] = True
        found = rf.visible_centroid(grid, ys, xs)
        self.assertIsNotNone(found)
        self.assertGreater(found[1], 0.40)

    def test_empty_grid_has_no_centroid(self):
        ys, xs = axes()
        self.assertIsNone(rf.visible_centroid(
            np.zeros((len(ys), len(xs)), bool), ys, xs))


class FollowTest(unittest.TestCase):

    def test_centred_road_steers_straight(self):
        ys, xs = axes()
        command = rf.follow(straight_road(ys, xs), ys, xs, rf.FollowState())
        self.assertEqual(command.state, "normal")
        self.assertAlmostEqual(command.steer_rad, 0.0, delta=math.radians(1.0))

    def test_offset_road_steers_toward_it(self):
        ys, xs = axes()
        left = rf.follow(straight_road(ys, xs, +0.25), ys, xs, rf.FollowState())
        right = rf.follow(straight_road(ys, xs, -0.25), ys, xs, rf.FollowState())
        self.assertGreater(left.steer_rad, 0.0)
        self.assertLess(right.steer_rad, 0.0)

    def test_steering_never_exceeds_the_vehicle_limit(self):
        ys, xs = axes()
        grid = straight_road(ys, xs, +0.80, width_m=0.2)
        command = rf.follow(grid, ys, xs, rf.FollowState())
        self.assertLessEqual(abs(command.steer_rad), rf.MAX_STEER_RAD + 1e-9)
        self.assertLessEqual(abs(command.curvature), rf.MAX_CURVATURE + 1e-9)

    def test_rate_limit_holds_a_jump_to_what_the_car_could_do(self):
        ys, xs = axes()
        state = rf.FollowState()
        rf.follow(straight_road(ys, xs, 0.0), ys, xs, state)
        before = state.offset_m
        rf.follow(straight_road(ys, xs, +0.60), ys, xs, state)
        self.assertLessEqual(abs(state.offset_m - before),
                             rf.rate_limit_m(rf.PRIMARY_LOOKAHEAD_M) + 1e-6)

    def test_falls_back_to_a_nearer_band(self):
        """Losing the far band must not mean losing the road."""

        ys, xs = axes()
        grid = straight_road(ys, xs)
        grid[:, xs > 0.55] = False           # nothing beyond 0.55 m
        command = rf.follow(grid, ys, xs, rf.FollowState())
        self.assertEqual(command.state, "near")
        self.assertLess(command.lookahead_m, rf.PRIMARY_LOOKAHEAD_M)

    def test_falls_back_to_the_centroid_and_steers_toward_road(self):
        ys, xs = axes()
        grid = np.zeros((len(ys), len(xs)), bool)
        # A patch of road off to the left, in no usable band.
        patch = (ys > 0.45)[:, None] & (xs > 1.30)[None, :]
        grid[patch] = True
        command = rf.follow(grid, ys, xs, rf.FollowState())
        self.assertEqual(command.state, "centroid")
        self.assertGreater(command.steer_rad, 0.0)
        self.assertGreater(command.speed_mps, 0.0)

    def test_nothing_drivable_holds_before_it_stops(self):
        """Stopping instantly is what deadlocked the car off-track."""

        ys, xs = axes()
        state = rf.FollowState()
        rf.follow(straight_road(ys, xs, +0.20), ys, xs, state)
        empty = np.zeros((len(ys), len(xs)), bool)
        first = rf.follow(empty, ys, xs, state)
        self.assertEqual(first.state, "lost")
        self.assertGreater(first.speed_mps, 0.0)
        for _ in range(int(rf.LOST_HOLD_SEC * rf.PERCEPTION_HZ) + 2):
            last = rf.follow(empty, ys, xs, state)
        self.assertEqual(last.state, "lost")
        self.assertEqual(last.speed_mps, 0.0)

    def test_recovers_once_the_road_comes_back(self):
        ys, xs = axes()
        state = rf.FollowState()
        empty = np.zeros((len(ys), len(xs)), bool)
        for _ in range(20):
            rf.follow(empty, ys, xs, state)
        command = rf.follow(straight_road(ys, xs), ys, xs, state)
        self.assertEqual(command.state, "normal")
        self.assertGreater(command.speed_mps, 0.0)

    def test_speed_drops_as_the_turn_tightens(self):
        ys, xs = axes()
        straight = rf.follow(straight_road(ys, xs), ys, xs, rf.FollowState())
        turning = rf.follow(straight_road(ys, xs, +0.35), ys, xs, rf.FollowState())
        self.assertLess(turning.speed_mps, straight.speed_mps)
        self.assertGreaterEqual(turning.speed_mps, rf.MIN_MPS)


class RateLimitTest(unittest.TestCase):

    def test_bound_grows_with_lookahead(self):
        self.assertLess(rf.rate_limit_m(0.4), rf.rate_limit_m(1.0))

    def test_bound_matches_the_vehicle_at_the_primary_lookahead(self):
        # v*dt + d*v*dt*kappa_max with v = 0.43 m/s at 15 Hz, d = 0.80 m.
        self.assertAlmostEqual(rf.rate_limit_m(0.80), 0.075, delta=0.002)


if __name__ == "__main__":
    unittest.main()
