import math
import unittest

import numpy as np

from amet_perception.road_sem_core import (
    BevGeometry,
    boundary_error_samples,
    build_metric_bev_map,
    encode_drivable_grid_values,
    keep_vehicle_connected,
    restore_crop_mask,
    validate_drivable_bev,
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
        geometry = BevGeometry()
        truth = np.zeros((geometry.height, geometry.width), np.uint8)
        pred = np.zeros_like(truth)
        centre = geometry.width // 2
        truth[:, centre - 40:centre + 40] = 255
        pred[:, centre - 50:centre + 50] = 255
        samples = boundary_error_samples(pred, truth)
        self.assertTrue(samples)
        self.assertTrue(all(item["left_outward_m"] > 0 for item in samples))
        self.assertTrue(all(item["right_outward_m"] > 0 for item in samples))

    def test_drivable_grid_preserves_camera_unknown(self):
        # BEV rows: far->near; columns: left->right.
        drivable = np.array([[255, 0], [0, 255]], dtype=np.uint8)
        visible = np.array([[255, 255], [0, 255]], dtype=np.uint8)
        values = encode_drivable_grid_values(drivable, visible, 2, 2)
        # Vehicle grid rows: right->left; columns: near->far.
        np.testing.assert_array_equal(
            values,
            np.array([[0, 100], [-1, 0]], dtype=np.int8),
        )


if __name__ == "__main__":
    unittest.main()
