"""Protect the final vehicle projection and fail on partial configurations."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from amet_perception import road_boundary
from amet_perception.opencv import bev
from amet_perception.road_sem_node import apply_vehicle_calibration


ROOT = Path(__file__).resolve().parents[3]
VEHICLE = yaml.safe_load((ROOT / "config/vehicle/road_sem.yaml").read_text())[
    "amet_road_sem"]["ros__parameters"]


def configure(values):
    apply_vehicle_calibration(
        lambda name, default: SimpleNamespace(value=values.get(name, default)))


@pytest.mark.parametrize("name", [key for key in VEHICLE if key.startswith("bev_")])
def test_missing_vehicle_value_never_inherits_sim_geometry(name):
    values = VEHICLE.copy()
    del values[name]
    with pytest.raises(ValueError, match=name):
        configure(values)


def test_vehicle_projection_and_explicit_camera_origin():
    intrinsics = bev.FX, bev.FY, bev.CX, bev.CY
    pitch, x, y, z = bev.CAMERA_PITCH_DOWN_DEG, *bev.CAMERA_POSITION
    half_width = bev.BEV_Y_MAX
    try:
        configure(VEHICLE)
        assert (bev.FX, bev.FY, bev.CX, bev.CY) == (261.559, 261.559, 231.82, 169.603)
        assert (bev.CAMERA_PITCH_DOWN_DEG, bev.BEV_Y_MAX) == (15.6, 1.10)
        np.testing.assert_allclose(bev.CAMERA_POSITION, (0.107583, 0, 0.143))
        pixel = bev.ground_to_pixel(0.8, 0.2)
        configure(dict(VEHICLE, bev_camera_x_m=0.117583, bev_camera_y_m=-0.03))
        np.testing.assert_allclose(road_boundary.pixel_to_ground(*pixel), (0.81, 0.17))
        point = bev.pixel_to_ground(*pixel)
        np.testing.assert_allclose((point.x, point.y), (0.81, 0.17))
    finally:
        bev.apply_camera_intrinsics(*intrinsics)
        bev.apply_camera_pose(pitch, z, x_m=x, y_m=y)
        bev.apply_bev_extent(half_width)
