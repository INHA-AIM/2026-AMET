import math
import unittest

import camera_projection as cp


class TiltToPitchTest(unittest.TestCase):
    def test_matches_documented_worked_example(self):
        """opencv/bev.py 주석의 실측 예: joint -0.258631 rad -> pitch_down ~14.818deg."""
        pitch = cp.tilt_joint_to_pitch_down_rad(-0.258631)
        self.assertAlmostEqual(math.degrees(pitch), 14.818, places=2)

    def test_sign_flips(self):
        self.assertAlmostEqual(cp.tilt_joint_to_pitch_down_rad(0.1), -0.1)


class OpticalAxisGroundIntersectionTest(unittest.TestCase):
    """카메라 광축이 지면과 만나는 점은 정확히 이미지 정중앙(CX, CY)에 투영돼야 한다."""

    def test_ground_intersection_projects_to_image_center(self):
        theta = math.radians(14.818)
        cx, _, cz = cp.CAMERA_POSITION
        t = cz / math.sin(theta)
        ground_point = (cx + t * math.cos(theta), 0.0, 0.0)
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        pixel = cp.world_to_pixel(ground_point, vehicle_pose, theta)

        self.assertIsNotNone(pixel)
        self.assertAlmostEqual(pixel[0], cp.CX, places=6)
        self.assertAlmostEqual(pixel[1], cp.CY, places=6)

    def test_point_left_of_axis_projects_left_of_center(self):
        """차량 좌측(+Y)의 점은 픽셀 u 가 CX 보다 작아야 한다(광학 +X = base -Y)."""
        theta = math.radians(14.818)
        cx, _, cz = cp.CAMERA_POSITION
        t = cz / math.sin(theta)
        ground_point = (cx + t * math.cos(theta), 0.3, 0.0)
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        pixel = cp.world_to_pixel(ground_point, vehicle_pose, theta)

        self.assertIsNotNone(pixel)
        self.assertLess(pixel[0], cp.CX)


class BehindCameraTest(unittest.TestCase):
    def test_point_behind_vehicle_is_not_visible(self):
        theta = math.radians(14.818)
        world_point = (-5.0, 0.0, 0.0)
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        self.assertIsNone(cp.world_to_pixel(world_point, vehicle_pose, theta))


class VehiclePoseTransformTest(unittest.TestCase):
    def test_forward_axis_maps_to_base_plus_x(self):
        """차량이 world 에서 yaw 만큼 돌아 있으면, 그 전방 방향의 world 점은
        base 좌표에서 +X 축(전방)에 정확히 놓여야 한다."""
        vyaw = 0.7
        vehicle_pose = (2.0, -1.0, 0.0, vyaw)
        world_point = (
            2.0 + 3.0 * math.cos(vyaw),
            -1.0 + 3.0 * math.sin(vyaw),
            0.0,
        )
        base = cp.world_to_base(world_point, vehicle_pose)
        self.assertAlmostEqual(base[0], 3.0, places=9)
        self.assertAlmostEqual(base[1], 0.0, places=9)


class ObjectBboxTest(unittest.TestCase):
    def test_cone_directly_ahead_centers_horizontally(self):
        """차량 정면 y=0 에 있는 콘은 bbox 가 이미지 좌우 중심에 가까워야 한다."""
        theta = math.radians(14.818)
        pose = {"x": 1.5, "y": 0.0, "z": 0.19, "yaw": 0.0}
        size = {"x": 0.18, "y": 0.18, "z": 0.38}
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        bbox = cp.project_object_bbox(pose, size, vehicle_pose, theta)

        self.assertIsNotNone(bbox)
        u_min, v_min, u_max, v_max = bbox
        u_center = (u_min + u_max) / 2.0
        self.assertAlmostEqual(u_center, cp.CX, delta=1.0)
        self.assertLess(u_min, u_max)
        self.assertLess(v_min, v_max)

    def test_cone_far_away_makes_smaller_box(self):
        theta = math.radians(14.818)
        size = {"x": 0.18, "y": 0.18, "z": 0.38}
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        near = cp.project_object_bbox(
            {"x": 1.0, "y": 0.0, "z": 0.19, "yaw": 0.0}, size, vehicle_pose, theta
        )
        far = cp.project_object_bbox(
            {"x": 3.0, "y": 0.0, "z": 0.19, "yaw": 0.0}, size, vehicle_pose, theta
        )

        near_area = (near[2] - near[0]) * (near[3] - near[1])
        far_area = (far[2] - far[0]) * (far[3] - far[1])
        self.assertGreater(near_area, far_area)

    def test_object_far_behind_is_not_visible(self):
        theta = math.radians(14.818)
        pose = {"x": -5.0, "y": 0.0, "z": 0.19, "yaw": 0.0}
        size = {"x": 0.18, "y": 0.18, "z": 0.38}
        vehicle_pose = (0.0, 0.0, 0.0, 0.0)

        self.assertIsNone(cp.project_object_bbox(pose, size, vehicle_pose, theta))


class ClipBboxTest(unittest.TestCase):
    def test_fully_inside_unchanged(self):
        bbox = (10.0, 10.0, 100.0, 100.0)
        self.assertEqual(cp.clip_bbox_to_image(bbox), bbox)

    def test_partially_outside_is_clipped(self):
        bbox = (-50.0, -20.0, 100.0, 400.0)
        clipped = cp.clip_bbox_to_image(bbox, image_width=480, image_height=360)
        self.assertEqual(clipped, (0.0, 0.0, 100.0, 360.0))

    def test_fully_outside_returns_none(self):
        bbox = (500.0, 500.0, 600.0, 600.0)
        self.assertIsNone(cp.clip_bbox_to_image(bbox, image_width=480, image_height=360))


class BboxToYoloTest(unittest.TestCase):
    def test_known_values(self):
        bbox = (100.0, 50.0, 200.0, 150.0)
        x, y, w, h = cp.bbox_to_yolo(bbox, image_width=480, image_height=360)
        self.assertAlmostEqual(x, 150.0 / 480.0)
        self.assertAlmostEqual(y, 100.0 / 360.0)
        self.assertAlmostEqual(w, 100.0 / 480.0)
        self.assertAlmostEqual(h, 100.0 / 360.0)


if __name__ == "__main__":
    unittest.main()
