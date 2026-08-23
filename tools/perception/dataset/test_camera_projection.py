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
        """여러 틸트 각도에서 성립해야 한다.

        광학 중심이 틸트축에서 33 mm 떨어져 있어 각도마다 위치가 달라진다. 위치를 고정하고
        각도만 돌리면 이 불변식이 15deg 부근에서만 성립하고 다른 각도에서 조용히 깨진다.
        """
        for deg in (0.0, 10.0, 14.818, 15.0, 20.0, 25.0):
            with self.subTest(tilt_deg=deg):
                theta = math.radians(deg)
                cx, _, cz = cp.camera_position_for_pitch(theta)
                if deg == 0.0:
                    # 광축이 지면과 만나지 않는다. 대신 정면 무한원이 중앙에 오는지 본다.
                    pixel = cp.world_to_pixel((1e6, 0.0, cz), (0.0, 0.0, 0.0, 0.0), theta)
                else:
                    t = cz / math.sin(theta)
                    pixel = cp.world_to_pixel((cx + t * math.cos(theta), 0.0, 0.0),
                                              (0.0, 0.0, 0.0, 0.0), theta)
                self.assertIsNotNone(pixel)
                self.assertAlmostEqual(pixel[0], cp.CX, places=6)
                self.assertAlmostEqual(pixel[1], cp.CY, places=6)

    def test_camera_position_follows_tilt(self):
        """틸트하면 광학 중심이 호를 그린다 — 고정 상수로 두면 각도를 바꿀 때 틀어진다."""
        p0 = cp.camera_position_for_pitch(0.0)
        p15 = cp.camera_position_for_pitch(math.radians(15.0))
        p20 = cp.camera_position_for_pitch(math.radians(20.0))
        self.assertAlmostEqual(p0[2] - p15[2], 0.008242, places=5, msg="0->15deg 에서 8.2 mm 내려간다")
        self.assertLess(p20[2], p15[2], "더 숙이면 더 내려간다")
        self.assertGreater(p20[0], p15[0], "더 숙이면 조금 앞으로 나온다")
        # 틸트축에서의 거리는 보존된다 (회전이므로)
        for p in (p0, p15, p20):
            r = math.hypot(p[0] - cp.CAMERA_TILT_PIVOT[0], p[2] - cp.CAMERA_TILT_PIVOT[2])
            self.assertAlmostEqual(r, math.hypot(*cp.CAMERA_TILT_ARM[::2]), places=9)

    def test_legacy_constant_was_derived_at_14_818deg(self):
        """예전 상수가 **어느 각도의 값이었는지** 못 박아 둔다.

        bev.py 주석의 14.818deg(joint -0.258631)에서 마이크로미터 단위로 일치한다.
        우리 수집 데이터는 15.182deg 라 0.2 mm(1 m 에서 0.04 px) 어긋나 있었다 — 무시할
        수준이지만, "이 상수는 모든 각도에 쓸 수 있다"는 오해를 막기 위한 기록이다.
        """
        p = cp.camera_position_for_pitch(math.radians(14.818))
        self.assertAlmostEqual(p[0], cp.CAMERA_POSITION[0], places=6)
        self.assertAlmostEqual(p[2], cp.CAMERA_POSITION[2], places=6)

        used = cp.camera_position_for_pitch(math.radians(15.182))
        self.assertLess(abs(used[2] - cp.CAMERA_POSITION[2]), 0.0005,
                        "실제 수집 각도에서의 오차는 0.5 mm 미만이어야 한다")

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


class ConeSilhouetteTest(unittest.TestCase):
    """콘 collision 은 직육면체지만 보이는 메쉬는 원뿔이다."""

    POSE = {"x": 1.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
    SIZE = {"x": 0.18, "y": 0.18, "z": 0.38}

    def test_base_is_square_not_circle(self):
        """밑판은 정사각이다. 원으로 모델링하면 대각선에서 1.41 배 좁아진다
        — 실측에서 렌더 대비 0.79 배로 과보정됐다."""
        pts = cp.cone_silhouette_world(self.POSE, self.SIZE)
        base = [p for p in pts if abs(p[2]) < 1e-9]
        self.assertEqual(len(base), 4, "밑판은 네 점")
        xs = sorted(p[0] for p in base)
        self.assertAlmostEqual(xs[-1] - xs[0], 0.18, places=6)

    def test_apex_on_axis_at_full_height(self):
        pts = cp.cone_silhouette_world(self.POSE, self.SIZE)
        apex = max(pts, key=lambda p: p[2])
        self.assertAlmostEqual(apex[2], 0.38, places=6)
        self.assertAlmostEqual(apex[0], 1.0, places=6)
        self.assertAlmostEqual(apex[1], 0.0, places=6)

    def test_base_rotates_with_yaw(self):
        pts = cp.cone_silhouette_world(dict(self.POSE, yaw=math.pi / 4), self.SIZE)
        base = [p for p in pts if abs(p[2]) < 1e-9]
        xs = sorted(p[0] for p in base)
        self.assertAlmostEqual(xs[-1] - xs[0], 0.18 * math.sqrt(2), places=5,
                               msg="45도면 대각선이 폭이 된다")

    def test_cone_box_is_narrower_than_cuboid(self):
        """측면 근거리에서 가장 크게 갈린다 — 회피 판단이 일어나는 상황이다."""
        veh = (0.0, 0.0, 0.0, 0.0)
        pitch = cp.tilt_joint_to_pitch_down_rad(-0.26497)
        centre = {"x": 0.8, "y": 0.3, "z": 0.19, "yaw": 0.0}
        base = {"x": 0.8, "y": 0.3, "z": 0.0, "yaw": 0.0}
        box = cp.project_object_bbox(centre, self.SIZE, veh, pitch)
        cone = cp.project_object_bbox(base, self.SIZE, veh, pitch, shape="cone")
        self.assertIsNotNone(box)
        self.assertIsNotNone(cone)
        self.assertLess(cone[2] - cone[0], (box[2] - box[0]) * 0.85)

    def test_default_shape_is_box(self):
        veh = (0.0, 0.0, 0.0, 0.0)
        pitch = cp.tilt_joint_to_pitch_down_rad(-0.26497)
        a = cp.project_object_bbox(self.POSE, self.SIZE, veh, pitch)
        b = cp.project_object_bbox(self.POSE, self.SIZE, veh, pitch, shape="box")
        self.assertEqual(a, b)
