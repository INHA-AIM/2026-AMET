import json
import math
import pathlib
import unittest

from amet_perception.sim_truth import (
    SimTruthError,
    parse_objects,
    parse_vehicle_pose,
    summarize_objects,
    yaw_to_quaternion,
)

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
WORLD_ID = "71e69ee938032295503bfed557fde18c"


class YawToQuaternionTest(unittest.TestCase):
    def test_zero_yaw_is_identity(self):
        self.assertEqual(yaw_to_quaternion(0.0), (0.0, 0.0, 0.0, 1.0))

    def test_roundtrip(self):
        for yaw in (-math.pi / 2, -0.3, 0.0, 1.2, math.pi / 2):
            _, _, qz, qw = yaw_to_quaternion(yaw)
            self.assertAlmostEqual(math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz), yaw, places=9)

    def test_roll_pitch_are_zero(self):
        qx, qy, _, _ = yaw_to_quaternion(0.7)
        self.assertEqual((qx, qy), (0.0, 0.0))


class ParseVehiclePoseTest(unittest.TestCase):
    def test_normal(self):
        self.assertEqual(
            parse_vehicle_pose({"x": 1.4, "y": 3.39, "z": 0.05, "yaw": -1.57}),
            (1.4, 3.39, 0.05, -1.57),
        )

    def test_z_defaults_to_zero(self):
        self.assertEqual(parse_vehicle_pose({"x": 1.0, "y": 2.0, "yaw": 0.0})[2], 0.0)

    def test_error_response_rejected(self):
        """월드가 안 떴을 때 503 + {"error": ..} 가 온다."""
        with self.assertRaises(SimTruthError) as ctx:
            parse_vehicle_pose({"error": "pose not available"})
        self.assertIn("pose not available", str(ctx.exception))

    def test_missing_field_rejected(self):
        with self.assertRaises(SimTruthError) as ctx:
            parse_vehicle_pose({"x": 1.0, "z": 0.0})
        self.assertIn("y", str(ctx.exception))

    def test_non_numeric_rejected(self):
        with self.assertRaises(SimTruthError):
            parse_vehicle_pose({"x": "여기", "y": 1.0, "yaw": 0.0})

    def test_non_dict_rejected(self):
        with self.assertRaises(SimTruthError):
            parse_vehicle_pose([1, 2, 3])


class ParseObjectsTest(unittest.TestCase):
    def _payload(self, **over):
        obj = {
            "name": "cone2", "type": "object", "static": False, "movable": True,
            "origin": {"x": 8.3253, "y": 1.039, "z": 0.19, "yaw": 0.0},
            "current": {"x": 8.5, "y": 1.1, "z": 0.19, "yaw": 0.3},
            "size": {"x": 0.18, "y": 0.18, "z": 0.38},
        }
        obj.update(over)
        return {"world": "custom_x", "objects": [obj]}

    def test_prefers_current_over_origin(self):
        """콘은 movable 이라 주행 중 밀린다. 라벨은 라이브 pose 를 써야 한다."""
        _, objs = parse_objects(self._payload())
        self.assertEqual(objs[0]["pose"]["x"], 8.5)
        self.assertEqual(objs[0]["pose"]["yaw"], 0.3)

    def test_falls_back_to_origin(self):
        payload = self._payload()
        del payload["objects"][0]["current"]
        _, objs = parse_objects(payload)
        self.assertEqual(objs[0]["pose"]["x"], 8.3253)

    def test_size_preserved(self):
        _, objs = parse_objects(self._payload())
        self.assertEqual(objs[0]["size"], {"x": 0.18, "y": 0.18, "z": 0.38})

    def test_object_without_size_is_allowed(self):
        payload = self._payload()
        del payload["objects"][0]["size"]
        _, objs = parse_objects(payload)
        self.assertNotIn("size", objs[0])

    def test_error_response_rejected(self):
        with self.assertRaises(SimTruthError):
            parse_objects({"error": "no world running"})

    def test_missing_pose_rejected(self):
        with self.assertRaises(SimTruthError):
            parse_objects({"objects": [{"name": "cone1"}]})

    def test_objects_not_list_rejected(self):
        with self.assertRaises(SimTruthError):
            parse_objects({"objects": {}})


class RealCompetitionWorldTest(unittest.TestCase):
    """저장해 둔 대회 월드 응답으로 실제 형태를 검증한다."""

    def setUp(self):
        path = REPO_ROOT / "config" / "world" / WORLD_ID / "objects.json"
        if not path.exists():
            self.skipTest(f"{path} 없음")
        self.payload = json.loads(path.read_text(encoding="utf-8"))

    def test_parses(self):
        world, objs = parse_objects(self.payload)
        self.assertTrue(world.endswith(WORLD_ID))
        kinds = {}
        for o in objs:
            kinds[o["type"]] = kinds.get(o["type"], 0) + 1
        self.assertEqual(kinds.get("object"), 6, "콘 6개")
        self.assertEqual(kinds.get("light"), 1, "신호등 1개")
        self.assertEqual(kinds.get("wall"), 4, "벽 4개")

    def test_cone_size_matches_documented_geometry(self):
        _, objs = parse_objects(self.payload)
        cones = [o for o in objs if o["type"] == "object"]
        for cone in cones:
            self.assertEqual(cone["size"], {"x": 0.18, "y": 0.18, "z": 0.38})
            self.assertTrue(cone["movable"], "콘은 밀릴 수 있어야 한다")

    def test_summary(self):
        _, objs = parse_objects(self.payload)
        self.assertEqual(summarize_objects(objs), "light 1, object 6, wall 4")


if __name__ == "__main__":
    unittest.main()
