"""bag_reader 테스트. 합성 bag 을 만들어 돌리므로 실데이터·ROS 없이 돈다.

    PYTHONPATH=tools/perception/dataset python3 -m unittest discover -s tools/perception/dataset -p 'test_*.py'

``rosbags`` 가 없으면 통째로 건너뛴다 — Codespaces 에서는 rosbag2_py 를 쓰므로 필수가 아니다.
"""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

try:
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore
    HAVE_ROSBAGS = True
except ImportError:
    HAVE_ROSBAGS = False

from bag_reader import open_bag, pick_backend

CAMERA = "/camera/image_raw/compressed"
OBJECTS = "/sim_truth_publisher/objects"

#: 실제 JPEG 헤더로 시작하는 바이트열. numpy 배열로 새어 나오면 이 비교가 깨진다.
JPEG_BYTES = b"\xff\xd8\xff\xe0" + bytes(range(256)) * 3 + b"\xff\xd9"


def write_bag(path, storage):
    """카메라 2장 + objects 1건이 든 최소 bag."""
    ts = get_typestore(Stores.ROS2_JAZZY)
    Img = ts.types["sensor_msgs/msg/CompressedImage"]
    Str = ts.types["std_msgs/msg/String"]
    Header = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]

    plugin = getattr(StoragePlugin, storage.upper())
    with Writer(path, version=9, storage_plugin=plugin) as w:
        cam = w.add_connection(CAMERA, "sensor_msgs/msg/CompressedImage", typestore=ts)
        obj = w.add_connection(OBJECTS, "std_msgs/msg/String", typestore=ts)
        for i, stamp in enumerate((1_000_000_000, 1_066_000_000)):
            msg = Img(header=Header(stamp=Time(sec=0, nanosec=0), frame_id="camera"),
                      format="jpeg",
                      # 직렬화기는 uint8[] 를 numpy 배열로 받는다.
                      data=np.frombuffer(JPEG_BYTES + bytes([i]), dtype=np.uint8))
            w.write(cam, stamp, ts.serialize_cdr(msg, "sensor_msgs/msg/CompressedImage"))
        payload = json.dumps({"objects": [{"type": "object", "id": "cone1"}]})
        w.write(obj, 1_010_000_000,
                ts.serialize_cdr(Str(data=payload), "std_msgs/msg/String"))


@unittest.skipUnless(HAVE_ROSBAGS, "rosbags 미설치")
class RosbagsBackendTest(unittest.TestCase):
    storage = "sqlite3"

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.path = Path(self._tmp.name) / "bag"
        write_bag(self.path, self.storage)
        self.addCleanup(self._tmp.cleanup)

    def test_types_are_listed(self):
        with open_bag(self.path, backend="rosbags") as bag:
            self.assertEqual(bag.types[CAMERA], "sensor_msgs/msg/CompressedImage")
            self.assertEqual(bag.types[OBJECTS], "std_msgs/msg/String")

    def test_compressed_image_data_is_bytes(self):
        """numpy 배열로 새어 나오면 그대로 파일에 써도 JPEG 이 아니게 된다."""
        with open_bag(self.path, backend="rosbags") as bag:
            _, msg, _ = next(iter(bag.messages([CAMERA])))
        self.assertIsInstance(msg.data, bytes)
        self.assertTrue(msg.data.startswith(b"\xff\xd8\xff"), "JPEG 매직이 보존돼야 한다")
        self.assertEqual(len(msg.data), len(JPEG_BYTES) + 1)

    def test_uses_bag_receive_time_not_header_stamp(self):
        """header.stamp 를 0 으로 넣었으니 그게 새어 나오면 바로 잡힌다."""
        with open_bag(self.path, backend="rosbags") as bag:
            stamps = [s for _, _, s in bag.messages([CAMERA])]
        self.assertEqual(stamps, [1_000_000_000, 1_066_000_000])

    def test_topic_filter(self):
        with open_bag(self.path, backend="rosbags") as bag:
            topics = {t for t, _, _ in bag.messages([OBJECTS])}
        self.assertEqual(topics, {OBJECTS})

    def test_missing_topic_yields_nothing_not_the_whole_bag(self):
        """rosbags 는 connections=[] 를 \"전부\" 로 읽는다. 없는 토픽을 물어봤는데
        bag 전체가 돌아오면 부르는 쪽은 그걸 그 토픽으로 믿고 엉뚱한 메시지를 쓴다."""
        with open_bag(self.path, backend="rosbags") as bag:
            self.assertEqual(list(bag.messages(["/does/not/exist"])), [])

    def test_partly_missing_filter_keeps_only_what_exists(self):
        with open_bag(self.path, backend="rosbags") as bag:
            topics = {t for t, _, _ in bag.messages([OBJECTS, "/does/not/exist"])}
        self.assertEqual(topics, {OBJECTS})

    def test_no_filter_reads_everything(self):
        with open_bag(self.path, backend="rosbags") as bag:
            self.assertEqual(len(list(bag.messages())), 3)

    def test_messages_can_be_iterated_twice(self):
        """SequentialReader 는 1회용이라 실수하기 쉽다. 두 번째도 같아야 한다."""
        with open_bag(self.path, backend="rosbags") as bag:
            first = [s for _, _, s in bag.messages([CAMERA])]
            second = [s for _, _, s in bag.messages([CAMERA])]
        self.assertEqual(first, second)

    def test_string_payload_survives(self):
        with open_bag(self.path, backend="rosbags") as bag:
            _, msg, _ = next(iter(bag.messages([OBJECTS])))
        self.assertEqual(json.loads(msg.data)["objects"][0]["id"], "cone1")


@unittest.skipUnless(HAVE_ROSBAGS, "rosbags 미설치")
class McapStorageTest(RosbagsBackendTest):
    """Jazzy 의 기본 저장 형식. sqlite3 와 같은 결과여야 한다."""
    storage = "mcap"


class BackendPickTest(unittest.TestCase):
    def test_env_override_is_validated(self):
        import os
        old = os.environ.get("AMET_BAG_BACKEND")
        os.environ["AMET_BAG_BACKEND"] = "nonsense"
        try:
            with self.assertRaises(SystemExit):
                pick_backend()
        finally:
            if old is None:
                os.environ.pop("AMET_BAG_BACKEND")
            else:
                os.environ["AMET_BAG_BACKEND"] = old


if __name__ == "__main__":
    unittest.main()


@unittest.skipUnless(HAVE_ROSBAGS, "rosbags 미설치")
class GenerateLabelsIntegrationTest(unittest.TestCase):
    """generate_labels 가 ROS 없이 bag 을 읽어내는지 — 로컬 재유도의 전제조건."""

    def _write_full_bag(self, path, *, drop=()):
        import generate_labels as gl

        ts = get_typestore(Stores.ROS2_JAZZY)
        Img = ts.types["sensor_msgs/msg/CompressedImage"]
        Str = ts.types["std_msgs/msg/String"]
        Joint = ts.types["sensor_msgs/msg/JointState"]
        Pose = ts.types["geometry_msgs/msg/PoseStamped"]
        Header = ts.types["std_msgs/msg/Header"]
        Time = ts.types["builtin_interfaces/msg/Time"]
        Point = ts.types["geometry_msgs/msg/Point"]
        Quat = ts.types["geometry_msgs/msg/Quaternion"]
        Pose_ = ts.types["geometry_msgs/msg/Pose"]

        hdr = Header(stamp=Time(sec=0, nanosec=0), frame_id="f")
        plan = [
            (gl.CAMERA_TOPIC, "sensor_msgs/msg/CompressedImage",
             Img(header=hdr, format="jpeg",
                 data=np.frombuffer(JPEG_BYTES, dtype=np.uint8))),
            (gl.JOINT_TOPIC, "sensor_msgs/msg/JointState",
             Joint(header=hdr, name=["camera_tilt_joint", "camera_pan_joint"],
                   position=np.array([-0.262, 0.0]), velocity=np.array([]),
                   effort=np.array([]))),
            (gl.POSE_TOPIC, "geometry_msgs/msg/PoseStamped",
             Pose(header=hdr, pose=Pose_(position=Point(x=1.0, y=2.0, z=0.0),
                                         orientation=Quat(x=0.0, y=0.0, z=0.0, w=1.0)))),
            (gl.OBJECTS_TOPIC, "std_msgs/msg/String",
             Str(data=json.dumps({"objects": [{"type": "object", "id": "cone1"}]}))),
            (gl.WORLD_TOPIC, "std_msgs/msg/String",
             Str(data=json.dumps({"world_id": "71e69ee938032295503bfed557fde18c"}))),
        ]
        with Writer(path, version=9, storage_plugin=StoragePlugin.SQLITE3) as w:
            for topic, msgtype, msg in plan:
                if topic in drop:
                    continue
                conn = w.add_connection(topic, msgtype, typestore=ts)
                w.write(conn, 1_000_000_000, ts.serialize_cdr(msg, msgtype))

    def test_reads_every_topic_without_ros(self):
        import generate_labels as gl

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bag"
            self._write_full_bag(path)
            out = gl.read_bag_messages(path)

        self.assertEqual(len(out["camera"]), 1)
        self.assertIsInstance(out["camera"][0][1].data, bytes)
        self.assertEqual(out["joint"][0][1].name[0], "camera_tilt_joint")
        self.assertAlmostEqual(out["pose"][0][1].pose.position.x, 1.0)
        self.assertEqual(out["objects"][0][1][0]["id"], "cone1",
                         "String 페이로드가 objects 목록으로 풀려야 한다")
        self.assertEqual(out["world"][0][1]["world_id"],
                         "71e69ee938032295503bfed557fde18c")

    def test_missing_required_topic_is_refused(self):
        import generate_labels as gl

        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "bag"
            self._write_full_bag(path, drop=(gl.OBJECTS_TOPIC,))
            with self.assertRaises(SystemExit) as cm:
                gl.read_bag_messages(path)
        self.assertIn(gl.OBJECTS_TOPIC, str(cm.exception))


class CameraLagTest(unittest.TestCase):
    """카메라 경로 지연 실측 — 회전 중 라벨이 밀리는 것을 막는다."""

    class _Msg:
        def __init__(self, sec, nanosec):
            self.header = type("H", (), {"stamp": type("S", (), {
                "sec": sec, "nanosec": nanosec})()})()

    def _data(self, cam_lag_ms, pose_lag_ms, n=20):
        """header.stamp 는 같고 bag 수신 시각만 지연만큼 다른 데이터."""
        import generate_labels as gl  # noqa: F401
        mk = lambda lag: [
            (i * 10**8 + int(lag * 1e6), self._Msg(i // 10, (i % 10) * 10**8))
            for i in range(n)
        ]
        return {"camera": mk(cam_lag_ms), "pose": mk(pose_lag_ms)}

    def test_measures_difference(self):
        import generate_labels as gl
        self.assertAlmostEqual(
            gl.measure_camera_lag_ms(self._data(56.0, 3.0)), 53.0, places=3)

    def test_zero_when_paths_match(self):
        import generate_labels as gl
        self.assertAlmostEqual(gl.measure_camera_lag_ms(self._data(5.0, 5.0)), 0.0, places=6)

    def test_zero_when_too_few_samples(self):
        import generate_labels as gl
        self.assertEqual(gl.measure_camera_lag_ms(self._data(56.0, 3.0, n=5)), 0.0)

    def test_ignores_messages_without_usable_stamp(self):
        """header 가 없거나 stamp 가 0 인 메시지는 세지 않는다."""
        import generate_labels as gl
        d = self._data(56.0, 3.0)
        d["camera"].append((10**9, object()))            # header 없음
        d["camera"].append((10**9, self._Msg(0, 0)))      # stamp 0
        self.assertAlmostEqual(gl.measure_camera_lag_ms(d), 53.0, places=3)

    def test_median_resists_outliers(self):
        import generate_labels as gl
        d = self._data(56.0, 3.0)
        d["camera"][0] = (d["camera"][0][0] + 10**9, d["camera"][0][1])   # 1초 튄 프레임
        self.assertAlmostEqual(gl.measure_camera_lag_ms(d), 53.0, places=3)


class PoseInterpolationTest(unittest.TestCase):
    """pose 최근접 대신 보간 — 21 Hz 양자화(±24 ms)가 회전 중 ±9.7 px 를 만든다."""

    @staticmethod
    def _pose(x, y, yaw):
        import math
        q = type("Q", (), {"z": math.sin(yaw/2), "w": math.cos(yaw/2)})()
        pos = type("P", (), {"x": x, "y": y, "z": 0.0})()
        return type("PS", (), {"pose": type("Pp", (), {"position": pos, "orientation": q})()})()

    def _items(self):
        return [(0, self._pose(0.0, 0.0, 0.0)), (10**8, self._pose(1.0, 2.0, 1.0))]

    def test_midpoint_is_halfway(self):
        import generate_labels as gl
        (x, y, _, yaw), gap = gl.interpolate_vehicle_pose(self._items(), 5 * 10**7)
        self.assertAlmostEqual(x, 0.5, places=6)
        self.assertAlmostEqual(y, 1.0, places=6)
        self.assertAlmostEqual(yaw, 0.5, places=6)
        self.assertEqual(gap, 0.0, "두 샘플 사이면 간격 위반이 아니다")

    def test_endpoints_exact(self):
        import generate_labels as gl
        for t, want in ((0, 0.0), (10**8, 1.0)):
            (x, *_), _ = gl.interpolate_vehicle_pose(self._items(), t)
            self.assertAlmostEqual(x, want, places=6)

    def test_outside_range_reports_gap(self):
        import generate_labels as gl
        _, gap = gl.interpolate_vehicle_pose(self._items(), -2 * 10**8)
        self.assertAlmostEqual(gap, 200.0, places=3)

    def test_yaw_wraps_the_short_way(self):
        """+pi 근처에서 -pi 로 넘어갈 때 반대로 한 바퀴 돌면 안 된다."""
        import generate_labels as gl, math
        items = [(0, self._pose(0,0, math.pi - 0.1)), (10**8, self._pose(0,0, -math.pi + 0.1))]
        (_, _, _, yaw), _ = gl.interpolate_vehicle_pose(items, 5 * 10**7)
        self.assertAlmostEqual(abs(yaw), math.pi, places=3)

    def test_empty_is_safe(self):
        import generate_labels as gl
        pose, gap = gl.interpolate_vehicle_pose([], 0)
        self.assertIsNone(pose)
        self.assertEqual(gap, float("inf"))


class TimeSourceTest(unittest.TestCase):
    """header.stamp(시뮬 시계) 정합 — 경로 지연의 프레임별 지터를 없앤다."""

    @staticmethod
    def _msg(sec, nanosec):
        return type("M", (), {"header": type("H", (), {
            "stamp": type("S", (), {"sec": sec, "nanosec": nanosec})()})()})()

    def test_header_stamp_reads_ns(self):
        import generate_labels as gl
        self.assertEqual(gl.header_stamp_ns(self._msg(3, 500)), 3 * 10**9 + 500)

    def test_header_stamp_none_when_absent_or_zero(self):
        import generate_labels as gl
        self.assertIsNone(gl.header_stamp_ns(object()))
        self.assertIsNone(gl.header_stamp_ns(self._msg(0, 0)))

    def test_bag_to_sim_maps_between_samples(self):
        """bag 시계와 시뮬 시계는 오프셋이 일정하지 않고 표류한다 — 구간선형이어야 한다."""
        import generate_labels as gl
        # stamp 0 은 "미설정"으로 취급되므로 테스트도 0 을 쓰지 않는다.
        items = [(1000 * 10**6, self._msg(10, 0)),
                 (2000 * 10**6, self._msg(10, 500 * 10**6))]  # bag 1 s 가 시뮬 0.5 s
        conv = gl.build_bag_to_sim(items)
        self.assertEqual(conv(1000 * 10**6), 10 * 10**9)
        self.assertEqual(conv(2000 * 10**6), 10 * 10**9 + 500 * 10**6)
        self.assertEqual(conv(1500 * 10**6), 10 * 10**9 + 250 * 10**6, "중간은 절반")

    def test_bag_to_sim_extrapolates_beyond_ends(self):
        import generate_labels as gl
        items = [(0, self._msg(10, 0)), (10**9, self._msg(11, 0))]
        conv = gl.build_bag_to_sim(items)
        self.assertEqual(conv(-10**9), 9 * 10**9)

    def test_bag_to_sim_needs_two_samples(self):
        import generate_labels as gl
        self.assertIsNone(gl.build_bag_to_sim([]))
        self.assertIsNone(gl.build_bag_to_sim([(0, self._msg(1, 0))]))

    def test_retime_prefers_header_and_sorts(self):
        import generate_labels as gl
        a, b = self._msg(5, 0), self._msg(1, 0)
        out = gl.retime([(0, a), (10**9, b)], lambda ns: ns)
        self.assertEqual([t for t, _ in out], [1 * 10**9, 5 * 10**9],
                         "header 기준으로 다시 정렬돼야 한다")

    def test_retime_falls_back_for_headerless(self):
        import generate_labels as gl
        out = gl.retime([(7 * 10**9, object())], lambda ns: ns + 100)
        self.assertEqual(out[0][0], 7 * 10**9 + 100)
