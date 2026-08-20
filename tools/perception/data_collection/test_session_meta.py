"""session_meta 파싱 테스트. ROS 없이 돈다.

    python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
"""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from session_meta import build_meta, parse_echoed_json, parse_number  # noqa: E402

WORLD = {
    "world": "custom_71e69ee938032295503bfed557fde18c",
    "world_id": "71e69ee938032295503bfed557fde18c",
    "rev": "msxw4l0xae4bc354",
    "display": "AMET 2026",
    "evaluation": True,
}
RAW = json.dumps(WORLD)


class ParseEchoedJsonTest(unittest.TestCase):
    """ros2 topic echo --field 의 출력 형식은 배포판마다 다르다. 전부 받아야 한다."""

    def _ok(self, raw, label):
        got = parse_echoed_json(raw)
        self.assertIsInstance(got, dict, label)
        self.assertEqual(got.get("world_id"), WORLD["world_id"], label)

    def test_bare_json(self):
        self._ok(RAW, "값만")

    def test_data_prefix(self):
        self._ok(f"data: {RAW}", "data: 접두")

    def test_trailing_separator(self):
        """echo 는 메시지마다 '---' 구분자를 찍는다."""
        self._ok(f"{RAW}\n---\n", "--- 구분자")

    def test_data_prefix_with_separator(self):
        self._ok(f"data: {RAW}\n---", "접두 + 구분자")

    def test_double_quoted_and_escaped(self):
        self._ok(json.dumps(RAW), "따옴표 + 이스케이프")

    def test_single_quoted(self):
        self._ok(f"'{RAW}'", "홑따옴표")

    def test_leading_blank_lines(self):
        self._ok(f"\n\n{RAW}\n", "앞뒤 공백")

    def test_empty_is_none(self):
        self.assertIsNone(parse_echoed_json(""))
        self.assertIsNone(parse_echoed_json("   \n  "))
        self.assertIsNone(parse_echoed_json(None))

    def test_unparseable_preserves_raw(self):
        """파싱 못 해도 원문을 남겨야 나중에 형식을 맞출 수 있다."""
        got = parse_echoed_json("Waiting for message...")
        self.assertEqual(got, {"raw": "Waiting for message..."})

    def test_non_dict_json_is_not_accepted(self):
        got = parse_echoed_json("[1, 2, 3]")
        self.assertIn("raw", got)


class ParseNumberTest(unittest.TestCase):
    def test_ros2_param_get_format(self):
        self.assertEqual(parse_number("Double value is: 15.0"), 15.0)

    def test_bare_number(self):
        self.assertEqual(parse_number("15.0"), 15.0)

    def test_negative(self):
        self.assertEqual(parse_number("Double value is: -20.0"), -20.0)

    def test_integer(self):
        self.assertEqual(parse_number("Integer value is: 20"), 20.0)

    def test_missing(self):
        self.assertIsNone(parse_number(""))
        self.assertIsNone(parse_number("Parameter not set"))
        self.assertIsNone(parse_number(None))


class BuildMetaTest(unittest.TestCase):
    def test_produces_valid_json(self):
        meta = build_meta({
            "STAMP": "20260820_120000",
            "GIT_SHA": "abc1234-dirty",
            "HOSTNAME_": "4ab265dc7047",
            "WORLD_RAW": f"data: {RAW}\n---",
            "TILT_RAW": "Double value is: 15.0",
            "SCENARIO": '콘 6개 "예선" 배치, 시계방향',
            "NOTES": "줄바꿈\n포함",
        })
        # 따옴표·줄바꿈이 섞여도 유효한 JSON 이어야 한다 (셸 heredoc 이면 깨진다).
        round_trip = json.loads(json.dumps(meta, ensure_ascii=False))
        self.assertEqual(round_trip["world"]["world_id"], WORLD["world_id"])
        self.assertEqual(round_trip["camera_tilt_down_deg"], 15.0)
        self.assertEqual(round_trip["scenario"], '콘 6개 "예선" 배치, 시계방향')

    def test_missing_inputs_do_not_raise(self):
        meta = build_meta({})
        self.assertIsNone(meta["world"])
        self.assertIsNone(meta["camera_tilt_down_deg"])
        json.dumps(meta)


if __name__ == "__main__":
    unittest.main()


from check_bag import CAMERA_TOPIC, JOINT_TOPIC, OBJECTS_TOPIC, POSE_TOPIC, analyze_alignment, verdict  # noqa: E402

NS = 1_000_000_000


def _stamps(start_s, count, hz):
    step = int(NS / hz)
    return [int(start_s * NS) + i * step for i in range(count)]


class AlignmentTest(unittest.TestCase):
    def test_well_aligned(self):
        """카메라 15Hz, pose 20Hz 가 같은 시계면 간격이 반주기 이내여야 한다."""
        a = analyze_alignment(_stamps(100.0, 150, 15), _stamps(100.0, 200, 20))
        self.assertTrue(a["overlap"])
        self.assertLess(a["p95_gap_ms"], 25.0)
        self.assertEqual(verdict({t: 1 for t in (CAMERA_TOPIC, JOINT_TOPIC, POSE_TOPIC, OBJECTS_TOPIC)}, a), [])

    def test_different_clocks_detected(self):
        """시뮬 시간(작은 값)과 유닉스 시간(큰 값)이 섞이면 잡아야 한다."""
        a = analyze_alignment(_stamps(100.0, 150, 15), _stamps(1.787e9, 200, 20))
        self.assertFalse(a["overlap"])
        problems = verdict({t: 1 for t in (CAMERA_TOPIC, JOINT_TOPIC, POSE_TOPIC, OBJECTS_TOPIC)}, a)
        self.assertTrue(any("시계가 겹치지 않는다" in p for p in problems))

    def test_slow_polling_flagged(self):
        """pose 가 2Hz 로 떨어지면 간격이 커져 경고가 나와야 한다."""
        a = analyze_alignment(_stamps(100.0, 150, 15), _stamps(100.0, 20, 2))
        self.assertTrue(a["overlap"])
        self.assertGreater(a["p95_gap_ms"], 100.0)
        problems = verdict({t: 1 for t in (CAMERA_TOPIC, JOINT_TOPIC, POSE_TOPIC, OBJECTS_TOPIC)}, a)
        self.assertTrue(any("매칭 간격" in p for p in problems))

    def test_missing_required_topic(self):
        a = analyze_alignment(_stamps(100.0, 10, 15), _stamps(100.0, 10, 20))
        problems = verdict({CAMERA_TOPIC: 5, JOINT_TOPIC: 5, POSE_TOPIC: 5, OBJECTS_TOPIC: 0}, a)
        self.assertTrue(any(OBJECTS_TOPIC in p for p in problems))

    def test_empty_inputs_do_not_crash(self):
        a = analyze_alignment([], [])
        self.assertIsNone(a["p95_gap_ms"])
        self.assertFalse(a["overlap"])
        verdict({}, a)
