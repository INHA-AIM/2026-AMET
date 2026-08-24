"""vehicle_session_meta 테스트. ROS 없이 돈다.

    python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
"""
import json
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from vehicle_session_meta import build_vehicle_meta  # noqa: E402


class BuildVehicleMetaTest(unittest.TestCase):
    def test_produces_valid_json(self):
        meta = build_vehicle_meta({
            "STAMP": "20260825_090000_vehicle_day1",
            "GIT_SHA": "abc1234-dirty",
            "HOSTNAME_": "raspberrypi",
            "TILT_RAW": "Double value is: 15.0",
            "LOCATION": "coex",
            "SCENARIO": '콘 6개 "예선" 배치, 출발선 30초 정지',
            "NOTES": "첫 실차 녹화\n틸트 부호 미확정",
        })
        # 따옴표·줄바꿈이 섞여도 유효한 JSON 이어야 한다.
        round_trip = json.loads(json.dumps(meta, ensure_ascii=False))
        self.assertEqual(round_trip["camera_tilt_down_deg"], 15.0)
        self.assertEqual(round_trip["location"], "coex")
        self.assertEqual(round_trip["scenario"], '콘 6개 "예선" 배치, 출발선 30초 정지')
        self.assertNotIn("world", round_trip)

    def test_missing_inputs_do_not_raise(self):
        meta = build_vehicle_meta({})
        self.assertIsNone(meta["camera_tilt_down_deg"])
        self.assertEqual(meta["location"], "")
        json.dumps(meta)

    def test_negative_tilt(self):
        meta = build_vehicle_meta({"TILT_RAW": "Double value is: -20.0"})
        self.assertEqual(meta["camera_tilt_down_deg"], -20.0)


if __name__ == "__main__":
    unittest.main()
