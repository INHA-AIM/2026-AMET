"""light_consistency 의 순수 판정 로직 테스트 (ROS 없이 돈다).

    python3 -m unittest discover -s tools/perception/data_collection -p 'test_*.py'
"""

import unittest

import light_consistency as lc

# 실제 `ros2 topic echo --once --full-length` 출력 형태. --full-length 를 빼면 긴 문자열이
# `...'` 로 잘려 파싱이 실패한다 — 2026-08-24 에 이걸로 한 번 헛짚었다.
DIAG_ECHO = (
    "data: '{\"visible\": true, \"box_h_px\": 66.1, \"est_range_m\": 0.43, "
    "\"det_conf\": 0.953, \"reason\": \"ok\", \"led_pixels\": 525, "
    "\"led_fraction\": 0.31, \"ratios\": {\"RED\": 0.0, \"GREEN\": 1.0, \"YELLOW\": 0.0}, "
    "\"color_gate\": \"pass\", \"state\": \"GREEN\", \"confirmed\": true}'\n---\n"
)
TRUTH_ECHO = (
    "data: '{\"lights\":[{\"name\":\"light1\",\"x\":1.007,\"y\":2.8238,\"yaw\":1.3788,"
    "\"state\":\"green\",\"builtin\":true,\"panel\":{\"px\":0.00751,\"pz\":0.07206,"
    "\"pitch\":-0.1745,\"lamp_r\":0.02784}}]}'\n---\n"
)


class TestPayload(unittest.TestCase):
    def test_parses_nested_objects(self):
        """ratios·panel 같은 중첩 {} 가 있어도 통째로 잡아야 한다."""
        d = lc.payload(DIAG_ECHO)
        self.assertEqual(d["state"], "GREEN")
        self.assertEqual(d["ratios"]["GREEN"], 1.0)
        t = lc.payload(TRUTH_ECHO)
        self.assertEqual(t["lights"][0]["panel"]["lamp_r"], 0.02784)

    def test_truncated_output_is_not_parsed(self):
        """--full-length 없이 잘린 출력은 조용히 통과시키지 않는다."""
        self.assertIsNone(lc.payload("data: '{\"visible\": true, \"led_fraction\": 0...'"))

    def test_double_quoted_form(self):
        self.assertEqual(lc.payload('data: "{\\"state\\": \\"RED\\"}"'), {"state": "RED"})

    def test_garbage(self):
        self.assertIsNone(lc.payload(""))
        self.assertIsNone(lc.payload("no data here"))


def diag(state, visible=True):
    return {"state": state, "visible": visible}


def truth(state):
    return {"lights": [{"name": "light1", "state": state}]}


class TestVerdict(unittest.TestCase):
    def test_match(self):
        self.assertTrue(lc.verdict(diag("GREEN"), truth("green")).startswith("ok"))

    def test_case_insensitive(self):
        self.assertTrue(lc.verdict(diag("red"), truth("RED")).startswith("ok"))

    def test_mismatch_is_failure(self):
        v = lc.verdict(diag("GREEN"), truth("red"))
        self.assertTrue(v.startswith("fail"), v)
        self.assertIn("GREEN", v)
        self.assertIn("RED", v)

    def test_unknown_is_skipped_not_failed(self):
        """멀거나 화면 밖이면 판정하지 않는다 — 콘 장면 녹화를 막으면 안 된다."""
        self.assertTrue(lc.verdict(diag("UNKNOWN"), truth("red")).startswith("skip"))

    def test_invisible_is_skipped(self):
        self.assertTrue(lc.verdict(diag("GREEN", visible=False), truth("red")).startswith("skip"))

    def test_missing_inputs_skipped(self):
        self.assertTrue(lc.verdict(None, truth("red")).startswith("skip"))
        self.assertTrue(lc.verdict(diag("GREEN"), None).startswith("skip"))

    def test_truth_without_state_skipped(self):
        self.assertTrue(lc.verdict(diag("GREEN"), {"lights": [{}]}).startswith("skip"))

    def test_end_to_end_from_echo_text(self):
        self.assertTrue(lc.verdict(lc.payload(DIAG_ECHO), lc.payload(TRUTH_ECHO)).startswith("ok"))


if __name__ == "__main__":
    unittest.main()
