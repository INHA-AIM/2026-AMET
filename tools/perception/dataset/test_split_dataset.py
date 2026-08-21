"""split_dataset 순수 로직 테스트. ROS·데이터 없이 돈다.

    PYTHONPATH=tools/perception/dataset python3 -m unittest discover -s tools/perception/dataset -p 'test_*.py'
"""
import unittest

from split_dataset import (
    check_class_balance,
    group_by_session,
    parse_stem,
    split_holdout,
    split_tail,
)


def stems(session, n, start=1):
    return [f"{session}_{i:06d}" for i in range(start, start + n)]


class ParseStemTest(unittest.TestCase):
    def test_session_with_underscores_and_dot(self):
        """세션명에 '_' 와 '.' 이 섞여 있어도 프레임 번호만 떼야 한다."""
        s, f = parse_stem("20260821_123251_brightness_0.2_000042")
        self.assertEqual(s, "20260821_123251_brightness_0.2")
        self.assertEqual(f, 42)

    def test_rejects_bad_name(self):
        with self.assertRaises(ValueError):
            parse_stem("no_frame_number")


class GroupTest(unittest.TestCase):
    def test_sorted_by_frame_not_lexicographic(self):
        """프레임 번호는 6자리 제로패딩이지만 정렬은 숫자 기준이어야 한다."""
        g = group_by_session(["s_000010", "s_000002", "s_000001"])
        self.assertEqual(g["s"], ["s_000001", "s_000002", "s_000010"])

    def test_multiple_sessions(self):
        g = group_by_session(stems("a", 3) + stems("b", 2))
        self.assertEqual(sorted(g), ["a", "b"])
        self.assertEqual(len(g["a"]), 3)


class SplitTailTest(unittest.TestCase):
    def test_val_is_contiguous_tail(self):
        train, val, dropped = split_tail({"a": stems("a", 100)}, 0.2, gap=0)
        self.assertEqual(val, stems("a", 20, start=81))
        self.assertEqual(len(train), 80)
        self.assertEqual(dropped, [])

    def test_gap_removed_from_train_side(self):
        """경계 gap 은 train 끝에서 버린다. val 크기는 유지돼야 비교가 된다."""
        train, val, dropped = split_tail({"a": stems("a", 100)}, 0.2, gap=5)
        self.assertEqual(len(val), 20, "val 크기는 gap 과 무관")
        self.assertEqual(len(train), 75)
        self.assertEqual(len(dropped), 5)
        self.assertEqual(dropped, stems("a", 5, start=76))

    def test_per_session_independently(self):
        train, val, _ = split_tail({"a": stems("a", 100), "b": stems("b", 50)}, 0.2, gap=0)
        self.assertEqual(len([s for s in val if s.startswith("a_")]), 20)
        self.assertEqual(len([s for s in val if s.startswith("b_")]), 10)

    def test_tiny_session_goes_all_to_train(self):
        train, val, _ = split_tail({"a": stems("a", 2)}, 0.2, gap=0)
        self.assertEqual(len(val), 0)
        self.assertEqual(len(train), 2)

    def test_gap_larger_than_train_does_not_go_negative(self):
        train, val, dropped = split_tail({"a": stems("a", 10)}, 0.2, gap=100)
        self.assertEqual(len(val), 2)
        self.assertEqual(len(train), 0)
        self.assertEqual(len(dropped), 8)


class SplitHoldoutTest(unittest.TestCase):
    def test_whole_session_to_val(self):
        groups = {"a": stems("a", 10), "b": stems("b", 5)}
        train, val, dropped = split_holdout(groups, "b", gap=15)
        self.assertEqual(val, stems("b", 5))
        self.assertEqual(train, stems("a", 10))
        self.assertEqual(dropped, [], "세션 간에는 시간이 떨어져 있어 gap 불필요")

    def test_unknown_session_exits(self):
        with self.assertRaises(SystemExit):
            split_holdout({"a": stems("a", 3)}, "nope", gap=0)


class ClassBalanceTest(unittest.TestCase):
    """이 트랙의 실제 함정: 신호등이 출발선에만 있어 랩 후반에 몰린다."""

    def test_flags_traffic_light_starved_train(self):
        # 실측값: tail 20% 분할 시 train 232 / val 698
        w = check_class_balance(
            ["cone", "traffic_light"],
            {"train": [5496, 232], "val": [271, 698]},
            n_train=3257, n_val=832,
        )
        self.assertTrue(any("traffic_light" in x and "train" in x for x in w))
        self.assertTrue(any("cone" in x and "val" in x for x in w))

    def test_quiet_on_balanced_split(self):
        # 실측값: holdout 세션 분할
        w = check_class_balance(
            ["cone", "traffic_light"],
            {"train": [4667, 709], "val": [1165, 258]},
            n_train=3253, n_val=911,
        )
        self.assertEqual(w, [])

    def test_missing_class_reported(self):
        w = check_class_balance(["cone", "traffic_light"],
                                {"train": [100, 0], "val": [20, 0]}, 80, 20)
        self.assertTrue(any("어디에도 없다" in x for x in w))

    def test_no_frames_is_safe(self):
        self.assertEqual(check_class_balance(["a"], {"train": [0], "val": [0]}, 0, 0), [])


if __name__ == "__main__":
    unittest.main()
