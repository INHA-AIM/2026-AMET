"""split_dataset 순수 로직 테스트. ROS·데이터 없이 돈다.

    PYTHONPATH=tools/perception/dataset python3 -m unittest discover -s tools/perception/dataset -p 'test_*.py'
"""
import unittest

from split_dataset import (
    check_class_balance,
    group_by_session,
    parse_stem,
    parse_subsample,
    split_holdout,
    split_tail,
    subsample_groups,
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

    def test_multiple_sessions_to_val(self):
        """세션마다 성격이 달라 하나만 빼면 시나리오가 통째로 사라진다."""
        groups = {"a": stems("a", 10), "b": stems("b", 5), "c": stems("c", 3)}
        train, val, _ = split_holdout(groups, ["b", "c"], gap=0)
        self.assertEqual(val, stems("b", 5) + stems("c", 3))
        self.assertEqual(train, stems("a", 10))

    def test_reports_every_missing_session_at_once(self):
        with self.assertRaises(SystemExit) as cm:
            split_holdout({"a": stems("a", 3)}, ["nope", "also_nope"], gap=0)
        self.assertIn("nope", str(cm.exception))
        self.assertIn("also_nope", str(cm.exception))

    def test_refuses_to_empty_train(self):
        with self.assertRaises(SystemExit):
            split_holdout({"a": stems("a", 3), "b": stems("b", 3)}, ["a", "b"], gap=0)


class SubsampleTest(unittest.TestCase):
    """정지 세션이 근접 중복으로 학습·평가를 지배하는 것을 막는다."""

    def test_keeps_every_nth_frame_in_order(self):
        groups = {"still": stems("still", 10)}
        out, report = subsample_groups(groups, {"still": 5})
        self.assertEqual(out["still"], ["still_000001", "still_000006"])
        self.assertEqual(report, {"still": (10, 2)})

    def test_untouched_sessions_pass_through(self):
        groups = {"a": stems("a", 4), "still": stems("still", 4)}
        out, report = subsample_groups(groups, {"still": 2})
        self.assertEqual(out["a"], stems("a", 4))
        self.assertNotIn("a", report, "솎지 않은 세션은 보고에 넣지 않는다")

    def test_stride_one_is_identity(self):
        groups = {"a": stems("a", 3)}
        out, report = subsample_groups(groups, {"a": 1})
        self.assertEqual(out, groups)
        self.assertEqual(report, {}, "1 은 솎은 게 아니므로 보고하지 않는다")

    def test_unknown_session_exits(self):
        with self.assertRaises(SystemExit):
            subsample_groups({"a": stems("a", 3)}, {"typo": 5})

    def test_parses_session_names_containing_equals(self):
        self.assertEqual(parse_subsample(["a=b=5"]), {"a=b": 5})

    def test_rejects_bad_spec(self):
        for bad in ["nosep", "a=0", "a=-1", "a=x", "a="]:
            with self.subTest(bad=bad), self.assertRaises(SystemExit):
                parse_subsample([bad])

    def test_none_is_empty(self):
        self.assertEqual(parse_subsample(None), {})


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
