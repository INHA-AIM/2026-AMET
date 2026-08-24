#!/usr/bin/env python3

import math

from validate_camera_obstacles import greedy_match


def test_greedy_match_is_one_to_one():
    detections = [(1.0, 0.0), (1.1, 0.0)]
    truth = [(1.02, 0.0)]
    matches = greedy_match(detections, truth, max_distance_m=0.5)
    assert len(matches) == 1
    assert matches[0][0] == 0
    assert matches[0][1] == 0
    assert math.isclose(matches[0][2], 0.02)


def test_greedy_match_rejects_distant_pairs():
    assert greedy_match([(0.0, 0.0)], [(2.0, 0.0)], max_distance_m=0.5) == []


if __name__ == "__main__":
    test_greedy_match_is_one_to_one()
    test_greedy_match_rejects_distant_pairs()
    print("2 tests passed")
