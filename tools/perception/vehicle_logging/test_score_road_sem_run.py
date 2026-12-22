"""score_road_sem_run 의 판정 로직 테스트. bag 없이 돈다."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import score_road_sem_run as S


def _diags(valids, source="semantic", ns_step=66_700_000):
    return [(i * ns_step, {"lane_valid": v, "lane_confidence": 0.8 if v else 0.1,
                           "source": source, "semantic_gate": "ok" if v else "low_area"})
            for i, v in enumerate(valids)]


def _lat(**over):
    base = {"total_ms_median": 40.0, "processed_fps": 14.0, "fallback_rate": 0.02,
            "semantic_invalid_rate": 0.01, "inter_publish_p95_ms": 80.0,
            "max_gap_ms": 120.0, "ncnn_threads": 2}
    base.update(over)
    return [(0, base)]


def _check(report, name):
    return next(c for c in report["checks"] if c[0].startswith(name))


def test_healthy_run_passes():
    report = S.evaluate(_diags([True] * 300), _lat())
    assert report["passed"], report["checks"]


def test_low_valid_ratio_fails():
    report = S.evaluate(_diags([True] * 200 + [False] * 100), _lat())
    assert not _check(report, "lane 유효 비율")[3]


def test_flapping_fails_even_when_ratio_is_high():
    """유효 비율이 높아도 **자주 흔들리면** 제어가 못 따라간다."""
    valids = [True] * 300
    for i in range(0, 300, 10):          # 30 번 깜빡인다
        valids[i] = False
    report = S.evaluate(_diags(valids), _lat())
    assert _check(report, "lane 유효 비율")[3]        # 비율은 0.90
    assert not _check(report, "유효/무효 전환")[3]     # 전환에서 잡힌다


def test_gap_is_gated_even_when_median_is_fine():
    """중앙값이 좋아도 공백이 크면 조향이 끊긴다."""
    report = S.evaluate(_diags([True] * 300), _lat(total_ms_median=30.0, max_gap_ms=400.0))
    assert not _check(report, "최대 공백")[3]


def test_cv_fallback_is_gated():
    """fallback 이 높으면 학습 모델이 실차에서 안 먹는 것이다."""
    report = S.evaluate(_diags([True] * 300, source="cv"), _lat(fallback_rate=0.6))
    assert not _check(report, "CV fallback")[3]
    assert any("source 분포" in n for n in report["notes"])


def test_missing_latency_is_not_judged():
    report = S.evaluate(_diags([True] * 300), [])
    assert not any(c[0].startswith("처리 fps") for c in report["checks"])
    assert any("지연은 판정하지 않았다" in n for n in report["notes"])


def test_empty_diagnostics_is_an_error():
    try:
        S.evaluate([], _lat())
    except SystemExit:
        return
    raise AssertionError("빈 진단은 오류여야 한다")


if __name__ == "__main__":
    failed = 0
    for name, fn in sorted(globals().items()):
        if not name.startswith("test_"):
            continue
        try:
            fn()
            print(f"  ok    {name}")
        except AssertionError as exc:
            failed += 1
            print(f"  FAIL  {name}  {exc}")
    print(f"\n{failed} 실패")
    raise SystemExit(1 if failed else 0)
