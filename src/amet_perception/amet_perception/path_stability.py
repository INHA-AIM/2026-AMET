"""차선 곡선이 갑자기 튈 때 도로 무게중심으로 잡아 준다.

**무게중심을 값으로 쓰지 않는다 — 움직임으로 쓴다.**

road_full 의 무게중심은 조용하다. 실차 bag 에서 전방 0.5 m 좌우 오프셋의
프레임 간 변화가 p95 로 15~28 mm 인데, 차선 피팅은 같은 자리에서 42~84 mm 다.
그래서 무게중심을 그냥 대신 쓰고 싶어지지만 그러면 안 된다. 도로가 화면
밖으로 나가면 보이는 쪽으로 무게중심이 끌려가서, 두 신호의 치우침이
bag 과 거리에 따라 **+99 mm 에서 −52 mm 까지** 흔들린다. 값을 바꿔 끼우는
순간 그 치우침만큼 계단이 생긴다 — 없애려던 바로 그 튐이다.

치우침은 한 프레임 사이에 거의 변하지 않는다. 그러니 **차분**을 보면 치우침이
상쇄되고 "도로가 실제로 얼마나 움직였나" 만 남는다. 차선이 그보다 훨씬 크게
움직였다면 그건 도로가 움직인 게 아니라 피팅이 튄 것이다.

실측(전방 0.5 m, 문턱 50 mm)으로 걸린 프레임에서 차선은 중앙값 102~122 mm 를
움직였는데 무게중심은 5~16 mm 만 움직였다. 스무 배 차이다.

걸리면 **직전 곡선을 무게중심이 움직인 만큼 옆으로 민다.** 위치의 기준은 차선
피팅이 잡고(치우침 없음), 그 사이의 움직임은 무게중심이 준다(조용함).
직전 값을 그냥 붙들면 차는 그동안 계속 나아가므로 값이 낡는다.

여기서 매끄럽게 만들지는 않는다. EMA 나 변화율 제한은 지연을 만들고, 그건
제어기 몫이다. 인지가 할 일은 **틀린 측정을 틀렸다고 말하는 것**이다.
"""
from __future__ import annotations

import numpy as np

# 전방 몇 m 에서 두 신호를 비교하나. 제어기의 추종점이 이 근처다.
CHECK_LOOKAHEAD_M = 0.50
# 차선이 무게중심보다 이만큼 더 움직이면 튄 것으로 본다. 실측 p95(27~59 mm)
# 위, 실제 튐(102~122 mm) 아래다.
JUMP_GATE_M = 0.050
# 한 프레임 사이에 밀어 줄 수 있는 최대량. 무게중심 자체가 튄 경우를 막는다.
MAX_SHIFT_M = 0.060
# 연속으로 이만큼 거부했으면 그냥 받는다. 트랙이 정말 바뀌었을 수 있고,
# 영원히 막으면 낡은 곡선을 붙들고 이탈한다.
MAX_CONSECUTIVE_REJECTS = 5
# 겹치는 구간을 몇 점으로 보나. 한 점만 보면 멀쩡한 구간까지 갈아 끼운다.
CHECK_SAMPLES = 5


def _lateral(coefficients, x_range, x_m):
    """곡선의 전방 x_m 지점 좌우 오프셋. 관측 구간 밖이면 None — 외삽하지 않는다."""
    if coefficients is None or x_range is None:
        return None
    if not (x_range[0] <= x_m <= x_range[1]):
        return None
    return float(np.polyval(coefficients, x_m))


def _interpolate(points, x_m):
    """무게중심 표본에서 전방 x_m 의 좌우 오프셋. 구간 밖이면 None."""
    if not points or len(points) < 2:
        return None
    xs = np.asarray([p.x for p in points], dtype=np.float64)
    ys = np.asarray([p.y for p in points], dtype=np.float64)
    order = np.argsort(xs)
    xs, ys = xs[order], ys[order]
    if not (xs[0] <= x_m <= xs[-1]):
        return None
    return float(np.interp(x_m, xs, ys))


def _shift(coefficients, delta_m):
    """곡선을 통째로 옆으로 민다. 상수항만 바뀌므로 곡률은 그대로다."""
    shifted = list(coefficients)
    shifted[-1] = float(shifted[-1]) + float(delta_m)
    return shifted


class PathStabiliser:
    """프레임 사이의 튐을 걸러 낸다. 한 노드에 하나, 상태는 직전 프레임뿐이다."""

    def __init__(self, *, lookahead_m=CHECK_LOOKAHEAD_M, gate_m=JUMP_GATE_M,
                 max_shift_m=MAX_SHIFT_M,
                 max_consecutive_rejects=MAX_CONSECUTIVE_REJECTS,
                 check_samples=CHECK_SAMPLES):
        self.lookahead_m = float(lookahead_m)
        self.gate_m = float(gate_m)
        self.max_shift_m = float(max_shift_m)
        self.max_consecutive_rejects = int(max_consecutive_rejects)
        self.check_samples = max(int(check_samples), 2)
        self._previous = None          # (coefficients, x_range)
        self._previous_points = None   # 직전 프레임의 무게중심 표본
        self._previous_span = None
        self._rejects = 0

    def reset(self):
        self._previous = None
        self._previous_points = None
        self._previous_span = None
        self._rejects = 0

    def update(self, coefficients, x_range, reference_points):
        """(계수, 구간, 상태) 를 돌려준다. 상태는 판제가 구분할 수 있게 남긴다.

        reference_points 는 무게중심 표본(MetricPoint 목록)이다. 값의 기준이
        아니라 **움직임의 기준**으로만 쓴다.
        """
        span = self._reference_span(reference_points)

        if coefficients is None:
            # 곡선 자체가 없다 — 여기서 만들어 낼 것은 없다. 무게중심 폴백은
            # road_boundary 가 이미 했고, 그래도 없으면 정말 없는 것이다.
            self._previous = None
            self._previous_span = span
            self._previous_points = reference_points
            self._rejects = 0
            return None, None, "no_curve"

        # 검사 지점을 **고정하지도, 하나만 보지도 않는다.**
        #
        # 0.5 m 로 못 박으면 곡선이 거기까지 닿지 않는 프레임에서 검사가 통째로
        # 빠진다 — 실차에서 20~55% 가 그랬다. 그래서 네 구간(직전 곡선·현재
        # 곡선·직전 무게중심·현재 무게중심)이 겹치는 데를 쓴다.
        #
        # 그 안에서 **한 점만** 보면 다른 쪽이 망가진다. 먼 데서 곡률이 바뀐
        # 프레임을 튐으로 보고 곡선을 통째로 갈아 끼우면, 멀쩡하던 가까운
        # 구간까지 직전 프레임 값으로 덮인다 — practice4 의 0.30 m 가 p95
        # 13 mm 에서 49 mm 로 나빠졌다. 여러 점의 **중앙값**을 보면 진짜로
        # 통째로 밀린 프레임만 걸린다.
        window = self._evaluation_window(x_range, span)
        excesses = []
        if window is not None:
            for check_x in np.linspace(window[0], window[1], self.check_samples):
                previous_lateral = _lateral(self._previous[0], self._previous[1], check_x)
                current_lateral = _lateral(coefficients, x_range, check_x)
                reference = _interpolate(reference_points, check_x)
                previous_reference = _interpolate(self._previous_points, check_x)
                if None in (previous_lateral, current_lateral,
                            reference, previous_reference):
                    continue
                moved = current_lateral - previous_lateral
                reference_moved = reference - previous_reference
                excesses.append((abs(moved - reference_moved), reference_moved))

        # 비교할 수 없으면 통과시킨다. 근거 없이 막으면 그게 더 위험하다.
        if not excesses:
            return self._accept(coefficients, x_range, reference_points, span,
                                "no_reference")

        excess = float(np.median([e for e, _ in excesses]))
        reference_moved = float(np.median([m for _, m in excesses]))

        if excess <= self.gate_m:
            return self._accept(coefficients, x_range, reference_points, span,
                                "accepted")

        if self._rejects >= self.max_consecutive_rejects:
            # 계속 어긋난다면 막고 있는 우리 쪽이 틀렸을 수 있다. 트랙이 정말
            # 바뀌었는데 낡은 곡선을 붙들면 그대로 이탈한다.
            self._rejects = 0
            return self._accept(coefficients, x_range, reference_points, span,
                                "forced")

        self._rejects += 1
        shift = float(np.clip(reference_moved, -self.max_shift_m, self.max_shift_m))
        corrected = _shift(self._previous[0], shift)
        corrected_range = self._previous[1]
        self._previous = (corrected, corrected_range)
        self._previous_points = reference_points
        self._previous_span = span
        return corrected, corrected_range, "corrected"

    def _accept(self, coefficients, x_range, reference_points, span, status):
        self._previous = (list(coefficients), tuple(x_range))
        self._previous_points = reference_points
        self._previous_span = span
        self._rejects = 0
        return list(coefficients), tuple(x_range), status

    @staticmethod
    def _reference_span(reference_points):
        if not reference_points or len(reference_points) < 2:
            return None
        xs = [p.x for p in reference_points]
        return (min(xs), max(xs))

    def _evaluation_window(self, x_range, span):
        """네 구간이 모두 겹치는 구간. 없으면 None."""
        if self._previous is None:
            return None
        windows = [x_range, span, self._previous_span, self._previous[1]]
        if any(w is None for w in windows):
            return None
        low = max(w[0] for w in windows)
        high = min(w[1] for w in windows)
        if low > high:
            return None
        return (float(low), float(high))
