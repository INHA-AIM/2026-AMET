"""이 프로세스가 **실제로 쓸 수 있는 코어 수**를 알아낸다. ROS 의존 없는 순수 로직.

왜 필요한가
------------
NCNN 은 로드 시점에 스레드 수를 정하고, 기본값은 `get_cpu_count()` 즉 **호스트의 코어
수**다. 컨테이너나 cgroup 으로 제한된 환경에서는 그 값이 실제보다 크고, 스레드가 코어보다
많으면 스핀 대기로 **극적으로 느려진다.** 2026-08-24 실측:

    스레드 10 / 실효 코어 4   ->  66 ms      (20코어 머신을 taskset 으로 4코어 제한)
    스레드  4 / 실효 코어 4   ->   7.3 ms
    스레드  4 / 실효 코어 1   -> 320 ms      (코드스페이스, gz·rviz2 동시)
    스레드  1 / 실효 코어 1   ->  21 ms

15~45 배다. 그런데 **차량에서 가용 코어를 미리 알 수 없다** — PhysiCar 스택·판제·제어가
같이 돌고 부하가 시시각각 변한다. 그래서 실행 시점에 직접 센다.

세 가지를 보고 가장 작은 값을 쓴다
----------------------------------
1. ``sched_getaffinity`` — taskset·cpuset 으로 묶인 경우
2. cgroup v2 ``cpu.max`` / v1 ``cpu.cfs_quota_us`` — 컨테이너 CPU 할당량
3. ``os.cpu_count()`` — 물리 코어

어느 것도 부하를 반영하지는 않는다(load average 는 변동이 커서 쓰지 않는다).
**상한을 정확히 아는 것**이 목적이고, 그 위에서 몇 개를 쓸지는 정책이다.
"""

import os
import pathlib

#: cgroup v2 / v1 의 CPU 할당량 파일.
CGROUP_V2 = pathlib.Path("/sys/fs/cgroup/cpu.max")
CGROUP_V1_QUOTA = pathlib.Path("/sys/fs/cgroup/cpu/cpu.cfs_quota_us")
CGROUP_V1_PERIOD = pathlib.Path("/sys/fs/cgroup/cpu/cpu.cfs_period_us")


def _read(path):
    try:
        return path.read_text().strip()
    except OSError:
        return None


def cgroup_cpu_limit():
    """cgroup 이 허용한 코어 수(소수 가능). 제한이 없거나 못 읽으면 ``None``."""
    raw = _read(CGROUP_V2)
    if raw:
        quota, _, period = raw.partition(" ")
        if quota != "max":
            try:
                return float(quota) / float(period)
            except (ValueError, ZeroDivisionError):
                pass
        return None
    quota, period = _read(CGROUP_V1_QUOTA), _read(CGROUP_V1_PERIOD)
    if quota and period:
        try:
            q, p = float(quota), float(period)
            if q > 0 and p > 0:
                return q / p
        except ValueError:
            pass
    return None


def affinity_count():
    """``sched_getaffinity`` 로 묶인 코어 수. 지원하지 않는 플랫폼이면 ``None``."""
    try:
        return len(os.sched_getaffinity(0))
    except AttributeError:
        return None


def effective_cpus():
    """``(추천 스레드 수, 근거 dict)``.

    세 값 중 가장 작은 것을 올림해서 1 이상으로 돌려준다. 소수 할당량(예: 1.5 코어)은
    올림한다 — 내림하면 0 이 되는 경우가 있고, 1 개 더 쓰는 손해보다 코어를 놀리는
    손해가 크다.
    """
    detail = {
        "os_cpu_count": os.cpu_count(),
        "affinity": affinity_count(),
        "cgroup_limit": cgroup_cpu_limit(),
    }
    candidates = [v for v in (detail["os_cpu_count"], detail["affinity"],
                              detail["cgroup_limit"]) if v]
    if not candidates:
        detail["chosen"] = 1
        return 1, detail
    import math

    chosen = max(1, int(math.ceil(min(candidates))))
    detail["chosen"] = chosen
    return chosen, detail
