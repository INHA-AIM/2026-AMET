"""실차 수집 세션의 `meta.json` 을 만든다. `record_vehicle_session.sh` 가 호출한다.

시뮬용 `session_meta.py` 와 다른 점은 `world`/정답 관련 필드가 없다는 것이다 — 실차에는
`sim_truth_publisher` 가 없어 정답 pose 나 world_id 를 얻을 방법이 없다
(docs/vehicle-day1-checklist.md §10.1: "실차 트랙에는 정답 기하가 없다"). 숫자 파싱
(`ros2 param get` 출력이 배포판마다 다른 문제)은 이미 `session_meta.py` 에서 풀었으므로
`parse_number` 를 그대로 재사용한다.

실행:
    python3 vehicle_session_meta.py <출력경로>
환경변수로 입력을 받는다: STAMP GIT_SHA HOSTNAME_ TILT_RAW LOCATION SCENARIO NOTES
"""

import json
import os
import sys
from pathlib import Path

# parse_number 는 data_collection/session_meta.py 에 있다 — 배포판마다 다른
# `ros2 param get` 출력 형식 문제를 이미 거기서 풀었으므로 복제하지 않고 재사용한다.
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "data_collection"))

from session_meta import parse_number  # noqa: E402


def build_vehicle_meta(env):
    return {
        "stamp": env.get("STAMP", ""),
        "git_sha": env.get("GIT_SHA", "unknown"),
        "hostname": env.get("HOSTNAME_", ""),
        "camera_tilt_down_deg": parse_number(env.get("TILT_RAW")),
        # COEX(펜스 있음) vs 스페이스쉐어 삼성센터(펜스 없음, 20:00~07:00) — 두 환경을
        # 별도 scenario 로 검증한다 (docs/operations.md).
        "location": env.get("LOCATION", ""),
        "scenario": env.get("SCENARIO", ""),
        "notes": env.get("NOTES", ""),
    }


def main(argv):
    if len(argv) != 2:
        print(f"usage: {argv[0]} <meta.json 경로>", file=sys.stderr)
        return 2
    meta = build_vehicle_meta(os.environ)
    with open(argv[1], "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
        f.write("\n")

    if meta["camera_tilt_down_deg"] is None:
        print(
            "경고: 카메라 틸트 각도를 확인하지 못했다.\n"
            "  camera_pose_hold 가 --params-file config/system.yaml 과 함께 "
            "떠 있는지 확인하세요.",
            file=sys.stderr,
        )
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
