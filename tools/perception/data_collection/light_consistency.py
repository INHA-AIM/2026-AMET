"""신호등 정답과 카메라가 실제로 본 색이 같은지 판정한다.

    python3 light_consistency.py "<traffic_diag echo 출력>" "<traffic_lights echo 출력>"
    -> "ok ..." / "skip ..." / "fail ..." 한 줄

왜 필요한가
-----------
시뮬은 신호등 색 변경을 **램프색이 구워진 모델을 remove + create** 하는 방식으로 한다
(`sim_api.py:_apply_light_state`). 그런데 gz **센서** 렌더 씬이 그 교체를 반영하지 못하는
경우가 있다 — 웹 뷰어에서는 색이 바뀌는데 `/camera/image_raw` 는 그대로다
(2026-08-24 실측: 점등 GREEN 550 px 고정, API 는 red→green→red).

게다가 API 는 상태를 **먼저 커밋하고 실패를 롤백하지 않는다**:

    _lights[name] = sig                          # 커밋
    if not _apply_light_state(world, name, sig): # 재스폰
        return False, sig, "state change failed" # 롤백 없음

`_finish_yellow`(green→red 경유)는 반환값조차 확인하지 않는다. 그래서 어긋나면 **정답 쪽이
틀린 값**이고, 그 상태로 녹화하면 검출기는 맞게 봤는데 거짓 GO 로 판정된다. 2026-08-24 에
이 때문에 세션 하나를 버렸다.

`/amet_detector/traffic_diag` 는 검출기가 픽셀에서 읽은 색이므로 카메라 쪽 근거로 쓴다.
검출기가 확신하지 못할 때(멀거나 화면 밖)는 판정하지 않는다 — 그건 정상 상황이다.
"""

import json
import re
import sys

UNSURE = ("UNKNOWN", "NONE", "")


def payload(text):
    """`ros2 topic echo` 출력에서 std_msgs/String 의 JSON 을 꺼낸다."""
    flat = (text or "").replace("\n", "")
    # JSON 에 중첩 {} (ratios, panel) 가 있으므로 **탐욕적**으로 마지막 } 까지 잡는다.
    # 비탐욕(.*?)으로 하면 중첩 객체의 첫 } 에서 끊겨 파싱이 실패한다.
    m = re.search(r"data:\s*'(\{.*\})'", flat)
    if m:
        raw = m.group(1)
    else:
        # 배포판에 따라 겹따옴표로 감싸고 내부를 \" 로 escape 하는 형태도 있다.
        m = re.search(r'data:\s*"(\{.*\})"', flat)
        if not m:
            return None
        raw = m.group(1).replace('\\"', '"')
    try:
        return json.loads(raw)
    except json.JSONDecodeError:
        return None


def verdict(diag, truth):
    """(진단dict, 정답dict) -> 'ok|skip|fail <설명>'. 순수 함수."""
    if not diag or not truth:
        return "skip 진단·정답을 읽지 못했다"
    seen = str(diag.get("state") or "UNKNOWN").upper()
    lights = truth.get("lights") or [{}]
    want = str(lights[0].get("state") or "").upper()
    if not want:
        return "skip 정답에 신호등 상태가 없다"
    if not diag.get("visible") or seen in UNSURE:
        return f"skip 카메라가 색을 확신하지 못한다 (state={seen}) — 신호등이 멀거나 화면 밖"
    if seen == want:
        return f"ok 카메라 {seen} = 정답 {want}"
    return f"fail 카메라는 {seen} 인데 정답은 {want} 다"


def main(argv):
    if len(argv) < 3:
        print("skip 인자가 부족하다")
        return 0
    print(verdict(payload(argv[1]), payload(argv[2])))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
