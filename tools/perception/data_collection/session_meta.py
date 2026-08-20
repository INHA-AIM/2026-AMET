"""수집 세션의 `meta.json` 을 만든다. `record_session.sh` 가 호출한다.

왜 별도 파일인가
----------------
``ros2 topic echo --field data`` 와 ``ros2 param get`` 의 출력 형식은 배포판·버전마다 다르다.
확인된 것만도 이 정도 변형이 있다.

* ``{"world_id": ...}``            — 값만
* ``data: {"world_id": ...}``      — 필드 이름 접두
* ``{"world_id": ...}\\n---``       — echo 의 메시지 구분자가 뒤에 붙음
* ``"{\\"world_id\\": ...}"``        — 전체가 따옴표로 감싸이고 내부가 이스케이프됨

셸 heredoc 으로 JSON 을 조립하면 이런 변형에서 **깨진 JSON 이 조용히 만들어진다.** 수집이
끝난 뒤에야 메타데이터가 쓸모없다는 걸 알게 되므로, 파싱을 여기로 빼서 테스트한다.

[미검증 U1 — docs/perception-s2-runbook.md §4] 위 변형은 단위 테스트로 커버했지만
**Jazzy 의 실제 출력은 확인하지 못했다.** ``verify_s2.sh`` 가 실제 출력을 ``cat -A`` 로
찍고 이 파서가 소화하는지 판정한다. 실패하면 그 원문을 보고 파서를 맞춘다.

실행:
    python3 session_meta.py <출력경로>
환경변수로 입력을 받는다: STAMP GIT_SHA HOSTNAME_ WORLD_RAW TILT_RAW SCENARIO NOTES
"""

import json
import os
import re
import sys

_DECODER = json.JSONDecoder()


def parse_echoed_json(raw):
    """``ros2 topic echo --field data`` 출력에서 JSON 객체를 뽑는다.

    Returns:
        dict: 파싱된 객체.
        ``{"raw": ...}``: 파싱 실패했지만 내용은 있을 때 (원문 보존).
        ``None``: 출력이 비었을 때.
    """
    raw = (raw or "").strip()
    if not raw:
        return None

    for line in raw.splitlines():
        line = line.strip()
        if not line or line == "---":
            continue
        if line.startswith("data:"):
            line = line[len("data:"):].strip()

        # 전체가 따옴표로 감싸인 경우 한 겹 벗긴다.
        if len(line) >= 2 and line[0] == line[-1] and line[0] in "\"'":
            if line[0] == '"':
                try:
                    line = json.loads(line)
                except json.JSONDecodeError:
                    line = line[1:-1]
            else:
                line = line[1:-1]

        start = line.find("{")
        if start < 0:
            continue
        try:
            # raw_decode 는 뒤에 붙은 '---' 같은 잔여물을 무시한다.
            obj, _ = _DECODER.raw_decode(line[start:])
        except json.JSONDecodeError:
            continue
        if isinstance(obj, dict):
            return obj

    return {"raw": raw}


def parse_number(raw):
    """``ros2 param get`` 출력('Double value is: 15.0')에서 숫자를 뽑는다."""
    match = re.search(r"[-+]?\d+(?:\.\d+)?", raw or "")
    return float(match.group()) if match else None


def build_meta(env):
    return {
        "stamp": env.get("STAMP", ""),
        "git_sha": env.get("GIT_SHA", "unknown"),
        "hostname": env.get("HOSTNAME_", ""),
        "world": parse_echoed_json(env.get("WORLD_RAW")),
        "camera_tilt_down_deg": parse_number(env.get("TILT_RAW")),
        "scenario": env.get("SCENARIO", ""),
        "notes": env.get("NOTES", ""),
    }


def main(argv):
    if len(argv) != 2:
        print(f"usage: {argv[0]} <meta.json 경로>", file=sys.stderr)
        return 2
    meta = build_meta(os.environ)
    with open(argv[1], "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
        f.write("\n")

    world = meta["world"]
    if not isinstance(world, dict) or "world_id" not in world:
        print(
            "경고: world_id 를 확인하지 못했다. 어느 월드에서 모은 bag 인지 남지 않는다.\n"
            f"  받은 출력: {str(env_preview(os.environ.get('WORLD_RAW')))}\n"
            "  sim_truth_publisher 가 떠 있는지 확인하세요.",
            file=sys.stderr,
        )
    if meta["camera_tilt_down_deg"] is None:
        print("경고: 카메라 틸트 각도를 확인하지 못했다.", file=sys.stderr)
    return 0


def env_preview(raw, limit=200):
    raw = (raw or "").strip()
    return raw[:limit] + ("..." if len(raw) > limit else "") or "(비어 있음)"


if __name__ == "__main__":
    sys.exit(main(sys.argv))
