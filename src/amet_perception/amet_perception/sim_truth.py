"""시뮬레이터 정답(ground truth) 응답 파싱 (ROS 비의존).

시뮬 REST API 는 HTTP 라 bag 에 안 들어간다. 그래서 폴링해서 ROS 토픽으로 재발행하는데,
그 전에 응답을 검증하고 정규화하는 부분만 여기 모아 ROS 없이 테스트한다.

엔드포인트별 응답 형태
----------------------
``GET /sim/api/pose``
    ``{"x": .., "y": .., "z": .., "yaw": ..}``  — 차량 월드 좌표. yaw 만 주고 roll/pitch 는 없다
    (평지 트랙이라 충분하다). 월드가 없으면 404, 아직 준비 안 됐으면 503 에 ``{"error": ..}``.

``GET /sim/api/objects``
    ``{"world": .., "objects": [{"name", "type", "static", "movable", "origin", "current", "size"}, ..]}``
    ``type`` 은 ``object``(콘) / ``light``(신호등) / ``wall``.
    **``current`` 가 라이브 pose 다.** 콘은 ``movable: true`` 라 차가 치면 밀리므로,
    시작 시점 스냅샷을 재사용하면 충돌 이후 프레임의 라벨이 전부 틀어진다.
"""

import math


class SimTruthError(ValueError):
    """시뮬 응답이 기대한 형태가 아닐 때."""


def yaw_to_quaternion(yaw):
    """yaw(rad) → ``(x, y, z, w)``. 평지 주행이라 roll/pitch 는 0 으로 둔다."""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def parse_vehicle_pose(payload):
    """``GET /pose`` 응답을 ``(x, y, z, yaw)`` 로 정규화한다.

    Raises:
        SimTruthError: 오류 응답이거나 필수 좌표가 없을 때.
    """
    if not isinstance(payload, dict):
        raise SimTruthError(f"pose 응답이 dict 가 아니다: {type(payload).__name__}")
    if "error" in payload:
        raise SimTruthError(f"pose 오류 응답: {payload['error']}")
    try:
        return (
            float(payload["x"]),
            float(payload["y"]),
            float(payload.get("z", 0.0)),
            float(payload["yaw"]),
        )
    except KeyError as exc:
        raise SimTruthError(f"pose 응답에 {exc.args[0]} 가 없다: {sorted(payload)}") from exc
    except (TypeError, ValueError) as exc:
        raise SimTruthError(f"pose 좌표를 숫자로 읽을 수 없다: {payload}") from exc


def parse_objects(payload):
    """``GET /objects`` 응답을 ``(world, objects)`` 로 정규화한다.

    각 object 는 ``current`` 를 우선 쓰고 없으면 ``origin`` 으로 대체한다.
    라벨 생성에 필요한 것만 남긴다: name / type / pose / size.
    """
    if not isinstance(payload, dict):
        raise SimTruthError(f"objects 응답이 dict 가 아니다: {type(payload).__name__}")
    if "error" in payload:
        raise SimTruthError(f"objects 오류 응답: {payload['error']}")
    raw = payload.get("objects")
    if not isinstance(raw, list):
        raise SimTruthError(f"objects 가 list 가 아니다: {type(raw).__name__}")

    out = []
    for item in raw:
        if not isinstance(item, dict) or "name" not in item:
            raise SimTruthError(f"object 항목 형식 오류: {item!r}")
        pose = item.get("current") or item.get("origin")
        if not isinstance(pose, dict):
            raise SimTruthError(f"{item['name']} 에 current/origin 이 없다")
        entry = {
            "name": item["name"],
            "type": item.get("type", "model"),
            "movable": bool(item.get("movable", False)),
            "pose": {
                "x": float(pose["x"]),
                "y": float(pose["y"]),
                "z": float(pose.get("z", 0.0)),
                "yaw": float(pose.get("yaw", 0.0)),
            },
        }
        size = item.get("size")
        if isinstance(size, dict):
            entry["size"] = {
                "x": float(size["x"]),
                "y": float(size["y"]),
                "z": float(size["z"]),
            }
        out.append(entry)
    return payload.get("world", ""), out


def summarize_objects(objects):
    """로그용 요약: ``type`` 별 개수."""
    counts = {}
    for obj in objects:
        counts[obj["type"]] = counts.get(obj["type"], 0) + 1
    return ", ".join(f"{k} {v}" for k, v in sorted(counts.items())) or "없음"
