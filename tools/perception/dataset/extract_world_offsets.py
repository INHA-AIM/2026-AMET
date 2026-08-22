"""월드 SDF 에서 물체의 **collision 박스 중심 오프셋**을 뽑아 config/world 에 저장한다.

    python3 tools/perception/dataset/extract_world_offsets.py            # 시뮬에 있는 월드 전부
    python3 tools/perception/dataset/extract_world_offsets.py <world 파일>

왜 필요한가
-----------
``/sim/api/objects`` (그리고 그걸 재발행하는 ``/sim_truth_publisher/objects``) 가 주는
``pose`` 는 **모델 원점**이고, 우리가 라벨을 만들 때 쓰는 박스의 중심이 아니다. 둘의 차이는
SDF 의 ``<collision><pose>`` 에 들어 있다.

    cone*   : model pose z = 0.19  · collision pose (0, 0, 0)       -> 원점 = 박스 중심
    light1  : model pose z = 0.0   · collision pose (0, 0, 0.0707)  -> 원점 = 바닥, 중심은 +7.07 cm

이 차이를 무시하면 **신호등 라벨이 박스 하나만큼 아래로 밀린다**(2026-08-21 데이터에서 실제로
발생: 세로 편향 +13.2 px, 박스 높이 median 15.4 px). 콘은 오프셋이 0 이라 편향이 없었고,
그래서 투영 코드가 정상인데도 신호등만 틀렸다.

산출물은 ``config/world/<world_id>/collision_offsets.json`` 이고
[`generate_labels.py`](./generate_labels.py) 가 이걸 읽어 pose 를 박스 중심으로 옮긴다.
월드가 바뀌면 이 스크립트를 다시 돌린다.
"""

import argparse
import json
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_WORLD_DIR = Path("/opt/physicar/src/physicar-sim/share/worlds")


def parse_pose(text):
    """SDF ``<pose>`` 문자열 -> (x, y, z, roll, pitch, yaw). 없으면 전부 0."""
    values = [float(v) for v in (text or "0 0 0 0 0 0").split()]
    values += [0.0] * (6 - len(values))
    return tuple(values[:6])


def extract(world_file):
    """월드 SDF -> ``{"world": ..., "models": {name: {...}}}``."""
    root = ET.parse(world_file).getroot()
    models = {}
    for model in root.iter("model"):
        name = model.get("name")
        if not name:
            continue
        entry = {}
        for link in model.findall("link"):
            collision = link.find("collision")
            if collision is None:
                continue
            cx, cy, cz, _, _, _ = parse_pose(collision.findtext("pose"))
            size = collision.findtext("geometry/box/size")
            entry["offset"] = [round(cx, 6), round(cy, 6), round(cz, 6)]
            if size:
                entry["size"] = [round(float(v), 6) for v in size.split()]
            # 시각 모델이 collision 과 다르게 기울어져 있으면 참고용으로 남긴다
            # (라벨 박스는 collision 을 쓴다 — 실루엣 차이가 수 mm 수준이라 무시).
            visual = link.find("visual")
            if visual is not None:
                _, _, _, _, vpitch, _ = parse_pose(visual.findtext("pose"))
                if abs(vpitch) > 1e-6:
                    entry["visual_pitch_rad"] = round(vpitch, 6)
            break
        if entry:
            models[name] = entry
    world = root.findtext("world/name") or Path(world_file).stem
    return {"world": world, "models": models}


def world_id_of(world_file):
    """파일명 ``custom_<world_id>.world`` -> world_id."""
    m = re.match(r"custom_([0-9a-f]{32})$", Path(world_file).stem)
    return m.group(1) if m else None


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("worlds", nargs="*", help="월드 .world 파일 (기본: 시뮬 설치 경로 전부)")
    parser.add_argument("--print-only", action="store_true", help="저장하지 않고 출력만")
    args = parser.parse_args()

    files = [Path(w) for w in args.worlds] or sorted(DEFAULT_WORLD_DIR.glob("custom_*.world"))
    if not files:
        raise SystemExit(f"월드 파일을 찾지 못했다: {DEFAULT_WORLD_DIR}")

    for world_file in files:
        wid = world_id_of(world_file)
        data = extract(world_file)
        data["source"] = str(world_file)
        data["note"] = ("SDF <collision><pose> 오프셋. 시뮬 API 의 pose 는 모델 원점이므로, "
                        "라벨용 박스 중심으로 옮길 때 이 값을 더한다 "
                        "(offset 은 모델 좌표계 기준 — yaw 만큼 회전해서 적용).")
        offsets = {k: v for k, v in data["models"].items() if any(v.get("offset", []))}
        print(f"{world_file.name}: 모델 {len(data['models'])}개, "
              f"오프셋 0 이 아닌 모델 {len(offsets)}개 {list(offsets)}")
        for name, entry in sorted(data["models"].items()):
            print(f"   {name:10s} offset={entry.get('offset')} size={entry.get('size')}"
                  + (f" visual_pitch={entry['visual_pitch_rad']}" if "visual_pitch_rad" in entry else ""))
        if args.print_only or not wid:
            if not wid:
                print(f"   (world_id 를 파일명에서 읽지 못해 저장하지 않았다: {world_file.name})",
                      file=sys.stderr)
            continue
        out_dir = REPO_ROOT / "config" / "world" / wid
        out_dir.mkdir(parents=True, exist_ok=True)
        out = out_dir / "collision_offsets.json"
        out.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"   -> {out.relative_to(REPO_ROOT)}")


if __name__ == "__main__":
    main()
