"""bag 하나를 읽어 YOLO 학습용 이미지+라벨을 생성한다 (S3: 투영 기반 자동 라벨링).

    python3 tools/perception/dataset/generate_labels.py <세션 또는 bag 디렉터리>

무엇을 하나
-----------
프레임마다 그 순간에 가장 가까운 차량 pose(``/sim_truth_publisher/vehicle_pose``),
카메라 각도(``/joint_states``), 물체 위치(``/sim_truth_publisher/objects``)를 찾아
``camera_projection`` 으로 3D bbox 를 이미지에 투영하고 YOLO 형식 라벨을 만든다.

라벨을 만들 수 있는 상태인지는 이미 ``check_bag.py`` 가 검증한다 — 이 스크립트는 그
전제(시계 정합) 위에서 동작하고, 프레임 단위로도 매칭 간격이 큰 경우 개별적으로
건너뛴다(``--max-gap-ms``).

출력
----
``<bag 상위 디렉터리>/dataset/`` (``--output`` 으로 변경 가능) 아래에:

* ``images/<세션>_<프레임번호>.jpg`` — 원본 압축 바이트 그대로 (재인코딩 없음)
* ``labels/<세션>_<프레임번호>.txt`` — YOLO 형식 (``class x_center y_center width height``,
  0~1 정규화). 물체가 안 보이는 프레임은 빈 파일.
* ``classes.txt`` — 클래스 id -> 이름

정확도에 영향을 주는 알려진 가정 (S4 오버레이 육안 검증 대상)
------------------------------------------------------------
* pan 은 항상 0 으로 가정한다 (``camera_projection`` 참고, ``pan_joint_sign`` 미확정).
* 물체 pose 의 ``z`` 를 물체 중심으로 가정한다 (콘은 실측 확인, 다른 물체는 다를 수 있음).
* 시간 매칭은 네 토픽 모두 **bag 이 메시지를 수신한 시각**(rosbag2 recorder 의 시계)을
  쓴다. ``header.stamp``(시뮬 시간)는 안 쓴다 — ``/sim_truth_publisher/objects``
  (``std_msgs/String``)는 애초에 header 가 없어서 쓸 수 없고, 다른 토픽까지 섞어서
  일부는 header.stamp, 일부는 recorder 시각을 쓰면 서로 다른 시계를 비교하게 돼
  매칭이 통째로 깨진다(실제로 겪은 버그). recorder 시각은 네 토픽 모두 같은 프로세스가
  같은 시계로 기록하므로 서로 비교 가능하다.
"""

import argparse
import bisect
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data_collection"))

import camera_projection as cp
import label_refine  # noqa: E402
import dataset_manifest  # noqa: E402

CAMERA_TOPIC = "/camera/image_raw/compressed"
POSE_TOPIC = "/sim_truth_publisher/vehicle_pose"
OBJECTS_TOPIC = "/sim_truth_publisher/objects"
JOINT_TOPIC = "/joint_states"
WORLD_TOPIC = "/sim_truth_publisher/world"
TILT_JOINT_NAME = "camera_tilt_joint"
PAN_JOINT_NAME = "camera_pan_joint"

REQUIRED_TOPICS = (CAMERA_TOPIC, POSE_TOPIC, OBJECTS_TOPIC, JOINT_TOPIC)
REPO_ROOT = dataset_manifest.REPO_ROOT

# sim_truth object "type" -> YOLO class id/이름. "wall"은 검출 대상이 아니라 제외한다.
CLASS_MAP = {
    "object": (0, "cone"),
    "light": (1, "traffic_light"),
}

DEFAULT_MAX_GAP_MS = 100.0

#: ``--pose-lag-ms auto`` 의 기본. 카메라 경로가 pose 보다 늦게 bag 에 들어오는 만큼을
#: header.stamp 로 직접 재서 보정한다. 숫자를 주면 그 값을 쓰고, 0 이면 예전 동작.
DEFAULT_POSE_LAG_MS = "auto"


def header_stamp_ns(msg):
    """메시지의 ``header.stamp`` 를 ns 로. header 가 없거나 0 이면 ``None``."""
    header = getattr(msg, "header", None)
    if header is None:
        return None
    ns = int(header.stamp.sec) * 10 ** 9 + int(header.stamp.nanosec)
    return ns or None


def build_bag_to_sim(items):
    """``(bag_ns, msg)`` 목록에서 **bag 시각 → 시뮬 시각** 구간선형 사상을 만든다.

    header 가 있는 토픽은 두 시계를 모두 갖고 있으므로, 그 쌍으로 사상을 만들면
    **header 가 없는 토픽**(``/sim_truth_publisher/objects`` 는 ``std_msgs/String``)도
    시뮬 시각으로 옮길 수 있다. 두 시계는 일정 오프셋이 아니라 세션 동안 **표류**하므로
    상수 하나로는 안 되고 구간선형이어야 한다.
    """
    pairs = [(bag, header_stamp_ns(m)) for bag, m in items]
    pairs = sorted((b, h) for b, h in pairs if h)
    if len(pairs) < 2:
        return None
    bags = [b for b, _ in pairs]
    sims = [h for _, h in pairs]

    def convert(bag_ns):
        i = bisect.bisect_left(bags, bag_ns)
        if i == 0:
            return sims[0] + (bag_ns - bags[0])
        if i >= len(bags):
            return sims[-1] + (bag_ns - bags[-1])
        span = bags[i] - bags[i - 1]
        a = 0.0 if span <= 0 else (bag_ns - bags[i - 1]) / span
        return int(sims[i - 1] + a * (sims[i] - sims[i - 1]))

    return convert


def retime(items, to_sim):
    """``(bag_ns, msg)`` 를 시뮬 시각 기준으로 바꾼다. header 가 있으면 그것을 쓴다."""
    out = []
    for bag_ns, msg in items:
        h = header_stamp_ns(msg)
        out.append((h if h else to_sim(bag_ns), msg))
    out.sort(key=lambda it: it[0])
    return out


def measure_camera_lag_ms(data):
    """카메라가 pose 보다 얼마나 늦게 bag 에 도착하는지 잰다 (ms).

    두 토픽 모두 같은 시뮬 시계로 ``header.stamp`` 를 달고 나오지만, bag 에 기록되는
    시각은 각자의 경로 지연만큼 늦다. 카메라는 JPEG 인코딩 + gz 브리지 + DDS 를 거쳐
    **50 ms 이상** 늦다(2026-08-23 실측: 두 세션에서 53.4 / 51.4 ms). pose 는 3~10 ms 다.

    bag 수신 시각으로 매칭하면 이미지가 **미래의 pose** 와 짝지어진다. 직진에서는 티가
    안 나지만 회전 중에는 모든 물체가 yaw_rate x lag 만큼 **거리와 무관하게** 밀린다 —
    먼 물체일수록 박스 크기 대비 치명적이다.

    Returns:
        float: 보정할 지연(ms). 잴 수 없으면 0.0.
    """
    def offsets(items):
        out = []
        for bag_ns, msg in items:
            header = getattr(msg, "header", None)
            if header is None:
                continue
            h = int(header.stamp.sec) * 10 ** 9 + int(header.stamp.nanosec)
            if h:
                out.append((bag_ns - h) / 1e6)
        return sorted(out)

    cam, pose = offsets(data["camera"]), offsets(data["pose"])
    if len(cam) < 10 or len(pose) < 10:
        return 0.0
    return cam[len(cam) // 2] - pose[len(pose) // 2]


def read_bag_messages(bag_path):
    """bag 을 순차로 읽어 필요한 토픽의 메시지를 모은다.

    시간 매칭에는 메시지 자체의 ``header.stamp`` 대신 **bag 이 기록한 수신 시각**
    (``reader.read_next()`` 의 세 번째 반환값)을 모든 토픽에 동일하게 쓴다.

    ``/sim_truth_publisher/objects`` 는 ``std_msgs/String`` 이라 header 가 없어서
    애초에 ``header.stamp`` 를 쓸 수 없었는데, 처음 구현에서는 이 토픽만 bag 기록
    시각을, 나머지는 ``header.stamp``(시뮬 시간)를 써서 **서로 다른 시계**를
    비교하는 버그가 있었다 — 그러면 objects 매칭 간격이 항상 크게 나와 모든
    프레임이 걸러진다(실제로 발견됨). 네 토픽 모두 같은 레코더 프로세스가 같은
    시계로 수신 시각을 기록하므로, 이 값으로 통일하면 서로 비교 가능하다.

    bag 읽기는 ``bag_reader`` 가 맡는다 — ROS 2 가 있으면 ``rosbag2_py``, 없으면 pip 의
    ``rosbags`` 를 쓴다. 그래서 이 스크립트는 학습 PC(ROS 미설치)에서도 돈다.

    Returns:
        dict: ``camera`` -> [(bag_stamp_ns, CompressedImage), ...]
              ``joint`` -> [(bag_stamp_ns, JointState), ...]
              ``pose`` -> [(bag_stamp_ns, PoseStamped), ...]
              ``objects`` -> [(bag_stamp_ns, list[dict]), ...]
    """
    from bag_reader import open_bag

    #: 토픽 -> 결과 키. 여기 없는 토픽은 읽지 않는다.
    keys = {
        CAMERA_TOPIC: "camera",
        JOINT_TOPIC: "joint",
        POSE_TOPIC: "pose",
        OBJECTS_TOPIC: "objects",
        WORLD_TOPIC: "world",
    }
    out = {k: [] for k in ("camera", "joint", "pose", "objects", "world")}

    with open_bag(bag_path) as bag:
        missing = [t for t in REQUIRED_TOPICS if t not in bag.types]
        if missing:
            raise SystemExit(
                "필수 토픽이 bag 에 없다: " + ", ".join(missing) +
                "\ncheck_bag.py 로 먼저 검증하세요."
            )
        for topic, msg, stamp_ns in bag.messages(keys):
            key = keys[topic]
            if key == "objects":
                try:
                    out["objects"].append((stamp_ns, json.loads(msg.data).get("objects", [])))
                except (json.JSONDecodeError, AttributeError):
                    out["objects"].append((stamp_ns, []))
            elif key == "world":
                try:
                    out["world"].append((stamp_ns, json.loads(msg.data)))
                except (json.JSONDecodeError, AttributeError):
                    pass
            else:
                out[key].append((stamp_ns, msg))

    for key in out:
        out[key].sort(key=lambda item: item[0])
    return out


def find_nearest(sorted_items, stamp_ns):
    """``sorted_items`` (stamp 오름차순 정렬된 (stamp, value) 목록)에서 ``stamp_ns`` 에
    가장 가까운 항목과 그 간격(ms)을 돌려준다. 비어있으면 ``(None, None)``."""
    if not sorted_items:
        return None, None
    stamps = [item[0] for item in sorted_items]
    i = bisect.bisect_left(stamps, stamp_ns)
    candidates = [j for j in (i - 1, i) if 0 <= j < len(stamps)]
    best_j = min(candidates, key=lambda j: abs(stamps[j] - stamp_ns))
    gap_ms = abs(stamps[best_j] - stamp_ns) / 1e6
    return sorted_items[best_j][1], gap_ms


def extract_tilt_rad(joint_msg):
    if TILT_JOINT_NAME not in joint_msg.name:
        return None
    return joint_msg.position[joint_msg.name.index(TILT_JOINT_NAME)]


def extract_pan_rad(joint_msg):
    if PAN_JOINT_NAME not in joint_msg.name:
        return 0.0
    return joint_msg.position[joint_msg.name.index(PAN_JOINT_NAME)]


def interpolate_vehicle_pose(items, stamp_ns):
    """``stamp_ns`` 시점의 차량 pose 를 **선형 보간**해서 ``(x, y, z, yaw)`` 로 준다.

    왜 최근접이 아니라 보간인가: pose 는 약 21 Hz(주기 47 ms)다. 최근접을 쓰면 최대
    ±24 ms 의 양자화 오차가 남고, **2 rad/s 로 돌 때 ±9.7 px** 이다 — 관측된 가로 산포
    (σ≈10 px)와 같은 크기다. 게다가 지연 보정(``--pose-lag-ms``)이 샘플 간격보다 작으면
    같은 샘플이 다시 선택돼 **보정이 통째로 무시된다**(2026-08-23 에 실제로 그랬다:
    지연 28.8 ms 세션에서 v3 와 v4 라벨이 완전히 동일했다).

    yaw 는 ±pi 경계를 넘을 수 있으므로 차이를 정규화해서 보간한다.

    Returns:
        ``((x, y, z, yaw), gap_ms)``. 두 샘플 사이면 ``gap_ms`` 는 0 이고, 양 끝
        바깥이면 가장 가까운 샘플까지의 거리다(호출자가 ``max_gap_ms`` 로 거른다).
    """
    if not items:
        return None, float("inf")
    stamps = [it[0] for it in items]
    i = bisect.bisect_left(stamps, stamp_ns)
    if i == 0 or i >= len(items):
        j = 0 if i == 0 else len(items) - 1
        return pose_tuple(items[j][1]), abs(stamps[j] - stamp_ns) / 1e6
    (t0, m0), (t1, m1) = items[i - 1], items[i]
    span = t1 - t0
    a = 0.0 if span <= 0 else (stamp_ns - t0) / span
    p0, p1 = pose_tuple(m0), pose_tuple(m1)
    dyaw = (p1[3] - p0[3] + math.pi) % (2 * math.pi) - math.pi
    return (p0[0] + a * (p1[0] - p0[0]),
            p0[1] + a * (p1[1] - p0[1]),
            p0[2] + a * (p1[2] - p0[2]),
            p0[3] + a * dyaw), 0.0


def pose_tuple(msg):
    """PoseStamped -> ``(x, y, z, yaw)``."""
    return (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z,
            quaternion_to_yaw(msg.pose.orientation.z, msg.pose.orientation.w))


def quaternion_to_yaw(qz, qw):
    """roll/pitch=0 (이 레포 전역 평지 가정) 인 쿼터니언에서 yaw 를 뽑는다."""
    return 2.0 * math.atan2(qz, qw)


def guess_extension(msg_format):
    fmt = (msg_format or "").lower()
    return "png" if "png" in fmt else "jpg"


def load_collision_offsets(world_payload):
    """월드별 collision 박스 중심 오프셋 표를 읽는다.

    시뮬 API 의 물체 pose 는 **모델 원점**이라 박스 중심과 다를 수 있다. 콘은 오프셋 0
    이지만 신호등은 +0.0707 m 다 — 이걸 빼먹으면 신호등 라벨이 박스 하나만큼 아래로
    밀린다(2026-08-21 데이터에서 실제로 발생, 세로 편향 +13.2 px).

    표는 ``config/world/<world_id>/collision_offsets.json`` 이고
    ``extract_world_offsets.py`` 가 월드 SDF 에서 만든다. 없으면 보정 없이(예전 동작)
    진행하되 경고한다.


    Returns:
        dict: ``{모델이름: (dx, dy, dz)}``. 표가 없으면 빈 dict.
    """
    world_id = (world_payload or {}).get("world_id")
    if not world_id:
        print("  경고: bag 에 world 정보가 없어 collision 오프셋 보정을 건너뛴다 "
              "(신호등 라벨이 아래로 밀릴 수 있다).", file=sys.stderr)
        return {}
    path = REPO_ROOT / "config" / "world" / world_id / "collision_offsets.json"
    if not path.exists():
        print(f"  경고: {path.relative_to(REPO_ROOT)} 가 없어 보정을 건너뛴다. "
              "tools/perception/dataset/extract_world_offsets.py 를 먼저 돌린다.",
              file=sys.stderr)
        return {}
    data = json.loads(path.read_text(encoding="utf-8"))
    return {name: tuple(entry.get("offset", (0, 0, 0)))
            for name, entry in data.get("models", {}).items()}

def load_visual_geometry(world_id):
    """``config/world/<id>/visual_geometry.json`` — **보이는 메시** 기준 박스 기하.

    ``objects`` 토픽의 ``size`` 는 collision 박스다. 신호등은 그게 하우징보다 4 배 두꺼워
    (0.0326 vs 0.008) 정면에서 박스가 눈에 띄게 넓어진다. 이 표가 있으면 그 물체는
    collision 대신 여기 값을 쓴다.

    Returns:
        dict: ``{모델이름: {"offset": (dx,dy,dz), "size": {...}, "pitch": rad}}``.
        파일이 없으면 빈 dict — 예전 동작(collision 기준)으로 돌아간다.
    """
    path = REPO_ROOT / "config" / "world" / world_id / "visual_geometry.json"
    if not path.exists():
        return {}
    raw = json.loads(path.read_text(encoding="utf-8"))

    def parse(entry):
        sx, sy, sz = entry["size"]
        return {
            "offset": tuple(entry["offset"]),
            "size": {"x": sx, "y": sy, "z": sz},
            "pitch": float(entry.get("pitch", 0.0)),
            "shape": entry.get("shape", "box"),
        }

    # 이름별(신호등)과 type 별(콘) 둘 다 지원한다. type 별이면 콘을 재배치해도 유지된다.
    return {
        "by_name": {n: parse(e) for n, e in raw.get("models", {}).items()},
        "by_type": {t: parse(e) for t, e in raw.get("by_type", {}).items()},
    }


def session_context(bag_path):
    """세션 ``meta.json`` 에서 매니페스트용 scenario/environment 를 만든다.

    record_session.sh 가 이미 시나리오·월드·카메라 각도를 기록해 두므로 사람이 TODO 를
    다시 채우지 않아도 된다. meta.json 이 없으면(직접 만든 bag) TODO 를 남긴다.
    """
    scenario = "TODO: 시나리오/맵 정보를 채워주세요"
    environment = "TODO: 환경 조건을 채워주세요"
    try:
        meta = json.loads((bag_path.parent / "meta.json").read_text(encoding="utf-8"))
    except Exception:
        return scenario, environment

    if meta.get("scenario"):
        scenario = meta["scenario"]

    parts = [f"시뮬 {(meta.get('world') or {}).get('display', '월드 미기록')}"]
    if meta.get("camera_tilt_down_deg") is not None:
        parts.append(f"카메라 tilt {meta['camera_tilt_down_deg']:g}deg 아래")
    tag = bag_path.parent.name.split("_", 2)[2:]   # <날짜>_<시각>_<태그>
    if tag:
        parts.append(f"태그 {tag[0]}")
    if meta.get("notes"):
        parts.append(meta["notes"])
    return scenario, ", ".join(parts)


def generate(bag_path, output_dir, max_gap_ms, pan_warn_tolerance_rad, pose_lag_ms=0.0,
             time_source="header", refine_lights=True):
    bag_path = Path(bag_path)
    session_name = bag_path.parent.name if bag_path.name == "bag" else bag_path.name

    print(f"bag 읽는 중: {bag_path}")
    data = read_bag_messages(bag_path)
    print(
        f"  camera={len(data['camera'])} joint={len(data['joint'])} "
        f"pose={len(data['pose'])} objects={len(data['objects'])}"
    )

    world_payload = data["world"][0][1] if data["world"] else None
    refine_stats = {}
    offsets = load_collision_offsets(world_payload)
    world_id = (world_payload or {}).get("world_id", "")
    visual = load_visual_geometry(world_id)
    if visual and (visual["by_name"] or visual["by_type"]):
        parts = [f"{k} {v['shape']} size={tuple(round(x, 4) for x in v['size'].values())}"
                 for k, v in sorted(visual["by_name"].items())]
        parts += [f"type:{k} {v['shape']} size={tuple(round(x, 4) for x in v['size'].values())}"
                  for k, v in sorted(visual["by_type"].items())]
        print("  보이는 메시 기하 적용: " + ", ".join(parts))
    nonzero = {k: v for k, v in offsets.items() if any(v)}
    if nonzero:
        print("  박스 중심 보정: " + ", ".join(f"{k} {tuple(v)}" for k, v in sorted(nonzero.items())))

    images_dir = output_dir / "images"
    labels_dir = output_dir / "labels"
    images_dir.mkdir(parents=True, exist_ok=True)
    labels_dir.mkdir(parents=True, exist_ok=True)

    class_counts = {name: 0 for _, name in CLASS_MAP.values()}
    frame_count = 0
    skipped_gap = 0
    skipped_decode = 0
    pan_warned = False

    # 카메라 경로(JPEG 인코딩 + 브리지 + DDS)가 pose 폴링보다 느려서, bag 수신 시각으로
    # 맞추면 이미지가 **더 늦은** pose 와 짝지어진다. 직진에서는 안 보이지만 회전 중에는
    # 모든 물체가 yaw_rate*dt 만큼 거리와 무관하게 밀린다(2026-08-23 실측 12.1 px per rad/s).
    # header.stamp(시뮬 시계)로 맞출 수 있으면 그게 정확하다 — 경로별 지연이 **프레임마다**
    # 다르므로 세션 중앙값 하나로 빼는 것으로는 지터가 남는다. 2026-08-23 실측: 카메라
    # header 간격은 65 ms 로 단조롭고, bag 수신 시각과의 차이만 흔들린다.
    to_sim = build_bag_to_sim(data["pose"]) if time_source != "bag" else None
    if to_sim is not None and all(header_stamp_ns(m) for _, m in data["camera"][:5]):
        for key in ("camera", "joint", "pose", "world"):
            data[key] = retime(data[key], to_sim)
        data["objects"] = [(to_sim(b), v) for b, v in data["objects"]]
        data["objects"].sort(key=lambda it: it[0])
        print("  시각 기준: header.stamp (시뮬 시계) — 경로 지연 보정 불필요")
        pose_lag_ms = 0.0
    elif pose_lag_ms == "auto":
        pose_lag_ms = measure_camera_lag_ms(data)
        print(f"  시각 기준: bag 수신 시각. 카메라 경로 지연 실측 {pose_lag_ms:.1f} ms 만큼 앞당긴다")
    lag_ns = int(float(pose_lag_ms) * 1e6)
    for stamp_ns, cam_msg in data["camera"]:
        ref_ns = stamp_ns - lag_ns
        joint_msg, joint_gap = find_nearest(data["joint"], ref_ns)
        vehicle_pose, pose_gap = interpolate_vehicle_pose(data["pose"], ref_ns)
        objects, objects_gap = find_nearest(data["objects"], ref_ns)

        if joint_msg is None or vehicle_pose is None or objects is None:
            skipped_gap += 1
            continue
        if max(joint_gap, pose_gap, objects_gap) > max_gap_ms:
            skipped_gap += 1
            continue

        tilt_rad = extract_tilt_rad(joint_msg)
        if tilt_rad is None:
            skipped_gap += 1
            continue
        pan_rad = extract_pan_rad(joint_msg)
        if abs(pan_rad) > pan_warn_tolerance_rad and not pan_warned:
            pan_warned = True
            print(
                f"  경고: pan 이 {pan_rad:.3f}rad 로 0 이 아니다. "
                "이 스크립트는 pan 회전을 모델링하지 않아 라벨이 부정확할 수 있다.",
                file=sys.stderr,
            )

        pitch_down_rad = cp.tilt_joint_to_pitch_down_rad(tilt_rad)
        vehicle_pose = (
            vehicle_pose[0],
            vehicle_pose[1],
            vehicle_pose[2],
            vehicle_pose[3],
        )

        # 원본 바이트 검증 + 실제 해상도 확인 (재인코딩은 하지 않는다 — collect_frames.py 와 동일 원칙).
        arr = np.frombuffer(bytes(cam_msg.data), dtype=np.uint8)
        decoded = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if decoded is None:
            skipped_decode += 1
            continue
        height, width = decoded.shape[:2]
        frame_hsv = None      # 신호등 정제에 쓴다. 프레임당 한 번만 변환한다.

        labels = []
        for obj in objects:
            class_info = CLASS_MAP.get(obj.get("type"))
            if class_info is None:
                continue
            class_id, class_name = class_info
            pose = obj.get("pose")
            size = obj.get("size")
            if pose is None or size is None:
                continue

            # 보이는 메시 기하가 있으면 collision 대신 그걸 쓴다(신호등 패널).
            # 없으면 collision 박스 + 중심 오프셋 — 예전 동작이다.
            vis = (visual.get("by_name", {}).get(obj.get("name"))
                   or visual.get("by_type", {}).get(obj.get("type")))
            if vis is not None:
                pose = cp.apply_center_offset(pose, vis["offset"])
                pose = dict(pose, pitch=vis["pitch"])
                size = vis["size"]
                shape = vis["shape"]
            else:
                shape = "box"
                # 시뮬 API pose 는 모델 원점 -> 박스 중심으로 옮긴다 (콘은 오프셋 0).
                pose = cp.apply_center_offset(pose, offsets.get(obj.get("name")))
            bbox = cp.project_object_bbox(pose, size, vehicle_pose, pitch_down_rad, shape=shape)
            if bbox is None:
                continue

            # 보이는 픽셀로 박스를 다듬는다. 투영 잔차와 기하 모델의 한계를 동시에
            # 흡수한다(label_refine 모듈 주석에 실험 근거). 실패하면 투영 박스를 쓴다.
            #
            # 먼 물체일수록 효과가 크다 — 투영 잔차 3 px 는 60 px 박스에서 5% 지만
            # 14 px 박스에서는 21% 다. 콘 12~16 px 에서 IoU 0.119 -> 0.708.
            mask_fn = label_refine.MASKS.get(class_name)
            if refine_lights and mask_fn is not None:
                if frame_hsv is None:
                    frame_hsv = cv2.cvtColor(decoded, cv2.COLOR_BGR2HSV)
                refined, why = label_refine.refine_bbox(decoded, bbox, hsv=frame_hsv,
                                                        mask_fn=mask_fn)
                key = f"{class_name}:{why}"
                refine_stats[key] = refine_stats.get(key, 0) + 1
                if refined is not None:
                    bbox = refined
            bbox = cp.clip_bbox_to_image(bbox, image_width=width, image_height=height)
            if bbox is None:
                continue

            x, y, w, h = cp.bbox_to_yolo(bbox, image_width=width, image_height=height)
            labels.append(f"{class_id} {x:.6f} {y:.6f} {w:.6f} {h:.6f}")
            class_counts[class_name] += 1

        frame_count += 1
        stem = f"{session_name}_{frame_count:06d}"
        ext = guess_extension(getattr(cam_msg, "format", ""))
        (images_dir / f"{stem}.{ext}").write_bytes(bytes(cam_msg.data))
        (labels_dir / f"{stem}.txt").write_text(
            "\n".join(labels) + ("\n" if labels else ""), encoding="utf-8"
        )

    class_names_sorted = [name for _, name in sorted(CLASS_MAP.values())]
    (output_dir / "classes.txt").write_text("\n".join(class_names_sorted) + "\n", encoding="utf-8")

    print(f"\n생성된 프레임: {frame_count}")
    print(f"건너뜀 (시계 매칭 간격 > {max_gap_ms:.0f}ms 또는 필수 데이터 없음): {skipped_gap}")
    if skipped_decode:
        print(f"건너뜀 (이미지 디코딩 실패): {skipped_decode}")
    for name, count in class_counts.items():
        print(f"  {name}: {count}개 박스")
    if refine_stats:
        for cls in ("cone", "traffic_light"):
            items = {k.split(":", 1)[1]: v for k, v in refine_stats.items()
                     if k.startswith(cls + ":")}
            total = sum(items.values())
            if not total:
                continue
            ok = items.pop("ok", 0)
            detail = ", ".join(f"{k} {v}" for k, v in sorted(items.items()))
            print(f"  {cls} 색 정제: {ok}/{total} ({ok / total:.1%})"
                  + (f"   실패 {detail}" if detail else ""))
    print(f"\n저장 위치: {output_dir}")

    scenario, environment = session_context(bag_path)
    dataset_manifest.append_entry({
        "id": f"labels-{session_name}",
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "collector": dataset_manifest.get_collector(),
        "git_commit": dataset_manifest.get_git_commit(),
        "source": "S3 투영 기반 자동 라벨 생성 (tools/perception/dataset/generate_labels.py)",
        # 경로는 레포 상대경로로 — 절대경로면 사람마다 달라 목록이 쓸모없어진다
        "source_bag": dataset_manifest.rel_path(bag_path),
        "artifact_path": dataset_manifest.rel_path(output_dir),
        "frame_count": frame_count,
        "skipped_frame_count": skipped_gap + skipped_decode,
        "max_gap_ms": max_gap_ms,
        "pose_lag_ms": round(float(pose_lag_ms), 2),
        "time_source": time_source,
        "class_counts": class_counts,
        "scenario": scenario,
        "environment": environment,
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="세션 디렉터리(내부에 bag/ 포함) 또는 bag 디렉터리 자체")
    parser.add_argument("--output", help="출력 디렉터리 (기본: bag 상위 디렉터리/dataset)")
    parser.add_argument(
        "--no-refine-lights", action="store_true",
        help="박스를 보이는 픽셀로 다듬지 않는다(투영 박스 그대로). 비교용",
    )
    parser.add_argument(
        "--time-source", choices=("header", "bag"), default="header",
        help="header: 각 토픽의 header.stamp(시뮬 시계)로 맞춘다(기본, 정확). "
             "bag: 예전처럼 bag 수신 시각으로 맞추고 --pose-lag-ms 로 보정한다",
    )
    parser.add_argument(
        "--pose-lag-ms", default=DEFAULT_POSE_LAG_MS,
        help="카메라가 pose 보다 이만큼(ms) 늦게 도착한다고 보고 매칭을 앞당긴다. "
             f"'auto' 면 header.stamp 로 직접 잰다 (기본 {DEFAULT_POSE_LAG_MS}). 0 이면 예전 동작",
    )
    parser.add_argument(
        "--max-gap-ms", type=float, default=DEFAULT_MAX_GAP_MS,
        help=f"이 값(ms)을 넘는 매칭 간격이 있으면 프레임을 건너뜀 (기본 {DEFAULT_MAX_GAP_MS})",
    )
    parser.add_argument(
        "--pan-warn-tolerance-deg", type=float, default=1.0,
        help="이 값(deg)을 넘는 pan 이 관측되면 경고 (기본 1.0)",
    )
    args = parser.parse_args()

    bag_path = Path(args.bag).expanduser()
    if (bag_path / "bag").exists():
        bag_path = bag_path / "bag"
    if not bag_path.exists():
        raise SystemExit(f"bag 경로를 찾을 수 없다: {bag_path}")

    output_dir = Path(args.output).expanduser() if args.output else bag_path.parent / "dataset"

    generate(bag_path, output_dir, args.max_gap_ms,
             math.radians(args.pan_warn_tolerance_deg),
             args.pose_lag_ms if args.pose_lag_ms == "auto" else float(args.pose_lag_ms),
             args.time_source, not args.no_refine_lights)


if __name__ == "__main__":
    main()
