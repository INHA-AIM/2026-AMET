"""녹화한 세션이 **쓸 만한 주행이었나**를 bag 만 보고 판정한다.

    python3 tools/perception/data_collection/session_report.py data/sessions/<세션>
    python3 tools/perception/data_collection/session_report.py data/sessions/*/

`check_bag.py` 와 역할이 다르다. 그쪽은 **라벨을 만들 수 있는 상태인가**(필수 토픽·시계
정합)를 보고, 이쪽은 **무엇이 담겼나**를 본다 — 한 바퀴를 돌았는지, 콘마다 몇 프레임을
얻었는지, 검출기가 붙어 있었다면 몇 %에서 뭘 봤는지.

왜 필요한가
-----------
녹화가 끝난 직후에는 "잘 됐나?"를 눈으로 확인할 방법이 없다. 프레임 수만 보면 정상인데
실제로는 반 바퀴만 돌았거나, 콘 옆을 스치지 않아 근거리 표본이 0 인 경우가 있다. 로컬로
600 MB 를 옮긴 뒤에 알면 늦다.

읽는 것
-------
* ``/sim_truth_publisher/vehicle_pose``  — 주행 거리·랩 완주·방향
* ``/sim_truth_publisher/objects``       — **녹화 당시** 콘 좌표 (재배치했다면 그 배치)
* ``/sim_truth_publisher/traffic_lights``— 색 전환 시각
* ``/amet/perception/state``             — 검출기가 같이 녹화됐을 때만
* ``/amet_detector/latency``             — 같음

랩 완주는 **shoelace 면적**으로 본다. 대회 월드 센터라인을 한 바퀴 돌면 +35.6 m² 이고
부호가 +면 반시계다(CLAUDE.md "주행 방향"). 절반만 돌면 면적이 눈에 띄게 작아진다.
"""

import argparse
import json
import math
import pathlib
import sys
from collections import defaultdict

VEHICLE = "/sim_truth_publisher/vehicle_pose"
OBJECTS = "/sim_truth_publisher/objects"
LIGHTS = "/sim_truth_publisher/traffic_lights"
STATE = "/amet/perception/state"
LATENCY = "/amet_detector/latency"

WANTED = (VEHICLE, OBJECTS, LIGHTS, STATE, LATENCY)

# 대회 월드 한 바퀴(센터라인 30.505 m)의 shoelace 면적. 이보다 크게 작으면 완주가 아니다.
LAP_AREA_M2 = 35.56
TRAFFIC_NAMES = {0: "unknown", 1: "red", 2: "yellow", 3: "green"}
# 콘 접근 표본을 세는 거리들. 0.5 m 는 "옆을 스쳤다"에 해당한다 (콘 반폭 0.09 + 차 반폭 0.098).
NEAR_BANDS = (0.5, 1.0, 2.0, 3.0, 5.0)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def path_summary(points):
    """[(t, x, y, yaw)] -> 주행 요약. 순수 함수 (ROS 없이 테스트 가능)."""
    if len(points) < 2:
        return None
    duration = points[-1][0] - points[0][0]
    length = sum(math.dist(points[i][1:3], points[i + 1][1:3]) for i in range(len(points) - 1))
    area = 0.5 * sum(points[i][1] * points[i + 1][2] - points[i + 1][1] * points[i][2]
                     for i in range(len(points) - 1))
    turned = 0.0
    for i in range(len(points) - 1):
        d = points[i + 1][3] - points[i][3]
        turned += (d + math.pi) % (2 * math.pi) - math.pi   # 랩어라운드 제거
    return {
        "duration_s": duration,
        "path_m": length,
        "speed_mps": length / duration if duration > 0 else 0.0,
        "area_m2": area,
        "direction": "CCW" if area > 0 else "CW",
        "turned_deg": math.degrees(turned),
        "lap_fraction": abs(area) / LAP_AREA_M2,
    }


def near_counts(points, target, bands=NEAR_BANDS):
    """물체까지의 거리별 프레임 수. 순수 함수."""
    d = [math.dist((x, y), target) for _, x, y, _ in points]
    return min(d), {b: sum(1 for v in d if v <= b) for b in bands}


def read_bag(bag_dir):
    """필요한 토픽만 읽어 {토픽: [(ns, msg)]} 로 준다. ROS 의존은 여기뿐이다."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    present = [t for t in WANTED if t in types]
    if not present:
        return {}
    reader.set_filter(rosbag2_py.StorageFilter(topics=present))
    out = defaultdict(list)
    while reader.has_next():
        name, data, stamp = reader.read_next()
        out[name].append((stamp, deserialize_message(data, get_message(types[name]))))
    return out


def report(session):
    session = pathlib.Path(session)
    bag = session / "bag"
    if not bag.is_dir():
        print(f"{session.name}: bag 이 없다")
        return
    print(f"\n{'=' * 76}\n{session.name}\n{'=' * 76}")
    meta = session / "meta.json"
    if meta.exists():
        m = json.loads(meta.read_text())
        if m.get("scenario"):
            print(f"시나리오: {m['scenario']}")
        print(f"월드: {m.get('world', {}).get('display', '?')}  "
              f"틸트 {m.get('camera_tilt_down_deg', '?')}도  커밋 {m.get('git_sha', '?')}")

    data = read_bag(bag)

    points = []
    for stamp, msg in data.get(VEHICLE, []):
        p = msg.pose.position
        points.append((stamp / 1e9, p.x, p.y, yaw_of(msg.pose.orientation)))
    summary = path_summary(points)
    if summary:
        print(f"주행 {summary['duration_s']:.1f}s  경로 {summary['path_m']:.2f} m  "
              f"평균 {summary['speed_mps']:.3f} m/s  면적 {summary['area_m2']:+.2f} m2 "
              f"({summary['direction']}, 랩 {summary['lap_fraction']:.2f})  "
              f"yaw누적 {summary['turned_deg']:+.0f}도")
        if summary["lap_fraction"] < 0.9:
            print("  ! 한 바퀴를 채우지 못했다 — 구간이 빠졌을 수 있다")

    objects = data.get(OBJECTS, [])
    cones = {}
    if objects:
        for o in json.loads(objects[0][1].data)["objects"]:
            if o["type"] == "object":
                cones[o["name"]] = (o["pose"]["x"], o["pose"]["y"])
        print("콘(녹화 당시):", "  ".join(f"{n}({x:.2f},{y:.2f})" for n, (x, y) in sorted(cones.items())))

    if cones and points:
        head = "  ".join(f"<={b}m" for b in NEAR_BANDS)
        print(f"{'콘':8s} {'최근접':>7s}  {head}")
        for name, target in sorted(cones.items()):
            closest, counts = near_counts(points, target)
            row = "  ".join(f"{counts[b]:5d}" for b in NEAR_BANDS)
            flag = "" if counts[1.0] >= 20 else "   ! 근거리 표본 부족"
            print(f"{name:8s} {closest:7.2f}  {row}{flag}")

    states = data.get(STATE, [])
    if states:
        cone_hits = [m for _, m in states if m.cone_detected]
        by_light = defaultdict(int)
        for _, m in states:
            by_light[m.traffic_state] += 1
        light_seen = sum(v for k, v in by_light.items() if k != 0)
        print(f"검출: 프레임 {len(states)}  콘 {len(cone_hits)} "
              f"({100 * len(cone_hits) / len(states):.0f}%)  "
              f"신호등 {light_seen} ({100 * light_seen / len(states):.0f}%)  "
              + " ".join(f"{TRAFFIC_NAMES[k]}={v}" for k, v in sorted(by_light.items())))
        if cone_hits:
            r = sorted(m.cone_range_m for m in cone_hits)
            b = [m.cone_bearing_rad for m in cone_hits]
            c = sorted(m.cone_confidence for m in cone_hits)
            print(f"  콘 거리 {r[0]:.2f}~{r[-1]:.2f} m (중앙 {r[len(r) // 2]:.2f})  "
                  f"방위 {math.degrees(min(b)):+.0f}~{math.degrees(max(b)):+.0f}도  "
                  f"conf 중앙 {c[len(c) // 2]:.2f}")
            if r[-1] > 20.0:
                print(f"  ! 거리 최대 {r[-1]:.0f} m — min_box_px_light 를 4 px 로 열어 둔 탓에 "
                      "몇 px 짜리 오검출이 섞인다. 판제에서 거리 게이트가 필요하다")

    lights = data.get(LIGHTS, [])
    if lights:
        t0 = lights[0][0] / 1e9
        seq = []
        for stamp, msg in lights:
            s = json.loads(msg.data)["lights"][0]["state"]
            if not seq or seq[-1][1] != s:
                seq.append((stamp / 1e9 - t0, s))
        print("신호등 정답:", " -> ".join(f"{t:.0f}s {s}" for t, s in seq))

    latency = data.get(LATENCY, [])
    if latency:
        mid = json.loads(latency[len(latency) // 2][1].data)
        print(f"지연: median {mid.get('total_ms_median')} ms  p95 {mid.get('total_ms_p95')} ms  "
              f"유지율 {mid.get('keep_ratio')}  스레드 {mid.get('ncnn_threads')}  "
              f"drop {mid.get('dropped_in_callback')}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sessions", nargs="+", help="세션 디렉터리 (bag/ 를 담고 있는 것)")
    args = parser.parse_args(argv)
    for s in args.sessions:
        report(s)
    return 0


if __name__ == "__main__":
    sys.exit(main())
