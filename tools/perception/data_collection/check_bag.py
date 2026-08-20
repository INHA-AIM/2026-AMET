"""수집한 bag 이 자동 라벨을 만들 수 있는 상태인지 검사한다.

    python3 tools/perception/data_collection/check_bag.py <bag 디렉터리>

무엇을 보나
-----------
1. **필수 토픽 존재** — 하나라도 비면 라벨을 만들 수 없다.
2. **시계 정합** — 카메라 프레임과 차량 pose 가 같은 시계로 stamp 됐는가.
   카메라는 gz 브리지가 시뮬 시간으로 찍는데 재발행 노드가 시스템 시간을 쓰면
   범위가 통째로 어긋난다. 이걸 못 잡으면 S3 에서 엉뚱한 위치에 라벨이 찍힌다.
3. **매칭 간격** — 프레임마다 가장 가까운 pose 까지의 시간차. 이게 라벨 위치 오차로
   직결된다. 1 m/s 주행에서 50 ms 는 5 cm 이고, 도로 반폭이 0.35 m 이므로 무시할 수 없다.

ROS 의존은 bag 읽기뿐이고, 분석 로직은 :func:`analyze_alignment` 로 분리해 테스트한다.
"""

import sys

CAMERA_TOPIC = "/camera/image_raw/compressed"
POSE_TOPIC = "/sim_truth_publisher/vehicle_pose"
OBJECTS_TOPIC = "/sim_truth_publisher/objects"
JOINT_TOPIC = "/joint_states"

REQUIRED = (CAMERA_TOPIC, JOINT_TOPIC, POSE_TOPIC, OBJECTS_TOPIC)

NS = 1_000_000_000


def analyze_alignment(camera_ns, pose_ns):
    """카메라 stamp 마다 가장 가까운 pose stamp 까지의 간격을 요약한다.

    Args:
        camera_ns: 카메라 프레임 stamp (ns) 목록.
        pose_ns: 차량 pose stamp (ns) 목록.

    Returns:
        dict: ``overlap`` (두 시계 범위가 겹치는가), ``max_gap_ms`` / ``p95_gap_ms`` /
        ``median_gap_ms``, ``count``. 둘 중 하나가 비면 ``None`` 값들.
    """
    import bisect

    result = {
        "count": len(camera_ns),
        "pose_count": len(pose_ns),
        "overlap": False,
        "median_gap_ms": None,
        "p95_gap_ms": None,
        "max_gap_ms": None,
    }
    if not camera_ns or not pose_ns:
        return result

    cam_lo, cam_hi = min(camera_ns), max(camera_ns)
    pos_lo, pos_hi = min(pose_ns), max(pose_ns)
    result["overlap"] = cam_lo <= pos_hi and pos_lo <= cam_hi
    result["camera_span_s"] = (cam_hi - cam_lo) / NS
    result["pose_span_s"] = (pos_hi - pos_lo) / NS
    # 두 시계가 다르면 보통 수십 년 차이가 난다 (시뮬 시간 vs 유닉스 시간).
    result["start_offset_s"] = (cam_lo - pos_lo) / NS

    ordered = sorted(pose_ns)
    gaps = []
    for stamp in camera_ns:
        i = bisect.bisect_left(ordered, stamp)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(ordered):
                d = abs(ordered[j] - stamp)
                if best is None or d < best:
                    best = d
        gaps.append(best / 1e6)  # ms

    gaps.sort()
    result["median_gap_ms"] = gaps[len(gaps) // 2]
    result["p95_gap_ms"] = gaps[min(int(len(gaps) * 0.95), len(gaps) - 1)]
    result["max_gap_ms"] = gaps[-1]
    return result


def verdict(counts, alignment):
    """통과/실패 판정과 사람이 읽을 사유를 만든다."""
    problems = []
    for topic in REQUIRED:
        if counts.get(topic, 0) == 0:
            problems.append(f"필수 토픽 비어 있음: {topic}")

    if alignment["count"] and alignment["pose_count"]:
        if not alignment["overlap"]:
            problems.append(
                "카메라와 pose 의 시계가 겹치지 않는다 "
                f"(시작 시각 차이 {alignment['start_offset_s']:.0f}s). "
                "서로 다른 시계를 쓰고 있다 — use_sim_time 을 확인."
            )
        elif alignment["p95_gap_ms"] is not None and alignment["p95_gap_ms"] > 100.0:
            problems.append(
                f"프레임-pose 매칭 간격 p95 가 {alignment['p95_gap_ms']:.0f}ms 로 크다. "
                "vehicle_rate_hz 를 올리거나 폴링 지연을 확인."
            )
    return problems


def main(argv):
    if len(argv) != 2:
        print(f"usage: {argv[0]} <bag 디렉터리>", file=sys.stderr)
        return 2
    bag_path = argv[1]

    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        print(f"ROS 2 환경이 필요하다: {exc}", file=sys.stderr)
        print("source /opt/ros/jazzy/setup.bash 후 다시 실행.", file=sys.stderr)
        return 2

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id=""),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    counts = {}
    camera_ns = []
    pose_ns = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        counts[topic] = counts.get(topic, 0) + 1
        if topic in (CAMERA_TOPIC, POSE_TOPIC):
            msg = deserialize_message(data, get_message(types[topic]))
            stamp = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
            (camera_ns if topic == CAMERA_TOPIC else pose_ns).append(stamp)

    print(f"bag: {bag_path}\n")
    print("토픽별 메시지 수")
    for topic in sorted(counts):
        mark = ""
        if topic in REQUIRED:
            mark = "  [필수]" if counts[topic] else "  [필수·비어 있음]"
        print(f"  {counts[topic]:>7}  {topic}{mark}")
    for topic in REQUIRED:
        if topic not in counts:
            print(f"  {0:>7}  {topic}  [필수·기록 안 됨]")

    alignment = analyze_alignment(camera_ns, pose_ns)
    print("\n시계 정합")
    if alignment["count"] and alignment["pose_count"]:
        print(f"  카메라 {alignment['count']}개 / pose {alignment['pose_count']}개")
        print(f"  시작 시각 차이   {alignment['start_offset_s']:+.3f} s")
        print(f"  범위 겹침        {'예' if alignment['overlap'] else '아니오'}")
        print(f"  매칭 간격 median {alignment['median_gap_ms']:.1f} ms")
        print(f"  매칭 간격 p95    {alignment['p95_gap_ms']:.1f} ms")
        print(f"  매칭 간격 max    {alignment['max_gap_ms']:.1f} ms")
        # 1 m/s 기준 환산 — 라벨 위치 오차의 직관적 크기
        print(f"  (1 m/s 주행 시 p95 간격은 약 {alignment['p95_gap_ms']:.0f} mm 의 위치 오차)")
    else:
        print("  카메라 또는 pose stamp 가 없어 판정 불가")

    problems = verdict(counts, alignment)
    print()
    if problems:
        print("실패 — S3 로 넘어갈 수 없다:")
        for p in problems:
            print(f"  - {p}")
        return 1
    print("통과 — 자동 라벨 생성에 쓸 수 있다.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
