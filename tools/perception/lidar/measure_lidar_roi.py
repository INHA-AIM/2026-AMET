#!/usr/bin/env python3
"""Score the lidar obstacle detector's parameters against recorded scans.

Why replay through the real node
--------------------------------
The detector is C++ and its clustering is order-dependent, so a Python
reimplementation would drift from what the car runs.  This feeds recorded
``/scan_filtered`` into the actual ``lidar_obstacle_node`` and reads
``/obstacles`` back, so what is measured is what will drive.

Two traps this tool exists to avoid
-----------------------------------
**Recorded /obstacles is not evidence about the current parameters.**  The
2026-08-25 evening bags carry an ``/obstacles`` topic, and it averages 6.28
obstacles per frame.  Replaying the same scans through the node with the ROI
disabled reproduces 6.29 -- so those runs had no ROI at all, and their recorded
output says nothing about the configured one.

**A killed `ros2 run` leaves the node alive.**  Measuring several parameter sets
in one process space lets the previous node keep answering, and its empty
replies land in the next measurement -- which is how an early version of this
tool produced a monotone-looking sweep that was pure artifact.  So each
configuration gets its own container/process space, and the feeder aborts if
more than one detector is subscribed.

What the numbers mean
---------------------
``obst/frame`` counts everything published.  ``corridor`` counts only what falls
in front of the car inside the road width -- the only obstacles the planner can
act on, given ``planning_horizon_m: 1.20``.  Across ROI settings the corridor
count barely moves (23-31 detections in 300 scans) while the total swings from
0.4 to 6.3 per frame: the ROI is removing clutter, not obstacles.

``persist`` is the discriminator that needs no extrinsics: a real cone is seen
at nearly the same place on the next scan, clutter is not.  Tracks lasting one
or two frames are noise; the ones lasting eight or more are objects.

    # inside the ROS container, with scans pre-extracted by --extract
    python3 tools/perception/lidar/measure_lidar_roi.py --extract data/sessions/20260825_171204
    ros2 run amet_lidar_perception lidar_obstacle_node --ros-args \
        --params-file config/system.yaml -r __node:=lidar_obstacle_detector \
        -p require_camera_confirmation:=false -p roi_x_max:=1.40 &
    python3 tools/perception/lidar/measure_lidar_roi.py --feed /tmp/scans.npz --out /tmp/run.npz
    python3 tools/perception/lidar/measure_lidar_roi.py --report /tmp/run.npz
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

#: The planner only acts on what is ahead of it within the road width, so this
#: is the window the corridor count uses.  planning_horizon_m is 1.20 m and the
#: competition road is 0.700-0.875 m wide.
CORRIDOR_X = (0.0, 1.20)
CORRIDOR_HALF_Y = 0.45

#: Two consecutive detections of the same object never move this far at
#: practice speeds, and clutter rarely lands this close twice.
TRACK_MATCH_M = 0.20


def extract(session: Path, topic: str, limit: int, out: Path) -> None:
    """Pull LaserScan messages out of a bag into a .npz the feeder can replay."""

    from rosbags.highlevel import AnyReader

    rows, meta = [], None
    with AnyReader([session / "bag"]) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        if not connections:
            raise SystemExit(f"{session.name} has no {topic}")
        for connection, _stamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            if meta is None:
                meta = np.array([
                    message.angle_min, message.angle_max, message.angle_increment,
                    message.time_increment, message.scan_time,
                    message.range_min, message.range_max], np.float64)
            rows.append(np.asarray(message.ranges, np.float32))
            if len(rows) >= limit:
                break
    np.savez(out, meta=meta, ranges=np.stack(rows))
    print(f"{session.name}: {len(rows)} scans x {rows[0].size} beams -> {out}")


def feed(scans: Path, out: Path, limit: int, timeout_sec: float) -> None:
    """Replay scans one at a time and record what the running node answers."""

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                           qos_profile_sensor_data)
    from sensor_msgs.msg import LaserScan

    from amet_msgs.msg import ObstacleArray

    data = np.load(scans)
    meta, ranges = data["meta"], data["ranges"][:limit]

    rclpy.init()
    node = Node("lidar_roi_feeder")
    publisher = node.create_publisher(LaserScan, "/scan_filtered", qos_profile_sensor_data)
    replies: list[list[tuple]] = []
    node.create_subscription(
        ObstacleArray, "/obstacles",
        lambda message: replies.append(
            [(o.x, o.y, o.radius) for o in message.obstacles]),
        QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                   history=HistoryPolicy.KEEP_LAST))

    deadline = time.time() + 6.0
    while time.time() < deadline and publisher.get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.05)
    subscribers = publisher.get_subscription_count()
    if subscribers != 1:
        # More than one means a previous configuration's node is still alive and
        # its replies would be mixed into this run.  Refuse rather than lie.
        raise SystemExit(
            f"ABORT: {subscribers} detectors on /scan_filtered (expected exactly 1)")

    latencies = []
    for row in ranges:
        message = LaserScan()
        message.header.stamp = node.get_clock().now().to_msg()
        message.header.frame_id = "lidar_link"
        (message.angle_min, message.angle_max, message.angle_increment,
         message.time_increment, message.scan_time,
         message.range_min, message.range_max) = meta.tolist()
        message.ranges = row.tolist()
        before, started = len(replies), time.perf_counter()
        publisher.publish(message)
        end = time.time() + timeout_sec
        while len(replies) == before and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.002)
        if len(replies) > before:
            latencies.append((time.perf_counter() - started) * 1000)

    counts = np.array([len(r) for r in replies])
    points = (np.array([p for r in replies for p in r]).reshape(-1, 3)
              if counts.sum() else np.zeros((0, 3)))
    np.savez(out, counts=counts, pts=points, latencies=np.array(latencies))
    node.destroy_node()
    print(f"fed {len(ranges)}  replies {len(replies)}  -> {out}")
    report(out)


def track_lengths(counts: np.ndarray, points: np.ndarray) -> np.ndarray:
    """How many consecutive scans each detection survived."""

    frames, cursor = [], 0
    for count in counts:
        frames.append(points[cursor:cursor + count])
        cursor += count
    finished: list[int] = []
    active: list[tuple[float, float, int]] = []
    for frame in frames:
        used = [False] * len(frame)
        carried = []
        for ax, ay, length in active:
            best, best_distance = -1, TRACK_MATCH_M
            for index, (x, y, _radius) in enumerate(frame):
                if used[index]:
                    continue
                distance = float(np.hypot(x - ax, y - ay))
                if distance < best_distance:
                    best, best_distance = index, distance
            if best >= 0:
                used[best] = True
                carried.append((frame[best][0], frame[best][1], length + 1))
            else:
                finished.append(length)
        for index, (x, y, _radius) in enumerate(frame):
            if not used[index]:
                carried.append((x, y, 1))
        active = carried
    finished += [entry[2] for entry in active]
    return np.array(finished) if finished else np.array([0])


def report(path: Path) -> None:
    data = np.load(path)
    counts, points, latencies = data["counts"], data["pts"], data["latencies"]
    print(f"\n{path.name}: {len(counts)} scans, {len(points)} detections")
    print(f"  obst/frame  mean {counts.mean():.2f}  max {counts.max() if len(counts) else 0}")
    if len(latencies):
        print(f"  node round-trip  median {np.median(latencies):.2f} ms  "
              f"p95 {np.percentile(latencies, 95):.2f} ms")
    if not len(points):
        print("  no detections: with require_camera_confirmation on and no detector "
              "running, this is what the car gets -- no avoidance at all.")
        return
    x, y = points[:, 0], points[:, 1]
    inside = ((x >= CORRIDOR_X[0]) & (x <= CORRIDOR_X[1]) & (np.abs(y) <= CORRIDOR_HALF_Y))
    print(f"  x    p50 {np.median(x):5.2f}  max {x.max():5.2f}   "
          f"behind the car {100 * (x < 0).mean():5.1f}%")
    print(f"  |y|  p50 {np.median(np.abs(y)):5.2f}  max {np.abs(y).max():5.2f}")
    print(f"  corridor (x {CORRIDOR_X[0]}-{CORRIDOR_X[1]} m, |y| <= {CORRIDOR_HALF_Y} m): "
          f"{int(inside.sum())} = {100 * inside.mean():.1f}% of detections")
    runs = track_lengths(counts, points)
    print(f"  persist: {len(runs)} tracks  median {np.median(runs):.0f} frames  "
          f">=3f {int((runs >= 3).sum())}  >=8f {int((runs >= 8).sum())}  "
          f"longest {runs.max()}")
    print("  One- and two-frame tracks are clutter; the long ones are objects.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--extract", help="session directory to pull scans from")
    parser.add_argument("--topic", default="/scan_filtered")
    parser.add_argument("--feed", help=".npz of scans to replay into the running node")
    parser.add_argument("--report", help=".npz written by --feed")
    parser.add_argument("--out", default="/tmp/scans.npz")
    parser.add_argument("--limit", type=int, default=400)
    parser.add_argument("--reply-timeout", type=float, default=0.5)
    args = parser.parse_args()

    if args.extract:
        extract(Path(args.extract), args.topic, args.limit, Path(args.out))
    elif args.feed:
        sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src" / "amet_perception"))
        feed(Path(args.feed), Path(args.out), args.limit, args.reply_timeout)
    elif args.report:
        report(Path(args.report))
    else:
        parser.error("pass one of --extract, --feed, --report")


if __name__ == "__main__":
    main()
