#!/usr/bin/env python3
"""Extract lane_replay_probe input frames from a recorded driving bag.

lane_replay_probe (amet_planning_control) replays PickLane + AdvancedStanleyControl
against a text file of perceived lanes so a planning/control option can be turned
on and off against the *same* recorded run without touching the vehicle. This
script builds that text file from a session bag's /amet/perception/planning_lane,
/obstacles and /odom.

    python3 tools/perception/lane/extract_replay_frames.py \
        data/sessions/20260826_094102/bag /tmp/frames.txt

Field `path=` is the yellow centerline (PlanningLaneResult.path) -- the probe's
MakeLane wiring expects that key for it, not `yellow=`.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

from bag_reader import open_bag  # noqa: E402


def format_path(points) -> str:
    return ";".join(f"{p.x:.4f},{p.y:.4f}" for p in points)


def format_grid(message) -> str | None:
    """Compactly preserve the exact tri-state BEV grid used by the vehicle.

    The grid is mostly long runs of unknown/non-road/road, so a tiny text RLE is
    both human inspectable and much smaller than one integer per cell.  Values
    stay signed: -1=unknown, 0=road, 100=observed non-road.
    """
    data = list(getattr(message, "drivable_data", []))
    width = int(getattr(message, "drivable_width", 0))
    height = int(getattr(message, "drivable_height", 0))
    resolution = float(getattr(message, "drivable_resolution_m", 0.0))
    if width <= 0 or height <= 0 or resolution <= 0.0 or len(data) != width * height:
        return None
    runs: list[str] = []
    value, count = int(data[0]), 1
    for raw in data[1:]:
        current = int(raw)
        if current == value:
            count += 1
        else:
            runs.append(f"{value}:{count}")
            value, count = current, 1
    runs.append(f"{value}:{count}")
    return (
        f"{resolution:.6f},{float(message.drivable_x_min_m):.6f},"
        f"{float(message.drivable_y_min_m):.6f},{width},{height}|"
        + ",".join(runs)
    )


def nearest(sorted_ns, values, target_ns):
    if not sorted_ns:
        return None
    import bisect
    i = bisect.bisect_left(sorted_ns, target_ns)
    candidates = [j for j in (i - 1, i) if 0 <= j < len(sorted_ns)]
    if not candidates:
        return None
    best = min(candidates, key=lambda j: abs(sorted_ns[j] - target_ns))
    return values[best]


def parse_time(text: str) -> float:
    """Accept seconds or MM:SS(.sss), matching the run-video review notation."""
    if ":" not in text:
        return float(text)
    minutes, seconds = text.split(":", 1)
    return 60.0 * float(minutes) + float(seconds)


def parse_window(text: str) -> tuple[float, float]:
    start, end = text.split("-", 1)
    parsed = parse_time(start), parse_time(end)
    if parsed[0] < 0.0 or parsed[1] <= parsed[0]:
        raise argparse.ArgumentTypeError(f"invalid window: {text}")
    return parsed


def pose_and_twist(odom):
    q = odom.pose.pose.orientation
    yaw = math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )
    p = odom.pose.pose.position
    return (
        odom.twist.twist.linear.x,
        odom.twist.twist.angular.z,
        p.x,
        p.y,
        yaw,
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("bag_path")
    parser.add_argument("out_path")
    parser.add_argument(
        "--window", action="append", type=parse_window, default=[],
        help="bag-relative seconds or MM:SS-MM:SS; may be repeated",
    )
    parser.add_argument(
        "--include-invalid", action="store_true",
        help="keep frames without a valid primary path for memory/dropout tests",
    )
    args = parser.parse_args()
    bag_path, out_path = args.bag_path, args.out_path

    with open_bag(bag_path) as bag:
        first_message = next(bag.messages(), None)
        if first_message is None:
            print("empty bag", file=sys.stderr)
            return 1
        bag_start_ns = first_message[2]
        lane_msgs = list(bag.messages(["/amet/perception/planning_lane"]))
        obstacle_ns, obstacle_vals = [], []
        odom_ns, odom_vals = [], []
        for topic, m, ns in bag.messages(["/obstacles", "/odom"]):
            if topic == "/obstacles":
                obstacle_ns.append(ns)
                obstacle_vals.append((len(obstacle_vals) + 1, ns, list(m.obstacles)))
            elif topic == "/odom":
                odom_ns.append(ns)
                odom_vals.append(pose_and_twist(m))

    if not lane_msgs:
        print("no /amet/perception/planning_lane messages in this bag", file=sys.stderr)
        return 1

    frames = 0
    with open(out_path, "w") as out:
        for _, m, ns in lane_msgs:
            elapsed_sec = (ns - bag_start_ns) * 1.0e-9
            if args.window and not any(start <= elapsed_sec <= end for start, end in args.window):
                continue
            if not args.include_invalid and (not m.valid or len(m.path) < 2):
                continue
            fields = [f"time={elapsed_sec:.6f}", f"sequence={m.frame_sequence}"]
            grid = format_grid(m)
            if grid is not None:
                fields.append(f"grid={grid}")
            if m.valid and len(m.path) >= 2:
                fields.append(f"path={format_path(m.path)}")
            for key, valid_attr, path_attr in (
                ("left", "white_left_valid", "white_left_path"),
                ("right", "white_right_valid", "white_right_path"),
                ("center", "white_center_valid", "white_center_path"),
                ("line1", "white_line1_valid", "white_line1_path"),
                ("line2", "white_line2_valid", "white_line2_path"),
            ):
                # Early simulator recordings predate the optional white paths.
                if getattr(m, valid_attr, False) and len(getattr(m, path_attr)) >= 2:
                    fields.append(f"{key}={format_path(getattr(m, path_attr))}")

            obstacle_sample = nearest(obstacle_ns, obstacle_vals, ns)
            if obstacle_sample is None:
                obstacle_sequence, obstacle_time_ns, obstacles = 0, ns, []
            else:
                obstacle_sequence, obstacle_time_ns, obstacles = obstacle_sample
            fields.append(f"obs_sequence={obstacle_sequence}")
            fields.append(f"obs_time={(obstacle_time_ns - bag_start_ns) * 1.0e-9:.6f}")
            if obstacles:
                fields.append(
                    "obs=" + ";".join(f"{o.x:.4f},{o.y:.4f},{o.radius:.4f}" for o in obstacles)
                )

            odom = nearest(odom_ns, odom_vals, ns)
            speed, yaw, pose_x, pose_y, pose_yaw = (
                odom if odom is not None else (0.30, 0.0, 0.0, 0.0, 0.0)
            )
            fields.append(f"speed={speed:.4f}")
            fields.append(f"yaw={yaw:.4f}")
            fields.append(f"pose={pose_x:.6f},{pose_y:.6f},{pose_yaw:.6f}")

            out.write("\t".join(fields) + "\n")
            frames += 1

    print(f"{frames} frames -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
