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

import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

from bag_reader import open_bag  # noqa: E402


def format_path(points) -> str:
    return ";".join(f"{p.x:.4f},{p.y:.4f}" for p in points)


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


def main() -> int:
    if len(sys.argv) != 3:
        print(f"usage: {sys.argv[0]} <bag_path> <out_frames.txt>", file=sys.stderr)
        return 2
    bag_path, out_path = sys.argv[1], sys.argv[2]

    with open_bag(bag_path) as bag:
        lane_msgs = list(bag.messages(["/amet/perception/planning_lane"]))
        obstacle_ns, obstacle_vals = [], []
        odom_ns, odom_vals = [], []
        for topic, m, ns in bag.messages(["/obstacles", "/odom"]):
            if topic == "/obstacles":
                obstacle_ns.append(ns)
                obstacle_vals.append(list(m.obstacles))
            elif topic == "/odom":
                odom_ns.append(ns)
                odom_vals.append((m.twist.twist.linear.x, m.twist.twist.angular.z))

    if not lane_msgs:
        print("no /amet/perception/planning_lane messages in this bag", file=sys.stderr)
        return 1

    frames = 0
    with open(out_path, "w") as out:
        for _, m, ns in lane_msgs:
            if not m.valid or len(m.path) < 2:
                continue
            fields = [f"path={format_path(m.path)}"]
            for key, valid_attr, path_attr in (
                ("left", "white_left_valid", "white_left_path"),
                ("right", "white_right_valid", "white_right_path"),
                ("center", "white_center_valid", "white_center_path"),
                ("line1", "white_line1_valid", "white_line1_path"),
                ("line2", "white_line2_valid", "white_line2_path"),
            ):
                if getattr(m, valid_attr) and len(getattr(m, path_attr)) >= 2:
                    fields.append(f"{key}={format_path(getattr(m, path_attr))}")

            obstacles = nearest(obstacle_ns, obstacle_vals, ns) or []
            if obstacles:
                fields.append(
                    "obs=" + ";".join(f"{o.x:.4f},{o.y:.4f},{o.radius:.4f}" for o in obstacles)
                )

            odom = nearest(odom_ns, odom_vals, ns)
            speed, yaw = (odom if odom is not None else (0.30, 0.0))
            fields.append(f"speed={speed:.4f}")
            fields.append(f"yaw={yaw:.4f}")

            out.write("\t".join(fields) + "\n")
            frames += 1

    print(f"{frames} frames -> {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
