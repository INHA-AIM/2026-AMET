#!/usr/bin/env python3
"""Render a whole driving bag as video: camera, road grid, five lines, obstacles.

Why the recorded message and not a replay
-----------------------------------------
``PlanningLaneResult`` already carries the drivable grid and all five paths from
the same camera frame, and ``/obstacles`` carries what the planner actually saw.
Drawing those is the only way to see the run that happened; a replay would show
what a rebuild would decide today, which is a different question.

Each frame is the camera beside a top-down view in the vehicle frame -- +x
forward (up), +y left.  The HUD carries speed, the steering command, and how
many obstacles were on the road, so a stretch that looks wrong can be found in
the bag by time without opening it again.

    python3 tools/perception/lane/make_run_video.py \\
        --session data/sessions/20260826_094102 \\
        --out data/captures/runs/20260826_094102.mp4
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
FPS = 15.0
SCALE = 165                      # px per metre in the top-down panel
CENTRE_BGR = (0, 215, 255)
LEFT_BGR = (255, 170, 60)
RIGHT_BGR = (60, 90, 255)
LINE1_BGR = (255, 255, 0)
LINE2_BGR = (255, 0, 255)
OBSTACLE_BGR = (60, 60, 255)
LINES = (("white_left", LEFT_BGR), ("white_right", RIGHT_BGR),
         ("white_line1", LINE1_BGR), ("white_line2", LINE2_BGR))


def read(session: Path):
    from rosbags.highlevel import AnyReader

    frames, lanes, obstacles, odom = [], [], [], []
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        want = {"/camera/image_raw/compressed", "/amet/perception/planning_lane",
                "/obstacles", "/odom", "/cmd_vel"}
        commands = []
        for connection, stamp, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic in want]):
            message = reader.deserialize(raw, connection.msgtype)
            seconds = (stamp - start) / 1e9
            if connection.topic == "/camera/image_raw/compressed":
                frames.append((seconds, bytes(message.data)))
            elif connection.topic == "/obstacles":
                obstacles.append((seconds, [(o.x, o.y, o.radius)
                                            for o in message.obstacles]))
            elif connection.topic == "/odom":
                odom.append((seconds, message.twist.twist.linear.x))
            elif connection.topic == "/cmd_vel":
                commands.append((seconds, message.linear.x, message.angular.z))
            else:
                lanes.append((seconds, message))
    return frames, lanes, obstacles, odom, commands


def nearest(rows, seconds: float, limit: float):
    """The row closest in time, or None when nothing is within ``limit``."""

    if not rows:
        return None
    times = [row[0] for row in rows]
    index = int(np.searchsorted(times, seconds))
    best, gap = None, limit
    for candidate in (index - 1, index, index + 1):
        if 0 <= candidate < len(rows):
            distance = abs(times[candidate] - seconds)
            if distance <= gap:
                best, gap = rows[candidate], distance
    return best


def topdown(message, cones, height: int, far=2.0, half=0.9) -> np.ndarray:
    width_px = int(2 * half * SCALE) + 16
    canvas = np.full((height, width_px, 3), 24, np.uint8)

    def to_px(x, y):
        return (int(8 + (half - y) * SCALE), int(height - 10 - x * SCALE))

    if message is not None and len(message.drivable_data):
        grid_w, grid_h = int(message.drivable_width), int(message.drivable_height)
        if len(message.drivable_data) == grid_w * grid_h:
            cells = np.asarray(message.drivable_data, np.int8).reshape(grid_h, grid_w)
            resolution = float(message.drivable_resolution_m)
            ys = float(message.drivable_y_min_m) + (np.arange(grid_h) + 0.5) * resolution
            xs = float(message.drivable_x_min_m) + (np.arange(grid_w) + 0.5) * resolution
            for y_index in range(0, grid_h, 2):
                row = cells[y_index] == 0
                if not row.any():
                    continue
                columns = np.flatnonzero(row)
                for run in np.split(columns, np.flatnonzero(np.diff(columns) > 1) + 1):
                    cv2.line(canvas, to_px(xs[run[0]], ys[y_index]),
                             to_px(xs[run[-1]], ys[y_index]), (52, 100, 52), 2)

    for metre in np.arange(0.5, far + 1e-9, 0.5):
        _column, row = to_px(metre, 0.0)
        if 0 <= row < height:
            cv2.line(canvas, (0, row), (width_px, row), (58, 58, 66), 1)
            cv2.putText(canvas, f"{metre:.1f}", (2, row - 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.3, (120, 120, 132), 1, cv2.LINE_AA)
    centre_column, _row = to_px(0.0, 0.0)
    cv2.line(canvas, (centre_column, 0), (centre_column, height), (58, 58, 66), 1)

    if message is not None:
        for field, colour in LINES:
            if not getattr(message, f"{field}_valid"):
                continue
            path = getattr(message, f"{field}_path")
            for index in range(1, len(path)):
                cv2.line(canvas, to_px(path[index - 1].x, path[index - 1].y),
                         to_px(path[index].x, path[index].y), colour, 2)
        if message.valid:
            for index in range(1, len(message.path)):
                cv2.line(canvas, to_px(message.path[index - 1].x, message.path[index - 1].y),
                         to_px(message.path[index].x, message.path[index].y), CENTRE_BGR, 3)

    for x, y, radius in cones or []:
        cv2.circle(canvas, to_px(x, y), max(int(radius * SCALE), 3), OBSTACLE_BGR, 2)

    cv2.drawMarker(canvas, to_px(0.0, 0.0), (255, 255, 255),
                   cv2.MARKER_TRIANGLE_UP, 11, 2)
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", required=True)
    parser.add_argument("--out")
    parser.add_argument("--stride", type=int, default=1)
    args = parser.parse_args()

    session = Path(args.session)
    frames, lanes, obstacles, odom, commands = read(session)
    if not frames:
        raise SystemExit(f"{session.name}: no camera frames")
    print(f"{session.name}: {len(frames)} frames, {len(lanes)} lane, "
          f"{len(obstacles)} obstacle messages")

    out = Path(args.out) if args.out else (
        REPO_ROOT / "data" / "captures" / "runs" / f"{session.name}.mp4")
    out.parent.mkdir(parents=True, exist_ok=True)

    first = cv2.imdecode(np.frombuffer(frames[0][1], np.uint8), cv2.IMREAD_COLOR)
    height, width = first.shape[:2]
    panel = topdown(None, None, height)
    writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"),
                             FPS / max(args.stride, 1),
                             (width + 3 + panel.shape[1], height + 34))
    if not writer.isOpened():
        raise SystemExit(f"cannot open {out} for writing")

    legend = [("track ctr", CENTRE_BGR), ("L boundary", LEFT_BGR),
              ("R boundary", RIGHT_BGR), ("L lane ctr", LINE1_BGR),
              ("R lane ctr", LINE2_BGR), ("obstacle", OBSTACLE_BGR)]
    for index, (seconds, payload) in enumerate(frames[::max(args.stride, 1)]):
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        lane_row = nearest(lanes, seconds, 0.15)
        cone_row = nearest(obstacles, seconds, 0.30)
        speed_row = nearest(odom, seconds, 0.15)
        command_row = nearest(commands, seconds, 0.15)
        message = lane_row[1] if lane_row else None
        cones = cone_row[1] if cone_row else []
        view = topdown(message, cones, height)
        canvas = np.hstack([image, np.full((height, 3, 3), 80, np.uint8), view])
        canvas = cv2.copyMakeBorder(canvas, 34, 0, 0, 0, cv2.BORDER_CONSTANT,
                                    value=(24, 24, 24))
        state = ("VALID" if message is not None and message.valid else "NO LANE")
        text = (f"t={seconds:6.1f}s  {state}  "
                f"v={speed_row[1]:+.2f} m/s  " if speed_row else f"t={seconds:6.1f}s  {state}  ")
        if command_row:
            text += f"cmd v={command_row[1]:.2f} w={math.degrees(command_row[2]):+5.1f}deg  "
        text += f"obstacles={len(cones)}"
        cv2.putText(canvas, text, (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (235, 235, 235) if state == "VALID" else (90, 90, 255), 1, cv2.LINE_AA)
        x = 6
        for label, colour in legend:
            cv2.line(canvas, (x, 27), (x + 16, 27), colour, 3)
            cv2.putText(canvas, label, (x + 20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.34,
                        (205, 205, 205), 1, cv2.LINE_AA)
            x += 28 + 7 * len(label)
        writer.write(canvas)
        if index % 300 == 0:
            print(f"  {index}/{len(frames)//max(args.stride,1)}", flush=True)
    writer.release()
    print(f"-> {out}")


if __name__ == "__main__":
    main()
