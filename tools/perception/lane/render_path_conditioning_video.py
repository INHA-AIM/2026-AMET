#!/usr/bin/env python3
"""Render two planner/controller replay results on matching recorded BEV grids.

The replay files are produced by ``lane_replay_probe`` from the same extracted
frame TSV.  BEFORE must use ``--raw --no-memory`` and AFTER uses the current
The five perception paths and the selected 21-point feasible path are drawn
together.  Both panels therefore use the exact C++ lane selection, lookahead
target, steering, and speed calculation that the controller runs; this script
only draws the results.
"""

from __future__ import annotations

import argparse
import bisect
import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

from bag_reader import open_bag  # noqa: E402

FPS = 15.0
FAR_M = 1.40
HALF_WIDTH_M = 1.10
SCALE = 260
PANEL_HEIGHT = 430
PANEL_WIDTH = int(2.0 * HALF_WIDTH_M * SCALE) + 20
PATH_BEFORE = (0, 185, 255)
PATH_AFTER = (255, 220, 45)
TARGET_BGR = (60, 60, 255)
BOUNDARY_BGR = (220, 220, 220)
LEFT_LANE_CENTRE_BGR = (90, 215, 90)
TRACK_CENTRE_BGR = (30, 210, 245)
RIGHT_LANE_CENTRE_BGR = (215, 110, 210)
OBSTACLE_BGR = (30, 70, 245)
RECOVERY_BGR = (0, 145, 255)


def nearest(rows, timestamp: float, limit: float):
    if not rows:
        return None
    times = [row[0] for row in rows]
    index = bisect.bisect_left(times, timestamp)
    choices = [i for i in (index - 1, index) if 0 <= i < len(rows)]
    if not choices:
        return None
    best = min(choices, key=lambda i: abs(times[i] - timestamp))
    return rows[best] if abs(times[best] - timestamp) <= limit else None


def parse_points(text: str) -> list[tuple[float, float]]:
    points = []
    for pair in text.split(";"):
        if not pair or "," not in pair:
            continue
        x, y = pair.split(",", 1)
        points.append((float(x), float(y)))
    return points


def read_input(path: Path) -> list[dict]:
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = {}
        for field in line.split("\t"):
            if "=" in field:
                key, value = field.split("=", 1)
                fields[key] = value
        rows.append({
            "time": float(fields["time"]),
            "measured_speed": float(fields.get("speed", "nan")),
        })
    return rows


def read_replay(path: Path) -> list[dict]:
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        fields = line.split("\t")
        fields += [""] * max(0, 38 - len(fields))
        rows.append({
            "role": fields[1],
            "steering": float(fields[2]) if fields[2] != "nan" else math.nan,
            "speed": float(fields[3]),
            "condition": fields[5],
            "filled": int(fields[8] or 0),
            "extended": int(fields[9] or 0),
            "time": float(fields[12]),
            "target": (
                float(fields[13]), float(fields[14])
            ) if fields[13] != "nan" and fields[14] != "nan" else None,
            "path": parse_points(fields[15]),
            "speed_limit": float(fields[23]) if fields[23] not in ("", "nan") else math.nan,
            "curvature": float(fields[24]) if fields[24] not in ("", "nan") else math.nan,
            "corner_active": fields[26] == "1",
            "speed_limited": fields[27] == "1",
            "feasible_recovered": fields[29] == "1",
            "temporal_rejected": fields[30] == "1",
            "jump_distance": float(fields[31] or 0.0),
            "jump_heading": float(fields[32] or 0.0),
            "jump_confirm": int(fields[33] or 0),
            "five_line_recovery": fields[34] == "1",
            "obstacle_pass_tracking": fields[35] == "1",
            "corner_inside_applied": fields[36] == "1",
            "corner_inside_sign": int(fields[37] or 0),
        })
    return rows


def read_bag(session: Path):
    lane_rows, obstacle_rows = [], []
    with open_bag(session / "bag") as bag:
        first = next(bag.messages(), None)
        if first is None:
            raise RuntimeError(f"empty bag: {session}")
        start_ns = first[2]
        for topic, message, stamp_ns in bag.messages(
                ["/amet/perception/planning_lane", "/obstacles"]):
            seconds = (stamp_ns - start_ns) * 1.0e-9
            if topic == "/amet/perception/planning_lane":
                lane_rows.append((seconds, message))
            else:
                obstacle_rows.append((seconds, [
                    (float(o.x), float(o.y), float(o.radius)) for o in message.obstacles
                ]))
    return lane_rows, obstacle_rows


def to_px(x: float, y: float) -> tuple[int, int]:
    return (
        int(10 + (HALF_WIDTH_M - y) * SCALE),
        int(PANEL_HEIGHT - 14 - x * SCALE),
    )


def frame_data(message, obstacles) -> dict:
    if message is None:
        return {"grid": np.empty((0, 0), np.int8), "resolution": 0.0,
                "x_min": 0.0, "y_min": 0.0, "left": [], "right": [],
                "left_lane_center": [], "track_center": [],
                "right_lane_center": [], "obstacles": obstacles or []}
    width, height = int(message.drivable_width), int(message.drivable_height)
    raw_grid = np.asarray(message.drivable_data, np.int8)
    grid = (raw_grid.reshape(height, width) if width > 0 and height > 0 and
            raw_grid.size == width * height else np.empty((0, 0), np.int8))
    def path(field, valid_field):
        if not getattr(message, valid_field):
            return []
        return [(float(p.x), float(p.y)) for p in getattr(message, field)]
    return {
        "grid": grid,
        "resolution": float(message.drivable_resolution_m),
        "x_min": float(message.drivable_x_min_m),
        "y_min": float(message.drivable_y_min_m),
        "left": path("white_left_path", "white_left_valid"),
        "right": path("white_right_path", "white_right_valid"),
        "left_lane_center": path("white_line1_path", "white_line1_valid"),
        "track_center": path("white_center_path", "white_center_valid"),
        "right_lane_center": path("white_line2_path", "white_line2_valid"),
        "obstacles": obstacles or [],
    }


def export_cache(session: Path, inputs: list[dict], output: Path) -> None:
    lane_rows, obstacle_rows = read_bag(session)
    cached = []
    for row in inputs:
        seconds = row["time"]
        lane_row = nearest(lane_rows, seconds, 0.12)
        obstacle_row = nearest(obstacle_rows, seconds, 0.25)
        cached.append(frame_data(
            lane_row[1] if lane_row else None,
            obstacle_row[1] if obstacle_row else []))
    output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output, frames=np.asarray(cached, dtype=object))
    print(f"{session.name}: {len(cached)} cached BEV frames -> {output}")


def draw_grid(canvas: np.ndarray, data: dict) -> None:
    cells = data["grid"]
    if cells.size == 0:
        return
    height, width = cells.shape
    # data[y, x] -> panel[row=max_x-x, col=max_y-y]
    raster = cells.T[::-1, ::-1]
    colour = np.zeros((*raster.shape, 3), np.uint8)
    colour[raster == 0] = (43, 88, 48)
    colour[raster == 100] = (28, 28, 32)
    colour[raster < 0] = (17, 17, 21)
    resolution = data["resolution"]
    x_min = data["x_min"]
    x_max = x_min + width * resolution
    y_min = data["y_min"]
    y_max = y_min + height * resolution
    left = max(0, min(PANEL_WIDTH, to_px(x_min, y_max)[0]))
    right = max(0, min(PANEL_WIDTH, to_px(x_min, y_min)[0]))
    top = max(0, min(PANEL_HEIGHT, to_px(x_max, 0.0)[1]))
    bottom = max(0, min(PANEL_HEIGHT, to_px(x_min, 0.0)[1]))
    if right <= left or bottom <= top:
        return
    resized = cv2.resize(colour, (right - left, bottom - top), interpolation=cv2.INTER_NEAREST)
    canvas[top:bottom, left:right] = resized


def draw_path(canvas, points, colour, thickness=2, dots=False) -> None:
    for index in range(1, len(points)):
        cv2.line(canvas, to_px(*points[index - 1]), to_px(*points[index]),
                 colour, thickness, cv2.LINE_AA)
    if dots:
        for point in points:
            cv2.circle(canvas, to_px(*point), 2, colour, -1, cv2.LINE_AA)


def recovery_arc(steering_rad: float, distance_m: float = 0.45) -> list[tuple[float, float]]:
    """Draw the constant-steering path used while perception is transiently invalid."""
    curvature = math.tan(steering_rad) / 0.18
    points = []
    for distance in np.linspace(0.0, distance_m, 13):
        if abs(curvature) < 1.0e-6:
            points.append((float(distance), 0.0))
        else:
            points.append((
                math.sin(curvature * distance) / curvature,
                (1.0 - math.cos(curvature * distance)) / curvature,
            ))
    return points


def render_panel(data: dict, result: dict, after: bool) -> np.ndarray:
    canvas = np.full((PANEL_HEIGHT, PANEL_WIDTH, 3), 22, np.uint8)
    draw_grid(canvas, data)
    for distance in (0.5, 1.0, 1.4):
        row = to_px(distance, 0.0)[1]
        cv2.line(canvas, (0, row), (PANEL_WIDTH - 1, row), (67, 67, 75), 1)
        cv2.putText(canvas, f"{distance:.1f}m", (4, row - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (160, 160, 170), 1, cv2.LINE_AA)
    centre_x = to_px(0.0, 0.0)[0]
    cv2.line(canvas, (centre_x, 0), (centre_x, PANEL_HEIGHT - 1), (68, 68, 76), 1)

    left = data["left"]
    right = data["right"]
    left_lane_center = data["left_lane_center"]
    track_center = data["track_center"]
    right_lane_center = data["right_lane_center"]
    draw_path(canvas, left, BOUNDARY_BGR, 2)
    draw_path(canvas, right, BOUNDARY_BGR, 2)
    draw_path(canvas, left_lane_center, LEFT_LANE_CENTRE_BGR, 2, dots=True)
    draw_path(canvas, track_center, TRACK_CENTRE_BGR, 2, dots=True)
    draw_path(canvas, right_lane_center, RIGHT_LANE_CENTRE_BGR, 2, dots=True)

    path_colour = PATH_AFTER if after else PATH_BEFORE
    legend = [
        ("EDGE", BOUNDARY_BGR),
        ("LEFT LANE", LEFT_LANE_CENTRE_BGR),
        ("YELLOW/TRACK", TRACK_CENTRE_BGR),
        ("RIGHT LANE", RIGHT_LANE_CENTRE_BGR),
        ("21PT", path_colour),
    ]
    legend_x = 112
    cv2.rectangle(canvas, (legend_x - 6, 3), (PANEL_WIDTH - 5, 25),
                  (17, 17, 20), -1)
    for label, colour in legend:
        cv2.line(canvas, (legend_x, 14), (legend_x + 13, 14), colour, 2,
                 cv2.LINE_AA)
        cv2.putText(canvas, label, (legend_x + 17, 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.30, colour, 1, cv2.LINE_AA)
        legend_x += 30 + len(label) * 6

    for x, y, radius in data["obstacles"]:
        cv2.circle(canvas, to_px(x, y), max(3, int(radius * SCALE)), OBSTACLE_BGR, 2,
                   cv2.LINE_AA)

    draw_path(canvas, result["path"], path_colour, 4, dots=True)
    if "creep" in result["role"] and math.isfinite(result["steering"]):
        draw_path(canvas, recovery_arc(result["steering"]), RECOVERY_BGR, 4, dots=True)
        recovery_label = ("5-LINE BLENDED CREEP" if result["five_line_recovery"]
                          else "HELD STEERING CREEP")
        cv2.putText(canvas, recovery_label, (12, 48),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, RECOVERY_BGR, 1, cv2.LINE_AA)
    if result["target"] is not None:
        target = to_px(*result["target"])
        cv2.line(canvas, to_px(0.0, 0.0), target, (150, 150, 160), 1, cv2.LINE_AA)
        cv2.circle(canvas, target, 8, TARGET_BGR, 2, cv2.LINE_AA)
        cv2.drawMarker(canvas, target, TARGET_BGR, cv2.MARKER_CROSS, 12, 2)

    # Official vehicle footprint: length 0.27 m, width 0.195 m.
    vehicle = np.asarray([
        to_px(0.135, 0.0975), to_px(0.135, -0.0975),
        to_px(-0.135, -0.0975), to_px(-0.135, 0.0975),
    ], np.int32)
    cv2.polylines(canvas, [vehicle], True, (250, 250, 250), 2, cv2.LINE_AA)
    cv2.drawMarker(canvas, to_px(0.0, 0.0), (255, 255, 255),
                   cv2.MARKER_TRIANGLE_UP, 13, 2)
    return canvas


def format_clock(seconds: float) -> str:
    return f"{int(seconds // 60):02d}:{seconds % 60:04.1f}"


def add_panel_hud(panel: np.ndarray, result: dict, measured_speed: float,
                  title: str, after: bool, show_details: bool = True) -> np.ndarray:
    header = np.full((82, PANEL_WIDTH, 3), 24, np.uint8)
    colour = PATH_AFTER if after else PATH_BEFORE
    cv2.putText(header, title, (8, 21), cv2.FONT_HERSHEY_SIMPLEX,
                0.58, colour, 2, cv2.LINE_AA)
    steer = "STOP" if not math.isfinite(result["steering"]) else (
        f"steer {math.degrees(result['steering']):+5.1f} deg")
    target = "target --" if result["target"] is None else (
        f"target ({result['target'][0]:.2f}, {result['target'][1]:+.2f}) m")
    cv2.putText(header,
                f"{result['role']}  {target}  {steer}",
                (8, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.40,
                (232, 232, 235), 1, cv2.LINE_AA)
    memory = ""
    if show_details:
        memory = (f"  memory fill {result['filled']} / extend {result['extended']}  "
                  f"fit {result['condition']}")
        if result["feasible_recovered"]:
            memory += "  21PT MEMORY"
        if result["temporal_rejected"]:
            memory += (f"  JUMP HOLD {result['jump_distance']:.2f}m/"
                       f"{math.degrees(result['jump_heading']):.0f}deg"
                       f" {result['jump_confirm']}")
        if result["five_line_recovery"]:
            memory += "  5LINE BLEND"
        if result["obstacle_pass_tracking"]:
            memory += "  CONE PASS TRACK"
        if result["corner_inside_applied"]:
            memory += ("  CORNER INSIDE LEFT" if result["corner_inside_sign"] > 0
                       else "  CORNER INSIDE RIGHT")
    speed_plan = ""
    if math.isfinite(result["speed_limit"]):
        speed_plan = (
            f" plan {result['speed_limit']:.2f}  k90 {result['curvature']:.2f}/m"
            f"{' CORNER' if result['corner_active'] else ''}"
        )
    cv2.putText(header,
                f"cmd {result['speed']:.2f} m/s  measured {measured_speed:.2f} m/s"
                f"{speed_plan}  points {len(result['path'])}{memory}",
                (8, 68), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                (205, 205, 212), 1, cv2.LINE_AA)
    return np.vstack([header, panel])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", action="append", required=True,
                        help="session directory; replay files use its basename")
    parser.add_argument("--replay-dir", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--left-suffix", default="before")
    parser.add_argument("--right-suffix", default="after")
    parser.add_argument("--left-title", default="BEFORE  sparse selected path")
    parser.add_argument(
        "--right-title", default="AFTER  odom memory + feasible 21-point path")
    parser.add_argument(
        "--caption", default="red cross = controller lookahead target")
    parser.add_argument("--export-cache-only", action="store_true",
                        help="read ROS bags and save drawing-only NPZ; does not require cv2")
    args = parser.parse_args()

    replay_dir = Path(args.replay_dir)
    if args.export_cache_only:
        for session_text in args.session:
            session = Path(session_text)
            inputs = read_input(replay_dir / f"{session.name}.frames.tsv")
            export_cache(session, inputs, replay_dir / f"{session.name}.bev_cache.npz")
        return

    import cv2 as cv2_module
    globals()["cv2"] = cv2_module
    output = Path(args.out)
    output.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(output), cv2.VideoWriter_fourcc(*"mp4v"), FPS,
        (2 * PANEL_WIDTH + 4, PANEL_HEIGHT + 116))
    if not writer.isOpened():
        raise SystemExit(f"cannot open video writer: {output}")

    written = 0
    clip_count = 0
    for session_text in args.session:
        session = Path(session_text)
        stem = session.name
        inputs = read_input(replay_dir / f"{stem}.frames.tsv")
        before = read_replay(replay_dir / f"{stem}.{args.left_suffix}.tsv")
        after = read_replay(replay_dir / f"{stem}.{args.right_suffix}.tsv")
        if not (len(inputs) == len(before) == len(after)):
            raise RuntimeError(
                f"{stem}: row mismatch input={len(inputs)} before={len(before)} after={len(after)}")
        cache_path = replay_dir / f"{stem}.bev_cache.npz"
        cached_frames = list(np.load(cache_path, allow_pickle=True)["frames"])
        if len(cached_frames) != len(inputs):
            raise RuntimeError(
                f"{stem}: cache mismatch frames={len(inputs)} cache={len(cached_frames)}")
        previous_time = None
        for row, old, new, cached in zip(inputs, before, after, cached_frames):
            seconds = row["time"]
            if previous_time is None or seconds - previous_time > 0.5:
                clip_count += 1
                title = np.full((PANEL_HEIGHT + 116, 2 * PANEL_WIDTH + 4, 3), 22, np.uint8)
                label = f"CLIP {clip_count}  {stem}  from {format_clock(seconds)}"
                cv2.putText(title, label, (70, (PANEL_HEIGHT + 116) // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.85, (235, 235, 240), 2, cv2.LINE_AA)
                for _ in range(8):
                    writer.write(title)
                    written += 1
            previous_time = seconds
            left = add_panel_hud(
                render_panel(cached, old, False), old,
                row["measured_speed"], args.left_title, False,
                args.left_suffix == "after")
            right = add_panel_hud(
                render_panel(cached, new, True), new,
                row["measured_speed"], args.right_title, True,
                args.right_suffix == "after")
            frame = np.hstack([left, np.full((left.shape[0], 4, 3), 85, np.uint8), right])
            frame = cv2.copyMakeBorder(frame, 34, 0, 0, 0, cv2.BORDER_CONSTANT,
                                       value=(18, 18, 20))
            cv2.putText(
                frame, f"{stem}  bag time {format_clock(seconds)}  "
                f"{args.caption}",
                (8, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                (230, 230, 235), 1, cv2.LINE_AA)
            writer.write(frame)
            written += 1
            if written % 300 == 0:
                print(f"{written} frames", flush=True)
    writer.release()
    print(f"{clip_count} clips, {written} frames, {written / FPS:.1f}s -> {output}")


if __name__ == "__main__":
    main()
