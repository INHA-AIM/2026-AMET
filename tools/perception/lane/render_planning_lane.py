#!/usr/bin/env python3
"""Render what perception actually published: the drivable grid and the five lines.

Why read the bag instead of re-running perception
-------------------------------------------------
``PlanningLaneResult`` already carries everything the planner saw -- the yellow
centreline path, the five white-derived paths, and the drivable grid -- all from
the same camera frame.  Drawing the recorded message shows the output that
actually drove the car, with no risk that a replay picks different parameters or
a different model than the run being investigated.

Each tile is the camera frame beside a top-down view in the vehicle frame:
+x forward (up), +y left.  The grid spans x 0.15-2.00 m and y +-0.50 m, which is
narrower than the 0.70-0.875 m road, so the road is clipped at the sides by
design -- that is the window, not a perception failure.

What to look for
----------------
A healthy frame has the yellow path running away from the car with almost no
lateral spread.  The failure this was written for looks the opposite: the path
sits at a fixed distance ahead and runs sideways, because the fit crossed one
dash instead of following the dash line.  Measured on 20260826_023842, those
frames advance 0.065 m forward against 0.209 m sideways, where good frames
advance 0.486 m against 0.006 m.

    python3 tools/perception/lane/render_planning_lane.py \
        --session data/sessions/20260826_023842_full_track_no_obstacle \
        --times 37.16 37.23 37.30 --out /tmp/lane.png
    python3 tools/perception/lane/render_planning_lane.py --session <dir> --worst 12
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import cv2
import numpy as np

CAMERA_TOPIC = "/camera/image_raw/compressed"
LANE_TOPIC = "/amet/perception/planning_lane"

#: BGR, and the order they are drawn in.  The yellow centreline is drawn last so
#: it stays visible where the derived paths overlap it.
LINE_STYLE = [
    ("white_left", (255, 170, 60), "L"),
    ("white_right", (60, 90, 255), "R"),
    ("white_center", (235, 235, 235), "C"),
    ("white_line1", (255, 255, 0), "1"),
    ("white_line2", (255, 0, 255), "2"),
]
YELLOW_BGR = (0, 215, 255)

TOPDOWN_SCALE = 260          # px per metre
TOPDOWN_MARGIN_PX = 14


def read(session: Path, limit: int | None = None):
    """Camera frames and lane messages with bag-relative timestamps."""

    from rosbags.highlevel import AnyReader

    frames, lanes = [], []
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        connections = [c for c in reader.connections
                       if c.topic in (CAMERA_TOPIC, LANE_TOPIC)]
        if not connections:
            raise SystemExit(f"{session.name} has neither {CAMERA_TOPIC} nor {LANE_TOPIC}")
        for connection, stamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            seconds = (stamp - start) / 1e9
            if connection.topic == CAMERA_TOPIC:
                frames.append((seconds, bytes(message.data)))
            else:
                lanes.append((seconds, message))
            if limit and len(lanes) >= limit:
                break
    return frames, lanes


def paths_of(message) -> dict:
    out = {"yellow": [(p.x, p.y) for p in message.path]}
    for name, _colour, _tag in LINE_STYLE:
        valid = getattr(message, f"{name}_valid")
        points = getattr(message, f"{name}_path")
        out[name] = [(p.x, p.y) for p in points] if valid else []
    return out


def topdown(message, height: int) -> np.ndarray:
    """Drivable grid plus every published path, seen from above."""

    resolution = float(message.drivable_resolution_m)
    x_min, y_min = float(message.drivable_x_min_m), float(message.drivable_y_min_m)
    width, grid_height = int(message.drivable_width), int(message.drivable_height)
    x_max = x_min + width * resolution
    y_max = y_min + grid_height * resolution

    # The car looks up the image, so +x maps to -row and +y maps to -column.
    canvas_h = height
    scale = (canvas_h - 2 * TOPDOWN_MARGIN_PX) / max(x_max, 1e-6)
    canvas_w = int((y_max - y_min) * scale) + 2 * TOPDOWN_MARGIN_PX
    canvas = np.full((canvas_h, canvas_w, 3), 28, np.uint8)

    def to_px(x: float, y: float) -> tuple[int, int]:
        column = TOPDOWN_MARGIN_PX + int((y_max - y) * scale)
        row = canvas_h - TOPDOWN_MARGIN_PX - int(x * scale)
        return column, row

    if len(message.drivable_data) == width * grid_height:
        cells = np.asarray(message.drivable_data, np.int8).reshape(grid_height, width)
        # rows are y_index, columns are x_index; flip both so +x is up, +y is left
        image = np.zeros((grid_height, width, 3), np.uint8)
        image[cells == 0] = (55, 105, 55)
        image[cells != 0] = (38, 38, 46)
        image = cv2.resize(image, (int(width * resolution * scale),
                                   int(grid_height * resolution * scale)),
                           interpolation=cv2.INTER_NEAREST)
        # Rows are y_index and columns are x_index, with index 0 at y_min and
        # x_min.  Rotating counter-clockwise puts far x at the top but leaves
        # column 0 at y_min, which is the RIGHT side; the flip is what makes +y
        # come out on the left like the paths drawn through to_px().  Without it
        # the grid is mirrored against the very lines it is meant to line up
        # with -- which is exactly how this bug was spotted.
        image = cv2.flip(cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE), 1)
        top_left = to_px(x_max, y_max)
        rows = slice(top_left[1], top_left[1] + image.shape[0])
        columns = slice(top_left[0], top_left[0] + image.shape[1])
        if rows.stop <= canvas_h and columns.stop <= canvas_w:
            canvas[rows, columns] = image

    # metre grid
    for metre in np.arange(0.0, x_max + 1e-6, 0.5):
        _column, row = to_px(metre, 0.0)
        cv2.line(canvas, (0, row), (canvas_w, row), (60, 60, 68), 1)
        cv2.putText(canvas, f"{metre:.1f}", (2, row - 3),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (120, 120, 130), 1, cv2.LINE_AA)
    centre_column, _row = to_px(0.0, 0.0)
    cv2.line(canvas, (centre_column, 0), (centre_column, canvas_h), (60, 60, 68), 1)

    everything = paths_of(message)
    for name, colour, _tag in LINE_STYLE:
        points = everything[name]
        for index in range(1, len(points)):
            cv2.line(canvas, to_px(*points[index - 1]), to_px(*points[index]), colour, 2)
    yellow = everything["yellow"]
    for index in range(1, len(yellow)):
        cv2.line(canvas, to_px(*yellow[index - 1]), to_px(*yellow[index]), YELLOW_BGR, 3)
    for point in yellow:
        cv2.circle(canvas, to_px(*point), 2, (0, 0, 0), -1)

    # the car
    origin = to_px(0.0, 0.0)
    cv2.drawMarker(canvas, origin, (255, 255, 255), cv2.MARKER_TRIANGLE_UP, 12, 2)
    return canvas


def caption(message) -> str:
    heading = math.degrees(message.heading_rad)
    forward = lateral = 0.0
    if message.path:
        xs = [p.x for p in message.path]
        ys = [p.y for p in message.path]
        forward, lateral = max(xs) - min(xs), max(ys) - min(ys)
    valid = "VALID" if message.valid else "INVALID"
    return (f"{valid} conf {message.confidence:.2f} head {heading:+.1f}deg "
            f"pts {len(message.path)} dx {forward:.2f} dy {lateral:.2f}")


def legend(width: int) -> np.ndarray:
    bar = np.full((24, width, 3), 28, np.uint8)
    x = 8
    for text, colour in ([("yellow centre", YELLOW_BGR)] +
                         [(name.replace("white_", ""), colour)
                          for name, colour, _tag in LINE_STYLE] +
                         [("drivable", (55, 105, 55))]):
        cv2.line(bar, (x, 12), (x + 18, 12), colour, 3)
        cv2.putText(bar, text, (x + 22, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                    (210, 210, 210), 1, cv2.LINE_AA)
        x += 30 + 8 * len(text)
    return bar


def tile(image_bytes: bytes, message, seconds: float) -> np.ndarray:
    frame = cv2.imdecode(np.frombuffer(image_bytes, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        frame = np.zeros((360, 480, 3), np.uint8)
    view = topdown(message, frame.shape[0])
    joined = np.hstack([frame, np.full((frame.shape[0], 3, 3), 90, np.uint8), view])
    joined = cv2.copyMakeBorder(joined, 22, 3, 3, 3, cv2.BORDER_CONSTANT, value=(30, 30, 30))
    colour = (255, 255, 255) if message.valid else (90, 90, 255)
    cv2.putText(joined, f"t={seconds:6.2f}s  {caption(message)}", (5, 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, colour, 1, cv2.LINE_AA)
    return joined


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", required=True)
    parser.add_argument("--times", nargs="*", type=float, help="bag-relative seconds")
    parser.add_argument("--worst", type=int,
                        help="instead of --times, pick the N largest |heading| frames")
    parser.add_argument("--best", type=int, help="pick the N smallest |heading| frames")
    parser.add_argument("--every", type=float,
                        help="sample one frame every N seconds across the bag")
    parser.add_argument("--columns", type=int, default=2)
    parser.add_argument("--out", default="/tmp/planning_lane.png")
    args = parser.parse_args()

    session = Path(args.session)
    frames, lanes = read(session)
    if not lanes:
        raise SystemExit(f"{session.name} has no {LANE_TOPIC}")
    print(f"{session.name}: {len(frames)} camera frames, {len(lanes)} lane messages")

    if args.worst or args.best:
        scored = sorted(((abs(math.degrees(m.heading_rad)), t, m)
                         for t, m in lanes if m.valid),
                        reverse=bool(args.worst))
        chosen = [(t, m) for _score, t, m in scored[:(args.worst or args.best)]]
    elif args.every:
        chosen, next_at = [], 0.0
        for t, m in lanes:
            if t >= next_at:
                chosen.append((t, m))
                next_at = t + args.every
    else:
        wanted = args.times or [lanes[len(lanes) // 2][0]]
        chosen = []
        for want in wanted:
            t, m = min(lanes, key=lambda row: abs(row[0] - want))
            chosen.append((t, m))

    tiles = []
    for seconds, message in sorted(chosen, key=lambda row: row[0]):
        nearest = min(frames, key=lambda row: abs(row[0] - seconds)) if frames else None
        if nearest is None or abs(nearest[0] - seconds) > 0.15:
            continue
        tiles.append(tile(nearest[1], message, seconds))
    if not tiles:
        raise SystemExit("no frame matched a lane message within 0.15 s")

    width = max(t.shape[1] for t in tiles)
    tiles = [cv2.copyMakeBorder(t, 0, 0, 0, width - t.shape[1],
                                cv2.BORDER_CONSTANT, value=(30, 30, 30)) for t in tiles]
    columns = max(1, args.columns)
    while len(tiles) % columns:
        tiles.append(np.full_like(tiles[0], 30))
    rows = [np.hstack(tiles[i:i + columns]) for i in range(0, len(tiles), columns)]
    sheet = np.vstack(rows)
    sheet = np.vstack([legend(sheet.shape[1]), sheet])
    cv2.imwrite(args.out, sheet)
    print(f"{len(chosen)} tiles -> {args.out}  ({sheet.shape[1]}x{sheet.shape[0]})")


if __name__ == "__main__":
    main()
