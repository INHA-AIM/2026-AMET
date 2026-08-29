#!/usr/bin/env python3
"""Draw all five published paths and check the car fits between them.

Why look at the output rather than tune a constant
--------------------------------------------------
The half-width, the fit order and the smoothing all only matter through one
question: does the published left/centre/right follow the road?  This runs the
real ``build_three_line_corridor`` over recorded masks and draws its answer next
to the camera frame, so the failure mode -- if there is one -- is visible rather
than inferred from a summary statistic.

The numbers alongside are the ones that broke the car before.  A reference the
controller cannot follow is what saturated the steering on 46% of the bad frames
in ``20260826_023842``, so this reports how far the centre moves between frames
against the bound the vehicle itself sets: at 15 Hz and 0.43 m/s, with a 0.4945 m
minimum turn radius, a correct estimate at 0.8 m ahead cannot move more than
7.5 cm in one frame.  Anything past that is the estimator, not the car.

Input is a .npz of **image-space** masks and JPEG frames -- the corridor builder
projects mask rows to the ground itself and does not take a BEV.  Feeding it a
BEV silently produces boundaries that are both on the same side.

    python3 tools/perception/lane/render_three_line_review.py \\
        --frames /tmp/apipe.npz --out data/captures/three_line_review.png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception import road_boundary as rb  # noqa: E402

#: Vehicle bound on how far the centre can honestly move between frames at the
#: lookahead the controller reads.
JUMP_BOUND_M = 0.075
SAMPLE_X_M = 0.80
SCALE = 210
CENTRE_BGR = (0, 215, 255)
LEFT_BGR = (255, 170, 60)
RIGHT_BGR = (60, 90, 255)
LINE1_BGR = (255, 255, 0)
LINE2_BGR = (255, 0, 255)
#: PhysiCar body width; the band drawn around each derived lane centre.
VEHICLE_WIDTH_M = 0.195


def offset_at(points, x_m: float) -> float:
    """Lateral offset of a path where it crosses ``x_m``, or NaN."""

    if points is None or len(points) < 2:
        return math.nan
    xs = np.array([p.x for p in points], float)
    ys = np.array([p.y for p in points], float)
    if xs.min() > x_m or xs.max() < x_m:
        return math.nan
    order = np.argsort(xs)
    return float(np.interp(x_m, xs[order], ys[order]))


def topdown(lane, left, right, height: int, far: float = 1.40,
            half: float = 0.85, line1=None, line2=None) -> np.ndarray:
    width_px = int(2 * half * SCALE) + 20
    canvas = np.full((height, width_px, 3), 26, np.uint8)

    def to_px(x, y):
        return (int(10 + (half - y) * SCALE), int(height - 12 - x * SCALE))

    for metre in np.arange(0.5, far + 1e-9, 0.5):
        _c, row = to_px(metre, 0.0)
        if 0 <= row < height:
            cv2.line(canvas, (0, row), (width_px, row), (62, 62, 70), 1)
            cv2.putText(canvas, f"{metre:.1f}", (3, row - 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.32, (135, 135, 148), 1, cv2.LINE_AA)
    centre_column, _row = to_px(0.0, 0.0)
    cv2.line(canvas, (centre_column, 0), (centre_column, height), (62, 62, 70), 1)
    _c, row = to_px(SAMPLE_X_M, 0.0)
    cv2.line(canvas, (0, row), (width_px, row), (110, 110, 125), 1)

    # Vehicle-width band around each derived lane centre, drawn under the lines.
    for path in (line1, line2, lane):
        if path is None or len(path) < 2:
            continue
        xy = np.array([(p.x, p.y) for p in path], float)
        band = []
        for index in range(len(xy)):
            before = xy[max(0, index - 1)]
            after = xy[min(len(xy) - 1, index + 1)]
            tangent = after - before
            tangent = tangent / max(float(np.linalg.norm(tangent)), 1e-9)
            normal = np.array((-tangent[1], tangent[0]))
            band.append((xy[index] + VEHICLE_WIDTH_M / 2 * normal,
                         xy[index] - VEHICLE_WIDTH_M / 2 * normal))
        polygon = np.array([to_px(*a) for a, _b in band]
                           + [to_px(*b) for _a, b in reversed(band)], np.int32)
        overlay = canvas.copy()
        cv2.fillPoly(overlay, [polygon], (58, 58, 66))
        canvas = cv2.addWeighted(overlay, 0.55, canvas, 0.45, 0)

    for path, colour, thickness in ((left, LEFT_BGR, 2), (right, RIGHT_BGR, 2),
                                    (line1, LINE1_BGR, 2), (line2, LINE2_BGR, 2),
                                    (lane, CENTRE_BGR, 3)):
        if path is None or len(path) < 2:
            continue
        for index in range(1, len(path)):
            cv2.line(canvas, to_px(path[index - 1].x, path[index - 1].y),
                     to_px(path[index].x, path[index].y), colour, thickness)
        for point in path:
            cv2.circle(canvas, to_px(point.x, point.y), 2, (15, 15, 15), -1)
    cv2.drawMarker(canvas, to_px(0.0, 0.0), (255, 255, 255),
                   cv2.MARKER_TRIANGLE_UP, 11, 2)
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--frames", required=True)
    parser.add_argument("--lane-width", type=float, default=0.70)
    parser.add_argument("--tiles", type=int, default=8)
    parser.add_argument("--worst", action="store_true",
                        help="show the frames whose centre moved most, not a spread")
    parser.add_argument("--out", default="data/captures/three_line_review.png")
    args = parser.parse_args()

    data = np.load(args.frames, allow_pickle=True)
    masks, images = data["masks"], data["imgs"]
    times = data["times"] if "times" in data else np.arange(len(masks)) / 15.0
    yellow_rows = data["yellow"] if "yellow" in data else None

    rows = []
    for index, mask in enumerate(masks):
        # build_three_line_corridor returns (result, detail).
        yellow = None
        if yellow_rows is not None:
            yellow = [rb.bev.MetricPoint(float(x), float(y))
                      for x, y in np.asarray(yellow_rows[index]).reshape(-1, 2)]
        corridor, detail = rb.build_three_line_corridor(
            mask, yellow, lane_width_m=args.lane_width)
        lane = left = right = line1 = line2 = None
        if corridor.valid:
            lane_result, white = rb.corridor_to_five_lines(corridor, index)
            if lane_result.valid:
                lane = lane_result.path
            if white.left.valid:
                left = white.left.path
            if white.right.valid:
                right = white.right.path
            if white.line1.valid:
                line1 = white.line1.path
            if white.line2.valid:
                line2 = white.line2.path
        rows.append({"i": index, "t": float(times[index]), "lane": lane,
                     "detail": detail,
                     "left": left, "right": right,
                     "line1": line1, "line2": line2,
                     "c": offset_at(lane, SAMPLE_X_M),
                     "w": (offset_at(left, SAMPLE_X_M) - offset_at(right, SAMPLE_X_M))})

    valid = np.array([r["lane"] is not None for r in rows])
    both = np.array([r["left"] is not None and r["right"] is not None for r in rows])
    centres = np.array([r["c"] for r in rows])
    widths = np.array([r["w"] for r in rows])
    pairs = np.isfinite(centres[1:]) & np.isfinite(centres[:-1])
    jumps = np.abs(np.diff(centres))[pairs]

    print(f"{len(rows)} frames")
    print(f"  centre valid      {100*valid.mean():5.1f}%")
    print(f"  left+right valid  {100*both.mean():5.1f}%")
    print(f"  centre reaches {SAMPLE_X_M:.2f} m  {100*np.isfinite(centres).mean():5.1f}%")
    if jumps.size:
        print(f"  centre jump  p50 {np.median(jumps)*100:5.2f} cm  "
              f"p95 {np.percentile(jumps, 95)*100:5.2f} cm  "
              f"over the {JUMP_BOUND_M*100:.1f} cm vehicle bound "
              f"{100*(jumps > JUMP_BOUND_M).mean():4.1f}%")
    finite_width = widths[np.isfinite(widths)]
    if finite_width.size:
        print(f"  width at {SAMPLE_X_M:.2f} m  p50 {np.median(finite_width):.3f} m  "
              f"p10 {np.percentile(finite_width, 10):.3f}  "
              f"p90 {np.percentile(finite_width, 90):.3f}")

    if args.worst and jumps.size:
        order = np.argsort(-np.abs(np.diff(centres)))
        picked = sorted({int(i) for i in order[:args.tiles * 2]})[:args.tiles]
    else:
        picked = list(np.linspace(0, len(rows) - 1, args.tiles).astype(int))

    tiles = []
    for index in picked:
        row = rows[index]
        image = cv2.imdecode(np.frombuffer(images[index], np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        view = topdown(row["lane"], row["left"], row["right"], image.shape[0],
                       line1=row["line1"], line2=row["line2"])
        camera = np.hstack([image, np.full((image.shape[0], 3, 3), 90, np.uint8), view])
        camera = cv2.copyMakeBorder(camera, 22, 0, 0, 0, cv2.BORDER_CONSTANT,
                                    value=(24, 24, 24))
        state = "OK" if row["lane"] is not None else "NO CENTRE"
        sides = ("L+R" if row["left"] is not None and row["right"] is not None
                 else "L" if row["left"] is not None
                 else "R" if row["right"] is not None else "-")
        text = (f"t={row['t']:6.1f}s  {state}  sides {sides}  "
                f"c@{SAMPLE_X_M:.1f}m {row['c']*100:+.0f}cm  w {row['w']:.2f}m"
                if np.isfinite(row["c"]) else
                f"t={row['t']:6.1f}s  {state}  sides {sides}")
        cv2.putText(camera, text, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (235, 235, 235) if row["lane"] is not None else (90, 90, 255),
                    1, cv2.LINE_AA)
        tiles.append(cv2.copyMakeBorder(camera, 2, 2, 2, 2, cv2.BORDER_CONSTANT,
                                        value=(85, 85, 85)))

    legend = np.full((26, max(t.shape[1] for t in tiles), 3), 24, np.uint8)
    x = 8
    for label, colour in (("track ctr", CENTRE_BGR), ("L boundary", LEFT_BGR),
                          ("R boundary", RIGHT_BGR),
                          ("L lane ctr", LINE1_BGR),
                          ("R lane ctr", LINE2_BGR),
                          ("car width band", (58, 58, 66))):
        cv2.line(legend, (x, 13), (x + 20, 13), colour, 3)
        cv2.putText(legend, label, (x + 24, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                    (215, 215, 215), 1, cv2.LINE_AA)
        x += 34 + 9 * len(label)
    width = legend.shape[1]
    tiles = [cv2.copyMakeBorder(t, 0, 0, 0, width - t.shape[1], cv2.BORDER_CONSTANT,
                                value=(24, 24, 24)) for t in tiles]
    out = REPO_ROOT / args.out if not Path(args.out).is_absolute() else Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), np.vstack([legend] + tiles))
    print(f"\n{len(tiles)} tiles -> {out}")


if __name__ == "__main__":
    main()
