#!/usr/bin/env python3
"""Measure road/paint/grass HSV ranges from our own frames.

Why not borrow the numbers
--------------------------
``road_label_geometry`` seeded its thresholds from the team lane node
(``opencv/bev.py``), which were hand-tuned in a colour tuner, and from other
teams' repositories -- but those were tuned on a different camera entirely
(2026-SMH runs a C920e LIMO).  Borrowed constants are a silent trap: they look
reasonable, they mostly work, and the frames where they do not are exactly the
distant, thin, anti-aliased ones that matter.

This measures them instead, from the frames we actually label.

How the regions are chosen
--------------------------
The projected route says *where* to sample, never *what* colour to expect:

    road   the inner half of the lane, away from both edges
    centre the metric band around route.center, keeping only the dash pixels
    edge   the metric band around route.inner/outer
    grass  outside the lane by more than a road width

So the ranges come from the rendered pixels, and the geometry only decides which
pixels to look at.  Percentiles, not min/max, so one stray pixel cannot open a
range up.

    python3 tools/perception/dataset/measure_road_hsv.py
    python3 tools/perception/dataset/measure_road_hsv.py --stride 5 --near-only
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import camera_projection as cp  # noqa: E402
import road_label_geometry as rg  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_WORLD = "71e69ee938032295503bfed557fde18c"
#: Sampling regions, and the low/high percentile kept for each channel.
PERCENTILES = (2.0, 98.0)


def sample_regions(route, pose, pitch, frame, near_only):
    """Return {region: boolean mask} for one frame, chosen by geometry alone.

    The bands are deliberately narrow.  The projection still carries a few
    pixels of residual error, so a band wide enough to be "generous" is wide
    enough to swallow the neighbouring colour, and then the measured range is
    the union of two things rather than one.
    """

    shape = frame.shape[:2]
    normals = rg._route_normals(route)
    segments = rg.local_route_segment_indices(route, pose)

    def band(centre_line, half_width, offset=0.0):
        line = centre_line + normals * offset
        return rg._fill_quads(
            line + normals * half_width, line - normals * half_width,
            pose, pitch, shape, segment_indices=segments,
        ) > 0

    horizon = cp.CY - cp.FY * math.tan(pitch) + rg.ROAD_PROJECTION_ROW_OFFSET_PX
    below = np.zeros(shape, bool)
    below[int(max(horizon + 10, 0)):] = True
    if near_only:
        # 0.3-1.2 m: paint is several pixels wide here, so anti-aliasing does
        # not contaminate the ranges.  Compare against the full run to see what
        # distance costs.
        below &= rg._fill_quads(route.inner, route.outer, pose, pitch, shape,
                                x_range_m=(0.3, 1.2), segment_indices=segments) > 0

    # Asphalt: a thin strip in each half-lane, clear of the dash and both edges.
    asphalt = (band(route.center, 0.05, offset=+0.18)
               | band(route.center, 0.05, offset=-0.18)) & below
    # The dash is intermittent, so a band on route.center is mostly bare asphalt
    # between dashes; and the white line turned out to sit ~6 cm INSIDE
    # route.outer (see camera_projection.ROW_OFFSET_MEASURED_PX), so a band on
    # route.outer lands on grass.  Both bands are therefore searched wide and
    # the target picked out of them by `pick`, below.
    return {
        "road_asphalt": (asphalt, None),
        "centre_yellow": (band(route.center, 0.06) & below, "minority"),
        "edge_white": ((band(route.inner, 0.09, offset=-0.05)
                        | band(route.outer, 0.09, offset=+0.05)) & below, "bright"),
        "grass": ((band(route.inner, 0.15, offset=+0.28)
                   | band(route.outer, 0.15, offset=-0.28)) & below, None),
    }


def pick(values, kind):
    """Pull one surface out of a band that contains two.

    Two structural rules, stated here rather than hidden inside a threshold.
    Neither assumes a hue or a level, so neither can bias the answer toward the
    range we already have:

    ``minority``  the centre dash is intermittent, so most of a band on
                  route.center is bare asphalt between dashes.  Keep the pixels
                  furthest from that band's own dominant colour.
    ``bright``    within the edge band the paint is the brighter population.
    """

    if kind is None or len(values) < 200:
        return values
    if kind == "minority":
        median = np.median(values, axis=0)
        distance = np.abs(values.astype(np.int16) - median).sum(axis=1)
        chosen = values[distance >= np.percentile(distance, 80.0)]
    else:
        cut = np.percentile(values[:, 2], 70.0)
        chosen = values[values[:, 2] >= cut]
    return chosen if len(chosen) >= 100 else values


def dominant_core(values, tolerance=(12, 60, 60)):
    """Keep the pixels near the region's modal colour.

    Even a narrow band picks up some of the neighbouring surface, and a 2/98
    percentile over that mixture describes neither colour.  Taking the channel
    medians and keeping what sits near them is the same thing a person does in a
    colour tuner: aim at the dominant colour, ignore the fringe.
    """

    median = np.median(values, axis=0)
    close = np.all(np.abs(values.astype(np.int16) - median) <= np.array(tolerance), axis=1)
    return values[close] if close.sum() >= 20 else values


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--world", default=DEFAULT_WORLD)
    parser.add_argument("--sessions", nargs="*")
    parser.add_argument("--stride", type=int, default=40, help="use every Nth frame")
    parser.add_argument("--near-only", action="store_true",
                        help="restrict to 0.3-1.2 m, where paint is several px wide")
    args = parser.parse_args()

    route = rg.RouteGeometry.load(
        REPO_ROOT / "config" / "world" / args.world / "route.json")
    sessions = ([Path(v).expanduser() for v in args.sessions] if args.sessions
                else sorted((REPO_ROOT / "data" / "sessions").glob("*")))

    pools: dict[str, list[np.ndarray]] = {}
    frames = 0
    for session in sessions:
        meta = session / "dataset" / "road_layers" / "frame_meta.jsonl"
        images = session / "dataset" / "images"
        if not meta.is_file():
            continue
        rows = [json.loads(line) for line in meta.open(encoding="utf-8") if line.strip()]
        for row in rows[::args.stride]:
            candidates = list(images.glob(f"{row['stem']}.*"))
            if not candidates:
                continue
            frame = cv2.imread(str(candidates[0]))
            if frame is None:
                continue
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            regions = sample_regions(route, tuple(row["vehicle_pose"]),
                                     float(row["pitch_down_rad"]), frame, args.near_only)
            for name, (mask, kind) in regions.items():
                if mask.sum() >= 40:
                    pools.setdefault(name, []).append(pick(hsv[mask], kind))
            frames += 1
    if not pools:
        raise SystemExit("no samples collected; check --sessions/--stride")

    print(f"{frames} frames sampled"
          f"{' (0.3-1.2 m only)' if args.near_only else ''}\n")
    print(f"{'region':16s} {'pixels':>9s}   H (p2..p98)      S (p2..p98)      V (p2..p98)")
    ranges = {}
    for name, chunks in pools.items():
        values = dominant_core(np.concatenate(chunks))
        lo = np.percentile(values, PERCENTILES[0], axis=0)
        hi = np.percentile(values, PERCENTILES[1], axis=0)
        ranges[name] = (lo, hi)
        print(f"{name:16s} {len(values):9d}   "
              f"{lo[0]:5.0f}..{hi[0]:<5.0f}    {lo[1]:5.0f}..{hi[1]:<5.0f}    "
              f"{lo[2]:5.0f}..{hi[2]:<5.0f}")

    print("\nOverlap check (a range pair that overlaps in ALL THREE channels")
    print("cannot be separated by a plain inRange threshold):")
    names = sorted(ranges)
    for i, first in enumerate(names):
        for second in names[i + 1:]:
            lo1, hi1 = ranges[first]
            lo2, hi2 = ranges[second]
            overlap = [not (hi1[c] < lo2[c] or hi2[c] < lo1[c]) for c in range(3)]
            verdict = "SEPARABLE" if not all(overlap) else "** OVERLAPS **"
            axes = "".join("HSV"[c] for c in range(3) if not overlap[c]) or "-"
            print(f"  {first:16s} vs {second:16s} {verdict:15s} separated by: {axes}")

    print("\nIn use now (road_label_geometry):")
    for name, low, high in (("YELLOW", rg.YELLOW_LOW, rg.YELLOW_HIGH),
                            ("WHITE", rg.WHITE_LOW, rg.WHITE_HIGH),
                            ("GRASS", rg.GRASS_LOW, rg.GRASS_HIGH)):
        print(f"  {name:7s} H {low[0]:3d}..{high[0]:<3d}  S {low[1]:3d}..{high[1]:<3d}"
              f"  V {low[2]:3d}..{high[2]:<3d}")
    print("\nWiden a range only as far as the overlap check still says SEPARABLE.")


if __name__ == "__main__":
    main()
