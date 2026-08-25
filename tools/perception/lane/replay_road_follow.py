#!/usr/bin/env python3
"""Replay the drivable grid through the follower and sweep the BEV window.

What is being decided
---------------------
Three things about the window, and they do not trade off the same way:

**Half width.**  The deployed +-0.50 m is narrower than the 0.700-0.875 m road,
so on 20260825_113518_practice1 the mask ran into the window edge rather than the
road edge in 99.8% of frames, and the estimate could not exceed +-22 cm.  Wider
is not obviously worse -- being generous sideways costs cells, not correctness.

**Far cut.**  Cells near the horizon are a handful of image pixels each and the
mask there is the least reliable part of the frame.  They do not touch the band
estimate at 0.80 m at all, but the centroid fallback averages the whole grid, so
a far cut that reaches into noise drags the fallback with it.

**Near cut.**  Below about 0.9 m the 87 deg lens cannot see both road edges --
+-0.38 m at 0.4 m ahead -- so near rows describe the frustum, not the road.

The follower's own failure modes are what is scored: how often it holds the
primary band, how often it degrades, and how much the steering chatters.  Sign
flips per second is the direct measure of the wobble the car showed on track
(2.08-3.85 Hz across the autonomous bags).

    python3 tools/perception/lane/replay_road_follow.py --grids /tmp/vis_w0.85.npz
    python3 tools/perception/lane/replay_road_follow.py --grids ... --sweep
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "amet_perception"))

from amet_perception import road_follow_core as rf  # noqa: E402

FAR_CUTS = (1.0, 1.4, 1.8, 2.0)
HALF_WIDTHS = (0.50, 0.65, 0.85)
NEAR_CUT_M = 0.15


def run(grids, visible, ys, xs, use_visibility: bool) -> dict:
    state = rf.FollowState()
    rows = []
    for grid in grids:
        rows.append(rf.follow(grid, ys, xs, state,
                              visible if use_visibility else None))
    states = [r.state for r in rows]
    steer = np.array([r.steer_rad for r in rows])
    speed = np.array([r.speed_mps for r in rows])
    signs = np.sign(steer)
    flips = int(np.count_nonzero(np.diff(signs[signs != 0]))) if (signs != 0).any() else 0
    seconds = len(rows) / rf.PERCEPTION_HZ
    offsets = np.array([r.offset_m for r in rows])
    return {
        "frames": len(rows),
        "normal": states.count("normal") / len(rows),
        "near": states.count("near") / len(rows),
        "centroid": states.count("centroid") / len(rows),
        "lost": states.count("lost") / len(rows),
        "steer_p50": float(np.median(np.abs(steer))),
        "steer_p95": float(np.percentile(np.abs(steer), 95)),
        "saturated": float((np.abs(steer) >= rf.MAX_STEER_RAD - 1e-6).mean()),
        "flips_hz": flips / max(seconds, 1e-6),
        "stopped": float((speed <= 0.0).mean()),
        "offset_p95": float(np.percentile(np.abs(offsets), 95)),
    }


def show(label: str, stats: dict) -> None:
    print(f"{label:34s} normal {stats['normal']*100:5.1f}%  near {stats['near']*100:4.1f}%  "
          f"centroid {stats['centroid']*100:4.1f}%  lost {stats['lost']*100:4.1f}%  |  "
          f"steer p50 {math.degrees(stats['steer_p50']):4.1f} p95 "
          f"{math.degrees(stats['steer_p95']):5.1f} deg  sat {stats['saturated']*100:4.1f}%  "
          f"flips {stats['flips_hz']:4.2f} Hz  stop {stats['stopped']*100:4.1f}%")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--grids", required=True, help=".npz with grids and visible")
    parser.add_argument("--sweep", action="store_true",
                        help="also try narrower windows and shorter far cuts")
    args = parser.parse_args()

    data = np.load(args.grids)
    meta = data["meta"]
    resolution, x_min, y_min = float(meta[0]), float(meta[1]), float(meta[2])
    grids = data["grids"]
    visible = data["visible"] if "visible" in data else None
    moving = data["moving"].astype(bool) if "moving" in data else np.ones(len(grids), bool)
    grids = grids[moving]
    xs = x_min + (np.arange(grids.shape[2]) + 0.5) * resolution
    ys = y_min + (np.arange(grids.shape[1]) + 0.5) * resolution
    print(f"{len(grids)} moving frames, x {xs[0]:.2f}~{xs[-1]:.2f} m, "
          f"y {ys[0]:+.2f}~{ys[-1]:+.2f} m\n")

    print("unknown handling, at the window as built:")
    show("  visibility ignored", run(grids, visible, ys, xs, False))
    if visible is not None:
        show("  unknown separated", run(grids, visible, ys, xs, True))

    if not args.sweep:
        return
    print("\nwindow sweep (unknown separated):")
    for half in HALF_WIDTHS:
        keep_y = np.abs(ys) <= half + 1e-9
        if keep_y.sum() < 20:
            continue
        for far in FAR_CUTS:
            keep_x = (xs >= NEAR_CUT_M) & (xs <= far + 1e-9)
            if keep_x.sum() < 20:
                continue
            sub = grids[:, keep_y][:, :, keep_x]
            sub_vis = visible[keep_y][:, keep_x] if visible is not None else None
            show(f"  y +-{half:.2f}  x {NEAR_CUT_M:.2f}-{far:.2f}",
                 run(sub, sub_vis, ys[keep_y], xs[keep_x], True))
    print("\nnormal% is the share of frames the primary band carried on its own;"
          "\nflips is the chatter the car showed on track at 2.08-3.85 Hz.")


if __name__ == "__main__":
    main()
