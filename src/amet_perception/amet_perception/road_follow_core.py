"""Steer from the drivable grid alone: no fitting, no path, one number.

Why not fit anything
--------------------
The deployed reference comes from a segment fitted to the yellow centreline, and
on 20260826_023842 that fit put 9.4% of valid frames at |heading| > 60 deg, up
to 99.9 deg, with the sign flipping between frames -- it had crossed a single
dash instead of following the dash line.  The controller followed it and
saturated its steering on 46% of those frames.  A threshold on the output cannot
repair a reference that is allowed to be perpendicular.

So this reads the drivable grid and returns one lateral offset at one lookahead.
A scalar cannot be perpendicular and has no endpoint ordering to flip, which
removes that failure by construction rather than by clamping.

Where the numbers come from
---------------------------
Wheelbase 0.18 m and a 0.4945 m minimum turn radius cap curvature at 2.022 1/m.
At 15 Hz and the measured 0.43 m/s the car advances 2.9 cm per frame and can
change heading by 3.32 deg, so a correct estimate at lookahead d can move at
most ``v*dt + d*v*dt*kappa_max`` -- 7.5 cm at d = 0.80 m.  That bound is the
rate limit: it passes every honest movement and clips the rest.

Swept over the hand-driven lap 20260825_113518_practice1 (1437 moving frames) at
a +-0.85 m window, d = 0.80 m and near-weighted row midpoints gave 100%
availability, a 3.11 cm p95 frame-to-frame jump against that 7.5 cm bound, and a
pure-pursuit demand of 5.5 deg median / 12.3 deg p95 against a 20 deg limit.

Degrading toward the road, not toward straight
----------------------------------------------
When the band at 0.80 m has too little drivable area, going straight is the
wrong answer: in those frames the drivable region is strongly to one side, so
straight drives off the track.  The fallbacks pull the band closer and then fall
back to the centroid of everything visible, which keeps steering toward road.
Every stage reads the same grid the same way, so switching between them does not
step the command.

Unknown is not an obstacle
--------------------------
Cells outside the camera frustum come back as zeros from ``mask_to_bev``, which
is indistinguishable from "not road".  At +-0.85 m that is 16.1% of the window.
Pass the visibility mask so a road edge that is merely out of frame is not
mistaken for the edge of the road.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

# -- vehicle; from CLAUDE.md and config/world, do not re-derive ----------------
WHEELBASE_M = 0.18
MIN_TURN_RADIUS_M = 0.4945
MAX_CURVATURE = 1.0 / MIN_TURN_RADIUS_M
MAX_STEER_RAD = math.radians(20.0)
#: Width used to rebuild a hidden edge.  This is the width the **mask** has in
#: BEV (0.62-0.64 m, flat across distance), not the 0.70 m the track is specified
#: at.  The 6 cm gap is either the mask leaving the white lines out or a scale
#: residual in the IPM, and the bags do not separate those -- a BEV that is not
#: tilted proves the pitch, not the scale.  Reconstructing with 0.70 would inject
#: that 6 cm every time an edge is out of frame, which is a third of the rows.
NOMINAL_ROAD_WIDTH_M = 0.64

# -- estimator ----------------------------------------------------------------
PRIMARY_LOOKAHEAD_M = 0.80
FALLBACK_LOOKAHEADS_M = (0.60, 0.40)
BAND_HALF_M = 0.15
ROW_WEIGHT_POWER = 2.0
MIN_COLUMN_CELLS = 8
MIN_BAND_CELLS = 150
#: Below this the grid is not showing a road at all, only speckle.
MIN_TOTAL_CELLS = 400

# -- smoothing ----------------------------------------------------------------
PERCEPTION_HZ = 15.0
NOMINAL_SPEED_MPS = 0.43
EMA_ALPHA = 0.4

# -- speed --------------------------------------------------------------------
CRUISE_MPS = 0.30
CENTROID_MPS = 0.15
MIN_MPS = 0.10
#: How long the last command is held once nothing usable is left.
LOST_HOLD_SEC = 0.5


def rate_limit_m(lookahead_m: float, speed_mps: float = NOMINAL_SPEED_MPS) -> float:
    """The most a correct estimate of the centre can move in one frame."""

    step = speed_mps / PERCEPTION_HZ
    return step + lookahead_m * step * MAX_CURVATURE


@dataclass
class FollowCommand:
    state: str                  # normal | near | centroid | lost
    lookahead_m: float
    offset_m: float             # smoothed lateral offset of the road centre
    raw_offset_m: float
    curvature: float
    steer_rad: float
    speed_mps: float
    reason: str = ""


@dataclass
class FollowState:
    """Carried between frames; the only mutable thing here."""

    offset_m: float | None = None
    lost_frames: int = 0
    last: FollowCommand | None = field(default=None, repr=False)


def _band_columns(xs: np.ndarray, lookahead_m: float) -> np.ndarray:
    return np.flatnonzero(np.abs(xs - lookahead_m) <= BAND_HALF_M)


def row_midpoint_offset(grid: np.ndarray, visible: np.ndarray | None,
                        ys: np.ndarray, xs: np.ndarray,
                        lookahead_m: float) -> float:
    """Near-weighted mean of each column's drivable midpoint, or NaN.

    A column whose drivable run reaches the edge of what the camera can see has
    had one side hidden, not closed.  Its midpoint would be pulled inward, so the
    visible edge is reflected across the nominal road width instead -- and if
    both sides are hidden the column is dropped, because nothing about the road's
    position is known there.
    """

    columns = _band_columns(xs, lookahead_m)
    if columns.size == 0:
        return math.nan
    band = grid[:, columns]
    if int(band.sum()) < MIN_BAND_CELLS:
        return math.nan
    seen = visible[:, columns] if visible is not None else None
    half_width = NOMINAL_ROAD_WIDTH_M / 2.0
    midpoints, weights = [], []
    span = max(xs[columns].max() - xs[columns].min(), 1e-6)
    for index in range(band.shape[1]):
        rows = np.flatnonzero(band[:, index])
        if rows.size < MIN_COLUMN_CELLS:
            continue
        low, high = ys[rows.min()], ys[rows.max()]
        if seen is not None:
            column_seen = np.flatnonzero(seen[:, index])
            if column_seen.size == 0:
                continue
            hidden_low = rows.min() <= column_seen.min()
            hidden_high = rows.max() >= column_seen.max()
            if hidden_low and hidden_high:
                continue                       # both edges unknown: says nothing
            if hidden_low:
                low = high - NOMINAL_ROAD_WIDTH_M
            elif hidden_high:
                high = low + NOMINAL_ROAD_WIDTH_M
        midpoints.append(0.5 * (low + high))
        near = 1.0 + (xs[columns].max() - xs[columns][index]) / span
        weights.append(near ** ROW_WEIGHT_POWER)
    if not midpoints:
        return math.nan
    weights = np.asarray(weights, float)
    return float(np.dot(np.asarray(midpoints, float), weights) / weights.sum())


def visible_centroid(grid: np.ndarray, ys: np.ndarray,
                     xs: np.ndarray) -> tuple[float, float] | None:
    """Centre of mass of every drivable cell, as (lookahead, offset).

    The last resort before stopping.  It has no notion of a lane, but on the
    frames where the band estimate fails the drivable region sits clearly to one
    side, so it still points at road -- which going straight does not.
    """

    total = float(grid.sum())
    if total < MIN_TOTAL_CELLS:
        return None
    y_weight = grid.sum(axis=1).astype(float)
    x_weight = grid.sum(axis=0).astype(float)
    return (float(np.dot(xs, x_weight) / total), float(np.dot(ys, y_weight) / total))


def follow(grid: np.ndarray, ys: np.ndarray, xs: np.ndarray,
           state: FollowState, visible: np.ndarray | None = None) -> FollowCommand:
    """One frame of the grid in, one steering command out."""

    lookahead = PRIMARY_LOOKAHEAD_M
    raw = row_midpoint_offset(grid, visible, ys, xs, lookahead)
    mode, reason = "normal", ""
    if math.isnan(raw):
        for candidate in FALLBACK_LOOKAHEADS_M:
            raw = row_midpoint_offset(grid, visible, ys, xs, candidate)
            if not math.isnan(raw):
                lookahead, mode = candidate, "near"
                reason = f"band at {PRIMARY_LOOKAHEAD_M:.2f} m too thin"
                break
    if math.isnan(raw):
        found = visible_centroid(grid, ys, xs)
        if found is not None:
            lookahead, raw = found
            lookahead = max(lookahead, 0.25)
            mode, reason = "centroid", "no usable band; steering at drivable centre of mass"
    if math.isnan(raw):
        state.lost_frames += 1
        held = state.last
        speed = (CRUISE_MPS if state.lost_frames <= LOST_HOLD_SEC * PERCEPTION_HZ
                 else 0.0)
        return FollowCommand(
            state="lost",
            lookahead_m=held.lookahead_m if held else PRIMARY_LOOKAHEAD_M,
            offset_m=state.offset_m if state.offset_m is not None else 0.0,
            raw_offset_m=math.nan,
            curvature=held.curvature if held else 0.0,
            steer_rad=held.steer_rad if held else 0.0,
            speed_mps=speed,
            reason="no drivable area" + ("" if speed else "; stopping"))

    state.lost_frames = 0
    limit = rate_limit_m(lookahead)
    if state.offset_m is None:
        smoothed = raw
    else:
        stepped = state.offset_m + max(-limit, min(limit, raw - state.offset_m))
        smoothed = (1.0 - EMA_ALPHA) * state.offset_m + EMA_ALPHA * stepped
    state.offset_m = smoothed

    curvature = 2.0 * smoothed / (lookahead ** 2)
    curvature = max(-MAX_CURVATURE, min(MAX_CURVATURE, curvature))
    steer = math.atan(curvature * WHEELBASE_M)
    steer = max(-MAX_STEER_RAD, min(MAX_STEER_RAD, steer))

    base = CENTROID_MPS if mode == "centroid" else CRUISE_MPS
    speed = max(MIN_MPS, base * (1.0 - 0.5 * abs(curvature) / MAX_CURVATURE))
    command = FollowCommand(mode, lookahead, smoothed, raw, curvature, steer,
                            speed, reason)
    state.last = command
    return command
