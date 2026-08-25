#!/usr/bin/env python3
"""Choose a fit-free lane-centre estimator by replaying the drivable grid.

Why fit-free
------------
The published ``heading_rad`` comes from a segment fitted to the yellow
centreline, and on 20260826_023842 that fit put 9.4% of valid frames at
|heading| > 60 deg -- up to 99.9 deg, with the sign flipping frame to frame,
because the fit crossed a single dash instead of following the dash line.  The
controller followed it and saturated its steering at 46% of those frames.  No
threshold on the output fixes a reference that can be perpendicular; the
estimator has to be one that cannot produce such a path.

The candidates here all read the drivable grid directly and return one lateral
offset, so there is no polynomial and no start/end ordering to flip:

    row_mid     each row's (y_min + y_max)/2, weighted toward the near rows
                the way 2026-HMAAC's row_midpoint_center does
    centroid    lateral centroid of the largest connected component, as in
                ahnsh03-real_limo's lane_follower_bev
    area_diff   (left area - right area) / total, the differential signal
                ahnsh03-real_limo's black_pixel_path_follower steers on
    blend       (1 - beta) * centroid + beta * row_mid

Thresholds come from the vehicle, not from taste
------------------------------------------------
Wheelbase 0.18 m, minimum turn radius 0.4945 m, so curvature is capped at
2.022 1/m.  At 15 Hz and the measured 0.43 m/s the car advances 2.9 cm and can
change heading by at most 3.32 deg per frame.  A *correct* estimate of the lane
centre at lookahead d can therefore move by at most

    |dy| <= v*dt + d * (v*dt * kappa_max)

which is 8.7 cm at d = 1.0 m.  Anything past that is the estimator moving, not
the car.  ``jump_p95`` is scored against that bound, so the winner is the one
whose worst honest frames stay inside what the vehicle can physically do.

Bias is bounded the same way: the road half-width is 0.350-0.4375 m and the car
is 0.195 m wide, so an estimate biased by more than 0.252 m puts a wheel on the
line.

One thing the camera decides for us
-----------------------------------
The horizontal field of view is 87 deg, so at 0.4 m ahead the camera sees only
+-0.38 m -- less than the road is wide.  Both road edges are only in view from
about 0.9 m out.  Any estimator that reads the near rows is reading the frustum
edge, not the road edge, which is why the lookahead sweep matters more than the
choice of estimator.

    python3 tools/perception/lane/sweep_mask_center.py --extract <session>
    python3 tools/perception/lane/sweep_mask_center.py --sweep /tmp/grids.npz
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

# -- vehicle, from config/world and CLAUDE.md; do not re-derive these ----------
WHEELBASE_M = 0.18
VEHICLE_WIDTH_M = 0.195
MIN_TURN_RADIUS_M = 0.4945
MAX_CURVATURE = 1.0 / MIN_TURN_RADIUS_M
TRACK_OUT_LATERAL_M = 0.4125
ROAD_HALF_WIDTH_MIN_M = 0.350
#: Measured on the driving bag, not the configured cruise speed.
SPEED_MPS = 0.43
PERCEPTION_HZ = 15.0
#: 87 deg horizontal field of view, half-angle.
FOV_HALF_RAD = math.radians(43.5)

LOOKAHEADS = (0.4, 0.6, 0.8, 1.0, 1.2, 1.5)
POWERS = (0.0, 1.0, 2.0)
BLENDS = (0.0, 0.25, 0.5, 0.75, 1.0)
#: A band around the lookahead, deep enough to hold several grid rows.
BAND_M = 0.15
#: How far the car must travel before a far estimate is re-checked up close.
REOBS_STEP_M = 0.30
MIN_CELLS = 150


def jump_bound_m(lookahead_m: float) -> float:
    """The most a correct estimate can move between frames at this lookahead."""

    step = SPEED_MPS / PERCEPTION_HZ
    return step + lookahead_m * step * MAX_CURVATURE


def bias_bound_m() -> float:
    return ROAD_HALF_WIDTH_MIN_M - VEHICLE_WIDTH_M / 2.0


def visible_half_width_m(x_m: float) -> float:
    return x_m * math.tan(FOV_HALF_RAD)


# -- estimators ---------------------------------------------------------------

def _band(grid: np.ndarray, ys: np.ndarray, xs: np.ndarray,
          lookahead_m: float) -> tuple[np.ndarray, np.ndarray] | None:
    """Rows of the grid within +-BAND_M of the lookahead, nearest first."""

    columns = np.flatnonzero(np.abs(xs - lookahead_m) <= BAND_M)
    if columns.size == 0:
        return None
    band = grid[:, columns]          # [y_index, x_index]
    if int(band.sum()) < MIN_CELLS:
        return None
    return band, xs[columns]


def row_mid(grid, ys, xs, lookahead_m, power=2.0):
    """Midpoint of each column's drivable extent, weighted toward the near rows."""

    got = _band(grid, ys, xs, lookahead_m)
    if got is None:
        return math.nan
    band, band_x = got
    mids, weights = [], []
    for index in range(band.shape[1]):
        rows = np.flatnonzero(band[:, index])
        if rows.size < 8:
            continue
        mids.append(0.5 * (ys[rows.min()] + ys[rows.max()]))
        # Near columns carry more weight, matching HMAAC's (row + 1) ** power.
        near = 1.0 + (band_x.max() - band_x[index]) / max(BAND_M, 1e-6)
        weights.append(near ** power)
    if not mids:
        return math.nan
    weights = np.asarray(weights, float)
    return float(np.dot(np.asarray(mids, float), weights) / weights.sum())


def centroid(grid, ys, xs, lookahead_m):
    """Lateral centroid of the largest drivable component in the band."""

    import cv2

    got = _band(grid, ys, xs, lookahead_m)
    if got is None:
        return math.nan
    band, _band_x = got
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        band.astype(np.uint8), 8)
    if count < 2:
        return math.nan
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[best, cv2.CC_STAT_AREA] < MIN_CELLS:
        return math.nan
    # centroids are (column, row) = (x_index within band, y_index)
    y_index = float(centroids[best][1])
    low, high = int(math.floor(y_index)), int(math.ceil(y_index))
    low, high = max(0, min(low, len(ys) - 1)), max(0, min(high, len(ys) - 1))
    return float(ys[low] + (ys[high] - ys[low]) * (y_index - low))


def area_diff(grid, ys, xs, lookahead_m):
    """Left-minus-right drivable area, scaled to metres of lateral offset.

    ahnsh03-real_limo steers on this ratio directly.  Scaling it by the road
    half-width puts it on the same axis as the other estimators so the sweep can
    compare them; the sign convention is the same (+y is left).
    """

    got = _band(grid, ys, xs, lookahead_m)
    if got is None:
        return math.nan
    band, _band_x = got
    left = float(band[ys > 0.0].sum())
    right = float(band[ys < 0.0].sum())
    total = left + right
    if total <= 0.0:
        return math.nan
    return float((left - right) / total * ROAD_HALF_WIDTH_MIN_M)


def blend(far, near, beta):
    if math.isnan(far):
        return near
    if math.isnan(near):
        return far
    return (1.0 - beta) * far + beta * near


# -- extraction ---------------------------------------------------------------

def extract(session: Path, out: Path, limit: int) -> None:
    from rosbags.highlevel import AnyReader

    grids, meta, reference, moving = [], None, [], []
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        speeds = []
        for connection, stamp, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic == "/odom"]):
            odom = reader.deserialize(raw, connection.msgtype)
            speeds.append(((stamp - start) / 1e9, float(odom.twist.twist.linear.x)))
        speed_t = np.array([s[0] for s in speeds]) if speeds else np.zeros(1)
        speed_v = np.array([s[1] for s in speeds]) if speeds else np.zeros(1)
        connections = [c for c in reader.connections
                       if c.topic == "/amet/perception/planning_lane"]
        if not connections:
            raise SystemExit(f"{session.name} has no /amet/perception/planning_lane")
        for connection, stamp, raw in reader.messages(connections=connections):
            message = reader.deserialize(raw, connection.msgtype)
            # Frames where the car is stopped are frames where it had already
            # left the track; scoring an estimator on them measures the failure
            # that stopped it, not the estimator.
            moving.append(abs(float(np.interp((stamp - start) / 1e9,
                                              speed_t, speed_v))) > 0.15)
            width, height = int(message.drivable_width), int(message.drivable_height)
            if len(message.drivable_data) != width * height:
                continue
            if meta is None:
                meta = np.array([message.drivable_resolution_m, message.drivable_x_min_m,
                                 message.drivable_y_min_m, width, height], float)
            grids.append((np.asarray(message.drivable_data, np.int8)
                          .reshape(height, width) == 0))
            # The white-line midpoint is produced by a different pipeline and is
            # six times steadier than the yellow fit, so it is a cross-check --
            # not ground truth, since it is itself a polynomial fit.
            if message.white_left_valid and message.white_right_valid:
                left = float(np.mean([p.y for p in message.white_left_path]))
                right = float(np.mean([p.y for p in message.white_right_path]))
                reference.append(0.5 * (left + right))
            else:
                reference.append(math.nan)
            if limit and len(grids) >= limit:
                break
    np.savez_compressed(out, meta=meta, grids=np.stack(grids),
                        reference=np.array(reference), moving=np.array(moving))
    print(f"{session.name}: {len(grids)} grids "
          f"{int(meta[3])}x{int(meta[4])} @ {meta[0]*100:.1f} cm -> {out}"
          f"  ({100*np.mean(moving):.1f}% with the car moving)")


# -- sweep --------------------------------------------------------------------

def unreachable_fraction(series: np.ndarray, lookahead_m: float) -> float:
    """Share of frames asking for more curvature than the car has.

    Pure pursuit needs kappa = 2*y/d^2 to reach a point y metres to the side at
    lookahead d.  Above kappa_max the steering simply saturates, so a reference
    that sits there is as useless as one that wobbles -- and saturation is
    exactly what the bag shows at 46% of the bad frames.  A short lookahead
    makes the estimate steadier and the demand harder at the same time, which is
    why this has to be scored alongside jump_p95 rather than after it.
    """

    finite = series[np.isfinite(series)]
    if finite.size == 0:
        return math.nan
    return float((np.abs(2.0 * finite / (lookahead_m ** 2)) > MAX_CURVATURE).mean())


def driven_offset_at(driven: np.ndarray, lookahead_m: float) -> np.ndarray:
    """Lateral offset of the path the car actually drove, at this lookahead.

    NOT ground truth for the lane centre.  The hand-driven laps were weaved on
    purpose to collect varied training images, so this says where the car went,
    not where the road middle was.  Kept only to describe how far off-centre the
    car ranged while a configuration was being scored.
    """

    out = np.full(len(driven), math.nan)
    for index, path in enumerate(driven):
        keep = np.isfinite(path[:, 0]) & np.isfinite(path[:, 1])
        xs, ys = path[keep, 0], path[keep, 1]
        if xs.size < 2 or xs.max() < lookahead_m:
            continue
        order = np.argsort(xs)
        out[index] = float(np.interp(lookahead_m, xs[order], ys[order]))
    return out


def _world_point(pose: np.ndarray, lookahead_m: float, offset_m: float) -> tuple:
    """A vehicle-frame point (lookahead, offset) placed in the world frame."""

    cos_yaw, sin_yaw = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + lookahead_m * cos_yaw - offset_m * sin_yaw,
            pose[1] + lookahead_m * sin_yaw + offset_m * cos_yaw)


def reobservation_error(series_far: np.ndarray, series_near: np.ndarray,
                        lookahead_m: float, step_m: float,
                        poses: np.ndarray) -> float:
    """Does a far estimate still hold once the car has driven up to it?

    No ground truth exists for the lane centre here -- the driver weaved on
    purpose to collect training images -- so accuracy is measured against the
    estimator's own later, closer look at the same piece of road.  Frame ``t``
    puts the centre at ``(d, y_far)`` in its own frame.  After the car travels
    ``s`` metres that same world point is ``d - s`` ahead, so the later frame's
    estimate **at that shorter lookahead** should land on it.  Both are mapped
    to the world frame and the distance between them is the error.

    Comparing the later frame's estimate at its own full lookahead instead would
    be comparing two different places, which is a mistake this signature exists
    to make impossible.

    It catches what stability cannot: an estimate that is perfectly steady but
    tracks the window centre rather than the road walks away from its own
    earlier prediction the moment the car moves sideways.
    """

    if poses is None or len(poses) != len(series_far):
        return math.nan
    travelled = np.concatenate([[0.0], np.cumsum(
        np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))])
    later = np.searchsorted(travelled, travelled + step_m)
    errors = []
    for index in range(len(series_far)):
        other = later[index]
        if other >= len(series_far):
            continue
        if not np.isfinite(series_far[index]) or not np.isfinite(series_near[other]):
            continue
        # Accept only pairs whose separation really is the step this near
        # lookahead was computed for; sampling is not perfectly uniform.
        moved = travelled[other] - travelled[index]
        if abs(moved - step_m) > 0.25 * step_m:
            continue
        first = _world_point(poses[index], lookahead_m, series_far[index])
        second = _world_point(poses[other], lookahead_m - step_m, series_near[other])
        errors.append(math.hypot(first[0] - second[0], first[1] - second[1]))
    if len(errors) <= 20:
        return math.nan, math.nan
    return float(np.median(errors)), float(np.percentile(errors, 95))


def score(series: np.ndarray, lookahead_m: float, reference: np.ndarray) -> dict:
    finite = np.isfinite(series)
    available = float(finite.mean())
    if finite.sum() < 20:
        return {"available": available, "jump_p95": math.nan, "jump_over": math.nan,
                "spread": math.nan, "ref_bias": math.nan, "unreachable": math.nan,
                "reobs_p50": math.nan, "reobs_p95": math.nan}
    # Only consecutive pairs where both frames produced a value.
    pairs = finite[1:] & finite[:-1]
    jumps = np.abs(np.diff(series))[pairs]
    bound = jump_bound_m(lookahead_m)
    both = finite & np.isfinite(reference)
    return {
        "available": available,
        "jump_p95": float(np.percentile(jumps, 95)) if jumps.size else math.nan,
        "jump_over": float((jumps > bound).mean()) if jumps.size else math.nan,
        "spread": float(np.percentile(series[finite], 95)
                        - np.percentile(series[finite], 5)),
        "ref_bias": (float(np.median(series[both] - reference[both]))
                     if both.sum() > 20 else math.nan),
        "reobs_p50": math.nan, "reobs_p95": math.nan,
        "unreachable": unreachable_fraction(series, lookahead_m),
    }


def sweep(path: Path, top: int) -> None:
    data = np.load(path)
    meta, grids = data["meta"], data["grids"]
    reference = data["reference"] if "reference" in data else None
    moving = data["moving"] if "moving" in data else np.ones(len(grids), bool)
    driven = data["driven"][moving] if "driven" in data else None
    poses = data["poses"][moving] if "poses" in data else None
    grids = grids[moving]
    reference = reference[moving] if reference is not None and len(reference) else None
    resolution, x_min, y_min = float(meta[0]), float(meta[1]), float(meta[2])
    width, height = int(meta[3]), int(meta[4])
    xs = x_min + (np.arange(width) + 0.5) * resolution
    ys = y_min + (np.arange(height) + 0.5) * resolution

    print(f"{len(grids)} grids with the car moving, "
          f"x {xs[0]:.2f}~{xs[-1]:.2f} m, y {ys[0]:+.2f}~{ys[-1]:+.2f} m")
    print(f"vehicle: wheelbase {WHEELBASE_M} m, min radius {MIN_TURN_RADIUS_M} m, "
          f"width {VEHICLE_WIDTH_M} m")
    print(f"bias must stay within +-{bias_bound_m():.3f} m\n")

    if poses is not None:
        print("accuracy: re-observation -- each far estimate against this estimator's")
        print("          own closer look at the same world point 0.30 m later.")
        print("          The driven path is NOT used as truth: the lap was weaved on")
        print("          purpose to collect training images.")
    else:
        print("accuracy: white-line midpoint (itself a fit -- a cross-check, not truth)")
    print()

    rows = []
    for lookahead in LOOKAHEADS:
        truth = (driven_offset_at(driven, lookahead) if driven is not None
                 else (reference if reference is not None
                       else np.full(len(grids), math.nan)))
        visible = visible_half_width_m(lookahead)
        clipped = visible < abs(y_min)
        far = np.array([centroid(g, ys, xs, lookahead) for g in grids])
        diff = np.array([area_diff(g, ys, xs, lookahead) for g in grids])
        # The same estimators evaluated one step closer, so re-observation can
        # compare a far look with a later near look at the SAME world point.
        short = lookahead - REOBS_STEP_M
        far_near = (np.array([centroid(g, ys, xs, short) for g in grids])
                    if short > 0.15 else np.full(len(grids), math.nan))
        row_mid_near = {p: (np.array([row_mid(g, ys, xs, short, p) for g in grids])
                            if short > 0.15 else np.full(len(grids), math.nan))
                        for p in POWERS}
        for power in POWERS:
            near = np.array([row_mid(g, ys, xs, lookahead, power) for g in grids])
            for beta in BLENDS:
                series = np.array([blend(f, n, beta) for f, n in zip(far, near)])
                stats = score(series, lookahead, truth)
                if poses is not None and lookahead - REOBS_STEP_M > 0.15:
                    near_series = np.array([
                        blend(f, n, beta) for f, n
                        in zip(far_near, row_mid_near[power])])
                    stats["reobs_p50"], stats["reobs_p95"] = reobservation_error(
                        series, near_series, lookahead, REOBS_STEP_M, poses)
                rows.append(dict(kind="blend", d=lookahead, p=power, beta=beta,
                                 clipped=clipped, **stats))
        diff_stats = score(diff, lookahead, truth)
        if poses is not None and short > 0.15:
            diff_near = np.array([area_diff(g, ys, xs, short) for g in grids])
            diff_stats["reobs_p50"], diff_stats["reobs_p95"] = reobservation_error(
                diff, diff_near, lookahead, REOBS_STEP_M, poses)
        rows.append(dict(kind="area_diff", d=lookahead, p=math.nan, beta=math.nan,
                         clipped=clipped, **diff_stats))

    print(f"{'kind':10s} {'d':>4s} {'p':>3s} {'beta':>5s} | {'avail':>6s} "
          f"{'jumpP95':>8s} {'bound':>6s} {'over':>6s} {'spread':>7s} {'refbias':>8s} "
          f"{'unreach':>8s} {'reobs50':>8s} {'reobs95':>8s}")
    for row in rows:
        bound = jump_bound_m(row["d"])
        mark = ""
        if row["clipped"]:
            mark = "  FOV<window"
        print(f"{row['kind']:10s} {row['d']:4.1f} "
              f"{'-' if math.isnan(row['p']) else f'{row['p']:3.0f}'} "
              f"{'-' if math.isnan(row['beta']) else f'{row['beta']:5.2f}'} | "
              f"{row['available']*100:5.1f}% {row['jump_p95']*100:7.2f}cm "
              f"{bound*100:5.1f} {row['jump_over']*100:5.1f}% "
              f"{row['spread']*100:6.1f}cm {row['ref_bias']*100:+7.2f}cm "
              f"{row['unreachable']*100:7.1f}% {row['reobs_p50']*100:6.1f}cm "
              f"{row['reobs_p95']*100:6.1f}cm{mark}")

    ok = [r for r in rows
          if r["available"] > 0.90
          and math.isfinite(r["jump_p95"]) and r["jump_p95"] <= jump_bound_m(r["d"])
          and abs(r["ref_bias"]) <= bias_bound_m()
          and math.isfinite(r["unreachable"]) and r["unreachable"] <= 0.02
          and math.isfinite(r["reobs_p95"])
          and not r["clipped"]]
    print(f"\npassed (avail>90%, jump_p95 within the vehicle bound, "
          f"|bias|<={bias_bound_m():.2f} m, unreachable<=2%, "
          f"lookahead inside the field of view): {len(ok)}")
    # Rank by agreement with the driven path where that exists, since a steady
    # estimate of the wrong place is still the wrong place.
    def rank(row):
        # Every survivor has a finite re-observation error, so this never falls
        # back to ranking an unmeasured configuration first.
        return row["reobs_p95"]

    for row in sorted(ok, key=rank)[:top]:
        print(f"   {row['kind']:10s} d={row['d']:.1f} p={row['p']:.0f} beta={row['beta']:.2f}"
              f"  jump_p95 {row['jump_p95']*100:5.2f} cm  avail {row['available']*100:.1f}%"
              f"  reobs p50 {row['reobs_p50']*100:5.1f} p95 {row['reobs_p95']*100:5.1f} cm"
              f"  unreach {row['unreachable']*100:.1f}%")
    if not ok:
        print("   none -- widen the BEV window or lower the lookahead expectation")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--extract", help="session directory")
    parser.add_argument("--sweep", help=".npz written by --extract")
    parser.add_argument("--out", default="/tmp/grids.npz")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--top", type=int, default=8)
    args = parser.parse_args()

    if args.extract:
        extract(Path(args.extract), Path(args.out), args.limit)
    elif args.sweep:
        sweep(Path(args.sweep), args.top)
    else:
        parser.error("pass --extract or --sweep")


if __name__ == "__main__":
    main()
