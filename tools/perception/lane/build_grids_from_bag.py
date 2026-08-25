#!/usr/bin/env python3
"""Build drivable grids and a driven-path reference from a hand-driven lap.

Why a hand-driven lap, and what its trajectory is NOT
----------------------------------------------------
The autonomous bags were recorded while the car was wobbling and leaving the
track, so scoring a lane-centre estimator on them measures the failure as much
as the estimator.  A hand-driven lap gives frames that are all on the track, at
speed, with no recovery manoeuvres -- and, because the driver deliberately
weaved to collect varied training images, a wide range of vehicle poses
relative to the lane, which is exactly the range an estimator has to survive.

**The driven trajectory is not the lane centre.**  That weaving was on purpose,
so odometry says where the car went, not where the road middle was.  The pose
history is stored anyway because it is what lets two frames be compared in a
common world frame -- see the re-observation metric in ``sweep_mask_center.py``
-- but it must never be treated as ground truth for the centre.

Those bags carry no ``/amet/perception/planning_lane``, because perception was
not running, so the grid has to be produced here with the deployed model
(``models/road_segmentation/v4_real_mix``) and the deployed geometry.

Odometry caveat: the reference is dead-reckoned, so it drifts over a lap.  It is
only ever used over the next ~2 m, where drift is far below the centimetres this
measures, and never as a global path.

    python3 tools/perception/lane/build_grids_from_bag.py \
        --session data/sessions/20260825_114024_practice2 \
        --model models/road_segmentation/v4_real_mix/best_ncnn_model \
        --out /tmp/hand_114024.npz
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

from amet_perception.road_sem_core import (  # noqa: E402
    BevGeometry,
    bev_visibility,
    build_metric_bev_map,
    keep_vehicle_connected,
    mask_to_bev,
    restore_crop_mask,
)

def vehicle_bev_calibration(profile: str = "vehicle") -> dict:
    """IPM parameters from config, never the simulator's.

    ``config/vehicle/road_sem.yaml`` carries the calibration that was fitted on
    the real track and verified by eye, and it says in as many words not to mix
    the simulator values in.  Hardcoding fx = 201.39 / cx = 240 / pitch = 17 here
    would do exactly that: fx is 30% low, and 17 deg makes the real road measure
    0.562 m against a 0.70 m spec.  Reading the file keeps every tool on the same
    numbers the node runs with, and makes a recalibration land everywhere at once.
    """

    import yaml

    path = REPO_ROOT / "config" / profile / "road_sem.yaml"
    if not path.is_file():
        raise SystemExit(f"missing {path}; pass --profile for a different one")
    values = yaml.safe_load(path.read_text(encoding="utf-8"))["amet_road_sem"]["ros__parameters"]
    return {
        "fx": float(values["bev_fx"]),
        "fy": float(values["bev_fy"]),
        "cx": float(values["bev_cx"]),
        "cy": float(values["bev_cy"]),
        "camera_x_m": float(values["bev_camera_x_m"]),
        "camera_z_m": float(values["bev_camera_z_m"]),
        "pitch_down_deg": float(values["bev_pitch_down_deg"]),
        "crop_top_px": int(values.get("crop_top_px", 72)),
    }

#: How far ahead the reference path is sampled, and at what spacing.
REFERENCE_RANGE_M = 2.0
REFERENCE_STEP_M = 0.05
MOVING_MPS = 0.15


def semantic_array(result) -> np.ndarray:
    value = result.semantic_mask.data
    if hasattr(value, "cpu"):
        value = value.cpu().numpy()
    return np.asarray(value, dtype=np.uint8)


def driven_reference(poses: np.ndarray, index: int) -> np.ndarray:
    """Where the car went next, in the vehicle frame of frame ``index``.

    Returns an (N, 2) array of (x forward, y left) samples, or an empty array if
    the car did not travel far enough after this frame.
    """

    x0, y0, yaw0 = poses[index]
    ahead = poses[index:]
    steps = np.hypot(np.diff(ahead[:, 0]), np.diff(ahead[:, 1]))
    travelled = np.concatenate([[0.0], np.cumsum(steps)])
    if travelled[-1] < REFERENCE_RANGE_M:
        return np.zeros((0, 2))
    wanted = np.arange(0.0, REFERENCE_RANGE_M + 1e-9, REFERENCE_STEP_M)
    xs = np.interp(wanted, travelled, ahead[:, 0])
    ys = np.interp(wanted, travelled, ahead[:, 1])
    cos_yaw, sin_yaw = math.cos(-yaw0), math.sin(-yaw0)
    dx, dy = xs - x0, ys - y0
    return np.stack([dx * cos_yaw - dy * sin_yaw, dx * sin_yaw + dy * cos_yaw], axis=1)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--session", required=True)
    parser.add_argument("--model",
                        default="models/road_segmentation/v4_real_mix/best_ncnn_model")
    parser.add_argument("--out", required=True)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--y-half-width", type=float, default=0.50,
                        help="BEV half width; the deployed value is 0.50 m")
    parser.add_argument("--profile", default="vehicle",
                        help="which config/<profile>/road_sem.yaml the IPM comes from")
    args = parser.parse_args()

    from rosbags.highlevel import AnyReader

    session = Path(args.session)
    frames, odom = [], []
    with AnyReader([session / "bag"]) as reader:
        start = reader.start_time
        wanted = {"/camera/image_raw/compressed", "/odom"}
        for connection, stamp, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic in wanted]):
            message = reader.deserialize(raw, connection.msgtype)
            seconds = (stamp - start) / 1e9
            if connection.topic == "/odom":
                q = message.pose.pose.orientation
                odom.append((seconds, message.pose.pose.position.x,
                             message.pose.pose.position.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y),
                                        1 - 2 * (q.y * q.y + q.z * q.z)),
                             message.twist.twist.linear.x))
            else:
                frames.append((seconds, bytes(message.data)))
    if not frames or not odom:
        raise SystemExit(f"{session.name}: needs both camera and odom")
    odom = np.array(odom)
    frames = frames[::max(1, args.stride)]
    if args.limit:
        frames = frames[:args.limit]

    # 1 cm to match what PlanningLaneResult carries, so grids from this tool and
    # grids read out of a bag can be swept by the same code.
    calibration = vehicle_bev_calibration(args.profile)
    crop_top = calibration["crop_top_px"]
    print(f"IPM from config/{args.profile}/road_sem.yaml: "
          f"fx={calibration['fx']:.1f} cx={calibration['cx']:.1f} "
          f"pitch={calibration['pitch_down_deg']:.1f} deg")
    geometry = BevGeometry(resolution_m=0.01,
                           y_min_m=-args.y_half_width, y_max_m=args.y_half_width)
    maps = build_metric_bev_map(
        calibration["fx"], calibration["fy"], calibration["cx"], calibration["cy"],
        calibration["camera_x_m"], calibration["camera_z_m"],
        math.radians(calibration["pitch_down_deg"]),
        distortion_gain=0.0, geometry=geometry)

    from ultralytics import YOLO
    model = YOLO(str(REPO_ROOT / args.model) if not Path(args.model).is_absolute()
                 else args.model, task="semantic")

    # Pose sampled at the camera timestamps, so the reference and the grid come
    # from the same instant.
    poses = np.stack([
        np.interp([f[0] for f in frames], odom[:, 0], odom[:, 1]),
        np.interp([f[0] for f in frames], odom[:, 0], odom[:, 2]),
        np.unwrap(np.interp([f[0] for f in frames], odom[:, 0], np.unwrap(odom[:, 3]))),
    ], axis=1)
    speeds = np.interp([f[0] for f in frames], odom[:, 0], odom[:, 4])

    grids, references, moving, kept_poses = [], [], [], []
    for index, (_seconds, payload) in enumerate(frames):
        image = cv2.imdecode(np.frombuffer(payload, np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            continue
        result = model.predict(image[crop_top:], imgsz=[192, 320], verbose=False)[0]
        road = keep_vehicle_connected(restore_crop_mask(semantic_array(result), crop_top))
        # build_metric_bev_map lays cells out with x and y both DESCENDING
        # (far at row 0, left at column 0).  The message convention -- and the
        # sweep that reads it -- is [y_index][x_index] with both ascending, so
        # reverse both axes and transpose.  Getting this wrong mirrors the grid
        # against the very paths it is compared with.
        grids.append((mask_to_bev(road, *maps) > 0)[::-1, ::-1].T)
        path = driven_reference(poses, index)
        references.append(path if len(path) else np.full((1, 2), np.nan))
        kept_poses.append(poses[index])
        moving.append(abs(float(speeds[index])) > MOVING_MPS)
        if index % 200 == 0:
            print(f"  {index}/{len(frames)}", flush=True)

    lengths = [len(r) for r in references]
    padded = np.full((len(references), max(lengths), 2), np.nan)
    for row, path in enumerate(references):
        padded[row, :len(path)] = path
    # BevGeometry.height counts x cells and .width counts y cells; the message
    # calls them drivable_width and drivable_height the other way round.
    meta = np.array([geometry.resolution_m, geometry.x_min_m, geometry.y_min_m,
                     geometry.height, geometry.width], float)
    # Which cells the camera can see at all.  Whatever reads these grids needs
    # it to tell "outside the frame" from "not road" -- see bev_visibility.
    np.savez_compressed(args.out, meta=meta, grids=np.stack(grids),
                        visible=bev_visibility(maps[0])[::-1, ::-1].T,
                        driven=padded, driven_step=REFERENCE_STEP_M,
                        poses=np.stack(kept_poses), moving=np.array(moving))
    usable = sum(1 for length in lengths if length > 1)
    print(f"{session.name}: {len(grids)} grids "
          f"{geometry.height}x{geometry.width} (x by y) @ {geometry.resolution_m*100:.1f} cm, "
          f"{100*np.mean(moving):.1f}% moving, {usable} with a driven reference -> {args.out}")


if __name__ == "__main__":
    main()
