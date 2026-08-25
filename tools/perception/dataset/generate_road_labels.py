#!/usr/bin/env python3
"""Generate canonical AMET road source layers from one simulator bag.

The script intentionally reuses ``generate_labels.py`` time alignment and
camera projection.  Output is written beside the existing detector dataset::

    <session>/dataset/road_layers/{road_full,center_marking_yellow,
                                   outer_boundary_white,ignore}/

Source layers are overlapping 0/255 PNG masks.  They are not a YOLO training
target until ``build_road_sem_dataset.py`` compiles them into exclusive IDs.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data_collection"))

import camera_projection as cp  # noqa: E402
import dataset_manifest  # noqa: E402
import generate_labels as gl  # noqa: E402
import label_refine  # noqa: E402
from road_label_geometry import (  # noqa: E402
    BOUNDARY_BAND_HALF_WIDTH_M,
    BOUNDARY_SNAP_MAX_PX,
    CENTER_BAND_HALF_WIDTH_M,
    LOCAL_ROUTE_AHEAD_M,
    LOCAL_ROUTE_BEHIND_M,
    LOCAL_ROUTE_TRUST_AHEAD_M,
    RouteGeometry,
    ROAD_EFFECTIVE_PITCH_DOWN_DEG,
    ROAD_PROJECTION_ROW_OFFSET_PX,
    boundary_row_steps,
    build_source_layers,
    project_route_bands,
    rendered_road_surface,
    route_frame_metrics,
    visible_boundary_alignment_errors,
)


#: joint pitch may differ from the command by this much before a frame is dropped.
#: Steady state is within 0.2 deg; the servo sweep is tens of degrees away.
SETTLING_PITCH_TOLERANCE_DEG = 1.0

LAYER_NAMES = (
    "road_full",
    "center_marking_yellow",
    "outer_boundary_white",
    "ignore",
)

# Frames that exposed projection/association regressions during manual review.
# Always include them in source-layer overlays when their session is rebuilt.
REGRESSION_OVERLAY_STEMS = {
    "20260821_123251_brightness_0.2_000090",
    "20260821_123251_brightness_0.2_000195",
    "20260821_123251_brightness_0.2_000255",
    "20260821_123251_brightness_0.2_000266",
    "20260821_123251_brightness_0.2_000381",
    "20260821_123251_brightness_0.2_000794",
    "20260821_123251_brightness_0.2_000807",
    "20260821_123430_brightness_0.6_000134",
    "20260821_123828_brightness_1.5_000453",
    "20260821_124002_brightness_2.0_000403",
    "20260821_124002_brightness_2.0_000507",
    "20260821_124002_brightness_2.0_000550",
    "20260822_193459_start_line_light_000401",
    "20260822_193918_offset_left_000403",
    "20260822_193918_offset_left_000648",
    "20260822_193918_offset_left_001032",
    "20260822_193918_offset_left_001303",
    "20260822_193918_offset_left_001561",
}

def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_route(world_payload: dict) -> tuple[Path, RouteGeometry]:
    world_id = str((world_payload or {}).get("world_id", ""))
    if not world_id:
        raise SystemExit("bag world payload에 world_id가 없어 road label을 만들 수 없다")
    path = dataset_manifest.REPO_ROOT / "config" / "world" / world_id / "route.json"
    if not path.is_file():
        raise SystemExit(f"route 정답 파일이 없다: {path}")
    return path, RouteGeometry.load(path)


def configured_sim_pitch_down_deg() -> float:
    """Read the simulator camera command; it is the projection source of truth."""

    # ``config/system.yaml`` is the canonical location after the camera/lidar/
    # planning settings were consolidated.  The old per-profile path is still
    # accepted so an older checkout, or a worktree holding recorded sessions,
    # can regenerate labels without being updated first.
    path = dataset_manifest.REPO_ROOT / "config" / "system.yaml"
    if not path.is_file():
        path = dataset_manifest.REPO_ROOT / "config" / "sim" / "system.yaml"
    if not path.is_file():
        raise SystemExit(f"camera settings not found: {path}")
    config = yaml.safe_load(path.read_text(encoding="utf-8"))
    return float(config["camera_pose_hold"]["ros__parameters"]["tilt_down_deg"])


def object_ignore_mask(
    objects: list[dict],
    frame: np.ndarray,
    vehicle_pose: tuple[float, float, float, float],
    pitch_down_rad: float,
    offsets: dict,
    visual: dict,
    frame_hsv: np.ndarray | None = None,
) -> np.ndarray:
    """Ignore visible cone/light boxes instead of teaching their pixels as road.

    Uses the same boxes the detector labels use (cones_v15): visible-mesh
    geometry looked up by name **and** by type, the cone silhouette rather than
    its collision cuboid, and ``label_refine`` to pull the box onto the rendered
    pixels.  This previously called ``visual.get(name)`` while
    ``load_visual_geometry`` returns ``{"by_name": ..., "by_type": ...}``, so the
    lookup silently returned ``None`` on every object and every box fell back to
    the collision cuboid — 1.23-1.86x too large by area, which threw away road
    pixels as ``ignore`` (one near cone cost 5468 of them).
    """

    height, width = frame.shape[:2]
    mask = np.zeros((height, width), dtype=np.uint8)
    by_name = visual.get("by_name", {})
    by_type = visual.get("by_type", {})
    for obj in objects:
        if obj.get("type") not in gl.CLASS_MAP:
            continue
        pose, size = obj.get("pose"), obj.get("size")
        if pose is None or size is None:
            continue
        visible = by_name.get(obj.get("name")) or by_type.get(obj.get("type"))
        if visible is not None:
            pose = cp.apply_center_offset(pose, visible["offset"])
            pose = dict(pose, pitch=visible["pitch"])
            size = visible["size"]
            shape = visible["shape"]
        else:
            shape = "box"
            pose = cp.apply_center_offset(pose, offsets.get(obj.get("name")))
        bbox = cp.project_object_bbox(pose, size, vehicle_pose, pitch_down_rad, shape=shape)
        if bbox is None:
            continue
        class_id, _name = gl.CLASS_MAP[obj["type"]]
        if frame_hsv is None:
            frame_hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask_fn = label_refine.housing_mask if class_id == 1 else label_refine.cone_mask
        refined, _why = label_refine.refine_bbox(frame, bbox, hsv=frame_hsv, mask_fn=mask_fn)
        if refined is not None:
            bbox = refined
        bbox = cp.clip_bbox_to_image(bbox, width, height)
        if bbox is None:
            continue
        x0, y0, x1, y1 = bbox
        # One-pixel expansion absorbs the projection/raster rounding boundary.
        x0, y0 = max(0, int(math.floor(x0)) - 1), max(0, int(math.floor(y0)) - 1)
        x1, y1 = min(width - 1, int(math.ceil(x1)) + 1), min(height - 1, int(math.ceil(y1)) + 1)
        cv2.rectangle(mask, (x0, y0), (x1, y1), 255, thickness=-1)
    return mask


def draw_overlay(frame: np.ndarray, layers: dict[str, np.ndarray]) -> np.ndarray:
    """Road green, center yellow, outer boundary white and ignore magenta."""

    colour = np.zeros_like(frame)
    colour[layers["road_full"] > 0] = (50, 170, 60)
    colour[layers["center_marking_yellow"] > 0] = (0, 220, 255)
    colour[layers["outer_boundary_white"] > 0] = (255, 255, 255)
    colour[layers["ignore"] > 0] = (220, 30, 220)
    active = np.any(colour != 0, axis=2)
    output = frame.copy()
    output[active] = cv2.addWeighted(frame, 0.45, colour, 0.55, 0)[active]
    for row in (72, 180, 240, 300):
        cv2.line(output, (0, row), (output.shape[1] - 1, row), (255, 80, 20), 1)
    return output


def choose_overlay_stems(metadata: list[dict], limit: int) -> set[str]:
    available = {row["stem"] for row in metadata}
    regression = REGRESSION_OVERLAY_STEMS & available
    if limit <= 0 or len(metadata) <= limit:
        return available
    # Sort by route progress first so straight/corner/lap regions are represented.
    ordered = sorted(metadata, key=lambda row: (row["route_progress_m"], row["frame_index"]))
    indices = np.linspace(0, len(ordered) - 1, limit, dtype=int)
    return {ordered[int(index)]["stem"] for index in indices} | regression


def write_schema(
    output: Path,
    world_payload: dict,
    route_path: Path,
    camera_shape: tuple[int, int],
    commanded_pitch_down_deg: float,
    observed_pitch_down_deg: dict[str, float] | None,
    stats: dict,
) -> None:
    schema = {
        "schema_version": 7,
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "git_commit": dataset_manifest.get_git_commit(),
        "world_id": world_payload.get("world_id"),
        "world_revision": world_payload.get("rev"),
        "route_path": dataset_manifest.rel_path(route_path),
        "route_sha256": sha256_file(route_path),
        "image_width": int(camera_shape[1]),
        "image_height": int(camera_shape[0]),
        "layers": {
            "road_full": "ego-local drivable surface including yellow centre paint and the complete white outer boundary line",
            "center_marking_yellow": "visible yellow center paint; overlaps road_full",
            "outer_boundary_white": "visible route-associated left/right outer white paint; overlaps road_full",
            "ignore": "non-local visible route, projected cone/light boxes and uncertain pixels; training ID 255",
        },
        "derived": {
            "binary": "road = road_full",
            "multiclass": "road_base = road_full - center_marking_yellow - outer_boundary_white",
        },
        "geometry": {
            "center_search_half_width_m": CENTER_BAND_HALF_WIDTH_M,
            "boundary_search_half_width_m": BOUNDARY_BAND_HALF_WIDTH_M,
            "visible_boundary_snap_max_px": BOUNDARY_SNAP_MAX_PX,
            "boundary_identity": "projected route edge; never image-half x<width/2",
            "boundary_gap_fill": "smoothed per-edge residual over curved route projection",
            "local_route_behind_m": LOCAL_ROUTE_BEHIND_M,
            "local_route_ahead_m": LOCAL_ROUTE_AHEAD_M,
            "local_route_trust_ahead_m": LOCAL_ROUTE_TRUST_AHEAD_M,
            "projection_pitch_down_deg": ROAD_EFFECTIVE_PITCH_DOWN_DEG,
            "projection_pitch_source": "empirical effective angle, matched to opencv/bev.py CAMERA_PITCH_DOWN_DEG",
            "projection_pitch_warning": (
                "17 deg is not the physical joint angle; the commanded/observed camera "
                "angle is about 15 deg. It absorbs unresolved camera-model error and "
                "must be revisited together with opencv/bev.py if the tilt command changes."
            ),
            "commanded_pitch_down_deg": commanded_pitch_down_deg,
            "observed_pitch_down_deg": observed_pitch_down_deg,
            "lens_distortion_gain": cp.DISTORTION_GAIN,
        },
        "stats": stats,
    }
    (output / "schema.yaml").write_text(
        yaml.safe_dump(schema, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )


def generate(
    bag_path: Path,
    output_dir: Path,
    max_gap_ms: float,
    time_source: str,
    pose_lag_ms: str | float,
    overlay_limit: int,
    record_manifest: bool = True,
) -> dict:
    bag_path = Path(bag_path)
    session_name = bag_path.parent.name if bag_path.name == "bag" else bag_path.name
    data = gl.read_bag_messages(bag_path)
    world_payload = data["world"][0][1] if data["world"] else None
    route_path, route = resolve_route(world_payload)
    commanded_pitch_down_deg = configured_sim_pitch_down_deg()
    offsets = gl.load_collision_offsets(world_payload)
    visual = gl.load_visual_geometry(str(world_payload.get("world_id", "")))

    layer_root = output_dir / "road_layers"
    # Road frames get their own image directory, written from the same camera
    # message as the mask beside it.
    #
    # They used to share ``dataset/images/`` with the detector labels, and that
    # silently mispaired them.  Both generators number frames by counting the
    # frames they *accepted*, so any skip shifts every later stem -- and they do
    # not skip the same frames.  When this run dropped 30 tilt-excursion frames
    # from weave_slalom, every later mask landed on a detector image of a
    # different moment, and the writer kept the existing file rather than
    # overwriting it, so nothing complained: 5.7% of the median frame's "road"
    # was grass, and 99.96% of it at p95.
    images_dir = layer_root / "images"
    images_dir.mkdir(parents=True, exist_ok=True)
    for name in LAYER_NAMES:
        (layer_root / name).mkdir(parents=True, exist_ok=True)
    overlays_dir = layer_root / "overlays"
    overlays_dir.mkdir(parents=True, exist_ok=True)

    to_sim = gl.build_bag_to_sim(data["pose"]) if time_source != "bag" else None
    if to_sim is not None and all(gl.header_stamp_ns(message) for _, message in data["camera"][:5]):
        for key in ("camera", "joint", "pose", "world"):
            data[key] = gl.retime(data[key], to_sim)
        data["objects"] = sorted((to_sim(stamp), value) for stamp, value in data["objects"])
        pose_lag_ms = 0.0
        resolved_time_source = "header"
    else:
        if pose_lag_ms == "auto":
            pose_lag_ms = gl.measure_camera_lag_ms(data)
        resolved_time_source = "bag"
    lag_ns = int(float(pose_lag_ms) * 1e6)

    metadata: list[dict] = []
    skipped_gap = skipped_decode = empty_road = unexpected_empty_road = crop_violating_frames = 0
    skipped_settling = 0
    boundary_step_max: list[float] = []
    layer_invariant_failures = 0
    counts = {name: 0 for name in LAYER_NAMES}
    boundary_alignment_errors: list[int] = []
    projection_pitch_down_values: list[float] = []
    frame_index = 0
    image_shape = (cp.IMAGE_HEIGHT, cp.IMAGE_WIDTH)

    for stamp_ns, camera_message in data["camera"]:
        reference_ns = stamp_ns - lag_ns
        joint_message, joint_gap = gl.find_nearest(data["joint"], reference_ns)
        vehicle_pose, pose_gap = gl.interpolate_vehicle_pose(data["pose"], reference_ns)
        objects, objects_gap = gl.find_nearest(data["objects"], reference_ns)
        if joint_message is None or vehicle_pose is None or objects is None:
            skipped_gap += 1
            continue
        if max(joint_gap, pose_gap, objects_gap) > max_gap_ms:
            skipped_gap += 1
            continue
        tilt_rad = gl.extract_tilt_rad(joint_message)
        if tilt_rad is None:
            skipped_gap += 1
            continue
        pitch_down_rad = cp.tilt_joint_to_pitch_down_rad(tilt_rad)
        # The tilt servo sweeps to its commanded angle at session start, and
        # 20260822_193459_start_line_light reaches -23.5 deg on the way.  Those
        # frames project onto a camera that was pointing somewhere else, so the
        # whole mask is wrong.  Drop them rather than labelling garbage.
        if abs(math.degrees(pitch_down_rad) - commanded_pitch_down_deg) > SETTLING_PITCH_TOLERANCE_DEG:
            skipped_settling += 1
            continue
        projection_pitch_down_values.append(pitch_down_rad)
        array = np.frombuffer(bytes(camera_message.data), dtype=np.uint8)
        frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
        if frame is None:
            skipped_decode += 1
            continue
        image_shape = frame.shape[:2]

        frame_index += 1
        stem = f"{session_name}_{frame_index:06d}"
        image_path = images_dir / f"{stem}.{gl.guess_extension(getattr(camera_message, 'format', ''))}"
        # Always write: the bytes must come from the same message as the mask.
        image_path.write_bytes(bytes(camera_message.data))
        # Keep the measured joint angle for settling/audit, but project with the
        # empirical effective angle so labels share a frame with the runtime BEV
        # (opencv/bev.py CAMERA_PITCH_DOWN_DEG).  Never combine it with a row
        # offset -- they correct the same residual.
        projection_pitch_down_rad = math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG)
        projected = project_route_bands(
            route, vehicle_pose, projection_pitch_down_rad, image_shape
        )
        layers = build_source_layers(frame, projected)
        layers["ignore"] = cv2.bitwise_or(
            projected["untrusted_route_ignore"],
            object_ignore_mask(
                objects,
                frame,
                vehicle_pose,
                projection_pitch_down_rad,
                offsets,
                visual,
            ),
        )
        if not np.any(layers["road_full"]):
            empty_road += 1
            # An all-background frame is valid when the ego car points away
            # from the track.  It is only a projection failure if the 0.3--1 m
            # route gate says road should have been visible.
            unexpected_empty_road += int(np.any(projected["crop_relevant_road"]))
        # Only the centre dash has to lie inside road_full.  ``build_source_layers``
        # deliberately keeps the white edge line out of the road -- white paint and
        # the concrete shoulder are the same colour, so growing the road out to the
        # paint also reached into the shoulder -- so white sitting just outside is
        # the intended shape, not a violation.
        invariant_failed = bool(
            np.any((layers["center_marking_yellow"] > 0) & (layers["road_full"] == 0))
        )
        layer_invariant_failures += int(invariant_failed)
        boundary_alignment_errors.extend(
            visible_boundary_alignment_errors(
                projected["road_geometry"], layers["white_paint_raw"]
            )
        )
        steps = boundary_row_steps(layers["road_full"])
        if steps:
            boundary_step_max.append(max(steps))
        crop_violation_pixels = int(np.count_nonzero(projected["crop_relevant_road"][:72]))
        crop_violating_frames += crop_violation_pixels > 0
        for name in LAYER_NAMES:
            cv2.imwrite(str(layer_root / name / f"{stem}.png"), layers[name])
            counts[name] += int(np.count_nonzero(layers[name]))

        row = {
            "stem": stem,
            "session": session_name,
            "frame_index": frame_index,
            "stamp_ns": int(stamp_ns),
            "vehicle_pose": [float(value) for value in vehicle_pose],
            "pitch_down_rad": float(pitch_down_rad),
            "projection_pitch_down_rad": float(projection_pitch_down_rad),
            "crop_violation_pixels": crop_violation_pixels,
            **route_frame_metrics(route, vehicle_pose),
        }
        metadata.append(row)
    selected = choose_overlay_stems(metadata, overlay_limit)
    for stem in selected:
        candidates = list(images_dir.glob(f"{stem}.*"))
        frame = cv2.imread(str(candidates[0])) if candidates else None
        if frame is None:
            continue
        layers = {
            name: cv2.imread(str(layer_root / name / f"{stem}.png"), cv2.IMREAD_GRAYSCALE)
            for name in LAYER_NAMES
        }
        if any(mask is None for mask in layers.values()):
            continue
        cv2.imwrite(str(overlays_dir / f"{stem}.jpg"), draw_overlay(frame, layers))

    with (layer_root / "frame_meta.jsonl").open("w", encoding="utf-8") as stream:
        for row in metadata:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")

    stats = {
        "frame_count": frame_index,
        "skipped_gap": skipped_gap,
        "skipped_decode": skipped_decode,
        "skipped_settling": skipped_settling,
        "empty_road_frames": empty_road,
        "unexpected_empty_road_frames": unexpected_empty_road,
        "crop_violating_frames": crop_violating_frames,
        "layer_invariant_failures": layer_invariant_failures,
        "visible_boundary_error_p95_px": (
            round(float(np.percentile(boundary_alignment_errors, 95)), 3)
            if boundary_alignment_errors else None
        ),
        "visible_boundary_error_samples": len(boundary_alignment_errors),
        "visible_boundary_error_median_px": (
            round(float(np.median(boundary_alignment_errors)), 3)
            if boundary_alignment_errors else None
        ),
        "boundary_row_step_p95_frac": (
            round(float(np.percentile(boundary_step_max, 95)), 4)
            if boundary_step_max else None
        ),
        "boundary_row_step_max_frac": (
            round(float(max(boundary_step_max)), 4) if boundary_step_max else None
        ),
        "projection_row_offset_px": ROAD_PROJECTION_ROW_OFFSET_PX,
        "crop_top_candidate_px": 72,
        "overlay_count": len(selected),
        "nonzero_pixels": counts,
        "time_source": resolved_time_source,
        "pose_lag_ms": round(float(pose_lag_ms), 3),
    }
    observed_pitch_down_deg = None
    if projection_pitch_down_values:
        pitch_degrees = np.degrees(np.asarray(projection_pitch_down_values))
        observed_pitch_down_deg = {
            "min": round(float(np.min(pitch_degrees)), 6),
            "median": round(float(np.median(pitch_degrees)), 6),
            "max": round(float(np.max(pitch_degrees)), 6),
        }
    write_schema(
        layer_root,
        world_payload,
        route_path,
        image_shape,
        commanded_pitch_down_deg,
        observed_pitch_down_deg,
        stats,
    )
    (layer_root / "audit.json").write_text(
        json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )

    scenario, environment = gl.session_context(bag_path)
    if record_manifest:
        dataset_manifest.append_entry({
            "id": f"road-labels-{session_name}",
            "created_at": datetime.now().isoformat(timespec="seconds"),
            "collector": dataset_manifest.get_collector(),
            "git_commit": dataset_manifest.get_git_commit(),
            "source": "ego-local route projection + ignored remote route + geometry-constrained paint masks",
            "source_bag": dataset_manifest.rel_path(bag_path),
            "artifact_path": dataset_manifest.rel_path(layer_root),
            "frame_count": frame_index,
            "skipped_frame_count": skipped_gap + skipped_decode,
            "scenario": scenario,
            "environment": environment,
            "classes": list(LAYER_NAMES),
            "audit": stats,
        })
    return stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="session directory containing bag/, or bag directory")
    parser.add_argument("--output", help="detector dataset root (default: <session>/dataset)")
    parser.add_argument("--max-gap-ms", type=float, default=gl.DEFAULT_MAX_GAP_MS)
    parser.add_argument("--time-source", choices=("header", "bag"), default="header")
    parser.add_argument("--pose-lag-ms", default=gl.DEFAULT_POSE_LAG_MS)
    parser.add_argument("--overlay-limit", type=int, default=50)
    parser.add_argument("--no-manifest", action="store_true", help="validation run: do not edit data/manifest.yaml")
    parser.add_argument("--force", action="store_true", help="replace road_layers only; preserve detector dataset")
    parser.add_argument("--strict", action="store_true", help="fail if any frame has an empty road mask")
    args = parser.parse_args()

    bag_path = Path(args.bag).expanduser()
    if (bag_path / "bag").exists():
        bag_path = bag_path / "bag"
    if not bag_path.exists():
        raise SystemExit(f"bag path not found: {bag_path}")
    output = Path(args.output).expanduser() if args.output else bag_path.parent / "dataset"
    layer_root = output / "road_layers"
    if layer_root.exists():
        if not args.force:
            raise SystemExit(f"road layers exist: {layer_root}; pass --force to rebuild them")
        shutil.rmtree(layer_root)
    pose_lag = args.pose_lag_ms if args.pose_lag_ms == "auto" else float(args.pose_lag_ms)
    stats = generate(
        bag_path,
        output,
        args.max_gap_ms,
        args.time_source,
        pose_lag,
        args.overlay_limit,
        not args.no_manifest,
    )
    print(json.dumps(stats, ensure_ascii=False, indent=2))
    print(f"road layers: {output / 'road_layers'}")
    # visible_boundary_error_* is informational, not a gate.  It measures the
    # distance from the projected edge to the painted line, which includes the
    # unknown constant offset between route.outer and where the simulator draws
    # that line -- so a non-zero value is expected and its absolute size means
    # nothing.  What a gate can assert is that the boundary does not jump from
    # one row to the next, which is the defect the overlays actually showed.
    boundary_failed = (
        stats["boundary_row_step_p95_frac"] is not None
        and stats["boundary_row_step_p95_frac"] > 0.20
    )
    if args.strict and (
        stats["unexpected_empty_road_frames"]
        or stats["layer_invariant_failures"]
        or boundary_failed
    ):
        raise SystemExit(
            "road label strict gate failed: "
            f"unexpected_empty={stats['unexpected_empty_road_frames']}, "
            f"layer_invariants={stats['layer_invariant_failures']}, "
            f"row_step_p95_frac={stats['boundary_row_step_p95_frac']}"
        )


if __name__ == "__main__":
    main()
