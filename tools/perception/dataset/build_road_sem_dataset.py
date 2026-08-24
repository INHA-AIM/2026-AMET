#!/usr/bin/env python3
"""Compile canonical road layers into an Ultralytics semantic dataset."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data_collection"))

import dataset_manifest  # noqa: E402
from road_label_geometry import (  # noqa: E402
    derive_binary_mask,
    derive_multiclass_mask,
    diversity_key,
)


DEFAULT_HOLDOUT = "20260822_194257_offset_right"
DEFAULT_STATIONARY = "20260822_193459_start_line_light"


def read_jsonl(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def discover_sources(paths: list[str] | None) -> list[Path]:
    if paths:
        candidates = [Path(value).expanduser() for value in paths]
    else:
        candidates = sorted((dataset_manifest.REPO_ROOT / "data" / "sessions").glob("*/dataset/road_layers"))
    sources = []
    for candidate in candidates:
        if candidate.name != "road_layers" and (candidate / "road_layers").is_dir():
            candidate = candidate / "road_layers"
        if not (candidate / "frame_meta.jsonl").is_file():
            raise SystemExit(f"road layer source is incomplete: {candidate}")
        sources.append(candidate)
    if not sources:
        raise SystemExit("no road_layers sources found; run generate_road_labels.py first")
    return sources


def select_rows(
    rows: list[dict],
    holdout_session: str,
    stationary_session: str,
    stationary_limit: int,
    max_per_bin: int = 1,
) -> tuple[list[dict], list[dict]]:
    """Session holdout plus train-only pose diversity sampling.

    Rows within one pose bin are ordered by session and time, then sampled at
    evenly spaced indices.  ``max_per_bin=1`` exactly preserves the original
    v2 first-frame de-duplication; larger values retain lighting/session and
    temporal variation without letting long adjacent sequences dominate.
    """

    if max_per_bin < 1:
        raise ValueError("max_per_bin must be at least 1")

    validation = [row for row in rows if row["session"] == holdout_session]
    candidates = [row for row in rows if row["session"] != holdout_session]
    if not validation:
        raise ValueError(f"holdout session not found: {holdout_session}")

    stationary = [row for row in candidates if row["session"] == stationary_session]
    if stationary_limit >= 0 and len(stationary) > stationary_limit:
        indices = np.linspace(0, len(stationary) - 1, stationary_limit, dtype=int)
        keep_stems = {stationary[int(index)]["stem"] for index in indices}
        candidates = [
            row for row in candidates
            if row["session"] != stationary_session or row["stem"] in keep_stems
        ]

    grouped: dict[tuple[int, int, int], list[dict]] = {}
    for row in sorted(candidates, key=lambda item: (item["session"], item["frame_index"])):
        grouped.setdefault(diversity_key(row), []).append(row)

    training = []
    for group in grouped.values():
        if len(group) <= max_per_bin:
            training.extend(group)
            continue
        indices = np.linspace(0, len(group) - 1, max_per_bin, dtype=int)
        training.extend(group[int(index)] for index in indices)
    training.sort(key=lambda item: (item["session"], item["frame_index"]))
    validation = sorted(validation, key=lambda item: item["frame_index"])
    return training, validation


def find_image(source: Path, stem: str) -> Path:
    """Prefer the road generator's own images; they are guaranteed to pair.

    ``dataset/images/`` is shared with the detector labels, which number frames
    from a different accepted-frame count, so a stem there can be a different
    moment entirely.  Older sessions have no ``road_layers/images/`` and still
    fall back to it.
    """

    for images_dir in (source / "images", source.parent / "images"):
        matches = list(images_dir.glob(f"{stem}.*"))
        if len(matches) == 1:
            return matches[0]
        if len(matches) > 1:
            raise FileNotFoundError(f"ambiguous source image for {stem} in {images_dir}")
    raise FileNotFoundError(f"no source image for {stem}")


def load_layers(source: Path, stem: str) -> dict[str, np.ndarray]:
    layers = {}
    for name in ("road_full", "center_marking_yellow", "outer_boundary_white", "ignore"):
        path = source / name / f"{stem}.png"
        mask = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if mask is None:
            raise FileNotFoundError(path)
        layers[name] = mask
    return layers


def materialize_image(source: Path, destination: Path, crop_top: int) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    if crop_top == 0 and source.suffix.lower() == destination.suffix.lower():
        try:
            os.link(source, destination)
            return
        except OSError:
            shutil.copy2(source, destination)
            return
    image = cv2.imread(str(source), cv2.IMREAD_COLOR)
    if image is None or not 0 <= crop_top < image.shape[0]:
        raise ValueError(f"invalid image/crop: {source}, crop_top={crop_top}")
    if not cv2.imwrite(str(destination), image[crop_top:]):
        raise OSError(f"failed to write {destination}")


def build_sample(
    source: Path,
    row: dict,
    destination: Path,
    split: str,
    schema: str,
    crop_top: int,
) -> tuple[Path, Path]:
    stem = row["stem"]
    source_image = find_image(source, stem)
    extension = source_image.suffix.lower() if crop_top == 0 else ".png"
    image_path = destination / "images" / split / f"{stem}{extension}"
    mask_path = destination / "masks" / split / f"{stem}.png"
    materialize_image(source_image, image_path, crop_top)

    layers = load_layers(source, stem)
    if schema == "binary":
        mask = derive_binary_mask(layers["road_full"], layers["ignore"])
    else:
        mask = derive_multiclass_mask(
            layers["road_full"],
            layers["center_marking_yellow"],
            layers["outer_boundary_white"],
            layers["ignore"],
        )
    mask_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(mask_path), mask[crop_top:]):
        raise OSError(f"failed to write {mask_path}")
    evaluation_path = destination / "evaluation_masks" / split / f"{stem}.png"
    evaluation_path.parent.mkdir(parents=True, exist_ok=True)
    evaluation_road = np.where(layers["road_full"] > 0, 1, 0).astype(np.uint8)
    if not cv2.imwrite(str(evaluation_path), evaluation_road[crop_top:]):
        raise OSError(f"failed to write {evaluation_path}")
    return image_path, mask_path


def build(args) -> dict:
    sources = discover_sources(args.sources)
    source_for_stem: dict[str, Path] = {}
    rows: list[dict] = []
    source_schemas = []
    for source in sources:
        source_schemas.append(dataset_manifest.rel_path(source / "schema.yaml"))
        for row in read_jsonl(source / "frame_meta.jsonl"):
            if row["stem"] in source_for_stem:
                raise SystemExit(f"duplicate frame stem across sources: {row['stem']}")
            source_for_stem[row["stem"]] = source
            rows.append(row)

    training, validation = select_rows(
        rows,
        args.holdout_session,
        args.stationary_session,
        args.stationary_limit,
        args.max_per_bin,
    )
    crop_unsafe = any(int(row.get("crop_violation_pixels", 0)) > 0 for row in training + validation)
    crop_top = 0 if crop_unsafe else args.crop_top
    network_shape = (256, 320) if crop_top == 0 else (192, 320)

    destination = dataset_manifest.REPO_ROOT / "data" / "training" / args.name
    if destination.exists():
        if not args.force:
            raise SystemExit(f"output exists: {destination}; pass --force to rebuild")
        shutil.rmtree(destination)
    destination.mkdir(parents=True)

    output_rows = {"train": training, "val": validation}
    class_pixels: dict[str, dict[int, int]] = {"train": {}, "val": {}}
    for split, split_rows in output_rows.items():
        for row in split_rows:
            _image, mask_path = build_sample(
                source_for_stem[row["stem"]], row, destination, split, args.schema, crop_top
            )
            mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE)
            values, counts = np.unique(mask, return_counts=True)
            for value, count in zip(values.tolist(), counts.tolist()):
                class_pixels[split][int(value)] = class_pixels[split].get(int(value), 0) + int(count)

    names = ({0: "road"} if args.schema == "binary" else {
        0: "background",
        1: "road_base",
        2: "center_marking_yellow",
        3: "outer_boundary_white",
    })
    dataset_yaml = {
        "path": str(destination.resolve()),
        "train": "images/train",
        "val": "images/val",
        "masks_dir": "masks",
        "names": names,
    }
    yaml_path = destination / "amet_road_binary.yaml"
    yaml_path.write_text(
        yaml.safe_dump(dataset_yaml, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )

    report = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "git_commit": dataset_manifest.get_git_commit(),
        "schema": args.schema,
        "source_schemas": source_schemas,
        "holdout_session": args.holdout_session,
        "stationary_session": args.stationary_session,
        "stationary_limit": args.stationary_limit,
        "max_per_diversity_bin": args.max_per_bin,
        "frames": {"train": len(training), "val": len(validation)},
        "sessions": {
            split: sorted({row["session"] for row in split_rows})
            for split, split_rows in output_rows.items()
        },
        "crop_top_px": crop_top,
        "crop_fallback_triggered": crop_unsafe,
        "network_input_hw": list(network_shape),
        "class_pixels": class_pixels,
    }
    (destination / "build_manifest.yaml").write_text(
        yaml.safe_dump(report, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    if not args.no_manifest:
        dataset_manifest.append_entry({
            "id": args.name,
            "created_at": report["created_at"],
            "collector": dataset_manifest.get_collector(),
            "git_commit": report["git_commit"],
            "source": "canonical road layers compiled for YOLO26 semantic",
            "artifact_path": dataset_manifest.rel_path(destination),
            "frame_count": len(training) + len(validation),
            "class_counts": class_pixels,
            "split": report["sessions"],
            "crop_top_px": crop_top,
            "network_input_hw": list(network_shape),
        })
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", default="road_binary_v1")
    parser.add_argument("--schema", choices=("binary", "multiclass"), default="binary")
    parser.add_argument("--sources", nargs="+", help="road_layers directories; default discovers all sessions")
    parser.add_argument("--holdout-session", default=DEFAULT_HOLDOUT)
    parser.add_argument("--stationary-session", default=DEFAULT_STATIONARY)
    parser.add_argument("--stationary-limit", type=int, default=50)
    parser.add_argument(
        "--max-per-bin",
        type=int,
        default=1,
        help="maximum frames retained per 0.1m/0.05m/5deg pose bin",
    )
    parser.add_argument("--crop-top", type=int, default=72)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--no-manifest", action="store_true", help="validation run: do not edit data/manifest.yaml")
    args = parser.parse_args()
    report = build(args)
    print(yaml.safe_dump(report, allow_unicode=True, sort_keys=False))


if __name__ == "__main__":
    main()
