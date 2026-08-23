#!/usr/bin/env python3
"""Build a 60/40 sim/real binary-road fine-tuning dataset.

Only explicitly human-reviewed real masks are admitted.  ``review_action`` is
``accepted`` or ``corrected`` for training and ``gold`` for the immutable real
validation set.  Path repetition in ``train.txt`` changes sampling weight
without duplicating image/mask bytes.
"""

from __future__ import annotations

import argparse
import json
import math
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
from road_label_geometry import derive_binary_mask  # noqa: E402


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def read_jsonl(path: Path) -> list[dict]:
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def link_or_copy(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def find_image(images_dir: Path, stem: str) -> Path:
    matches = [path for path in images_dir.glob(f"{stem}.*") if path.suffix.lower() in IMAGE_SUFFIXES]
    if len(matches) != 1:
        raise FileNotFoundError(f"expected one image for {stem} in {images_dir}, found {len(matches)}")
    return matches[0]


def copy_compiled_split(source_root: Path, split: str, destination: Path, prefix: str) -> list[Path]:
    output = []
    for source_image in sorted((source_root / "images" / split).iterdir()):
        if source_image.suffix.lower() not in IMAGE_SUFFIXES:
            continue
        source_mask = source_root / "masks" / split / f"{source_image.stem}.png"
        if not source_mask.is_file():
            raise FileNotFoundError(source_mask)
        stem = f"{prefix}__{source_image.stem}"
        image = destination / "images" / split / f"{stem}{source_image.suffix.lower()}"
        mask = destination / "masks" / split / f"{stem}.png"
        link_or_copy(source_image, image)
        link_or_copy(source_mask, mask)
        source_evaluation = source_root / "evaluation_masks" / split / f"{source_image.stem}.png"
        if source_evaluation.is_file():
            link_or_copy(
                source_evaluation,
                destination / "evaluation_masks" / split / f"{stem}.png",
            )
        output.append(image)
    return output


def materialize_real(
    layer_root: Path,
    rows: list[dict],
    destination: Path,
    split: str,
    crop_top: int,
    prefix: str,
) -> list[Path]:
    output = []
    images_dir = layer_root.parent / "images"
    for row in rows:
        stem = row["stem"]
        source_image = find_image(images_dir, stem)
        road = cv2.imread(str(layer_root / "road_full" / f"{stem}.png"), cv2.IMREAD_GRAYSCALE)
        ignore = cv2.imread(str(layer_root / "ignore" / f"{stem}.png"), cv2.IMREAD_GRAYSCALE)
        frame = cv2.imread(str(source_image), cv2.IMREAD_COLOR)
        if road is None or ignore is None or frame is None:
            raise FileNotFoundError(f"incomplete reviewed sample: {stem}")
        if frame.shape[:2] != road.shape or road.shape != ignore.shape:
            raise ValueError(f"shape mismatch in reviewed sample: {stem}")
        compiled = derive_binary_mask(road, ignore)
        output_stem = f"{prefix}__{stem}"
        output_image = destination / "images" / split / f"{output_stem}.png"
        output_mask = destination / "masks" / split / f"{output_stem}.png"
        output_evaluation = destination / "evaluation_masks" / split / f"{output_stem}.png"
        output_image.parent.mkdir(parents=True, exist_ok=True)
        output_mask.parent.mkdir(parents=True, exist_ok=True)
        output_evaluation.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(output_image), frame[crop_top:]):
            raise OSError(output_image)
        if not cv2.imwrite(str(output_mask), compiled[crop_top:]):
            raise OSError(output_mask)
        evaluation_road = np.where(road > 0, 1, 0).astype(np.uint8)
        if not cv2.imwrite(str(output_evaluation), evaluation_road[crop_top:]):
            raise OSError(output_evaluation)
        output.append(output_image)
    return output


def reviewed_rows(layer_root: Path, action: str) -> list[dict]:
    rows = read_jsonl(layer_root / "frame_meta.jsonl")
    return [
        row for row in rows
        if row.get("human_reviewed") is True and row.get("review_action") == action
    ]


def relative_lines(paths: list[Path], root: Path) -> list[str]:
    # Ultralytics resolves only lines beginning with "./" relative to train.txt.
    return [f"./{path.resolve().relative_to(root.resolve())}" for path in paths]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-data", required=True, help="compiled sim amet_road_binary.yaml")
    parser.add_argument("--real-layers", nargs="+", required=True)
    parser.add_argument("--name", default="road_binary_sim2real_v1")
    parser.add_argument("--real-fraction", type=float, default=0.40)
    parser.add_argument("--min-real-train", type=int, default=150)
    parser.add_argument("--min-real-gold", type=int, default=50)
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--no-manifest", action="store_true")
    args = parser.parse_args()
    if not 0.0 < args.real_fraction < 1.0:
        raise SystemExit("--real-fraction must be between 0 and 1")

    sim_yaml_path = Path(args.sim_data).expanduser().resolve()
    sim_yaml = yaml.safe_load(sim_yaml_path.read_text(encoding="utf-8"))
    sim_root = Path(sim_yaml["path"]).expanduser().resolve()
    sim_build = yaml.safe_load((sim_root / "build_manifest.yaml").read_text(encoding="utf-8"))
    crop_top = int(sim_build["crop_top_px"])
    destination = dataset_manifest.TRAINING_DIR / args.name
    if destination.exists():
        if not args.force:
            raise SystemExit(f"output exists: {destination}; pass --force to rebuild")
        shutil.rmtree(destination)
    destination.mkdir(parents=True)

    sim_train = copy_compiled_split(sim_root, "train", destination, "sim")
    sim_val = copy_compiled_split(sim_root, "val", destination, "sim")
    real_train, real_gold = [], []
    review_counts = []
    for index, value in enumerate(args.real_layers):
        layer_root = Path(value).expanduser().resolve()
        if layer_root.name != "road_layers" and (layer_root / "road_layers").is_dir():
            layer_root = layer_root / "road_layers"
        accepted = reviewed_rows(layer_root, "accepted") + reviewed_rows(layer_root, "corrected")
        gold = reviewed_rows(layer_root, "gold")
        prefix = f"real{index + 1}"
        real_train.extend(materialize_real(layer_root, accepted, destination, "train", crop_top, prefix))
        real_gold.extend(materialize_real(layer_root, gold, destination, "val_real", crop_top, prefix))
        review_counts.append({"source": str(layer_root), "train": len(accepted), "gold": len(gold)})
    if len(real_train) < args.min_real_train:
        raise SystemExit(
            f"reviewed real train masks {len(real_train)} < required {args.min_real_train}"
        )
    if len(real_gold) < args.min_real_gold:
        raise SystemExit(
            f"immutable real gold masks {len(real_gold)} < required {args.min_real_gold}"
        )

    # Sampling weight is encoded by repeated path lines; the artifacts remain hardlinked/single-copy.
    repeats = max(1, math.ceil(args.real_fraction * len(sim_train) / ((1.0 - args.real_fraction) * len(real_train))))
    train_paths = sim_train + real_train * repeats
    weighted_real_fraction = len(real_train) * repeats / len(train_paths)
    (destination / "train.txt").write_text(
        "\n".join(relative_lines(train_paths, destination)) + "\n", encoding="utf-8"
    )

    names = {0: "road"}
    main_yaml = {
        "path": str(destination.resolve()),
        "train": "train.txt",
        "val": "images/val_real",
        "masks_dir": "masks",
        "names": names,
    }
    sim_holdout_yaml = {
        "path": str(destination.resolve()),
        "train": "train.txt",
        "val": "images/val",
        "masks_dir": "masks",
        "names": names,
    }
    main_path = destination / "amet_road_binary_sim2real.yaml"
    sim_path = destination / "amet_road_binary_sim_holdout.yaml"
    main_path.write_text(yaml.safe_dump(main_yaml, sort_keys=False), encoding="utf-8")
    sim_path.write_text(yaml.safe_dump(sim_holdout_yaml, sort_keys=False), encoding="utf-8")
    report = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "git_commit": dataset_manifest.get_git_commit(),
        "schema": "binary",
        "source_sim_data": dataset_manifest.rel_path(sim_yaml_path),
        "review_sources": review_counts,
        "frames_unique": {
            "sim_train": len(sim_train),
            "real_train": len(real_train),
            "real_gold_val": len(real_gold),
            "sim_holdout_val": len(sim_val),
        },
        "real_repeat_count": repeats,
        "weighted_real_fraction": round(weighted_real_fraction, 4),
        "crop_top_px": crop_top,
        "network_input_hw": sim_build["network_input_hw"],
        "real_gold_never_train": True,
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
            "source": "human-reviewed real road masks mixed with sim binary road",
            "artifact_path": dataset_manifest.rel_path(destination),
            "frame_count": len(sim_train) + len(real_train) + len(real_gold) + len(sim_val),
            "weighted_real_fraction": report["weighted_real_fraction"],
            "real_gold_never_train": True,
        })
    print(yaml.safe_dump(report, allow_unicode=True, sort_keys=False))


if __name__ == "__main__":
    main()
