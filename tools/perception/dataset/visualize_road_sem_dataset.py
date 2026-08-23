#!/usr/bin/env python3
"""Create review overlays from a compiled road semantic dataset."""

from __future__ import annotations

import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np
import yaml


IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def paired_path(root: Path, image: Path, directory: str) -> Path:
    relative = image.resolve().relative_to(root.resolve())
    parts = list(relative.parts)
    parts[parts.index("images")] = directory
    return root.joinpath(*parts).with_suffix(".png")


def selected_images(directory: Path, limit: int, include_stems: set[str] | None = None) -> list[Path]:
    images = sorted(path for path in directory.iterdir() if path.suffix.lower() in IMAGE_SUFFIXES)
    if limit <= 0 or len(images) <= limit:
        return images
    indices = np.linspace(0, len(images) - 1, limit, dtype=int)
    selected = {images[int(index)] for index in indices}
    if include_stems:
        selected.update(path for path in images if path.stem in include_stems)
    return sorted(selected)


def overlay(frame: np.ndarray, road: np.ndarray, ignore: np.ndarray, label: str) -> np.ndarray:
    valid_road = (road > 0) & (ignore == 0)
    colour = np.zeros_like(frame)
    colour[valid_road] = (45, 175, 55)
    colour[ignore > 0] = (220, 30, 220)
    active = np.any(colour != 0, axis=2)
    output = frame.copy()
    output[active] = cv2.addWeighted(frame, 0.42, colour, 0.58, 0)[active]

    valid_mask = valid_road.astype(np.uint8) * 255
    boundary = cv2.subtract(
        valid_mask,
        cv2.erode(valid_mask, np.ones((3, 3), np.uint8)),
    )
    boundary[cv2.dilate((ignore > 0).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0] = 0
    output[boundary > 0] = (255, 255, 255)
    cv2.putText(
        output,
        label,
        (6, 18),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (255, 255, 255),
        1,
        cv2.LINE_AA,
    )
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", required=True, help="amet_road_binary.yaml")
    parser.add_argument("--limit-per-split", type=int, default=50)
    parser.add_argument(
        "--include-stems",
        nargs="*",
        default=[],
        help="always render these review/regression stems in addition to sampled frames",
    )
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    dataset_yaml = Path(args.data).expanduser().resolve()
    data = yaml.safe_load(dataset_yaml.read_text(encoding="utf-8"))
    root = Path(data["path"]).expanduser().resolve()
    output_root = root / "overlays"
    if output_root.exists():
        if not args.force:
            raise SystemExit(f"overlays exist: {output_root}; pass --force to rebuild")
        shutil.rmtree(output_root)

    counts = {}
    for split in ("train", "val"):
        image_directory = root / "images" / split
        output_directory = output_root / split
        output_directory.mkdir(parents=True)
        images = selected_images(image_directory, args.limit_per_split, set(args.include_stems))
        for image_path in images:
            frame = cv2.imread(str(image_path), cv2.IMREAD_COLOR)
            training_mask = cv2.imread(
                str(paired_path(root, image_path, "masks")), cv2.IMREAD_GRAYSCALE
            )
            evaluation_path = paired_path(root, image_path, "evaluation_masks")
            road_mask = cv2.imread(str(evaluation_path), cv2.IMREAD_GRAYSCALE)
            if frame is None or training_mask is None or road_mask is None:
                raise RuntimeError(f"incomplete dataset sample: {image_path}")
            ignore = np.where(training_mask == 255, 255, 0).astype(np.uint8)
            road = np.where(road_mask == 1, 255, 0).astype(np.uint8)
            rendered = overlay(frame, road, ignore, f"{split} | {image_path.stem}")
            cv2.imwrite(str(output_directory / f"{image_path.stem}.jpg"), rendered)
        counts[split] = len(images)
    print(f"road review overlays: {output_root} ({counts})")


if __name__ == "__main__":
    main()
