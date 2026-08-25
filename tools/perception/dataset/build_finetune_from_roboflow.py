#!/usr/bin/env python3
"""Build a sim+real road fine-tune set from a Roboflow PNG-mask export.

How this differs from ``build_road_sim2real_dataset.py``
--------------------------------------------------------
That tool consumes real layers produced by ``pseudo_label_real_road.py`` and
gated on a ``human_reviewed`` flag.  This one consumes a **Roboflow semantic
segmentation export** instead, because hand-labelling in Roboflow turned out to
be the faster route: 60 frames in 30 minutes, and the export already matches our
convention -- 480x360 PNG masks valued 0/1, so only the top crop has to be
applied.  Generate the Roboflow version with **no preprocessing and no
augmentation**, or the frames come back stretched to a square.

What the mixture is for
-----------------------
The sim frames teach shape: where the horizon sits for this camera, that a lane
is a wedge opening toward the bottom.  The handful of real frames teach
appearance -- the camera's colour cast, the surface, and whatever obstacle the
venue has that the simulator never contained.  Keeping sim dominant is what
stops a few dozen real frames from washing the geometry away, and the repeat
count is a sampling weight, not new information: at 37 real frames against 5381
sim ones, one pass each would leave the real ones at 0.7% of the gradient.

The Roboflow **valid** split is deliberately not touched.  It is the only
held-out real ground truth, and scoring on it is the only honest signal for
whether the fine-tune worked -- see ``evaluate_road_real_gold.py``.

    python3 tools/perception/dataset/build_finetune_from_roboflow.py \
        --roboflow ../roboflow-personal/amet-real-road-seed-v1 \
        --sim data/training/road_binary_v3 \
        --name road_sim2real_v1
"""

from __future__ import annotations

import argparse
import glob
import os
import shutil
from pathlib import Path

import cv2
import yaml

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CROP_TOP = 72
#: Real frames are repeated on disk so they carry weight against thousands of
#: sim frames.  12 puts 37 real frames at ~7.6% of a 5381-frame sim set.
DEFAULT_REPEAT = 12


def link_or_copy(source: Path, destination: Path) -> None:
    try:
        os.link(source, destination)
    except OSError:
        shutil.copy2(source, destination)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--roboflow", required=True, help="Roboflow png-mask-semantic export root")
    parser.add_argument("--sim", required=True, help="sim dataset root, e.g. data/training/road_binary_v3")
    parser.add_argument("--name", required=True)
    parser.add_argument("--repeat", type=int, default=DEFAULT_REPEAT)
    parser.add_argument("--crop-top", type=int, default=DEFAULT_CROP_TOP)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    sim = Path(args.sim)
    real = Path(args.roboflow)
    destination = REPO_ROOT / "data" / "training" / args.name
    if destination.exists():
        if not args.force:
            raise SystemExit(f"output exists: {destination}; pass --force to rebuild")
        shutil.rmtree(destination)
    for split in ("train", "val"):
        (destination / "images" / split).mkdir(parents=True)
        (destination / "masks" / split).mkdir(parents=True)

    sim_counts = {"train": 0, "val": 0}
    for split in ("train", "val"):
        for image in sorted((sim / "images" / split).glob("*")):
            mask = sim / "masks" / split / f"{image.stem}.png"
            if not mask.exists():
                continue
            link_or_copy(image, destination / "images" / split / f"sim_{image.name}")
            link_or_copy(mask, destination / "masks" / split / f"sim_{image.stem}.png")
            sim_counts[split] += 1
    if not sim_counts["train"]:
        raise SystemExit(f"no sim frames found under {sim}")

    # Roboflow's train split only.  Its valid split is the held-out gold set.
    real_unique = real_written = 0
    for image_path in sorted((real / "train").glob("*.jpg")):
        mask_path = image_path.with_name(image_path.stem + "_mask.png")
        mask = cv2.imread(str(mask_path), cv2.IMREAD_UNCHANGED)
        image = cv2.imread(str(image_path))
        if mask is None or image is None:
            continue
        if mask.ndim == 3:
            mask = mask[:, :, 0]
        if mask.shape[:2] != image.shape[:2]:
            raise SystemExit(f"mask/image size mismatch for {image_path.name}; "
                             "regenerate the Roboflow version with no preprocessing")
        cropped_image = image[args.crop_top:]
        cropped_mask = mask[args.crop_top:]
        real_unique += 1
        for repeat in range(args.repeat):
            stem = f"real_{repeat:02d}_{image_path.stem}"
            cv2.imwrite(str(destination / "images" / "train" / f"{stem}.png"), cropped_image)
            cv2.imwrite(str(destination / "masks" / "train" / f"{stem}.png"), cropped_mask)
            real_written += 1
    if not real_unique:
        raise SystemExit(f"no labelled real frames under {real / 'train'}")

    train_total = sim_counts["train"] + real_written
    (destination / "amet_road_binary.yaml").write_text(yaml.safe_dump({
        "path": str(destination.resolve()), "train": "images/train", "val": "images/val",
        "masks_dir": "masks", "names": {0: "road"},
    }, sort_keys=False), encoding="utf-8")
    (destination / "build_manifest.yaml").write_text(yaml.safe_dump({
        # 480x360 minus the top crop, rounded to the stride the network wants.
        "network_input_hw": [192, 320],
        "crop_top_px": args.crop_top,
        "sim_source": str(sim),
        "real_source": str(real) + " (train split only)",
        "real_repeat": args.repeat,
        "frames": {"train": train_total, "val": sim_counts["val"]},
        "real_share_of_train": round(real_written / train_total, 4),
        "note": "val is sim only; the Roboflow valid split is held out so it can score the result",
    }, sort_keys=False, allow_unicode=True), encoding="utf-8")

    print(f"sim   train {sim_counts['train']}  val {sim_counts['val']}")
    print(f"real  {real_unique} unique x{args.repeat} = {real_written} "
          f"({100 * real_written / train_total:.1f}% of train)")
    print(f"train {train_total}  val {sim_counts['val']}")
    print(f"\nwrote {destination}")
    print("held out (not in this dataset):", real / "valid")


if __name__ == "__main__":
    main()
