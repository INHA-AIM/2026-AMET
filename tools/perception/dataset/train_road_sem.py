#!/usr/bin/env python3
"""Train YOLO26n binary road semantic segmentation and optionally export NCNN."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml


def load_build_manifest(dataset_yaml: Path) -> dict:
    manifest = dataset_yaml.parent / "build_manifest.yaml"
    if not manifest.is_file():
        raise SystemExit(f"build manifest not found: {manifest}")
    return yaml.safe_load(manifest.read_text(encoding="utf-8"))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", required=True, help="amet_road_binary.yaml")
    parser.add_argument("--model", default="yolo26n-sem.pt")
    parser.add_argument("--project", default="runs/semantic")
    parser.add_argument("--name", default="road_binary_v1")
    parser.add_argument("--epochs", type=int, default=100)
    parser.add_argument("--batch", type=int, default=32)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument("--device", default=None)
    parser.add_argument("--lr0", type=float, help="override initial learning rate (sim2real: 0.001)")
    parser.add_argument("--export-ncnn", action="store_true")
    args = parser.parse_args()

    data = Path(args.data).expanduser().resolve()
    build = load_build_manifest(data)
    input_h, input_w = map(int, build["network_input_hw"])
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        raise SystemExit(
            "ultralytics with YOLO26 semantic support is required; install the team's pinned 8.4.x build"
        ) from exc

    model = YOLO(args.model, task="semantic")
    train_kwargs = {
        "data": str(data),
        "epochs": args.epochs,
        "imgsz": 320,
        "rect": True,
        "batch": args.batch,
        "workers": args.workers,
        "seed": 9,
        "mosaic": 0.0,
        "mixup": 0.0,
        "copy_paste": 0.0,
        "hsv_h": 0.03,
        "hsv_s": 0.5,
        "hsv_v": 0.8,
        "translate": 0.05,
        "scale": 0.20,
        "fliplr": 0.5,
        "degrees": 0.0,
        "project": args.project,
        "name": args.name,
    }
    if args.device is not None:
        train_kwargs["device"] = args.device
    if args.lr0 is not None:
        train_kwargs["lr0"] = args.lr0
    results = model.train(**train_kwargs)
    save_dir = Path(results.save_dir)
    best = save_dir / "weights" / "best.pt"
    if not best.is_file():
        raise SystemExit(f"training finished without best.pt: {best}")

    summary = {
        "data": str(data),
        "source_model": args.model,
        "best_pt": str(best.resolve()),
        "network_input_hw": [input_h, input_w],
        "train_args": train_kwargs,
    }
    if args.export_ncnn:
        exported = YOLO(str(best), task="semantic").export(
            format="ncnn", imgsz=[input_h, input_w]
        )
        summary["ncnn"] = str(Path(exported).resolve())
    (save_dir / "amet_training_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
