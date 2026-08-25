#!/usr/bin/env python3
"""Compare PT and NCNN semantic latency on the same cropped images."""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np


def benchmark(model, images, iterations):
    for image in images[:2]:
        model.predict(image, imgsz=[192, 320], verbose=False)
    values = []
    for index in range(iterations):
        started = time.perf_counter()
        model.predict(images[index % len(images)], imgsz=[192, 320], verbose=False)
        values.append((time.perf_counter() - started) * 1.0e3)
    return {
        "iterations": iterations,
        "latency_ms_p50": float(np.percentile(values, 50)),
        "latency_ms_p95": float(np.percentile(values, 95)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pt", required=True)
    parser.add_argument("--ncnn", required=True)
    parser.add_argument("--images", required=True)
    parser.add_argument("--iterations", type=int, default=100)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    paths = sorted(
        path for path in Path(args.images).iterdir()
        if path.suffix.lower() in {".jpg", ".jpeg", ".png"}
    )
    images = [cv2.imread(str(path)) for path in paths]
    images = [image for image in images if image is not None]
    if not images:
        raise SystemExit("no benchmark images")
    from ultralytics import YOLO
    report = {
        "host_relative_only": True,
        "input_hw": [192, 320],
        "pt": benchmark(YOLO(args.pt, task="semantic"), images, args.iterations),
        "ncnn": benchmark(YOLO(args.ncnn, task="semantic"), images, args.iterations),
    }
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
