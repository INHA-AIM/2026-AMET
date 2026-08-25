#!/usr/bin/env python3
"""Render correction-free road projection reviews on original simulator frames.

Unlike ``road_layers/overlays``, these images deliberately do not use HSV
surface fitting, boundary snapping, object ignores, connected-component
cleanup, or an image row offset.  They show only the local route polygon
projected at the configured effective pitch onto the JPEG captured from the
simulator, so camera/pose geometry errors remain visible.
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from road_label_geometry import (  # noqa: E402
    ROAD_PROJECTION_ROW_OFFSET_PX,
    RouteGeometry,
    project_route_bands,
)


#: 카메라 모델의 **경험적 유효각**. `bev.py` 의 ``CAMERA_PITCH_DOWN_DEG`` 와 같은 값이고
#: 물리 실측값(약 15 deg)이 아니다 — 미해결 카메라 모델 오차를 흡수한 값이다.
#:
#: 여기 두는 이유: main 의 라벨 경로는 유효각 대신 **행 오프셋**
#: (``road_label_geometry.ROAD_PROJECTION_ROW_OFFSET_PX``)을 택했고, 그래서
#: ``ROAD_EFFECTIVE_PITCH_DOWN_DEG`` 는 사라졌다. 이 도구는 바로 **그 두 가설을
#: 비교하는 것이 목적**이므로 상수를 스스로 들고 있어야 한다. `bev.py` 값을 바꾸면
#: 여기도 같이 본다.
ROAD_EFFECTIVE_PITCH_DOWN_DEG = 17.0

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_STEMS = (
    "20260821_123251_brightness_0.2_000090",
    "20260821_123251_brightness_0.2_000195",
    "20260821_123430_brightness_0.6_000134",
    "20260821_123828_brightness_1.5_000453",
    "20260821_124002_brightness_2.0_000403",
    "20260822_193459_start_line_light_000401",
    "20260822_193918_offset_left_000403",
    "20260822_193918_offset_left_000648",
    "20260822_193918_offset_left_001032",
    "20260822_193918_offset_left_001303",
    "20260822_193918_offset_left_001561",
)


def read_rows() -> dict[str, tuple[dict, Path]]:
    rows: dict[str, tuple[dict, Path]] = {}
    for metadata_path in sorted(
        (REPO_ROOT / "data" / "sessions").glob("*/dataset/road_layers/frame_meta.jsonl")
    ):
        for line in metadata_path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                rows[row["stem"]] = (row, metadata_path.parent)
    return rows


def load_original_frame(layer_root: Path, stem: str) -> np.ndarray:
    candidates = sorted((layer_root.parent / "images").glob(f"{stem}.*"))
    if len(candidates) != 1:
        raise FileNotFoundError(f"expected one original image for {stem}, found {len(candidates)}")
    frame = cv2.imread(str(candidates[0]), cv2.IMREAD_COLOR)
    if frame is None:
        raise OSError(f"failed to decode {candidates[0]}")
    return frame


def draw_raw_projection(frame: np.ndarray, mask: np.ndarray, stem: str) -> np.ndarray:
    overlay = frame.copy()
    green = np.zeros_like(frame)
    green[:] = (40, 210, 70)
    active = mask > 0
    overlay[active] = cv2.addWeighted(frame, 0.58, green, 0.42, 0)[active]

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(overlay, contours, -1, (0, 0, 255), 2, cv2.LINE_AA)
    title = (
        f"RAW route projection | pitch={ROAD_EFFECTIVE_PITCH_DOWN_DEG:.1f} deg | "
        f"row_offset={ROAD_PROJECTION_ROW_OFFSET_PX:.1f} px"
    )
    cv2.rectangle(overlay, (0, 0), (overlay.shape[1] - 1, 43), (20, 20, 20), -1)
    cv2.putText(overlay, title, (8, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (255, 255, 255), 1)
    cv2.putText(overlay, f"{stem} | no HSV / snap / fit / ignore", (8, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (210, 210, 210), 1)
    return overlay


def make_montage(images: list[np.ndarray], columns: int = 3) -> np.ndarray:
    thumb_w, thumb_h = 480, 360
    rows = math.ceil(len(images) / columns)
    canvas = np.zeros((rows * thumb_h, columns * thumb_w, 3), dtype=np.uint8)
    for index, image in enumerate(images):
        y, x = divmod(index, columns)
        canvas[y * thumb_h:(y + 1) * thumb_h, x * thumb_w:(x + 1) * thumb_w] = cv2.resize(
            image, (thumb_w, thumb_h), interpolation=cv2.INTER_AREA
        )
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default="data/training/road_binary_v2/review")
    parser.add_argument("--stems", nargs="*", default=list(DEFAULT_STEMS))
    parser.add_argument("--route", help="route.json; default requires exactly one config/world/*/route.json")
    args = parser.parse_args()

    if ROAD_PROJECTION_ROW_OFFSET_PX != 0.0:
        raise SystemExit("raw review requires ROAD_PROJECTION_ROW_OFFSET_PX == 0")
    if args.route:
        route_path = Path(args.route).expanduser()
        if not route_path.is_absolute():
            route_path = REPO_ROOT / route_path
    else:
        candidates = sorted((REPO_ROOT / "config" / "world").glob("*/route.json"))
        if len(candidates) != 1:
            raise SystemExit(f"expected one route.json, found {len(candidates)}; pass --route")
        route_path = candidates[0]
    route = RouteGeometry.load(route_path)
    rows = read_rows()
    output = Path(args.output).expanduser()
    if not output.is_absolute():
        output = REPO_ROOT / output
    output = output.resolve()
    training_root = (REPO_ROOT / "data" / "training").resolve()
    try:
        output.relative_to(training_root)
    except ValueError as exc:
        raise SystemExit(f"refusing to replace review outside {training_root}: {output}") from exc
    if output.name != "review":
        raise SystemExit(f"refusing to replace a directory not named review: {output}")
    if output.exists():
        shutil.rmtree(output)
    originals = output / "raw_projection_17deg"
    originals.mkdir(parents=True)

    rendered: list[np.ndarray] = []
    manifest: list[dict] = []
    for stem in args.stems:
        if stem not in rows:
            raise KeyError(f"metadata not found for {stem}")
        row, layer_root = rows[stem]
        frame = load_original_frame(layer_root, stem)
        pose = tuple(float(value) for value in row["vehicle_pose"])
        projected = project_route_bands(
            route,
            pose,
            math.radians(ROAD_EFFECTIVE_PITCH_DOWN_DEG),
            frame.shape[:2],
        )["road_geometry"]
        review = draw_raw_projection(frame, projected, stem)
        path = originals / f"{stem}.jpg"
        if not cv2.imwrite(str(path), review, [cv2.IMWRITE_JPEG_QUALITY, 94]):
            raise OSError(f"failed to write {path}")
        rendered.append(review)
        manifest.append({
            "stem": stem,
            "source": str((layer_root.parent / "images").relative_to(REPO_ROOT)),
            "pitch_down_deg": ROAD_EFFECTIVE_PITCH_DOWN_DEG,
            "row_offset_px": ROAD_PROJECTION_ROW_OFFSET_PX,
            "corrections": [],
        })

    montage = make_montage(rendered)
    cv2.imwrite(str(output / "raw_projection_17deg_montage.jpg"), montage,
                [cv2.IMWRITE_JPEG_QUALITY, 94])
    (output / "README.md").write_text(
        "# Raw road projection review\n\n"
        "원본 시뮬 JPEG 위에 route polygon만 투영했다. pitch는 17°, row offset은 0 px다. "
        "HSV surface fit, 흰선 snap, connected component, object ignore 및 기존 road mask는 "
        "사용하지 않았다. 따라서 이 폴더는 카메라/pose 투영 오차를 직접 확인하는 용도다.\n",
        encoding="utf-8",
    )
    (output / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"rendered {len(rendered)} raw reviews: {output}")


if __name__ == "__main__":
    main()
