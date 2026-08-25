#!/usr/bin/env python3
"""Compare camera-model knobs against rendered white boundaries on raw sim frames.

The cyan pixels/lines come only from the original JPEG's bright low-saturation
paint. Red lines are projections of route.inner/outer. This is an analysis
visualization; it never changes canonical masks or training data.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import camera_projection as cp  # noqa: E402
from road_label_geometry import (  # noqa: E402
    RouteGeometry,
    WHITE_HIGH,
    WHITE_LOW,
    local_route_segment_indices,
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
    "20260821_123702_brightness_1.0_000125",
    "20260821_123251_brightness_0.2_000381",
    "20260821_124002_brightness_2.0_000550",
)


@dataclass(frozen=True)
class Variant:
    name: str
    pitch_deg: float = ROAD_EFFECTIVE_PITCH_DOWN_DEG
    hfov_deg: float = math.degrees(cp.HFOV_RAD)
    distortion_gain: float = cp.DISTORTION_GAIN
    yaw_offset_deg: float = 0.0
    boundary_inset_m: float = 0.0


def load_rows() -> dict[str, tuple[dict, Path]]:
    result = {}
    for path in sorted((REPO_ROOT / "data/sessions").glob("*/dataset/road_layers/frame_meta.jsonl")):
        for line in path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                result[row["stem"]] = (row, path.parent)
    return result


def original_frame(layer_root: Path, stem: str) -> np.ndarray:
    paths = sorted((layer_root.parent / "images").glob(f"{stem}.*"))
    if len(paths) != 1:
        raise FileNotFoundError(f"expected one original frame for {stem}, found {len(paths)}")
    image = cv2.imread(str(paths[0]), cv2.IMREAD_COLOR)
    if image is None:
        raise OSError(paths[0])
    return image


def distorted_pixel(optical: tuple[float, float, float], variant: Variant) -> tuple[float, float] | None:
    x, y, z = optical
    if z <= 1.0e-6:
        return None
    xn, yn = x / z, y / z
    r2 = xn * xn + yn * yn
    if r2 <= cp.MAX_DISTORT_RADIUS * cp.MAX_DISTORT_RADIUS and variant.distortion_gain:
        radial = 1.0 + variant.distortion_gain * (
            cp.K1 * r2 + cp.K2 * r2 * r2 + cp.K3 * r2 * r2 * r2
        )
        if abs(radial) > 1.0e-9:
            xd, yd = xn / radial, yn / radial
            xd += 2.0 * cp.P1 * xn * yn + cp.P2 * (r2 + 2.0 * xn * xn)
            yd += cp.P1 * (r2 + 2.0 * yn * yn) + 2.0 * cp.P2 * xn * yn
            xn, yn = xd, yd
    focal = cp.IMAGE_WIDTH / (2.0 * math.tan(math.radians(variant.hfov_deg) / 2.0))
    return focal * xn + cp.CX, focal * yn + cp.CY


def project_line(
    world_line: np.ndarray,
    indices: list[int],
    vehicle_pose: tuple[float, float, float, float],
    variant: Variant,
) -> np.ndarray:
    pose = (*vehicle_pose[:3], vehicle_pose[3] + math.radians(variant.yaw_offset_deg))
    pitch = math.radians(variant.pitch_deg)
    points = []
    for index in indices:
        world = world_line[int(index) % len(world_line)]
        base = cp.world_to_base((float(world[0]), float(world[1]), 0.0), pose)
        pixel = distorted_pixel(cp.base_to_optical(base, pitch), variant)
        if pixel is None:
            continue
        u, v = pixel
        if -2000 < u < 2500 and -2000 < v < 2500:
            points.append((round(u), round(v)))
    return np.asarray(points, dtype=np.int32)


def projected_boundaries(route: RouteGeometry, pose, variant: Variant) -> tuple[np.ndarray, np.ndarray]:
    indices = local_route_segment_indices(route, pose)
    normal = route.inner - route.outer
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1.0e-9)
    inner = route.inner - normal * variant.boundary_inset_m
    outer = route.outer + normal * variant.boundary_inset_m
    return (
        project_line(inner, indices, pose, variant),
        project_line(outer, indices, pose, variant),
    )


def line_mask(lines: tuple[np.ndarray, np.ndarray], shape: tuple[int, int]) -> np.ndarray:
    mask = np.zeros(shape, dtype=np.uint8)
    for points in lines:
        if len(points) >= 2:
            cv2.polylines(mask, [points], False, 255, 1, cv2.LINE_AA)
    return mask


def observed_white_anchor(
    frame: np.ndarray, reference_mask: np.ndarray, anchor: str = "centre"
) -> np.ndarray:
    """Select outer edge, centre, or inner edge of each rendered white run."""

    if anchor not in {"outer", "centre", "inner"}:
        raise ValueError(anchor)

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, WHITE_LOW, WHITE_HIGH)
    result = np.zeros_like(white)
    for y in range(125, min(340, frame.shape[0])):
        predicted = np.flatnonzero(reference_mask[y] > 0)
        candidates = np.flatnonzero(white[y] > 0)
        if predicted.size < 2 or candidates.size == 0:
            continue
        groups = np.split(candidates, np.flatnonzero(np.diff(candidates) > 1) + 1)
        # One reference on each image half; choose the closest bright run.
        for side, x_ref in enumerate((predicted.min(), predicted.max())):
            group = min(groups, key=lambda values: np.min(np.abs(values - x_ref)))
            if np.min(np.abs(group - x_ref)) <= 45 and len(group) >= 2:
                if anchor == "centre":
                    selected = int(round(float(np.mean(group))))
                elif anchor == "outer":
                    selected = int(group.min() if side == 0 else group.max())
                else:
                    selected = int(group.max() if side == 0 else group.min())
                result[y, selected] = 255
    return result


def robust_fit(points: np.ndarray) -> tuple[float, float] | None:
    ys, xs = np.nonzero(points)
    if len(xs) < 30:
        return None
    keep = np.ones(len(xs), dtype=bool)
    for _ in range(3):
        slope, intercept = np.polyfit(ys[keep], xs[keep], 1)
        residual = np.abs(xs - (slope * ys + intercept))
        median = np.median(residual[keep])
        keep = residual <= max(2.0, 3.0 * median)
    return float(slope), float(intercept)


def side_masks(mask: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    left, right = np.zeros_like(mask), np.zeros_like(mask)
    left[:, :cp.IMAGE_WIDTH // 2] = mask[:, :cp.IMAGE_WIDTH // 2]
    right[:, cp.IMAGE_WIDTH // 2:] = mask[:, cp.IMAGE_WIDTH // 2:]
    return left, right


def score(lines, observed: np.ndarray, shape) -> tuple[float, float]:
    predicted = line_mask(lines, shape)
    slopes = []
    positions = []
    for pred_side, obs_side in zip(side_masks(predicted), side_masks(observed)):
        pfit, ofit = robust_fit(pred_side), robust_fit(obs_side)
        if pfit is None or ofit is None:
            continue
        slopes.append(abs(pfit[0] - ofit[0]))
        positions.append(abs((pfit[0] * 240 + pfit[1]) - (ofit[0] * 240 + ofit[1])))
    return (
        float(np.mean(slopes)) if slopes else float("nan"),
        float(np.mean(positions)) if positions else float("nan"),
    )


def render(
    frame, route, pose, variant, observed, observed_label="white outer"
) -> tuple[np.ndarray, tuple[float, float]]:
    lines = projected_boundaries(route, pose, variant)
    output = frame.copy()
    cyan = cv2.dilate(observed, np.ones((3, 3), np.uint8), iterations=1) > 0
    output[cyan] = (255, 255, 0)
    for points in lines:
        if len(points) >= 2:
            cv2.polylines(output, [points], False, (0, 0, 255), 2, cv2.LINE_AA)
    metric = score(lines, observed, frame.shape[:2])
    cv2.rectangle(output, (0, 0), (output.shape[1] - 1, 42), (15, 15, 15), -1)
    cv2.putText(output, variant.name, (7, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48,
                (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(output, f"cyan={observed_label} | angle={metric[0]:.3f}  x@240={metric[1]:.1f}px",
                (7, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (210, 210, 210), 1, cv2.LINE_AA)
    return output, metric


def montage(images: list[np.ndarray], columns=4) -> np.ndarray:
    height, width = images[0].shape[:2]
    rows = math.ceil(len(images) / columns)
    canvas = np.zeros((rows * height, columns * width, 3), dtype=np.uint8)
    for index, image in enumerate(images):
        row, column = divmod(index, columns)
        canvas[row * height:(row + 1) * height, column * width:(column + 1) * width] = image
    return canvas


def opencv_outer_road_mask(frame: np.ndarray, observed_outer: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Fill between smoothed outer paint edges; analysis prototype only."""

    height, width = observed_outer.shape
    curves = []
    for side in side_masks(observed_outer):
        ys, xs = np.nonzero(side)
        if len(xs) < 30:
            return np.zeros_like(observed_outer), np.zeros_like(observed_outer)
        order = np.argsort(ys)
        ys, xs = ys[order], xs[order]
        unique_y, first = np.unique(ys, return_index=True)
        unique_x = xs[first].astype(np.float32)
        dense_y = np.arange(int(unique_y.min()), int(unique_y.max()) + 1)
        dense_x = np.interp(dense_y, unique_y, unique_x).astype(np.float32)
        # A white outer edge is a continuous curve. Median rejects JPEG speckle;
        # Gaussian smoothing avoids encoding its one-pixel staircase as truth.
        padded = np.pad(dense_x, (4, 4), mode="edge")
        dense_x = np.median(np.lib.stride_tricks.sliding_window_view(padded, 9), axis=1)
        dense_x = cv2.GaussianBlur(dense_x.reshape(-1, 1), (1, 9), 0).reshape(-1)
        curves.append((dense_y, np.clip(np.rint(dense_x), 0, width - 1).astype(int)))

    y0 = max(int(curves[0][0].min()), int(curves[1][0].min()))
    y1 = min(int(curves[0][0].max()), int(curves[1][0].max()))
    left = np.interp(np.arange(y0, y1 + 1), curves[0][0], curves[0][1])
    right = np.interp(np.arange(y0, y1 + 1), curves[1][0], curves[1][1])
    mask, outline = np.zeros((height, width), np.uint8), np.zeros((height, width), np.uint8)
    for y, x0, x1 in zip(range(y0, y1 + 1), left, right):
        lo, hi = sorted((int(round(x0)), int(round(x1))))
        mask[y, lo:hi + 1] = 255
        outline[y, lo] = outline[y, hi] = 255
    return mask, outline


def render_opencv_prototype(frame: np.ndarray, observed_outer: np.ndarray, stem: str) -> np.ndarray:
    mask, outline = opencv_outer_road_mask(frame, observed_outer)
    output = frame.copy()
    green = np.zeros_like(frame)
    green[:] = (45, 190, 65)
    active = mask > 0
    output[active] = cv2.addWeighted(frame, 0.65, green, 0.35, 0)[active]
    cyan = cv2.dilate(outline, np.ones((3, 3), np.uint8), iterations=1) > 0
    output[cyan] = (255, 255, 0)
    cv2.rectangle(output, (0, 0), (output.shape[1] - 1, 43), (15, 15, 15), -1)
    cv2.putText(output, "OpenCV outer-edge prototype (not canonical label)", (7, 17),
                cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(output, f"{stem} | cyan=white outer edge | green=road incl. white", (7, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (210, 210, 210), 1, cv2.LINE_AA)
    return output


def hybrid_corrected_mask(
    frame: np.ndarray,
    observed_outer: np.ndarray,
    route_lines: tuple[np.ndarray, np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    """Fit an image-row correction to route lines, then bridge white occlusions."""

    height, width = observed_outer.shape
    observed_sides = side_masks(observed_outer)
    corrected = []
    for side_index, (points, observed) in enumerate(zip(route_lines, observed_sides)):
        observed_x = np.full(height, np.nan, np.float64)
        for y in range(height):
            xs = np.flatnonzero(observed[y] > 0)
            if xs.size:
                observed_x[y] = float(np.mean(xs))

        point_y, point_x = points[:, 1].astype(np.float64), points[:, 0].astype(np.float64)
        route_keep = (point_y >= 115) & (point_y <= 520)
        overlap = np.isfinite(observed_x)
        if np.count_nonzero(route_keep) < 10 or np.count_nonzero(overlap) < 20:
            return np.zeros((height, width), np.uint8), np.zeros((height, width), np.uint8)
        # This diagnostic uses straight frames, so extrapolate the unclipped
        # projected line itself instead of a raster line that stops at x=0/W.
        route_slope, route_intercept = np.polyfit(point_y[route_keep], point_x[route_keep], 1)
        ys = np.flatnonzero(overlap).astype(np.float64)
        delta = observed_x[overlap] - (route_slope * ys + route_intercept)
        keep = np.ones(len(ys), bool)
        for _ in range(3):
            slope, intercept = np.polyfit(ys[keep], delta[keep], 1)
            residual = np.abs(delta - (slope * ys + intercept))
            keep = residual <= max(2.0, 3.0 * float(np.median(residual[keep])))

        dense_y = np.arange(max(115, int(ys.min())), height)
        dense_x = (route_slope + slope) * dense_y + route_intercept + intercept
        corrected.append((dense_y, np.clip(dense_x, 0, width - 1)))

    y0 = max(int(corrected[0][0].min()), int(corrected[1][0].min()))
    ys = np.arange(y0, height)
    left = np.interp(ys, corrected[0][0], corrected[0][1])
    right = np.interp(ys, corrected[1][0], corrected[1][1])
    mask, outline = np.zeros((height, width), np.uint8), np.zeros((height, width), np.uint8)
    for y, x0, x1 in zip(ys, left, right):
        lo, hi = sorted((int(round(x0)), int(round(x1))))
        mask[y, lo:hi + 1] = 255
        outline[y, lo] = outline[y, hi] = 255
    return mask, outline


def render_hybrid_prototype(
    frame: np.ndarray,
    observed_outer: np.ndarray,
    route_lines: tuple[np.ndarray, np.ndarray],
    stem: str,
) -> np.ndarray:
    mask, outline = hybrid_corrected_mask(frame, observed_outer, route_lines)
    output = frame.copy()
    green = np.zeros_like(frame)
    green[:] = (45, 190, 65)
    active = mask > 0
    output[active] = cv2.addWeighted(frame, 0.65, green, 0.35, 0)[active]
    cyan = cv2.dilate(outline, np.ones((3, 3), np.uint8), iterations=1) > 0
    output[cyan] = (255, 255, 0)
    cv2.rectangle(output, (0, 0), (output.shape[1] - 1, 43), (15, 15, 15), -1)
    cv2.putText(output, "Hybrid: OpenCV outer edge + route bridge (prototype)", (7, 17),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(output, f"{stem} | fitted line correction; fills paint occlusion", (7, 36),
                cv2.FONT_HERSHEY_SIMPLEX, 0.38, (210, 210, 210), 1, cv2.LINE_AA)
    return output


def geometry_variants() -> list[Variant]:
    base = Variant("BASE pitch17 / HFOV100 / route +/-0.35m")
    return [
        replace(base, name="physical pitch 15.18", pitch_deg=15.1814),
        base,
        replace(base, name="pitch 18", pitch_deg=18.0),
        replace(base, name="HFOV 96", hfov_deg=96.0),
        replace(base, name="HFOV 104", hfov_deg=104.0),
        replace(base, name="no distortion", distortion_gain=0.0),
        replace(base, name="SDF distortion x1", distortion_gain=1.0),
        replace(base, name="boundary inset 3cm", boundary_inset_m=0.03),
        replace(base, name="boundary inset 5cm", boundary_inset_m=0.05),
        replace(base, name="boundary inset 6cm", boundary_inset_m=0.06),
        replace(base, name="yaw -1deg", yaw_offset_deg=-1.0),
        replace(base, name="yaw +1deg", yaw_offset_deg=1.0),
    ]


def camera_variants_after_inset() -> list[Variant]:
    base = Variant("BASE inset6cm / pitch17 / HFOV100 / dist2.07", boundary_inset_m=0.06)
    return [
        replace(base, name="pitch 15.18", pitch_deg=15.1814),
        replace(base, name="pitch 16", pitch_deg=16.0),
        base,
        replace(base, name="pitch 18", pitch_deg=18.0),
        replace(base, name="HFOV 96", hfov_deg=96.0),
        replace(base, name="HFOV 104", hfov_deg=104.0),
        replace(base, name="no distortion", distortion_gain=0.0),
        replace(base, name="SDF distortion x1", distortion_gain=1.0),
        replace(base, name="distortion x1.5", distortion_gain=1.5),
        replace(base, name="distortion x2.5", distortion_gain=2.5),
        replace(base, name="yaw -1deg", yaw_offset_deg=-1.0),
        replace(base, name="yaw +1deg", yaw_offset_deg=1.0),
    ]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stems", nargs="*", default=list(DEFAULT_STEMS))
    parser.add_argument(
        "--output", default="data/training/road_binary_v2/review/projection_parameter_sweeps"
    )
    args = parser.parse_args()

    output = Path(args.output).expanduser()
    if not output.is_absolute():
        output = REPO_ROOT / output
    output = output.resolve()
    review_root = (REPO_ROOT / "data/training/road_binary_v2/review").resolve()
    try:
        output.relative_to(review_root)
    except ValueError as exc:
        raise SystemExit(f"output must remain under {review_root}: {output}") from exc
    output.mkdir(parents=True, exist_ok=True)

    routes = sorted((REPO_ROOT / "config/world").glob("*/route.json"))
    if len(routes) != 1:
        raise SystemExit(f"expected one route.json, found {len(routes)}")
    route = RouteGeometry.load(routes[0])
    rows = load_rows()
    report = {}
    for stem in args.stems:
        row, layer_root = rows[stem]
        frame = original_frame(layer_root, stem)
        pose = tuple(float(value) for value in row["vehicle_pose"])
        reference = Variant("reference")
        reference_mask = line_mask(projected_boundaries(route, pose, reference), frame.shape[:2])
        observed = observed_white_anchor(frame, reference_mask, "outer")
        cv2.imwrite(
            str(output / f"{stem}_opencv_outer_edge_prototype.jpg"),
            render_opencv_prototype(frame, observed, stem),
            [cv2.IMWRITE_JPEG_QUALITY, 95],
        )
        no_distortion = Variant("no distortion", distortion_gain=0.0)
        no_distortion_lines = projected_boundaries(route, pose, no_distortion)
        cv2.imwrite(
            str(output / f"{stem}_opencv_route_hybrid_prototype.jpg"),
            render_hybrid_prototype(frame, observed, no_distortion_lines, stem),
            [cv2.IMWRITE_JPEG_QUALITY, 95],
        )
        report[stem] = {}
        groups = {
            "geometry": geometry_variants(),
            "camera_after_6cm_inset": camera_variants_after_inset(),
        }
        for group_name, group_variants in groups.items():
            images, metrics = [], {}
            for variant in group_variants:
                rendered, metric = render(
                    frame, route, pose, variant, observed, observed_label="white outer edge"
                )
                images.append(rendered)
                metrics[variant.name] = {
                    "angle_error_px_per_row": metric[0],
                    "x_error_at_y240_px": metric[1],
                }
            path = output / f"{stem}_{group_name}_sweep.jpg"
            cv2.imwrite(str(path), montage(images), [cv2.IMWRITE_JPEG_QUALITY, 95])
            report[stem][group_name] = metrics

        definition_images, definition_metrics = [], {}
        for inset in (0.0, 0.06):
            for anchor in ("outer", "centre", "inner"):
                observed_anchor = observed_white_anchor(frame, reference_mask, anchor)
                name = f"route {'original' if inset == 0 else 'inset6cm'} vs white {anchor}"
                variant = Variant(name, boundary_inset_m=inset)
                rendered, metric = render(
                    frame, route, pose, variant, observed_anchor, observed_label=f"white {anchor}"
                )
                definition_images.append(rendered)
                definition_metrics[name] = {
                    "angle_error_px_per_row": metric[0],
                    "x_error_at_y240_px": metric[1],
                }
        cv2.imwrite(
            str(output / f"{stem}_boundary_definition_sweep.jpg"),
            montage(definition_images, columns=3),
            [cv2.IMWRITE_JPEG_QUALITY, 95],
        )
        report[stem]["boundary_definition"] = definition_metrics

    (output / "metrics.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"sweeps: {output}")


if __name__ == "__main__":
    main()
