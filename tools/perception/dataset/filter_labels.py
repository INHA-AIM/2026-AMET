"""자동 라벨에서 '학습에 도움이 안 되는 박스'를 걷어내고 학습 세트를 만든다 (S3 후처리).

    # 전체 세션 → data/training/cones_v1/
    python3 tools/perception/dataset/filter_labels.py --name cones_v1

    # 기준만 바꿔 보며 통계 확인 (아무것도 쓰지 않는다)
    python3 tools/perception/dataset/filter_labels.py --dry-run --cone-max-distance 8

왜 필요한가
-----------
투영 라벨은 **보이든 안 보이든 기하학적으로 화면에 들어오면** 박스를 만든다. 그래서 30 m
트랙 반대편 콘까지 1~2 px 박스로 라벨이 붙는다. 2026-08-21 수집분(5 세션, 8149 박스) 실측:

    cone          6629개  폭 median 18.9 px · 높이 median 27.3 px · 최소 0.4 px
                          높이 12 px 미만 10%  (≈ 6.4 m 보다 먼 콘)
    traffic_light 1520개  폭 median  7.5 px · 높이 median 10.8 px · 최소 1.6 px
                          높이  6 px 미만 27%  (≈ 4.8 m 보다 먼 신호등)

1~3 px 박스는 사람도 못 맞히고, YOLO 에는 "이 무늬가 콘"이라는 잘못된 신호만 준다.
**클래스마다 크기가 다르므로 픽셀 기준을 하나로 통일하면 안 된다** — 신호등은 실물이
0.08 × 0.1415 m 라서 콘 기준(8 px)을 그대로 쓰면 절반이 날아간다.

기준을 어떻게 정했나
--------------------
픽셀 대신 **거리**로 정한다. 핀홀 모델에서 ``h_px = fx * 실제높이 / 거리`` 이므로
클래스별 실제 크기(``config/world/<world_id>/objects.json``)와 ``camera_projection.FX`` 로
거리 ↔ 픽셀을 환산할 수 있다. 시뮬 기준(FX = 201.4):

    거리      cone 높이(0.38 m)   traffic_light 높이(0.1415 m)
    3 m           25.5 px               9.5 px
    5 m           15.3 px               5.7 px
    6 m           12.7 px               4.7 px
    8 m            9.6 px               3.6 px

기본값은 콘 6 m, 신호등 5 m 다. 0.4~1.5 m/s 주행에서 계획이 반응하는 구간이고, 그보다 먼
박스는 검출기가 맞혀도 쓰지 않는다. 학습 결과를 보고 로컬에서 조정하면 된다.

**실차로 넘어가면 FX 를 바꿔야 한다.** ``camera_projection.FX`` 는 Gazebo SDF 의 hfov
100° 에서 나온 시뮬 값(201.4)이고, 실차 publish 이미지의 유효 초점거리는 261.559 다
(CLAUDE.md 참고). 같은 픽셀 크기가 실차에서는 더 먼 거리를 뜻한다.

무엇을 걸러내나
---------------
1. **far** — 클래스 거리 한계보다 먼 박스 (높이 기준. 폭은 yaw 에 따라 흔들린다)
2. **tiny** — 어떤 변이든 ``--min-px`` 미만 (거리 한계를 늘려도 남는 하한선)
3. **clipped** — 화면 경계에 걸려 대부분이 잘려 나간 박스. 잘린 박스는 종횡비가 실물
   비율에서 크게 벗어난다(콘 0.18/0.38 = 0.47). 경계에 닿은 박스만 검사한다.

박스가 모두 걸러진 프레임은 **빈 라벨 파일로 남긴다** — YOLO 에서 유효한 negative sample
이고, 실제로 물체가 없는 장면을 배우게 해 오검출을 줄인다. 비율이 과하면
``--max-empty-ratio`` 로 잘라낸다.

출력
----
``data/training/<name>/`` 아래에 ``images/``(원본 하드링크, 용량 추가 없음), ``labels/``,
``classes.txt``, ``filter_report.json``. 매니페스트에도 ``training-<name>`` 으로 등록한다.
"""

import argparse
import json
import sys
from collections import Counter
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "data_collection"))

import camera_projection  # noqa: E402
import dataset_manifest  # noqa: E402

IMAGE_WIDTH = camera_projection.IMAGE_WIDTH
IMAGE_HEIGHT = camera_projection.IMAGE_HEIGHT
FX = camera_projection.FX


class ClassSpec:
    """클래스별 실물 크기와 거리 한계. 크기는 config/world/<world_id>/objects.json 실측."""

    def __init__(self, name, real_width_m, real_height_m, max_distance_m):
        self.name = name
        self.real_width_m = real_width_m
        self.real_height_m = real_height_m
        self.max_distance_m = max_distance_m

    @property
    def nominal_aspect(self):
        """가려지지 않았을 때 기대되는 폭/높이 비."""
        return self.real_width_m / self.real_height_m


# generate_labels.CLASS_MAP 의 클래스 id 와 같아야 한다 (0 cone, 1 traffic_light).
CLASS_SPECS = {
    0: ClassSpec("cone", 0.18, 0.38, max_distance_m=6.0),
    1: ClassSpec("traffic_light", 0.08, 0.1415, max_distance_m=5.0),
}

DEFAULT_MIN_PX = 4.0
DEFAULT_MIN_ASPECT_RATIO = 0.4   # 실물 비율의 40% 미만이면 잘린 박스로 본다
DEFAULT_EDGE_MARGIN_PX = 1.0


def px_for_distance(real_size_m, distance_m, fx=FX):
    """핀홀 모델: 거리 ``distance_m`` 에 있는 ``real_size_m`` 물체의 픽셀 크기."""
    if distance_m <= 0:
        return float("inf")
    return fx * real_size_m / distance_m


def distance_for_px(real_size_m, size_px, fx=FX):
    """반대 방향 환산 — 박스 크기로부터 추정 거리(m). 통계 출력용."""
    if size_px <= 0:
        return float("inf")
    return fx * real_size_m / size_px


def parse_yolo_line(line):
    """YOLO 한 줄 -> ``(class_id, xc, yc, w, h)``. 형식이 아니면 ``None``."""
    parts = line.split()
    if len(parts) != 5:
        return None
    try:
        return (int(parts[0]), *(float(v) for v in parts[1:]))
    except ValueError:
        return None


def touches_border(xc, yc, w, h, image_width, image_height, margin_px):
    """정규화 좌표 박스가 화면 경계에 닿는가."""
    left = (xc - w / 2.0) * image_width
    right = (xc + w / 2.0) * image_width
    top = (yc - h / 2.0) * image_height
    bottom = (yc + h / 2.0) * image_height
    return (left <= margin_px or top <= margin_px
            or right >= image_width - margin_px or bottom >= image_height - margin_px)


def should_keep(box, specs=None, min_px=DEFAULT_MIN_PX,
                min_aspect_ratio=DEFAULT_MIN_ASPECT_RATIO,
                edge_margin_px=DEFAULT_EDGE_MARGIN_PX,
                image_width=IMAGE_WIDTH, image_height=IMAGE_HEIGHT):
    """박스 하나를 학습에 쓸지 판정한다.

    Args:
        box: ``(class_id, xc, yc, w, h)`` — YOLO 정규화 좌표.

    Returns:
        tuple: ``(keep, reason)``. reason 은 ``"keep"``/``"far"``/``"tiny"``/
        ``"clipped"``/``"unknown_class"``.
    """
    specs = CLASS_SPECS if specs is None else specs
    class_id, xc, yc, w, h = box
    spec = specs.get(class_id)
    if spec is None:
        return False, "unknown_class"

    w_px = w * image_width
    h_px = h * image_height

    # 잘린 박스를 먼저 본다 — 화면 밖으로 반쯤 나간 큰 물체가 'tiny' 로 집계되면
    # 통계를 보고 기준을 조정할 수 없다.
    if touches_border(xc, yc, w, h, image_width, image_height, edge_margin_px):
        if h_px > 0 and (w_px / h_px) < spec.nominal_aspect * min_aspect_ratio:
            return False, "clipped"

    if w_px < min_px or h_px < min_px:
        return False, "tiny"

    min_h_px = px_for_distance(spec.real_height_m, spec.max_distance_m)
    if h_px < min_h_px:
        return False, "far"

    return True, "keep"


def filter_label_text(text, **kwargs):
    """라벨 파일 내용을 걸러 ``(남긴 줄 목록, 사유 Counter)`` 로 돌려준다."""
    kept = []
    reasons = Counter()
    for line in text.splitlines():
        if not line.strip():
            continue
        box = parse_yolo_line(line)
        if box is None:
            reasons["malformed"] += 1
            continue
        keep, reason = should_keep(box, **kwargs)
        reasons[reason] += 1
        if keep:
            kept.append(line.strip())
    return kept, reasons


def link_or_copy(src, dst):
    """같은 파일시스템이면 하드링크(용량 0), 아니면 복사."""
    if dst.exists():
        dst.unlink()
    try:
        dst.hardlink_to(src)
    except OSError:
        dst.write_bytes(src.read_bytes())


def collect_sessions(paths):
    """세션/데이터셋 경로 목록 -> ``dataset`` 디렉터리 목록."""
    out = []
    for p in paths:
        p = Path(p).expanduser()
        if (p / "labels").is_dir():
            out.append(p)
        elif (p / "dataset" / "labels").is_dir():
            out.append(p / "dataset")
        else:
            print(f"경고: 라벨이 없어 건너뜀 — {p}")
    return out


def run(dataset_dirs, out_dir, dry_run, max_empty_ratio, **kwargs):
    reasons = Counter()
    per_class_kept = Counter()
    frames = 0
    empty_frames = 0
    written = []

    for dataset_dir in dataset_dirs:
        for label_file in sorted((dataset_dir / "labels").glob("*.txt")):
            image_file = next((dataset_dir / "images").glob(label_file.stem + ".*"), None)
            if image_file is None:
                reasons["no_image"] += 1
                continue
            kept, file_reasons = filter_label_text(
                label_file.read_text(encoding="utf-8"), **kwargs)
            reasons.update(file_reasons)
            for line in kept:
                per_class_kept[int(line.split()[0])] += 1
            frames += 1
            if not kept:
                empty_frames += 1
            written.append((label_file, image_file, kept))

    if frames and (empty_frames / frames) > max_empty_ratio:
        keep_empty = int(frames * max_empty_ratio)
        trimmed, seen_empty = [], 0
        for label_file, image_file, kept in written:
            if not kept:
                seen_empty += 1
                if seen_empty > keep_empty:
                    reasons["dropped_empty_frame"] += 1
                    continue
            trimmed.append((label_file, image_file, kept))
        written = trimmed

    total = sum(reasons[r] for r in ("keep", "far", "tiny", "clipped", "unknown_class"))
    print(f"\n프레임 {frames}개 · 박스 {total}개")
    for reason in ("keep", "far", "tiny", "clipped", "unknown_class", "malformed", "no_image"):
        if reasons[reason]:
            share = f"{reasons[reason] * 100 / total:5.1f}%" if total else "    -"
            print(f"  {reason:16s} {reasons[reason]:6d}  {share}")
    for class_id, count in sorted(per_class_kept.items()):
        spec = CLASS_SPECS.get(class_id)
        limit = px_for_distance(spec.real_height_m, spec.max_distance_m) if spec else 0
        name = spec.name if spec else class_id
        print(f"  남은 {name:14s} {count:6d}개  (높이 {limit:.1f}px = {spec.max_distance_m:.1f}m 이내)")
    print(f"  빈 프레임 {empty_frames}개 / {frames} ({empty_frames * 100 / max(frames, 1):.1f}%)")

    if dry_run:
        print("\n--dry-run: 아무것도 쓰지 않았다.")
        return

    (out_dir / "images").mkdir(parents=True, exist_ok=True)
    (out_dir / "labels").mkdir(parents=True, exist_ok=True)
    for label_file, image_file, kept in written:
        link_or_copy(image_file, out_dir / "images" / image_file.name)
        (out_dir / "labels" / label_file.name).write_text(
            "\n".join(kept) + ("\n" if kept else ""), encoding="utf-8")

    names = [CLASS_SPECS[i].name for i in sorted(CLASS_SPECS)]
    (out_dir / "classes.txt").write_text("\n".join(names) + "\n", encoding="utf-8")
    report = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "sources": [dataset_manifest.rel_path(d) for d in dataset_dirs],
        "frames": len(written),
        "kept_boxes": {CLASS_SPECS[c].name: n for c, n in per_class_kept.items() if c in CLASS_SPECS},
        "dropped": {k: v for k, v in reasons.items() if k != "keep"},
        "limits": {spec.name: {"max_distance_m": spec.max_distance_m,
                               "min_height_px": round(px_for_distance(spec.real_height_m,
                                                                     spec.max_distance_m), 2)}
                   for spec in CLASS_SPECS.values()},
        "fx": FX,
    }
    (out_dir / "filter_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n저장 위치: {out_dir}")

    dataset_manifest.append_entry({
        "id": f"training-{out_dir.name}",
        "created_at": report["created_at"],
        "collector": dataset_manifest.get_collector(),
        "git_commit": dataset_manifest.get_git_commit(),
        "source": "S3 라벨 필터링 (tools/perception/dataset/filter_labels.py)",
        "source_bag": ", ".join(report["sources"]),
        "artifact_path": dataset_manifest.rel_path(out_dir),
        "frame_count": report["frames"],
        "skipped_frame_count": reasons["dropped_empty_frame"],
        "class_counts": report["kept_boxes"],
        "scenario": "여러 세션 통합 학습 세트",
        "environment": f"필터: " + ", ".join(
            f"{s.name} {s.max_distance_m:g}m" for s in CLASS_SPECS.values()),
    })


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sessions", nargs="*",
                        help="세션 또는 dataset 디렉터리 (기본: data/sessions/* 전부)")
    parser.add_argument("--name", default="filtered",
                        help="출력 이름 → data/training/<name> (기본 filtered)")
    parser.add_argument("--cone-max-distance", type=float, default=CLASS_SPECS[0].max_distance_m,
                        help=f"콘을 학습할 최대 거리 m (기본 {CLASS_SPECS[0].max_distance_m})")
    parser.add_argument("--light-max-distance", type=float, default=CLASS_SPECS[1].max_distance_m,
                        help=f"신호등을 학습할 최대 거리 m (기본 {CLASS_SPECS[1].max_distance_m})")
    parser.add_argument("--min-px", type=float, default=DEFAULT_MIN_PX,
                        help=f"어떤 변이든 이 값 미만이면 버린다 (기본 {DEFAULT_MIN_PX})")
    parser.add_argument("--max-empty-ratio", type=float, default=1.0,
                        help="빈 라벨(negative) 프레임 허용 비율 (기본 1.0 = 전부 유지)")
    parser.add_argument("--dry-run", action="store_true", help="통계만 보고 쓰지 않는다")
    args = parser.parse_args()

    CLASS_SPECS[0].max_distance_m = args.cone_max_distance
    CLASS_SPECS[1].max_distance_m = args.light_max_distance

    paths = args.sessions or sorted(p for p in dataset_manifest.SESSIONS_DIR.glob("*") if p.is_dir())
    dataset_dirs = collect_sessions(paths)
    if not dataset_dirs:
        raise SystemExit("라벨이 있는 세션이 없다. generate_labels.py 를 먼저 돌린다.")

    print(f"입력 세션 {len(dataset_dirs)}개")
    for d in dataset_dirs:
        print(f"  {dataset_manifest.rel_path(d)}")
    run(dataset_dirs, dataset_manifest.TRAINING_DIR / args.name,
        args.dry_run, args.max_empty_ratio, min_px=args.min_px)


if __name__ == "__main__":
    main()
