#!/usr/bin/env python3
"""실차 색감을 재서 **시뮬 학습셋에 입힌다**.

    # 1) 실차 bag 의 색감을 잰다
    python3 tools/perception/dataset/color_transfer.py measure \
        --bag data/sessions/vehicle_day1/bag --out data/training/real_stats.json

    # 2) 시뮬 학습셋을 그 색감으로 바꾼다 (라벨은 그대로)
    python3 tools/perception/dataset/color_transfer.py apply \
        --stats data/training/real_stats.json \
        --src data/training/cones_v15 --dst data/training/cones_v16_real

    # 3) 눈으로 확인 — 이걸 건너뛰지 않는다
    python3 tools/perception/dataset/color_transfer.py preview \
        --stats data/training/real_stats.json --src data/training/cones_v15 \
        --out /tmp/transfer.jpg

왜 이렇게 하나
--------------
실차 트랙에는 **정답 기하가 없다.** 라벨은 시뮬의 물체 위치에서 나오는데 실차에는
그 정보가 없으니, 실차 프레임을 그냥 학습에 넣을 수가 없다(손라벨을 하지 않는 한).

반대로 시뮬에는 라벨이 공짜다. 그래서 **라벨이 있는 쪽을 없는 쪽처럼 보이게** 한다.
색 변환은 **기하 불변**이라 라벨을 손댈 필요가 전혀 없다 — ``brightness_sweep`` 이
val 만 변형하면서 라벨을 그대로 쓴 것과 같은 논리다.

한 점이 아니라 분포로
---------------------
측정값 하나에 정확히 맞추면 **그 조명에만** 맞는 모델이 된다. 대회장 조명은 시간에
따라 변하고 실측은 한 번뿐이다. 그래서 ``--jitter`` 로 측정값 주위를 흔들어, 모델이
"이 색"이 아니라 "이 근방"을 배우게 한다. 기본 0.25 다.

방법
----
Lab 공간의 채널별 평균·표준편차 정합(Reinhard). 밝기(L)와 색(a, b)이 분리돼 있어
조도와 화이트밸런스를 **따로** 옮길 수 있다. BGR 에서 하면 둘이 섞인다.
"""

from __future__ import annotations

import argparse
import json
import os
import random
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}
#: 채도가 이 값을 넘으면 "색이 있다"고 본다.
CHROMA_THRESHOLD = 30


def iter_images(paths, limit=None):
    """경로 목록(파일·디렉터리·bag)에서 BGR 프레임을 순서대로 낸다."""
    count = 0
    for path in paths:
        path = Path(path)
        if path.is_dir():
            files = sorted(f for f in path.rglob("*") if f.suffix.lower() in IMAGE_SUFFIXES)
        else:
            files = [path]
        for f in files:
            image = cv2.imread(str(f))
            if image is None:
                continue
            yield image
            count += 1
            if limit and count >= limit:
                return


def iter_bag_frames(bag_path, topic="/camera/image_raw/compressed", limit=None):
    from bag_reader import open_bag
    count = 0
    with open_bag(str(bag_path)) as bag:
        for _, msg, _ in bag.messages([topic]):
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            yield image
            count += 1
            if limit and count >= limit:
                return


def measure(frames):
    """프레임 묶음의 색 통계. Lab 평균·표준편차가 변환의 목표값이 된다."""
    l_all, a_all, b_all, sat, sharp = [], [], [], [], []
    n = 0
    for image in frames:
        lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(np.float32)
        l_all.append((lab[..., 0].mean(), lab[..., 0].std()))
        a_all.append((lab[..., 1].mean(), lab[..., 1].std()))
        b_all.append((lab[..., 2].mean(), lab[..., 2].std()))
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        sat.append(float((hsv[..., 1] > CHROMA_THRESHOLD).mean()))
        sharp.append(float(cv2.Laplacian(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY),
                                         cv2.CV_64F).var()))
        n += 1
    if not n:
        raise SystemExit("프레임이 하나도 없다")

    def agg(pairs):
        means = np.array([m for m, _ in pairs])
        stds = np.array([s for _, s in pairs])
        return {"mean": float(means.mean()), "std": float(stds.mean()),
                "mean_spread": float(means.std())}

    return {
        "frames": n,
        "lab": {"L": agg(l_all), "a": agg(a_all), "b": agg(b_all)},
        "chroma_fraction": float(np.mean(sat)),
        "sharpness": float(np.mean(sharp)),
    }


def transfer(image, source_stats, target_stats, jitter=0.0, rng=None):
    """Reinhard Lab 정합. ``jitter`` 만큼 목표값을 흔든다.

    평균의 흔들림은 **그 채널의 표준편차 기준**이다 (``±jitter·σ``). 비율로 흔들면
    a·b 가 128 을 중심으로 놓인 채널이라 25% 가 ±32 단위가 되어 색이 통째로 뒤집힌다
    — 첫 구현이 그랬고, 미리보기에서 하늘이 보라색이 됐다. σ 기준이면 모든 채널에서
    같은 뜻("분포 폭의 몇 분의 몇")이 된다.
    """
    rng = rng or random
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).astype(np.float32)
    out = lab.copy()
    for i, ch in enumerate("Lab"):
        src, tgt = source_stats["lab"][ch], target_stats["lab"][ch]
        t_mean = tgt["mean"] + rng.uniform(-jitter, jitter) * tgt["std"]
        t_std = tgt["std"] * (1.0 + rng.uniform(-jitter, jitter))
        if src["std"] < 1e-3:
            continue
        out[..., i] = (lab[..., i] - src["mean"]) * (t_std / src["std"]) + t_mean
    return cv2.cvtColor(np.clip(out, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)


def _link_or_copy(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def apply_to_dataset(src_root, dst_root, target_stats, jitter, seed, source_stats=None):
    """YOLO 데이터셋을 통째로 변환한다. **라벨과 yaml 은 그대로 복사한다.**"""
    src_root, dst_root = Path(src_root), Path(dst_root)
    images_root = src_root / "images"
    if not images_root.is_dir():
        raise SystemExit(f"{images_root} 가 없다 — YOLO 데이터셋 루트를 지정한다")
    if source_stats is None:
        print("시뮬 쪽 통계를 재는 중 …")
        source_stats = measure(iter_images([images_root], limit=400))
    rng = random.Random(seed)
    counts = {}
    for split_dir in sorted(images_root.iterdir()):
        if not split_dir.is_dir():
            continue
        n = 0
        for image_path in sorted(split_dir.iterdir()):
            if image_path.suffix.lower() not in IMAGE_SUFFIXES:
                continue
            image = cv2.imread(str(image_path))
            if image is None:
                continue
            out = dst_root / "images" / split_dir.name / image_path.name
            out.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out), transfer(image, source_stats, target_stats, jitter, rng))
            label = src_root / "labels" / split_dir.name / f"{image_path.stem}.txt"
            if label.exists():
                _link_or_copy(label, dst_root / "labels" / split_dir.name / label.name)
            n += 1
        counts[split_dir.name] = n
    for extra in src_root.glob("*.yaml"):
        shutil.copy2(extra, dst_root / extra.name)
    (dst_root / "color_transfer.json").write_text(json.dumps(
        {"source": source_stats, "target": target_stats, "jitter": jitter, "seed": seed},
        ensure_ascii=False, indent=2), encoding="utf-8")
    return counts, source_stats


def report(stats, label):
    lab = stats["lab"]
    return (f"{label}: n={stats['frames']}  "
            f"L {lab['L']['mean']:.1f}±{lab['L']['std']:.1f}  "
            f"a {lab['a']['mean']:.1f}±{lab['a']['std']:.1f}  "
            f"b {lab['b']['mean']:.1f}±{lab['b']['std']:.1f}  "
            f"유채색 {stats['chroma_fraction']:.3f}  선명도 {stats['sharpness']:.0f}")


def _frames_from_args(args, limit):
    if args.bag:
        return iter_bag_frames(args.bag, limit=limit)
    return iter_images(args.images, limit=limit)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    m = sub.add_parser("measure", help="색 통계를 잰다")
    m.add_argument("--bag")
    m.add_argument("--images", nargs="*", default=[])
    m.add_argument("--limit", type=int, default=400)
    m.add_argument("--out", type=Path)

    a = sub.add_parser("apply", help="시뮬 데이터셋에 색감을 입힌다")
    a.add_argument("--stats", type=Path, required=True)
    a.add_argument("--src", type=Path, required=True)
    a.add_argument("--dst", type=Path, required=True)
    a.add_argument("--jitter", type=float, default=0.25)
    a.add_argument("--seed", type=int, default=0)

    e = sub.add_parser("export", help="bag 에서 프레임을 뽑는다 (손라벨용 gold set)")
    e.add_argument("--bag", required=True)
    e.add_argument("--out", type=Path, required=True)
    e.add_argument("--stride", type=int, default=15, help="이 간격으로 한 장씩. 15 fps 라 기본은 1 초")
    e.add_argument("--limit", type=int, default=100)
    e.add_argument("--prefix", default="real")

    p = sub.add_parser("preview", help="원본/변환 나란히 붙인 이미지")
    p.add_argument("--stats", type=Path, required=True)
    p.add_argument("--src", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--count", type=int, default=4)
    p.add_argument("--jitter", type=float, default=0.25)

    args = ap.parse_args(argv)

    if args.cmd == "measure":
        if not args.bag and not args.images:
            ap.error("--bag 또는 --images 가 필요하다")
        stats = measure(_frames_from_args(args, args.limit))
        print(report(stats, "측정"))
        if stats["chroma_fraction"] < 0.05:
            print("⚠ 유채색 화소가 5% 미만이다 — 사실상 흑백에 가깝다. 색 변환보다 "
                  "신호등 HSV 판정이 성립하는지부터 확인한다(체크리스트 7).")
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(stats, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"{args.out} 저장")
        return 0

    if args.cmd == "export":
        # 손라벨용이라 **연속 프레임을 피한다** — 인접 프레임은 거의 같은 그림이라
        # 100 장을 라벨링해도 정보량이 20 장어치다.
        args.out.mkdir(parents=True, exist_ok=True)
        saved = 0
        for i, frame in enumerate(iter_bag_frames(args.bag)):
            if i % args.stride:
                continue
            cv2.imwrite(str(args.out / f"{args.prefix}_{saved:04d}.jpg"), frame)
            saved += 1
            if saved >= args.limit:
                break
        print(f"{saved} 장 -> {args.out}")
        return 0

    target = json.loads(args.stats.read_text(encoding="utf-8"))

    if args.cmd == "apply":
        counts, source = apply_to_dataset(args.src, args.dst, target, args.jitter, args.seed)
        print(report(source, "시뮬"))
        print(report(target, "실차"))
        print(f"변환 완료 {counts} -> {args.dst}")
        return 0

    images = list(iter_images([Path(args.src) / "images"], limit=args.count))
    if not images:
        images = list(iter_images([args.src], limit=args.count))
    source = measure(iter_images([Path(args.src) / "images"], limit=200))
    rng = random.Random(0)
    rows = [np.hstack([im, transfer(im, source, target, args.jitter, rng)]) for im in images]
    cv2.imwrite(str(args.out), np.vstack(rows))
    print(report(source, "시뮬"))
    print(report(target, "실차"))
    print(f"{args.out} — 왼쪽 원본 / 오른쪽 변환")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
