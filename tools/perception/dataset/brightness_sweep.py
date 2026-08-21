"""val 세트를 밝기 배율별로 만들고 모델을 평가한다 (runbook §2·§3).

    # val 변형 생성 + 평가를 한 번에
    python3 tools/perception/dataset/brightness_sweep.py \
        --model runs/baseline/weights/best.pt --label baseline

    # 여러 모델을 같은 스윕으로 비교
    python3 tools/perception/dataset/brightness_sweep.py \
        --model runs/baseline/weights/best.pt --label baseline \
        --model runs/aug_hsv/weights/best.pt --label aug_hsv

    # 변형만 만들고 평가는 나중에
    python3 tools/perception/dataset/brightness_sweep.py --build-only

무엇을 보려는 건가
------------------
학습 데이터는 **단일 조도**다. 시뮬에서는 조도를 바꿀 방법이 없기 때문이다
(``/sim/api/brightness`` 는 웹서버가 내보내는 이미지에만 곱해지고 ROS 토픽은 그대로 —
2026-08-21 실측: 0.2~2.0 전부 평균밝기 147.48). 그런데 실차에서는 조도가 진짜로 변한다.

그래서 **증강이 실제로 효과가 있는지**를 이 표 하나로 판단한다. 증강 없이 학습하면 배율 1.0
근처만 높고 양 끝에서 무너진다. 제대로 걸렸으면 곡선이 평평해진다.

평평해지지 않으면 증강 설정이 안 걸린 것이니 ``runs/<name>/args.yaml`` 에서 실제 값을 본다.

왜 val 만 변형하나
------------------
train 은 학습 시 on-the-fly 증강(``hsv_v`` 등)으로 처리한다. 디스크에 복제할 이유가 없다.
평가는 **고정된 입력**이어야 모델 간 비교가 되므로 val 만 파일로 만든다.

밝기 변경은 기하 불변이라 **라벨은 그대로 쓴다**. 하드링크라 용량이 늘지 않는다.

플랫폼과 같은 연산
------------------
주최측 웹서버(``state_manager.get_camera_image``)가 하는 것과 같은
``ImageEnhance.Brightness(img).enhance(f)`` 를 쓴다 — RGB 전 채널에 f 를 곱한다.
학습 쪽 ``hsv_v`` 는 V 채널에 곱하는데, 어둡게 하는 방향은 실측상 동일하고(평균 절대차
0.3/255) 밝게 하는 쪽만 포화 처리에서 갈린다. 평가 입력은 플랫폼과 같은 쪽으로 맞춘다.
"""

import argparse
import json
import pathlib
import sys
from datetime import datetime

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]

DEFAULT_SCALES = (0.2, 0.5, 1.0, 1.5, 2.0)


def read_split_list(path):
    """``./images/x.jpg`` 목록을 stem 목록으로."""
    return [pathlib.Path(line.strip()).stem
            for line in path.read_text(encoding="utf-8").splitlines() if line.strip()]


def build_variant(src_root, out_root, stems, scale):
    """``scale`` 배율의 val 사본을 만든다. 이미 있으면 건너뛴다.

    Returns:
        (생성한 이미지 수, 건너뛴 수)
    """
    from PIL import Image, ImageEnhance

    images_out, labels_out = out_root / "images", out_root / "labels"
    images_out.mkdir(parents=True, exist_ok=True)
    labels_out.mkdir(parents=True, exist_ok=True)

    made = skipped = 0
    for stem in stems:
        src_img = src_root / "images" / f"{stem}.jpg"
        dst_img = images_out / f"{stem}.jpg"
        if dst_img.exists():
            skipped += 1
        else:
            if scale == 1.0:
                dst_img.write_bytes(src_img.read_bytes())
            else:
                im = Image.open(src_img).convert("RGB")
                ImageEnhance.Brightness(im).enhance(scale).save(dst_img, quality=92)
            made += 1

        # 밝기는 기하 불변 → 라벨 동일. 하드링크로 용량을 아낀다.
        src_lbl = src_root / "labels" / f"{stem}.txt"
        dst_lbl = labels_out / f"{stem}.txt"
        if src_lbl.exists() and not dst_lbl.exists():
            try:
                dst_lbl.hardlink_to(src_lbl)
            except OSError:
                dst_lbl.write_text(src_lbl.read_text(encoding="utf-8"), encoding="utf-8")
    return made, skipped


def write_yaml(path, dataset_path, val_rel, classes):
    path.write_text(
        "# brightness_sweep.py 가 생성한다. 평가 전용 — train 은 쓰이지 않는다.\n"
        f"path: {dataset_path}\n"
        "train: train.txt\n"
        f"val: {val_rel}/images\n"
        "names:\n"
        + "".join(f"  {i}: {c}\n" for i, c in enumerate(classes)),
        encoding="utf-8",
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="cones_v1")
    ap.add_argument("--scales", type=float, nargs="+", default=list(DEFAULT_SCALES))
    ap.add_argument("--model", action="append", default=[],
                    help="평가할 가중치 경로 (여러 번 지정 가능)")
    ap.add_argument("--label", action="append", default=[],
                    help="--model 과 같은 순서의 표시 이름")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--build-only", action="store_true", help="변형만 만들고 평가하지 않음")
    args = ap.parse_args(argv)

    if args.model and len(args.model) != len(args.label):
        raise SystemExit("--model 과 --label 의 개수가 같아야 한다.")

    root = REPO_ROOT / "data" / "training" / args.name
    val_txt = root / "val.txt"
    if not val_txt.exists():
        raise SystemExit(f"{val_txt} 가 없다. split_dataset.py 를 먼저 돌린다.")

    classes = (root / "classes.txt").read_text(encoding="utf-8").split()
    stems = read_split_list(val_txt)
    sweep_root = root / "bsweep"
    print(f"val {len(stems)}장 × 배율 {args.scales}\n")

    yamls = {}
    for scale in args.scales:
        tag = f"b{scale}"
        out = sweep_root / tag
        made, skipped = build_variant(root, out, stems, scale)
        yaml_path = sweep_root / f"{tag}.yaml"
        write_yaml(yaml_path, root, f"bsweep/{tag}", classes)
        yamls[scale] = yaml_path
        print(f"  {tag}: 생성 {made}, 기존 {skipped}  → {yaml_path.relative_to(REPO_ROOT)}")

    if args.build_only or not args.model:
        print("\n변형 생성 완료. 평가하려면 --model/--label 을 준다.")
        return 0

    from ultralytics import YOLO

    results = {}
    for weights, label in zip(args.model, args.label):
        results[label] = {}
        print(f"\n=== {label}  ({weights})")
        for scale, yaml_path in yamls.items():
            m = YOLO(weights)
            metrics = m.val(data=str(yaml_path), imgsz=args.imgsz,
                            verbose=False, plots=False, split="val")
            per_class = {}
            for i, name in enumerate(classes):
                try:
                    per_class[name] = float(metrics.box.ap50[i])
                except (IndexError, AttributeError):
                    per_class[name] = float("nan")
            results[label][scale] = {
                "mAP50": float(metrics.box.map50),
                "mAP50_95": float(metrics.box.map),
                "per_class_ap50": per_class,
            }
            print(f"  배율 {scale}: mAP50 {metrics.box.map50:.3f}  "
                  f"mAP50-95 {metrics.box.map:.3f}  "
                  + "  ".join(f"{k} {v:.3f}" for k, v in per_class.items()))

    print("\n" + "=" * 72)
    print("조도 스윕 — mAP50")
    header = f"{'배율':>6}" + "".join(f"{l:>14}" for l in results)
    print(header)
    print("-" * len(header))
    for scale in args.scales:
        row = f"{scale:>6}"
        for label in results:
            row += f"{results[label][scale]['mAP50']:>14.3f}"
        print(row)
    print("-" * len(header))
    flat = f"{'평탄도*':>6}"
    for label in results:
        vals = [results[label][s]["mAP50"] for s in args.scales]
        flat += f"{min(vals) / max(vals):>14.2f}"
    print(flat)
    print("\n* 평탄도 = min/max. 1.0 에 가까울수록 조도에 강건하다.")

    out = sweep_root / "sweep_results.json"
    out.write_text(json.dumps({
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "dataset": args.name, "imgsz": args.imgsz,
        "val_frames": len(stems), "scales": args.scales,
        "models": dict(zip(args.label, args.model)),
        "results": results,
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"\n저장: {out.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
