"""여러 세션의 ``dataset/``(images+labels)을 하나의 YOLO 학습셋으로 합친다.

    python3 tools/perception/dataset/build_yolo_dataset.py <세션1>/dataset <세션2>/dataset ... \\
        --output <출력 디렉터리> [--val-fraction 0.2]

``generate_labels.py``는 세션(=bag 하나)마다 따로 ``images/``+``labels/``를 만든다.
학습하려면 이걸 하나로 합쳐야 하는데, 이때 프레임을 무작위로 섞지 않고
**세션 단위로** train/val 을 나눈다 — 같은 주행의 인접 프레임이 train 과 val 에
동시에 들어가면 사실상 정답을 미리 보고 검증하는 셈이라 데이터 누수가 된다
(``docs/perception-workflow.md`` 의 데이터 split 규칙).

출력
----
``<output>/images/train/``, ``<output>/images/val/``,
``<output>/labels/train/``, ``<output>/labels/val/`` — 원본을 복사(하드링크 시도,
실패하면 복사)해서 넣는다. ``<output>/data.yaml`` — ultralytics 가 바로 읽는 형식.
"""

import argparse
import random
import shutil
from pathlib import Path

import yaml


def load_classes(dataset_dir):
    path = dataset_dir / "classes.txt"
    if not path.exists():
        raise SystemExit(f"classes.txt 가 없다: {path}")
    return path.read_text(encoding="utf-8").splitlines()


def link_or_copy(src, dst):
    """가능하면 하드링크(빠르고 용량 절약), 안 되면(다른 파일시스템 등) 복사."""
    try:
        dst.hardlink_to(src)
    except (OSError, AttributeError, NotImplementedError):
        shutil.copy2(src, dst)


def split_sessions(dataset_dirs, val_fraction, seed):
    sessions = list(dataset_dirs)
    rng = random.Random(seed)
    rng.shuffle(sessions)
    val_count = max(1, round(len(sessions) * val_fraction)) if len(sessions) > 1 else 0
    val_sessions = set(sessions[:val_count])
    return {d: ("val" if d in val_sessions else "train") for d in dataset_dirs}


def build(dataset_dirs, output_dir, val_fraction, seed):
    dataset_dirs = [Path(d).expanduser() for d in dataset_dirs]
    for d in dataset_dirs:
        if not (d / "images").exists() or not (d / "labels").exists():
            raise SystemExit(f"images/, labels/ 가 없다 (generate_labels.py 출력이 맞는지 확인): {d}")

    class_names = load_classes(dataset_dirs[0])
    for d in dataset_dirs[1:]:
        other = load_classes(d)
        if other != class_names:
            raise SystemExit(
                f"classes.txt 가 세션마다 다르다: {dataset_dirs[0]}={class_names} vs {d}={other}"
            )

    assignment = split_sessions(dataset_dirs, val_fraction, seed)

    counts = {"train": 0, "val": 0}
    for dataset_dir, split in assignment.items():
        images_out = output_dir / "images" / split
        labels_out = output_dir / "labels" / split
        images_out.mkdir(parents=True, exist_ok=True)
        labels_out.mkdir(parents=True, exist_ok=True)

        for image_path in sorted((dataset_dir / "images").iterdir()):
            label_path = dataset_dir / "labels" / f"{image_path.stem}.txt"
            if not label_path.exists():
                continue
            link_or_copy(image_path, images_out / image_path.name)
            link_or_copy(label_path, labels_out / label_path.name)
            counts[split] += 1

        print(f"{dataset_dir.parent.name if dataset_dir.name == 'dataset' else dataset_dir.name}"
              f" -> {split} ({sum(1 for _ in (dataset_dir / 'images').iterdir())}장)")

    data_yaml = {
        "path": str(output_dir.resolve()),
        "train": "images/train",
        "val": "images/val" if counts["val"] else "images/train",
        "names": {i: name for i, name in enumerate(class_names)},
    }
    with open(output_dir / "data.yaml", "w", encoding="utf-8") as f:
        yaml.safe_dump(data_yaml, f, allow_unicode=True, sort_keys=False)

    print(f"\ntrain {counts['train']}장 / val {counts['val']}장")
    print(f"저장 위치: {output_dir}")
    print(f"학습: yolo detect train model=yolo26n.pt data={output_dir / 'data.yaml'} imgsz=320 epochs=100")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("datasets", nargs="+", help="generate_labels.py 의 출력 디렉터리들 (세션별 dataset/)")
    parser.add_argument("--output", required=True, help="합쳐진 학습셋을 저장할 디렉터리")
    parser.add_argument("--val-fraction", type=float, default=0.2, help="val 로 뺄 세션 비율 (기본 0.2)")
    parser.add_argument("--seed", type=int, default=42, help="세션 분배 난수 시드 (기본 42, 재현 가능하게 고정)")
    args = parser.parse_args()

    build(args.datasets, Path(args.output).expanduser(), args.val_fraction, args.seed)


if __name__ == "__main__":
    main()
