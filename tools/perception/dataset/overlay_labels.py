"""S4: 생성된 YOLO 라벨을 이미지 위에 그려서 눈으로 검증한다.

    python3 tools/perception/dataset/overlay_labels.py <dataset 디렉터리>

``generate_labels.py`` 가 만든 ``images/``+``labels/``+``classes.txt`` 를 읽어,
각 이미지에 bbox 를 그린 결과를 ``<dataset>/overlays/`` 에 저장한다. VNC/rqt 같은
실시간 화면 도구를 거치지 않고 **정적 파일로 남기므로**, 파일 탐색기(VSCode 등)에서
그냥 열어보면 된다.

전체를 다 그리면 수백~수천 장이 될 수 있어 기본적으로 ``--limit`` 장만, 세션 전체에서
고르게 간격을 두고 뽑는다(맨 앞부분만 보고 판단하면 왜곡되므로).
"""

import argparse
from pathlib import Path

import cv2

# BGR
CLASS_COLORS = {
    "cone": (0, 140, 255),
    "traffic_light": (60, 200, 60),
}
DEFAULT_COLOR = (0, 0, 255)


def load_classes(dataset_dir):
    classes_path = dataset_dir / "classes.txt"
    if not classes_path.exists():
        raise SystemExit(f"classes.txt 가 없다: {classes_path}")
    return classes_path.read_text(encoding="utf-8").splitlines()


def load_yolo_labels(label_path):
    """``[(class_id, x_center, y_center, width, height), ...]`` (모두 0~1 정규화)."""
    if not label_path.exists():
        return []
    boxes = []
    for line in label_path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        parts = line.split()
        class_id = int(parts[0])
        x, y, w, h = (float(v) for v in parts[1:5])
        boxes.append((class_id, x, y, w, h))
    return boxes


def draw_overlay(image, boxes, class_names):
    height, width = image.shape[:2]
    out = image.copy()
    for class_id, x, y, w, h in boxes:
        name = class_names[class_id] if 0 <= class_id < len(class_names) else str(class_id)
        color = CLASS_COLORS.get(name, DEFAULT_COLOR)
        u_min = int((x - w / 2) * width)
        v_min = int((y - h / 2) * height)
        u_max = int((x + w / 2) * width)
        v_max = int((y + h / 2) * height)
        cv2.rectangle(out, (u_min, v_min), (u_max, v_max), color, 2)
        cv2.putText(
            out, name, (u_min, max(v_min - 5, 12)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA,
        )
    return out


def pick_sample(image_files, limit):
    """세션 전체에서 고르게 ``limit`` 장을 뽑는다 (라벨 없는 프레임 포함해서 볼 수 있게)."""
    if limit <= 0 or len(image_files) <= limit:
        return image_files
    step = len(image_files) / limit
    return [image_files[int(i * step)] for i in range(limit)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", help="generate_labels.py 의 출력 디렉터리 (images/, labels/ 포함)")
    parser.add_argument("--output", help="오버레이 저장 위치 (기본: <dataset>/overlays)")
    parser.add_argument("--limit", type=int, default=20, help="그릴 이미지 수 (기본 20, 0=전체)")
    args = parser.parse_args()

    dataset_dir = Path(args.dataset).expanduser()
    images_dir = dataset_dir / "images"
    labels_dir = dataset_dir / "labels"
    if not images_dir.exists() or not labels_dir.exists():
        raise SystemExit(f"images/, labels/ 를 찾을 수 없다: {dataset_dir}")

    class_names = load_classes(dataset_dir)
    output_dir = Path(args.output).expanduser() if args.output else dataset_dir / "overlays"
    output_dir.mkdir(parents=True, exist_ok=True)

    image_files = sorted(images_dir.iterdir())
    sample = pick_sample(image_files, args.limit)

    boxes_drawn = 0
    empty_frames = 0
    for image_path in sample:
        image = cv2.imread(str(image_path))
        if image is None:
            print(f"경고: 디코딩 실패, 건너뜀 — {image_path.name}")
            continue
        boxes = load_yolo_labels(labels_dir / f"{image_path.stem}.txt")
        if not boxes:
            empty_frames += 1
        boxes_drawn += len(boxes)
        overlay = draw_overlay(image, boxes, class_names)
        cv2.imwrite(str(output_dir / image_path.name), overlay)

    print(f"{len(sample)}장 처리 (전체 {len(image_files)}장 중), 박스 {boxes_drawn}개, "
          f"물체 없는 프레임 {empty_frames}장")
    print(f"저장 위치: {output_dir}")
    print("VSCode 파일 탐색기에서 그 폴더를 열어 이미지를 클릭하면 미리보기로 바로 확인할 수 있다.")


if __name__ == "__main__":
    main()
