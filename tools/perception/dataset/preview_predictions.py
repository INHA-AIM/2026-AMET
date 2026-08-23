"""학습한 모델의 예측을 정답과 겹쳐 크게 그린다.

    python3 tools/perception/dataset/preview_predictions.py \
        --weights ../runs/v9_aug/weights/best.pt --dataset cones_v9

    # 거리 구간별 recall 표만
    python3 tools/perception/dataset/preview_predictions.py \
        --weights ../runs/v9_aug/weights/best.pt --dataset cones_v9 --metrics-only

왜 ultralytics 의 ``train_batch*.jpg`` 로는 부족한가
--------------------------------------------------
그 그림은 **증강이 적용된 학습 입력**이다. mosaic 로 4 장이 한 칸에 붙고, 밝기·색상이
무작위로 바뀌고, 잘리고 옮겨져 있다. "모델이 무엇을 보며 배우는가"를 확인하는 용도이지
**성능을 보는 용도가 아니다.** 성능은 증강 없는 val 이미지에 예측을 그려서 봐야 한다.

    초록 = 정답 라벨      빨강 = 모델 예측 (+ confidence)

거리 구간별 recall
------------------
대회에서 중요한 것은 mAP 가 아니라 **어느 거리까지 놓치지 않는가**다. 박스 높이로 거리를
환산해 구간별 recall 을 함께 낸다(``--metrics-only``).
"""

import argparse
import pathlib
import random
import warnings

warnings.filterwarnings("ignore")

import numpy as np
from PIL import Image, ImageDraw

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
IMAGE_WIDTH, IMAGE_HEIGHT = 480, 360
FX_SIM = 201.39

#: 클래스 id -> (이름, 실제 높이 m). 거리 환산에 쓴다.
CLASSES = {0: ("cone", 0.38), 1: ("traffic_light", 0.1415)}

#: 박스 높이 구간 (px). 거리와 반비례한다.
HEIGHT_BINS = ((0, 12), (12, 16), (16, 22), (22, 32), (32, 60), (60, 10 ** 6))


def read_labels(path):
    out = []
    if not path.exists():
        return out
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        c, x, y, w, h = line.split()
        out.append((int(c), float(x) * IMAGE_WIDTH, float(y) * IMAGE_HEIGHT,
                    float(w) * IMAGE_WIDTH, float(h) * IMAGE_HEIGHT))
    return out


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / union if union > 0 else 0.0


def recall_by_distance(model, root, stems, imgsz, conf):
    """``{class_id: [(박스높이, 맞췄나), ...]}`` 와 false positive 수."""
    hits = {c: [] for c in CLASSES}
    false_positives = predictions = 0
    for stem in stems:
        gt = read_labels(root / "labels" / f"{stem}.txt")
        result = model.predict(str(root / "images" / f"{stem}.jpg"),
                               imgsz=imgsz, conf=conf, verbose=False)[0]
        pred = [(int(c), b) for c, b in
                zip(result.boxes.cls.tolist(), result.boxes.xyxy.tolist())]
        predictions += len(pred)
        used = set()
        for c, x, y, w, h in gt:
            box = [x - w / 2, y - h / 2, x + w / 2, y + h / 2]
            best, best_j = 0.0, -1
            for j, (pc, pbox) in enumerate(pred):
                if j in used or pc != c:
                    continue
                v = iou(box, pbox)
                if v > best:
                    best, best_j = v, j
            if best >= 0.5:
                used.add(best_j)
            hits.setdefault(c, []).append((h, best >= 0.5))
        false_positives += len(pred) - len(used)
    return hits, false_positives, predictions


def print_metrics(hits, false_positives, predictions):
    for c, (name, real_h) in CLASSES.items():
        rows = np.array(hits.get(c) or [])
        if not len(rows):
            continue
        print(f"\n{name}  전체 recall {rows[:, 1].mean():.3f}  (n={len(rows)})")
        print(f"  {'박스높이':>13s}{'추정거리':>10s}{'n':>6s}{'recall':>9s}")
        for lo, hi in HEIGHT_BINS:
            s = rows[(rows[:, 0] >= lo) & (rows[:, 0] < hi)]
            if len(s) < 3:
                continue
            mid = (lo + min(hi, 200)) / 2
            print(f"  {lo:5.0f}~{hi if hi < 10**6 else 999:4.0f}px"
                  f"{FX_SIM * real_h / max(mid, 1):9.2f}m{len(s):6d}{s[:, 1].mean():9.3f}")
    if predictions:
        print(f"\n예측 {predictions}개 중 정답과 안 맞은 것(false positive) "
              f"{false_positives}개 = {false_positives / predictions:.1%}")


def draw_sheet(model, root, stems, out_path, imgsz, conf, scale, cols):
    tiles = []
    for stem in stems:
        im = Image.open(root / "images" / f"{stem}.jpg").convert("RGB")
        im = im.resize((IMAGE_WIDTH * scale, IMAGE_HEIGHT * scale), Image.LANCZOS)
        d = ImageDraw.Draw(im)
        for _, x, y, w, h in read_labels(root / "labels" / f"{stem}.txt"):
            d.rectangle([(x - w / 2) * scale, (y - h / 2) * scale,
                         (x + w / 2) * scale, (y + h / 2) * scale],
                        outline=(0, 230, 0), width=2)
        result = model.predict(str(root / "images" / f"{stem}.jpg"),
                               imgsz=imgsz, conf=conf, verbose=False)[0]
        for cls, cf, b in zip(result.boxes.cls.tolist(), result.boxes.conf.tolist(),
                              result.boxes.xyxy.tolist()):
            d.rectangle([b[0] * scale, b[1] * scale, b[2] * scale, b[3] * scale],
                        outline=(255, 80, 80), width=2)
            d.text((b[0] * scale, b[1] * scale - 13),
                   f"{CLASSES[int(cls)][0]} {cf:.2f}", fill=(255, 180, 80))
        d.text((8, 8), stem[-30:], fill=(255, 255, 0))
        tiles.append(im)
    rows = (len(tiles) + cols - 1) // cols
    sheet = Image.new("RGB", (IMAGE_WIDTH * scale * cols, IMAGE_HEIGHT * scale * rows), "black")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % cols) * IMAGE_WIDTH * scale, (i // cols) * IMAGE_HEIGHT * scale))
    sheet.save(out_path, quality=92)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--dataset", default="cones_v9", help="data/training/<이름>")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--count", type=int, default=6, help="그릴 장 수")
    ap.add_argument("--cols", type=int, default=2)
    ap.add_argument("--scale", type=int, default=2, help="확대 배율")
    ap.add_argument("--sample", type=int, default=0,
                    help="recall 계산에 쓸 프레임 수 (0=val 전체)")
    ap.add_argument("--metrics-only", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args(argv)

    from ultralytics import YOLO

    root = REPO_ROOT / "data" / "training" / args.dataset
    stems = [pathlib.Path(l.strip()).stem
             for l in (root / "val.txt").read_text(encoding="utf-8").splitlines() if l.strip()]
    model = YOLO(args.weights)

    subset = stems
    if args.sample and args.sample < len(stems):
        random.seed(0)
        subset = random.sample(stems, args.sample)
    hits, fps, npred = recall_by_distance(model, root, subset, args.imgsz, args.conf)
    print_metrics(hits, fps, npred)

    if args.metrics_only:
        return 0

    # 물체가 있는 프레임을 가장 큰 박스 크기순으로 정렬해 거리 스펙트럼을 고르게 뽑는다.
    sized = []
    for s in stems:
        labels = read_labels(root / "labels" / f"{s}.txt")
        if labels:
            sized.append((s, max(h for *_, h in labels)))
    sized.sort(key=lambda t: t[1])
    picks = [sized[min(int(len(sized) * f), len(sized) - 1)][0]
             for f in np.linspace(0.05, 0.97, args.count)]

    out = pathlib.Path(args.out) if args.out else root / "prediction_preview.jpg"
    draw_sheet(model, root, picks, out, args.imgsz, args.conf, args.scale, args.cols)
    print(f"\n초록 = 정답, 빨강 = 예측(+confidence)")
    print(f"저장: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
