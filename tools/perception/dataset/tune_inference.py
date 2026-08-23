"""추론 설정을 val 세트로 스윕한다. mAP 가 아니라 **대회에서 중요한 것**으로 고른다.

    python3 tools/perception/dataset/tune_inference.py \
        --weights ../models/object_detection/v12_refined/best_ncnn_model \
        --dataset cones_v12

    # 한 축만
    python3 tools/perception/dataset/tune_inference.py ... --sweep conf
    python3 tools/perception/dataset/tune_inference.py ... --sweep iou
    python3 tools/perception/dataset/tune_inference.py ... --sweep tracks

무엇을 보나
------------
mAP 는 개발용 대리 지표다(학습 runbook §4). 여기서는 규정에 직결되는 것을 본다.

* **콘 recall (거리 구간별)** — 놓치면 충돌이다. 특히 회피 판단이 일어나는 1.7~2.8 m
* **frame 당 false positive** — 유령 콘은 불필요한 회피 → 이탈
* **신호등 recall** — 출발 판단

`--sweep tracks` 는 유령 검출이 **몇 프레임 지속되는지** 본다. 대부분 1 프레임이면
시간 필터로 지울 수 있다. 다만 짧은 정답 트랙도 같이 사라지므로 표를 보고 판단한다.
"""

import argparse
import pathlib

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
IMAGE_WIDTH, IMAGE_HEIGHT = 480, 360
FX_SIM = 201.39
CLASSES = {0: ("cone", 0.38), 1: ("traffic_light", 0.1415)}

#: 거리 구간(박스 높이 px). 위쪽이 멀다.
HEIGHT_BINS = ((12, 16), (16, 22), (22, 32), (32, 60), (60, 10 ** 6))


def load_gt(root, stem):
    rows = []
    for line in (root / "labels" / f"{stem}.txt").read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        c, x, y, w, h = line.split()
        x, y = float(x) * IMAGE_WIDTH, float(y) * IMAGE_HEIGHT
        w, h = float(w) * IMAGE_WIDTH, float(h) * IMAGE_HEIGHT
        rows.append((int(c), [x - w / 2, y - h / 2, x + w / 2, y + h / 2], h))
    return rows


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def run_frames(model, root, stems, conf, nms_iou, imgsz):
    """프레임마다 ``[(class, box, 정답과 매칭됐나), ...]`` 와 정답 히트 목록."""
    per_frame, hits = [], {c: [] for c in CLASSES}
    for stem in stems:
        gt = load_gt(root, stem)
        result = model.predict(str(root / "images" / f"{stem}.jpg"), imgsz=imgsz,
                               conf=conf, iou=nms_iou, verbose=False)[0]
        pred = [(int(c), b) for c, b in
                zip(result.boxes.cls.tolist(), result.boxes.xyxy.tolist())]
        used = set()
        for cls, box, height in gt:
            best, best_j = 0.0, -1
            for j, (pc, pb) in enumerate(pred):
                if j in used or pc != cls:
                    continue
                v = iou(box, pb)
                if v > best:
                    best, best_j = v, j
            if best >= 0.5:
                used.add(best_j)
            hits[cls].append((height, best >= 0.5))
        per_frame.append([(pc, pb, j in used) for j, (pc, pb) in enumerate(pred)])
    return per_frame, hits


def summarise(per_frame, hits):
    fp = sum(1 for tags in per_frame for *_, ok in tags if not ok)
    out = {"fp_per_frame": fp / max(len(per_frame), 1)}
    for cls, (name, _) in CLASSES.items():
        a = np.array(hits[cls]) if hits[cls] else np.zeros((0, 2))
        out[name] = a[:, 1].mean() if len(a) else float("nan")
        far = a[a[:, 0] < 20] if len(a) else a
        out[f"{name}_far"] = far[:, 1].mean() if len(far) else float("nan")
    return out


def sweep_axis(model, root, stems, imgsz, axis):
    if axis == "conf":
        values, fixed = (0.15, 0.20, 0.25, 0.30, 0.35, 0.45, 0.55), 0.50
        header = "conf"
    else:
        values, fixed = (0.30, 0.50, 0.70, 0.90), 0.30
        header = "nms_iou"
    print(f"\n{header} 스윕 ({'nms_iou' if axis == 'conf' else 'conf'}={fixed} 고정)")
    print(f"{header:>8s}{'cone R':>9s}{'먼콘 R':>9s}{'light R':>9s}{'FP/frame':>10s}")
    for v in values:
        conf, nms = (v, fixed) if axis == "conf" else (fixed, v)
        s = summarise(*run_frames(model, root, stems, conf, nms, imgsz))
        print(f"{v:8.2f}{s['cone']:9.3f}{s['cone_far']:9.3f}"
              f"{s['traffic_light']:9.3f}{s['fp_per_frame']:10.3f}")


def sweep_tracks(model, root, stems, imgsz, conf, nms_iou):
    """유령이 몇 프레임 지속되는가. 주행 중이라 프레임 간 IoU 는 쉽게 0 이 되므로
    **중심 거리**로 잇는다."""
    per_frame, _ = run_frames(model, root, sorted(stems), conf, nms_iou, imgsz)
    centre = lambda b: ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)
    tracks, active = [], []
    for tags in per_frame:
        nxt, taken = [], set()
        for pc, pb, ok in tags:
            cx, cy = centre(pb)
            best, bi = 1e9, -1
            for i, t in enumerate(active):
                if i in taken or t["cls"] != pc:
                    continue
                tx, ty = centre(t["box"])
                d = float(np.hypot(cx - tx, cy - ty))
                if d < best:
                    best, bi = d, i
            if bi >= 0 and best <= max(1.5 * (pb[2] - pb[0]), 12):
                taken.add(bi)
                t = dict(active[bi])
                t.update(box=pb, n=t["n"] + 1)
                t["tp"] += ok
                nxt.append(t)
            else:
                nxt.append({"cls": pc, "box": pb, "n": 1, "tp": int(ok)})
        tracks.extend(t for i, t in enumerate(active) if i not in taken)
        active = nxt
    tracks.extend(active)

    tp = [t for t in tracks if t["tp"] > 0]
    fp = [t for t in tracks if t["tp"] == 0]
    print(f"\n트랙 (conf={conf}, nms_iou={nms_iou}): 정답 {len(tp)}, 유령 {len(fp)}")
    for name, ts in (("정답", tp), ("유령", fp)):
        if not ts:
            continue
        lengths = np.array([t["n"] for t in ts])
        print(f"  {name} 길이 중앙값 {np.median(lengths):.0f}  평균 {lengths.mean():.1f}"
              f"  1프레임 {np.mean(lengths == 1):.1%}  최대 {lengths.max()}")
    print(f"\n{'연속 요구':>10s}{'유령 남음':>10s}{'정답 유지':>10s}")
    for k in (1, 2, 3, 4):
        print(f"{k:>10d}{sum(1 for t in fp if t['n'] >= k):>10d}"
              f"{sum(1 for t in tp if t['n'] >= k):>10d}")
    print("\n유령은 대부분 1 프레임이라 시간 필터가 잘 듣지만 짧은 정답 트랙도 같이 사라진다.")
    print("콘 시간 필터는 판제의 장애물 hold 로직과 중복될 수 있으니 협의가 먼저다.")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--dataset", default="cones_v12")
    ap.add_argument("--imgsz", type=int, default=320)
    ap.add_argument("--sweep", choices=("all", "conf", "iou", "tracks"), default="all")
    ap.add_argument("--conf", type=float, default=0.30, help="tracks 스윕에서 쓸 값")
    ap.add_argument("--nms-iou", type=float, default=0.50)
    args = ap.parse_args(argv)

    import warnings
    warnings.filterwarnings("ignore")
    from ultralytics import YOLO

    root = REPO_ROOT / "data" / "training" / args.dataset
    stems = [pathlib.Path(l.strip()).stem
             for l in (root / "val.txt").read_text(encoding="utf-8").splitlines() if l.strip()]
    model = YOLO(args.weights, task="detect")
    print(f"{args.dataset} val {len(stems)} 프레임")

    if args.sweep in ("all", "conf"):
        sweep_axis(model, root, stems, args.imgsz, "conf")
    if args.sweep in ("all", "iou"):
        sweep_axis(model, root, stems, args.imgsz, "iou")
    if args.sweep in ("all", "tracks"):
        sweep_tracks(model, root, stems, args.imgsz, args.conf, args.nms_iou)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
