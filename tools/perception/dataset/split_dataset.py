"""학습 세트를 train/val 로 나누고 ultralytics 데이터 yaml 을 만든다.

    # 기본: 세션마다 뒤쪽 20% 를 val 로
    python3 tools/perception/dataset/split_dataset.py --name cones_v1

    # 세션 하나를 통째로 val 로
    python3 tools/perception/dataset/split_dataset.py --name cones_v1 --holdout-session 20260821_124002_brightness_2.0

    # 비율만 바꿔 통계 확인 (아무것도 쓰지 않는다)
    python3 tools/perception/dataset/split_dataset.py --name cones_v1 --val-fraction 0.3 --dry-run

왜 무작위 분할을 쓰지 않나
--------------------------
데이터는 **15 fps 연속 녹화**다. 인접 프레임은 거의 같은 장면이다. 실측(같은 세션, 480×360
평균 절대차):

    간격 1 프레임 (0.07 s)   8.4 / 255
    간격 5 프레임 (0.33 s)  18.8 / 255
    간격 15 프레임 (1.0 s)  35.2 / 255
    간격 150 프레임 (10 s)  39.4 / 255

1초만 지나면 사실상 독립적인 장면이지만 **0.1초 이내는 거의 중복**이다. 프레임 단위로
무작위 분할하면 val 프레임마다 train 에 쌍둥이가 남아 **mAP 가 부풀려진다.** 모델이 일반화한
게 아니라 옆 프레임을 외운 것이기 때문이다.

그래서 **연속 시간 블록**으로 자른다. 파일명 끝의 프레임 번호가 녹화 순서이므로 세션별로
정렬한 뒤 뒤쪽 일정 비율을 통째로 val 로 뺀다. 경계에서 train 마지막 프레임과 val 첫
프레임이 인접하는 문제는 ``--gap`` 프레임을 버려서 없앤다(기본 15 = 1초).

한계
----
어떤 방식이든 **val 은 같은 트랙·같은 조도**다. 5 세션이 모두 대회 월드, 반시계, 단일 조명
조건이라 이 val 점수를 일반화 성능으로 과신하면 안 된다. 진짜 검증은 실차 프레임이다
(``docs/perception-training-runbook.md`` §5).
"""

import argparse
import json
import pathlib
import re
import sys
from datetime import datetime

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]

#: 파일명은 ``<세션명>_<6자리 프레임번호>.jpg`` 다.
FRAME_RE = re.compile(r"^(?P<session>.+)_(?P<frame>\d{6})$")

#: 15 fps 이므로 15 프레임 = 1 초. 위 실측에서 1 초면 사실상 독립적인 장면이다.
DEFAULT_GAP = 15


def parse_stem(stem):
    """``20260821_123251_brightness_0.2_000042`` → ``("20260821_...0.2", 42)``."""
    m = FRAME_RE.match(stem)
    if not m:
        raise ValueError(f"파일명에서 세션/프레임을 읽을 수 없다: {stem}")
    return m.group("session"), int(m.group("frame"))


def group_by_session(stems):
    """세션별로 프레임 번호 순으로 모은다."""
    groups = {}
    for stem in stems:
        session, frame = parse_stem(stem)
        groups.setdefault(session, []).append((frame, stem))
    return {s: [stem for _, stem in sorted(v)] for s, v in sorted(groups.items())}


def split_tail(groups, val_fraction, gap):
    """세션마다 뒤쪽 ``val_fraction`` 을 val 로, 경계 ``gap`` 프레임은 버린다.

    Returns:
        ``(train, val, dropped)`` — 각각 stem 목록.
    """
    train, val, dropped = [], [], []
    for stems in groups.values():
        n = len(stems)
        n_val = int(round(n * val_fraction))
        if n_val == 0:
            train.extend(stems)
            continue
        cut = n - n_val
        # 경계의 gap 프레임은 train 쪽 끝에서 버린다. val 을 줄이면 세션마다 val 크기가
        # 달라져 비교가 어려워진다.
        gap_start = max(cut - gap, 0)
        train.extend(stems[:gap_start])
        dropped.extend(stems[gap_start:cut])
        val.extend(stems[cut:])
    return train, val, dropped


def split_holdout(groups, holdout, gap):
    """세션 하나를 통째로 val 로 뺀다. ``gap`` 은 쓰이지 않는다(세션 간 시간이 떨어져 있다)."""
    if holdout not in groups:
        raise SystemExit(
            f"세션 '{holdout}' 이 없다. 있는 세션:\n  " + "\n  ".join(groups)
        )
    train, val = [], []
    for session, stems in groups.items():
        (val if session == holdout else train).extend(stems)
    return train, val, []


def count_boxes(labels_dir, stems, num_classes):
    """stem 목록의 클래스별 박스 수와 빈 라벨 수."""
    counts = [0] * num_classes
    empty = 0
    for stem in stems:
        path = labels_dir / f"{stem}.txt"
        lines = [l for l in path.read_text(encoding="utf-8").splitlines() if l.strip()] \
            if path.exists() else []
        if not lines:
            empty += 1
        for line in lines:
            idx = int(line.split()[0])
            if 0 <= idx < num_classes:
                counts[idx] += 1
    return counts, empty


def check_class_balance(classes, stats, n_train, n_val, tolerance=0.5):
    """분할이 클래스를 한쪽으로 몰아넣었는지 본다.

    왜 필요한가: 이 트랙은 신호등이 출발선에만 있어서 랩 후반에만 보인다(전체 신호등 박스의
    72%가 마지막 20% 구간). 그래서 "세션마다 뒤쪽 20%" 같은 자연스러운 분할이 **신호등의
    72%를 val 로 보내고 train 에는 28%만 남긴다.** 프레임 수만 보면 8:2 로 맞아 보여서
    눈치채기 어렵다.

    프레임 비율로 기대되는 박스 수와 실제를 비교해, ``tolerance`` 배 미만이면 경고한다.
    """
    total_frames = n_train + n_val
    if not total_frames:
        return []
    out = []
    for i, name in enumerate(classes):
        train_boxes, val_boxes = stats["train"][i], stats["val"][i]
        total = train_boxes + val_boxes
        if total == 0:
            out.append(f"'{name}' 박스가 train·val 어디에도 없다.")
            continue
        for label, boxes, n in (("train", train_boxes, n_train), ("val", val_boxes, n_val)):
            expected = total * (n / total_frames)
            if expected > 0 and boxes < expected * tolerance:
                out.append(
                    f"'{name}' 이 {label} 에 치우쳐 적다 — {boxes}개 (프레임 비율 기준 기대 "
                    f"{expected:.0f}개, {boxes / expected:.0%}). 이 클래스가 트랙의 특정 "
                    f"구간에만 있어 시간 블록 분할이 한쪽으로 몰았을 수 있다. "
                    f"--holdout-session 으로 랩 단위 분할을 검토한다."
                )
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default="cones_v1",
                    help="data/training/<name> (기본 cones_v1)")
    ap.add_argument("--val-fraction", type=float, default=0.2,
                    help="세션마다 뒤쪽 몇 %%를 val 로 (기본 0.2)")
    ap.add_argument("--holdout-session", default=None,
                    help="이 세션을 통째로 val 로. 지정하면 --val-fraction 무시")
    ap.add_argument("--gap", type=int, default=DEFAULT_GAP,
                    help=f"train/val 경계에서 버릴 프레임 수 (기본 {DEFAULT_GAP} = 1초)")
    ap.add_argument("--dry-run", action="store_true", help="통계만 출력, 파일 쓰지 않음")
    args = ap.parse_args(argv)

    root = REPO_ROOT / "data" / "training" / args.name
    images, labels = root / "images", root / "labels"
    if not images.is_dir():
        raise SystemExit(f"{images} 가 없다. filter_labels.py 를 먼저 돌렸는지 확인.")

    classes = (root / "classes.txt").read_text(encoding="utf-8").split()
    stems = sorted(p.stem for p in images.glob("*.jpg"))
    if not stems:
        raise SystemExit(f"{images} 에 jpg 가 없다.")

    groups = group_by_session(stems)
    if args.holdout_session:
        train, val, dropped = split_holdout(groups, args.holdout_session, args.gap)
        mode = f"holdout session={args.holdout_session}"
    else:
        if not 0.0 < args.val_fraction < 1.0:
            raise SystemExit("--val-fraction 은 0 과 1 사이여야 한다.")
        train, val, dropped = split_tail(groups, args.val_fraction, args.gap)
        mode = f"tail {args.val_fraction:.0%} per session, gap {args.gap}"

    print(f"데이터셋 : {root.relative_to(REPO_ROOT)}")
    print(f"클래스   : {', '.join(classes)}")
    print(f"분할     : {mode}\n")
    print(f"{'세션':38s} {'전체':>6s} {'train':>6s} {'val':>6s}")
    for session, session_stems in groups.items():
        s = set(session_stems)
        print(f"{session:38s} {len(session_stems):6d} "
              f"{len(s & set(train)):6d} {len(s & set(val)):6d}")
    print(f"{'합계':38s} {len(stems):6d} {len(train):6d} {len(val):6d}")
    if dropped:
        print(f"{'경계 버림':38s} {len(dropped):6d}")

    print()
    stats = {}
    for label, subset in (("train", train), ("val", val)):
        counts, empty = count_boxes(labels, subset, len(classes))
        stats[label] = counts
        detail = ", ".join(f"{c} {n}" for c, n in zip(classes, counts))
        pct = empty / len(subset) * 100 if subset else 0.0
        print(f"{label:5s} {len(subset):5d}장 | {detail} | 배경만 {empty}장 ({pct:.1f}%)")

    warnings = check_class_balance(classes, stats, len(train), len(val))
    if warnings:
        print()
        for w in warnings:
            print(f"경고: {w}")

    if args.dry_run:
        print("\n--dry-run: 아무것도 쓰지 않았다.")
        return 0

    # ultralytics 는 txt 안의 './' 접두를 txt 위치 기준으로 풀어준다(data/base.py:173).
    # 절대경로를 쓰면 레포를 옮기면 깨지므로 상대경로로 쓴다.
    for label, subset in (("train", train), ("val", val)):
        (root / f"{label}.txt").write_text(
            "".join(f"./images/{stem}.jpg\n" for stem in subset), encoding="utf-8"
        )

    yaml_path = root / "amet.yaml"
    yaml_path.write_text(
        "# split_dataset.py 가 생성한다. 직접 고치지 말고 스크립트를 다시 돌린다.\n"
        f"path: {root}\n"
        "train: train.txt\n"
        "val: val.txt\n"
        "names:\n"
        + "".join(f"  {i}: {c}\n" for i, c in enumerate(classes)),
        encoding="utf-8",
    )

    (root / "split_report.json").write_text(json.dumps({
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "mode": mode,
        "val_fraction": None if args.holdout_session else args.val_fraction,
        "holdout_session": args.holdout_session,
        "gap": args.gap,
        "counts": {"total": len(stems), "train": len(train),
                   "val": len(val), "dropped_boundary": len(dropped)},
        "sessions": {s: len(v) for s, v in groups.items()},
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print(f"\n생성: {yaml_path.relative_to(REPO_ROOT)}, train.txt, val.txt, split_report.json")
    print(f"\n학습:\n  yolo detect train model=yolo26n.pt data={yaml_path} imgsz=320 epochs=100")
    return 0


if __name__ == "__main__":
    sys.exit(main())
