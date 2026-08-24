"""`bev.py` 의 색 임계를 프레임으로 다시 잡는다. 실차 첫날용.

    # 현재 임계로 마스크를 그려 눈으로 본다
    python3 tools/perception/opencv/tune_bev_thresholds.py preview \
        --bag data/sessions/<세션>/bag --out /tmp/bev_preview.jpg

    # 축별로 쓸어 본다
    python3 tools/perception/opencv/tune_bev_thresholds.py sweep --bag ... --target road
    python3 tools/perception/opencv/tune_bev_thresholds.py sweep --bag ... --target yellow

    # 지금 값 확인
    python3 tools/perception/opencv/tune_bev_thresholds.py show

왜 필요한가
------------
`bev.py` 의 도로 마스크는 **BGR inRange** 다(`ROAD_R/G/B_LOW/HIGH`). BGR 은 조도·화이트
밸런스에 가장 취약한 표현인데, 실차 카메라는 **IR-cut 이 없고 AWB 가 켜져 있다** — 색이
시간가변으로 틀어진다. 시뮬에서 맞춘 값이 실차에서 맞을 이유가 없다.

**대회 첫날 아침에 10 분 안에 다시 잡는 것이 목표다.** GUI 트랙바는 VNC·SSH 에서 느리고
기록도 안 남아서, 여기서는 **표와 그림**으로 낸다 — 신호등 HSV 를 그렇게 잡았고 한 번에
답이 나왔다(학습 runbook §21).

정답 없이 어떻게 점수를 매기나
------------------------------
실차에는 정답 마스크가 없다. 정답 없이도 믿을 수 있는 세 가지를 본다.

* **seed 도달률** — 차 바로 앞(화면 하단 중앙)이 도로로 잡히는 프레임 비율.
  여기가 비면 그 프레임은 주행 불가로 판정된다. **가장 중요하다**
* **연결 면적** — 도로가 한 덩어리로 이어지는가. 조각나면 경계가 튄다
* **변동(변동계수)** — 같은 주행에서 면적이 출렁이면 임계가 경계에 걸쳐 있다는 뜻이다

셋이 모두 좋은 구간이 **넓으면** 그 가운데를 고른다. 좁으면 그 임계는 실차에서 위험하다 —
값 하나를 맞히는 것보다 **여유 있는 구간을 찾는 것**이 목적이다.
"""

import argparse
import json
import pathlib
import sys

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "tools" / "perception" / "dataset"))

BEV_PATH = REPO_ROOT / "src/amet_perception/amet_perception/opencv/bev.py"

#: 차 바로 앞 도로. `bev.py` 의 ROAD_SEED_* 비율과 같은 뜻이다.
SEED_X = (0.25, 0.75)
SEED_Y = (0.82, 1.00)
#: seed 영역이 이 비율 이상 도로로 잡혀야 "도달" 로 센다.
SEED_HIT_RATIO = 0.30

INT_KEYS = ("ROAD_R_LOW", "ROAD_R_HIGH", "ROAD_G_LOW", "ROAD_G_HIGH",
            "ROAD_B_LOW", "ROAD_B_HIGH", "ROAD_MIN_COMPONENT_AREA")
ARRAY_KEYS = ("YELLOW_LOW", "YELLOW_HIGH", "DISTANT_YELLOW_LOW", "DISTANT_YELLOW_HIGH")


def read_bev_constants():
    """`bev.py` 에서 임계를 읽는다.

    import 하지 않고 파싱한다 — `bev.py` 는 최상단에서 rclpy·cv2 를 가져오는데
    이 도구는 ROS 없이도 돌아야 한다.
    """
    text = BEV_PATH.read_text(encoding="utf-8")
    out = {}
    for line in text.splitlines():
        s = line.strip()
        for key in INT_KEYS:
            if s.startswith(key + " ="):
                out[key] = int(s.split("=")[1].split("#")[0].strip())
    for name in ARRAY_KEYS:
        i = text.find(name + " = np.array(")
        if i < 0:
            continue
        body = text[text.find("[", i) + 1:text.find("]", i)]
        out[name] = [int(v) for v in body.split(",")]
    missing = [k for k in INT_KEYS if k not in out]
    if missing:
        raise SystemExit(f"bev.py 에서 못 읽은 상수: {missing} — 이름이 바뀌었는지 확인")
    return out


def load_frames(bag=None, folder=None, count=12):
    """bag 또는 폴더에서 고르게 뽑는다. ROS 없이 읽는다(bag_reader)."""
    import cv2

    if folder:
        paths = sorted(pathlib.Path(folder).glob("*.jpg"))
        if not paths:
            raise SystemExit(f"{folder} 에 jpg 가 없다")
        idx = np.linspace(0, len(paths) - 1, min(count, len(paths))).astype(int)
        return [cv2.imread(str(paths[i])) for i in idx]

    from bag_reader import open_bag

    raw = []
    with open_bag(pathlib.Path(bag)) as b:
        for _, msg, _ in b.messages(["/camera/image_raw/compressed"]):
            raw.append(bytes(msg.data))
    if not raw:
        raise SystemExit("bag 에 카메라 프레임이 없다")
    idx = np.linspace(0, len(raw) - 1, min(count, len(raw))).astype(int)
    return [cv2.imdecode(np.frombuffer(raw[i], np.uint8), cv2.IMREAD_COLOR) for i in idx]


def road_mask(frame, c):
    import cv2

    lo = np.array([c["ROAD_B_LOW"], c["ROAD_G_LOW"], c["ROAD_R_LOW"]], np.uint8)
    hi = np.array([c["ROAD_B_HIGH"], c["ROAD_G_HIGH"], c["ROAD_R_HIGH"]], np.uint8)
    return cv2.inRange(frame, lo, hi)


def yellow_mask(frame, c):
    import cv2

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array(c["YELLOW_LOW"], np.uint8),
                       np.array(c["YELLOW_HIGH"], np.uint8))


def score(frames, masks, min_area):
    """``{seed_reach, area_median, area_cv}``. 정답 없이 매길 수 있는 것들이다."""
    import cv2

    reach, areas = 0, []
    for m in masks:
        h, w = m.shape
        n, lab, stats, _ = cv2.connectedComponentsWithStats(m, 8)
        big = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= min_area]
        if not big:
            areas.append(0.0)
            continue
        y0, y1 = int(h * SEED_Y[0]), int(h * SEED_Y[1])
        x0, x1 = int(w * SEED_X[0]), int(w * SEED_X[1])
        seed = lab[y0:y1, x0:x1]
        best, best_hit = None, 0
        for i in big:
            hit = int((seed == i).sum())
            if hit > best_hit:
                best, best_hit = i, hit
        if best is not None and best_hit / max((y1 - y0) * (x1 - x0), 1) >= SEED_HIT_RATIO:
            reach += 1
            areas.append(stats[best, cv2.CC_STAT_AREA] / (h * w))
        else:
            areas.append(0.0)
    a = np.array(areas)
    return {"seed_reach": reach / max(len(frames), 1),
            "area_median": float(np.median(a)),
            "area_cv": float(np.std(a) / np.mean(a)) if a.mean() > 0 else float("inf")}


def cmd_preview(args, c):
    import cv2

    frames = load_frames(args.bag, args.folder, args.count)
    tiles = []
    for f in frames:
        rm, ym = road_mask(f, c), yellow_mask(f, c)
        vis = f.copy()
        vis[rm > 0] = (0.45 * vis[rm > 0] + 0.55 * np.array([255, 0, 0])).astype(np.uint8)
        vis[ym > 0] = (0.35 * vis[ym > 0] + 0.65 * np.array([0, 255, 255])).astype(np.uint8)
        tiles.append(vis)
    cols = min(4, len(tiles))
    rows = (len(tiles) + cols - 1) // cols
    h, w = tiles[0].shape[:2]
    sheet = np.zeros((rows * h, cols * w, 3), np.uint8)
    for i, t in enumerate(tiles):
        sheet[(i // cols) * h:(i // cols + 1) * h, (i % cols) * w:(i % cols + 1) * w] = t
    cv2.imwrite(args.out, sheet)
    s = score(frames, [road_mask(f, c) for f in frames], c["ROAD_MIN_COMPONENT_AREA"])
    print(f"현재 임계: seed 도달 {s['seed_reach']:.0%}  면적 중앙 {s['area_median']:.3f}  "
          f"변동 {s['area_cv']:.2f}")
    print(f"파랑=도로  노랑=중앙선   저장: {args.out}")


#: 축과 훑을 값. 도로는 BGR, 노랑은 HSV 의 어느 성분인지 함께 적는다.
ROAD_AXES = (("ROAD_G_HIGH", range(55, 136, 15)),
             ("ROAD_G_LOW", range(0, 46, 15)),
             ("ROAD_R_HIGH", range(80, 181, 25)),
             ("ROAD_B_HIGH", range(80, 181, 25)))
YELLOW_AXES = ((("YELLOW_HIGH", 0), range(12, 49, 6)),
               (("YELLOW_LOW", 1), range(40, 141, 25)),
               (("YELLOW_LOW", 2), range(50, 151, 25)))


def cmd_sweep(args, c):
    frames = load_frames(args.bag, args.folder, args.count)
    print(f"프레임 {len(frames)}장 · 대상 {args.target}")
    print("좋은 값 하나가 아니라 **좋은 구간이 넓은지**를 본다.\n")
    axes = ROAD_AXES if args.target == "road" else YELLOW_AXES
    make = road_mask if args.target == "road" else yellow_mask
    for axis, values in axes:
        label = axis if isinstance(axis, str) else f"{axis[0]}[{'HSV'[axis[1]]}]"
        cur = c[axis] if isinstance(axis, str) else c[axis[0]][axis[1]]
        print(f"{label:>20s}{'seed 도달':>11s}{'면적 중앙':>11s}{'변동':>8s}")
        for v in values:
            trial = {k: (list(x) if isinstance(x, list) else x) for k, x in c.items()}
            if isinstance(axis, str):
                trial[axis] = v
            else:
                trial[axis[0]][axis[1]] = v
            s = score(frames, [make(f, trial) for f in frames], c["ROAD_MIN_COMPONENT_AREA"])
            print(f"{v:20d}{s['seed_reach']:11.0%}{s['area_median']:11.3f}"
                  f"{s['area_cv']:8.2f}{'  ←현재' if v == cur else ''}")
        print()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=("preview", "sweep", "show"))
    ap.add_argument("--bag")
    ap.add_argument("--folder", help="jpg 폴더 (bag 대신)")
    ap.add_argument("--count", type=int, default=12)
    ap.add_argument("--target", choices=("road", "yellow"), default="road")
    ap.add_argument("--out", default="/tmp/bev_preview.jpg")
    args = ap.parse_args(argv)

    c = read_bev_constants()
    if args.command == "show":
        print(json.dumps(c, indent=2, ensure_ascii=False))
        return 0
    if not (args.bag or args.folder):
        raise SystemExit("--bag 또는 --folder 가 필요하다")
    (cmd_preview if args.command == "preview" else cmd_sweep)(args, c)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
