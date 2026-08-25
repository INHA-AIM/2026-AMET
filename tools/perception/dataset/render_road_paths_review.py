#!/usr/bin/env python3
"""road Sem 이 내는 실차용 3개 경로를 **눈으로 확인**할 수 있게 그린다.

    python3 tools/perception/dataset/render_road_paths_review.py \
        --bag data/sessions/20260825_171345/bag \
        --model models/road_segmentation/real_mix_v1/best_ncnn_model \
        --out /tmp/road_paths

왜 필요한가
-----------
`score_road_sem_run.py` 와 유효율 수치는 **자기 진단**이다. 경로가 통째로 엉뚱한
곳에 있어도 "유효"로 나올 수 있다. 그걸 잡는 방법은 보는 것뿐이다.

무엇을 그리나
-------------
왼쪽: 원본 프레임 + road 마스크
오른쪽: BEV. **창을 판제 격자보다 넓게** 잡는다 — 경로가 ±0.5 m 를 넘는 구간이
많아서(실차 실측 36%) 판제 창으로 그리면 보고 싶은 부분이 잘려 나간다.

    흰색   외곽 경계 left / right
    노랑   center (전체 차로 중심)
    노랑   공유 중심 경로, 흰색 road 좌·우 외곽선
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[2] / "src" / "amet_perception"))

from bag_reader import open_bag  # noqa: E402

#: 검토용 BEV 창. 판제 격자(±0.5 m)보다 넓다 — 그 밖의 경로도 봐야 하기 때문이다.
VIEW_X = (0.0, 2.4)
VIEW_Y = (-1.3, 1.3)
VIEW_RES = 0.006

COLOURS = {
    "left": (255, 255, 255),
    "right": (255, 255, 255),
    "center": (0, 230, 255),
}


#: 이 각도에서 벗어난 bag 은 **BEV 평가에 쓰면 안 된다.**
#: 2026-08-25 수집분 중 142020 / 142259 / 142506 세 세션이 틸트 0 도로 찍혔다.
#: 카메라가 정면을 보면 지면 투영이 통째로 다른 기하가 되므로, 그 bag 으로 보정을
#: 맞추면 틀린 값에 맞추게 된다.
EXPECTED_TILT_DOWN_DEG = 15.0
TILT_TOLERANCE_DEG = 1.5


def measured_tilt_down_deg(bag_path):
    """bag 의 ``/joint_states`` 에서 **실제** 카메라 하향각을 읽는다 [deg].

    meta.json 을 믿지 않는다 — 설정값이지 실측이 아니고, 비어 있는 세션도 있다.
    """
    import statistics
    values = []
    with open_bag(str(bag_path)) as bag:
        if "/joint_states" not in bag.types:
            return None
        for index, (_topic, message, _ns) in enumerate(bag.messages(["/joint_states"])):
            names = list(message.name)
            if "camera_tilt_joint" in names:
                values.append(message.position[names.index("camera_tilt_joint")])
            if len(values) >= 400:
                break
    if not values:
        return None
    return abs(math.degrees(statistics.median(values)))


def build_review_bev_map(bev):
    """검토용 BEV 격자 -> 이미지 픽셀 역투영 맵.

    격자 칸마다 지면 좌표를 만들고 ``bev.ground_to_pixel`` 로 이미지 위치를 찾는다.
    그걸로 ``cv2.remap`` 하면 마스크가 **하늘에서 본 그림**으로 채워진다 — 점을
    띄엄띄엄 찍는 것보다 기하를 훨씬 정확히 보여준다.

    파라미터가 맞으면 **곧은 트랙은 곧고 폭이 일정한 세로 띠**로 보인다.
    기울거나 위로 갈수록 벌어지면 내참·피치가 틀린 것이다.
    """
    height = int((VIEW_X[1] - VIEW_X[0]) / VIEW_RES)
    width = int((VIEW_Y[1] - VIEW_Y[0]) / VIEW_RES)
    map_x = np.full((height, width), -1.0, dtype=np.float32)
    map_y = np.full((height, width), -1.0, dtype=np.float32)
    for row in range(height):
        x = VIEW_X[1] - (row + 0.5) * VIEW_RES
        for col in range(width):
            y = VIEW_Y[1] - (col + 0.5) * VIEW_RES
            pixel = bev.ground_to_pixel(x, y)
            if pixel is None:
                continue
            u, v = pixel
            if 0 <= u < bev.IMAGE_WIDTH and 0 <= v < bev.IMAGE_HEIGHT:
                map_x[row, col] = u
                map_y[row, col] = v
    return map_x, map_y


def measure_band_width(mask_bev, distances=(0.5, 1.0, 1.5, 2.0)):
    """BEV 에서 도로 띠의 폭을 거리별로 잰다 [m]. 규격은 0.70 m 다.

    파라미터가 맞으면 거리와 무관하게 0.70 근처로 일정해야 한다. 멀수록 넓어지거나
    좁아지면 피치가 틀린 것이다.
    """
    out = {}
    height = mask_bev.shape[0]
    for distance in distances:
        row = int(round((VIEW_X[1] - distance) / VIEW_RES))
        if not (0 <= row < height):
            continue
        columns = np.flatnonzero(mask_bev[row])
        out[distance] = (round((columns[-1] - columns[0] + 1) * VIEW_RES, 3)
                         if columns.size else None)
    return out


def to_view(point):
    """차량 미터 좌표 -> 검토용 BEV 픽셀."""
    col = int(round((VIEW_Y[1] - point.y) / VIEW_RES))
    row = int(round((VIEW_X[1] - point.x) / VIEW_RES))
    return col, row


def render(frame, mask, result, detail, road_boundary, bev, review_map):
    height = int((VIEW_X[1] - VIEW_X[0]) / VIEW_RES)
    width = int((VIEW_Y[1] - VIEW_Y[0]) / VIEW_RES)
    map_x, map_y = review_map

    # 마스크를 BEV 로 **채워서** 편다. 하늘에서 본 그림이 되므로 기울기와 폭이 바로 보인다.
    mask_bev = cv2.remap(mask, map_x, map_y, interpolation=cv2.INTER_NEAREST,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    view = np.zeros((height, width, 3), np.uint8)
    view[mask_bev > 0] = (40, 95, 45)

    # 시야 밖(역투영이 이미지 밖으로 나가는 곳)은 어둡게 구분한다 — 도로가 없는 것과
    # 볼 수 없는 것은 다르다.
    unseen = map_x < 0
    view[unseen] = (18, 18, 18)

    for metre in np.arange(0.5, VIEW_X[1], 0.5):
        row = int(round((VIEW_X[1] - metre) / VIEW_RES))
        cv2.line(view, (0, row), (width, row), (70, 70, 70), 1)
        cv2.putText(view, f"{metre:.1f}m", (4, row - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 150, 150), 1)
    for y_m in (-1.0, -0.5, 0.0, 0.5, 1.0):
        col = int(round((VIEW_Y[1] - y_m) / VIEW_RES))
        colour = (110, 110, 110) if y_m == 0.0 else (70, 70, 70)
        cv2.line(view, (col, 0), (col, height), colour, 1)
        cv2.putText(view, f"{y_m:+.1f}", (col - 12, height - 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.32, (150, 150, 150), 1)

    for name, colour in COLOURS.items():
        path_result = getattr(result, name)
        if not path_result.valid:
            continue
        points = [to_view(p) for p in path_result.path]
        for a, b in zip(points, points[1:]):
            cv2.line(view, a, b, colour, 2)
        if points:
            cv2.circle(view, points[0], 4, colour, -1)

    widths = measure_band_width(mask_bev)
    width_text = "  ".join(f"{d:.1f}m:{('%.2f' % w) if w else '-'}" for d, w in widths.items())
    cv2.putText(view, f"band(0.70) {width_text}", (6, 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.40, (200, 200, 255), 1)
    legend = [f"{n}:{'O' if getattr(result, n).valid else 'X'}" for n in COLOURS]
    cv2.putText(view, " ".join(legend), (6, height - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)

    overlay = frame.copy()
    tint = np.zeros_like(frame)
    tint[mask > 0] = (30, 170, 40)
    active = np.any(tint != 0, axis=2)
    overlay[active] = cv2.addWeighted(frame, 0.55, tint, 0.45, 0)[active]
    cv2.putText(overlay, f"src={','.join(detail.get('sources', []))} "
                         f"yellow={detail.get('yellow_accepted', False)} "
                         f"rms={detail.get('rms_m', '-')}",
                (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

    scale = height / overlay.shape[0]
    overlay = cv2.resize(overlay, (int(overlay.shape[1] * scale), height))
    return np.hstack([overlay, view])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--model", required=True, type=Path)
    # 검토용 렌더는 전부 data/review/<날짜>_<주제>/ 아래에 모은다.
    # data/** 는 .gitignore 되어 있어 저장소가 무거워지지 않는다.
    ap.add_argument("--out", type=Path, default=None,
                    help="기본 data/review/<오늘>_road_paths")
    ap.add_argument("--stride", type=int, default=30)
    ap.add_argument("--count", type=int, default=12)
    # **검증 완료된 실차 보정값** (docs/camera-calibration.md). 바꾸지 않는다.
    #   fx/fy 261.559   cx 231.820   cy 169.603   pitch 15.0   height 0.1382
    # bev.py 기본값은 Gazebo 유도(시뮬)라 실차에 그대로 쓰면 안 된다.
    ap.add_argument("--fx", type=float, default=None,
                    help="실차 내참 261.559. 주면 bev 기본(시뮬)값을 덮어쓴다")
    ap.add_argument("--fy", type=float, default=None)
    ap.add_argument("--cx", type=float, default=None)
    ap.add_argument("--cy", type=float, default=None)
    ap.add_argument("--pitch", type=float, default=None, help="카메라 하향각 [deg]")
    ap.add_argument("--height", type=float, default=None, help="카메라 높이 [m]")
    ap.add_argument("--allow-any-tilt", action="store_true",
                    help="틸트가 15 deg 가 아닌 bag 도 강제로 본다")
    ap.add_argument("--video", action="store_true",
                    help="장면을 낱장 대신 MP4 한 편으로 저장한다")
    ap.add_argument("--fps", type=float, default=15.0,
                    help="영상 프레임률 (카메라와 같게 두면 실시간이다)")
    args = ap.parse_args(argv)

    if args.out is None:
        import datetime
        args.out = (Path("data/review")
                    / f"{datetime.date.today():%Y%m%d}_road_paths")

    tilt = measured_tilt_down_deg(args.bag)
    if tilt is None:
        print("경고: /joint_states 가 없어 카메라 각도를 확인하지 못했다")
    elif abs(tilt - EXPECTED_TILT_DOWN_DEG) > TILT_TOLERANCE_DEG:
        print(f"거부: 이 bag 의 카메라 하향각이 {tilt:.2f} deg 다 "
              f"(기대 {EXPECTED_TILT_DOWN_DEG} deg).")
        print("  틸트가 틀린 채 수집된 bag 으로 BEV 를 맞추면 틀린 값에 맞추게 된다.")
        print("  정말 보려면 --allow-any-tilt 를 준다.")
        if not args.allow_any_tilt:
            return 2
    else:
        print(f"카메라 하향각 실측 {tilt:.2f} deg — 정상")

    import warnings
    warnings.filterwarnings("ignore")
    from ultralytics import YOLO
    from amet_perception import road_boundary
    from amet_perception.opencv import bev

    # 보정 주입은 **개인 브랜치(race-seunghyun)에만** 있다. race 의 bev.py 는
    # 팀 공통 파일이라 손대지 않았다. 그래서 여기서는 전역을 직접 바꾼다 —
    # 이 도구는 분석 전용이고 발행되는 토픽에 영향을 주지 않는다.
    if args.fx:
        bev.FX = float(args.fx)
        bev.FY = float(args.fy if args.fy else args.fx)
        if args.cx:
            bev.CX = float(args.cx)
        if args.cy:
            bev.CY = float(args.cy)
        print(f"내참 적용 fx,fy,cx,cy = {(bev.FX, bev.FY, bev.CX, bev.CY)}")
    else:
        print("내참 미지정 — bev.py 기본(시뮬) 값을 쓴다")
    if args.pitch or args.height:
        # 회전 행렬과 카메라 위치를 다시 만든다. bev 의 build_optical_to_base_rotation
        # 이 CAMERA_PITCH_DOWN_RAD 를 읽으므로 그것부터 바꾼다.
        if args.pitch:
            bev.CAMERA_PITCH_DOWN_DEG = float(args.pitch)
            bev.CAMERA_PITCH_DOWN_RAD = math.radians(bev.CAMERA_PITCH_DOWN_DEG)
            bev.R_BASE_FROM_OPTICAL = bev.build_optical_to_base_rotation()
        if args.height:
            bev.CAMERA_Z = float(args.height)
            bev.CAMERA_POSITION = np.array(
                [bev.CAMERA_X, bev.CAMERA_Y, bev.CAMERA_Z], dtype=np.float64)
        print(f"자세 적용 pitch,height = "
              f"{(bev.CAMERA_PITCH_DOWN_DEG, float(bev.CAMERA_POSITION[2]))}")

    review_map = build_review_bev_map(bev)
    model = YOLO(str(args.model), task="semantic")
    args.out.mkdir(parents=True, exist_ok=True)
    # 영상은 **전 구간**을 본다 — 낱장은 골라 본 것이라 놓친 구간이 남는다.
    stride = 1 if args.video else args.stride
    limit = None if args.video else args.count
    writer = None
    valid_counts = {name: 0 for name in COLOURS}
    saved = 0
    with open_bag(str(args.bag)) as handle:
        for index, (_topic, message, _ns) in enumerate(
                handle.messages(["/camera/image_raw/compressed"])):
            if index % stride:
                continue
            frame = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                continue
            prediction = model.predict(frame, imgsz=(192, 320), verbose=False)[0]
            raw = prediction.semantic_mask.data
            mask = (raw.cpu().numpy() if hasattr(raw, "cpu") else np.asarray(raw)).squeeze()
            mask = (mask > 0).astype(np.uint8) * 255
            hsv_roi = bev.make_hsv_roi(frame)
            yellow_mask = bev.make_roi_color_mask(
                hsv_roi, bev.YELLOW_LOW, bev.YELLOW_HIGH
            )
            yellow_components = bev.extract_centroids_from_original(yellow_mask)
            corridor, detail = road_boundary.build_three_line_corridor(
                mask, yellow_components
            )
            lane, boundaries = road_boundary.corridor_to_three_lines(corridor, index)
            # render() consumes named WhitePathResult fields.  The planning
            # centre intentionally lives in the primary `path`, not in the
            # duplicate white_center field, so adapt it only for this picture.
            center = bev.WhitePathResult(
                lane.valid, lane.path, lane.incoming_heading_rad
            )
            result = bev.WhiteLaneResult(
                boundaries.left,
                boundaries.right,
                center,
                bev.empty_white_path_result(),
                bev.empty_white_path_result(),
            )
            sheet = render(frame, mask, result, detail, road_boundary, bev, review_map)
            for name in COLOURS:
                valid_counts[name] += bool(getattr(result, name).valid)
            if args.video:
                if writer is None:
                    height, width = sheet.shape[:2]
                    path = args.out / f"{args.bag.parent.name}_paths.mp4"
                    writer = cv2.VideoWriter(
                        str(path), cv2.VideoWriter_fourcc(*"mp4v"), args.fps,
                        (width, height))
                    if not writer.isOpened():
                        raise SystemExit(f"영상을 열지 못했다: {path}")
                writer.write(sheet)
            else:
                cv2.imwrite(str(args.out / f"paths_{saved:03d}.jpg"), sheet)
            saved += 1
            if limit is not None and saved >= limit:
                break
    if writer is not None:
        writer.release()
        print(f"{saved} 프레임 -> {args.out}/{args.bag.parent.name}_paths.mp4 "
              f"({saved / args.fps:.0f} 초)")
    else:
        print(f"{saved} 장 -> {args.out}")
    if saved:
        print("  선별 검출률: " + "  ".join(
            f"{name} {count / saved:.0%}" for name, count in valid_counts.items()))
    print("  왼쪽=원본+마스크  오른쪽=BEV (흰 road 외곽 2개 / 노랑 공유 중심)")
    print("  세로 점선 = 판제 격자 범위 ±0.5 m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
