"""road_boundary 의 기하와 강건성 테스트. ROS 노드 없이 돈다."""

import math
import unittest

import numpy as np

from amet_perception import road_boundary as rb
from amet_perception import road_sem_core as rc
from amet_perception.opencv import bev


def _blank():
    return np.zeros((bev.IMAGE_HEIGHT, bev.IMAGE_WIDTH), dtype=np.uint8)


def _draw_road(half_width_m=0.35, centre_y_m=0.0, x_from=0.2, x_to=1.9):
    """지면의 곧은 도로를 **이미지에** 그린다 (bev.ground_to_pixel 로 투영)."""
    mask = _blank()
    for i in range(400):
        x = x_from + (x_to - x_from) * i / 399.0
        left = bev.ground_to_pixel(x, centre_y_m + half_width_m)
        right = bev.ground_to_pixel(x, centre_y_m - half_width_m)
        if left is None or right is None:
            continue
        v = int(round(left[1]))
        if not (0 <= v < bev.IMAGE_HEIGHT):
            continue
        u0 = max(0, int(round(left[0])))
        u1 = min(bev.IMAGE_WIDTH, int(round(right[0])) + 1)
        if u1 > u0:
            mask[v, u0:u1] = 255
    return mask


# ── 기하 ────────────────────────────────────────────────────

def test_pixel_to_ground_is_the_exact_inverse_of_ground_to_pixel():
    """BEV 격자와 좌표계가 어긋나면 경로와 격자가 서로 다른 곳을 말한다."""
    for x, y in ((0.3, 0.0), (0.8, 0.25), (1.5, -0.4), (1.9, 0.6)):
        pixel = bev.ground_to_pixel(x, y)
        assert pixel is not None, (x, y)
        back = rb.pixel_to_ground(pixel[0], pixel[1])
        assert back is not None
        assert abs(back[0] - x) < 1e-6, (x, y, back)
        assert abs(back[1] - y) < 1e-6, (x, y, back)


def test_above_horizon_returns_none():
    """지평선 위 광선은 지면과 만나지 않는다. inf 좌표가 새어나가면 안 된다."""
    assert rb.pixel_to_ground(bev.CX, 0.0) is None


def test_left_of_image_is_positive_y():
    """이미지 왼쪽이 차량 +y 다. 뒤집히면 판제가 반대쪽을 벽으로 안다."""
    ground = rb.pixel_to_ground(bev.CX - 100.0, bev.IMAGE_HEIGHT - 20.0)
    assert ground is not None and ground[1] > 0.0


# ── 경계 추출 ───────────────────────────────────────────────

def test_boundary_matches_the_drawn_width():
    samples = rb.extract_boundary_samples(_draw_road(half_width_m=0.30))
    assert samples["left"].points and samples["right"].points
    left = np.median([p.y for p in samples["left"].points])
    right = np.median([p.y for p in samples["right"].points])
    assert abs(left - 0.30) < 0.03
    assert abs(right + 0.30) < 0.03


def test_image_edge_is_not_reported_as_a_boundary():
    """마스크가 화면 밖으로 이어지면 그 끝은 **도로의 끝이 아니라 시야의 끝**이다.

    그걸 경계로 넘기면 판제가 있지도 않은 벽을 피하려 든다.
    """
    mask = _blank()
    mask[bev.IMAGE_HEIGHT // 2:, :] = 255          # 아래 절반을 가득
    samples = rb.extract_boundary_samples(mask)
    assert not samples["left"].points
    assert not samples["right"].points
    assert samples["left"].rows_clipped == samples["left"].rows_seen

    result, detail = rb.build_lane_result(mask)
    assert not result.left.valid and not result.right.valid
    assert detail["left_reason"] == "clipped"


def test_short_rows_are_ignored_as_noise():
    mask = _blank()
    mask[300, 200:205] = 255
    assert rb.extract_boundary_samples(mask)["left"].rows_seen == 0


def test_short_span_is_rejected():
    """짧게만 관측된 경계로는 방향을 못 정한다.

    BEV 기반이던 때 **전방 0.45~0.58 m, 13 cm 짜리 중심선**이 통과했다.
    판제가 그걸로 조향하면 안 된다.
    """
    # 화각 안에 온전히 들어오는 거리에 **짧게만** 그린다 — 잘림이 아니라
    # 관측 구간이 짧아서 걸러지는 경우를 본다.
    result, detail = rb.build_lane_result(_draw_road(x_from=1.00, x_to=1.12))
    assert not result.center.valid
    assert detail["left_reason"] in {"too_few_points", "span_too_short"}, detail


# ── 다섯 경로 ───────────────────────────────────────────────

def test_straight_road_yields_five_paths():
    result, detail = rb.build_lane_result(_draw_road())
    assert result.left.valid and result.right.valid and result.center.valid
    centre_y = np.median([p.y for p in result.center.path])
    assert abs(centre_y) <= 0.06, detail


def test_derived_lanes_sit_a_quarter_width_from_centre():
    """line1/line2 는 중심에서 ±0.175 m 다 — 차로폭 0.7 m 의 1/4."""
    result, _ = rb.build_lane_result(_draw_road())
    if not (result.line1.valid and result.line2.valid):
        return
    y1 = np.median([p.y for p in result.line1.path])
    y2 = np.median([p.y for p in result.line2.path])
    assert abs(abs(y1 - y2) - bev.WHITE_ROAD_HALF_WIDTH_M) <= 0.08


def test_offset_road_shifts_the_centre():
    result, _ = rb.build_lane_result(_draw_road(centre_y_m=0.15))
    assert result.center.valid
    assert np.median([p.y for p in result.center.path]) > 0.05


def test_wide_road_beyond_the_old_bev_window_still_works():
    """예전 BEV 창(±0.5 m)을 넘는 도로도 잡아야 한다.

    실차 실측에서 왼쪽 끝 90% 지점이 +1.06 m 였고, 그래서 창 기반으로는
    행의 36% 를 통째로 버렸다.

    다만 **화각까지 넘어설 수는 없다.** 아주 가까운 곳의 넓은 도로는 화면 밖으로
    나가고, 그건 정상적으로 `clipped` 로 걸러진다 — 아래 별도 테스트가 그걸 본다.
    """
    result, detail = rb.build_lane_result(
        _draw_road(half_width_m=0.6, x_from=0.5, x_to=1.9)
    )
    assert result.left.valid and result.right.valid, detail
    assert np.median([p.y for p in result.left.path]) > 0.5


def test_clipped_rows_never_contribute_points():
    """화각을 넘는 부분은 관측이 아니다. 지어내면 판제가 없는 벽을 피한다.

    넓은 도로를 가까이서 보면 아래쪽 행들이 화면 밖으로 이어진다. 그 행들은
    **점을 하나도 내지 않아야** 하고, 피팅은 화면 안에서 본 행들로만 이뤄져야 한다.
    (행이 충분히 남으면 경계 자체는 유효할 수 있다 — 그건 정상이다.)
    """
    mask = _draw_road(half_width_m=0.8, x_from=0.2, x_to=1.9)
    samples = rb.extract_boundary_samples(mask)
    left = samples["left"]
    assert left.rows_clipped > 0, "이 장면은 잘림이 있어야 한다"
    assert len(left.points) + left.rows_clipped <= left.rows_seen

    # 남은 점들은 전부 화면 안에서 본 것이라, 그려 넣은 0.8 m 와 맞아야 한다.
    if left.points:
        assert abs(np.median([p.y for p in left.points]) - 0.8) < 0.15

    _, detail = rb.build_lane_result(mask)
    assert detail["left_clipped_ratio"] > 0.5


def test_empty_mask_is_invalid_not_a_crash():
    result, detail = rb.build_lane_result(_blank())
    assert not result.left.valid and not result.center.valid
    assert detail["rows_seen"] == 0


# ── 주행로 곡선 — 다섯 선을 함께 만든다 ─────────────────────

def _mask_one_side(half_width_m=0.35, keep="right"):
    """한쪽 경계만 화면 안에 있는 마스크. 반대쪽은 화면 밖으로 밀어 잘리게 한다."""
    mask = _draw_road(half_width_m=half_width_m,
                      centre_y_m=+0.45 if keep == "right" else -0.45)
    return mask


def test_one_side_still_yields_all_five():
    """왼쪽이 화면 밖이어도 다섯이 다 나와야 한다.

    실측 paths_000 / paths_006 에서 왼쪽 경계가 clipL=1.00 이라 left 도 line1 도
    통째로 사라졌다. 폭 0.7 m 를 알면 한쪽만 봐도 나머지가 정해진다.
    """
    result, detail = rb.build_lane_result_from_corridor(_mask_one_side(keep="right"))
    for name in ("left", "right", "center", "line1", "line2"):
        assert getattr(result, name).valid, (name, detail)


def test_all_five_share_one_span():
    """선마다 길이가 다르면 안 된다.

    실측 paths_002 에서 오른쪽은 0.35~1.75 m, 왼쪽은 1.0~1.75 m 로 그려졌다.
    같은 곡선의 평행 이동이므로 구간이 같아야 한다.
    """
    result, _ = rb.build_lane_result_from_corridor(_draw_road())
    spans = {n: (getattr(result, n).path[0].x, getattr(result, n).path[-1].x)
             for n in ("left", "right", "center", "line1", "line2")}
    first = next(iter(spans.values()))
    for name, span in spans.items():
        assert abs(span[0] - first[0]) < 1e-6, (name, spans)
        assert abs(span[1] - first[1]) < 1e-6, (name, spans)


def test_offsets_match_the_lane_geometry():
    """left-right 는 도로 폭, line1-line2 는 그 절반이어야 한다."""
    result, _ = rb.build_lane_result_from_corridor(_draw_road())
    i = len(result.center.path) // 2
    left, right = result.left.path[i].y, result.right.path[i].y
    line1, line2 = result.line1.path[i].y, result.line2.path[i].y
    assert abs((left - right) - rb.ROAD_WIDTH_M) < 1e-6
    assert abs((line1 - line2) - rb.ROAD_WIDTH_M / 2.0) < 1e-6


def test_yellow_centreline_alone_is_enough():
    """마스크가 비어도 노란 중앙선만 있으면 다섯이 나온다 — 상호 보완이다."""
    centre = [bev.MetricPoint(0.3 + 0.1 * i, 0.0) for i in range(15)]
    result, detail = rb.build_lane_result_from_corridor(_blank(), centre_points=centre)
    assert result.center.valid and result.left.valid and result.line1.valid
    assert detail["sources"] == ["yellow"]


def test_curved_road_is_not_a_straight_line():
    """코너에서 직선으로 근사하면 도로를 벗어난다. 곡률을 담아야 한다."""
    # y = 0.35 * x^2 인 곡선 중심선을 노란선으로 준다
    centre = [bev.MetricPoint(0.3 + 0.08 * i, 0.35 * (0.3 + 0.08 * i) ** 2)
              for i in range(20)]
    result, detail = rb.build_lane_result_from_corridor(_blank(), centre_points=centre)
    assert detail["order"] >= 2, detail        # 3 차까지 열려 있다
    path = result.center.path
    # 세 점을 직선으로 이었을 때와의 이탈이 있어야 곡선을 담은 것이다
    a, b, c = path[0], path[len(path) // 2], path[-1]
    straight_y = a.y + (c.y - a.y) * (b.x - a.x) / (c.x - a.x)
    assert abs(b.y - straight_y) > 0.01, (b.y, straight_y)
    assert detail["rms_m"] < 0.01, detail


def test_two_sources_agree_better_than_one():
    """양쪽 경계가 다 보이면 잔차가 작아야 한다 — 서로를 보강한다."""
    result, detail = rb.build_lane_result_from_corridor(_draw_road())
    assert set(detail["sources"]) >= {"left", "right"}
    assert detail["rms_m"] < 0.05, detail


def test_empty_input_is_invalid_not_a_crash():
    result, detail = rb.build_lane_result_from_corridor(_blank())
    assert not result.center.valid
    assert detail["reason"] == "too_few_points"


# ── 실차 3선 계약 ───────────────────────────────────────────

def test_boundary_half_width_offset_follows_the_local_normal():
    """기울어진 외곽선은 y축이 아니라 그 선의 법선으로 0.35m 옮겨야 한다."""
    x = np.linspace(0.20, 1.30, 40)
    centre = np.column_stack((x, 0.28 * x))
    tangent = np.asarray((1.0, 0.28))
    tangent /= np.linalg.norm(tangent)
    normal = np.asarray((-tangent[1], tangent[0]))
    left = centre + rb.THREE_LINE_HALF_WIDTH_M * normal
    points = [bev.MetricPoint(float(px), float(py)) for px, py in left]

    recovered = rb._boundary_to_centre(points, "left", rb.THREE_LINE_HALF_WIDTH_M)

    assert len(recovered) == len(centre)
    assert np.max(np.linalg.norm(recovered - centre, axis=1)) < 0.01


def test_sim_corridor_preserves_visible_points():
    # The fitted curve can end just short of the final 1.20 m sample at 17°.
    corridor, detail = rb.build_three_line_corridor(_draw_road(), [])
    lane, paths = rb.corridor_to_three_lines(corridor, frame_sequence=17)
    assert corridor.valid and lane.valid, detail
    assert len(corridor.points) >= 5
    assert len(lane.path) == len(paths.left.path) == len(paths.right.path) == len(corridor.points)
    np.testing.assert_allclose(
        [p.x for p in lane.path], rc.CORRIDOR_SAMPLE_DISTANCES_M[:len(lane.path)], atol=0.01
    )
    assert not paths.center.valid and not paths.line1.valid and not paths.line2.valid


def test_three_line_contract_has_no_line1_line2_or_duplicate_white_center():
    # The six-point check uses the vehicle calibration that supplies the full horizon.
    from pathlib import Path
    import yaml

    config = Path(__file__).resolve().parents[3] / "config/vehicle/road_sem.yaml"
    vehicle = yaml.safe_load(config.read_text(encoding="utf-8"))["amet_road_sem"]["ros__parameters"]
    original_intrinsics = bev.FX, bev.FY, bev.CX, bev.CY
    original_pose = bev.CAMERA_PITCH_DOWN_DEG, bev.CAMERA_Z
    try:
        bev.apply_camera_intrinsics(*(vehicle[f"bev_{k}"] for k in ("fx", "fy", "cx", "cy")))
        bev.apply_camera_pose(vehicle["bev_pitch_down_deg"], vehicle["bev_camera_z_m"])
        corridor, detail = rb.build_three_line_corridor(_draw_road(), [])
    finally:
        bev.apply_camera_intrinsics(*original_intrinsics)
        bev.apply_camera_pose(*original_pose)
    lane, paths = rb.corridor_to_three_lines(corridor, frame_sequence=17)

    assert corridor.valid, detail
    assert lane.valid and len(lane.path) == 6
    assert paths.left.valid and paths.right.valid
    assert not paths.center.valid
    assert not paths.line1.valid and not paths.line2.valid


def test_bad_transverse_yellow_is_gated_out_by_semantic_edges():
    """실차 실패처럼 횡방향으로 튄 노란 fit이 정상 road를 회전시키면 안 된다."""
    yellow = [
        bev.MetricPoint(0.45, -0.30),
        bev.MetricPoint(0.45, 0.00),
        bev.MetricPoint(0.45, 0.30),
    ]
    corridor, detail = rb.build_three_line_corridor(_draw_road(), yellow)

    assert corridor.valid, detail
    assert not detail["yellow_accepted"], detail
    assert all(abs(point.y) < 0.03 for point in corridor.points)


def test_good_yellow_dashes_join_two_semantic_edges_as_one_curve():
    yellow = [bev.MetricPoint(x, 0.0) for x in (0.25, 0.50, 0.78, 1.05)]
    corridor, detail = rb.build_three_line_corridor(_draw_road(), yellow)

    assert corridor.valid, detail
    assert detail["yellow_accepted"], detail
    assert set(detail["sources"]) == {"left", "right", "yellow"}
    assert corridor.source_flags & 2


def test_three_line_track_centre_preserves_vehicle_lateral_offset():
    """Perception reports the track pose; it must not snap the track onto ego."""

    for offset in (-0.18, -0.10, 0.10, 0.18):
        corridor, detail = rb.build_three_line_corridor(
            _draw_road(centre_y_m=offset), []
        )
        assert corridor.valid, detail
        observed = np.asarray([point.y for point in corridor.points])
        assert np.max(np.abs(observed - offset)) < 0.035, (offset, observed, detail)
        assert abs(detail["start_point"][1] - offset) < 0.035, detail


def test_three_line_fit_is_laterally_translation_equivariant():
    """Moving the observed track 12 cm must move all five lines by 12 cm."""

    base = [bev.MetricPoint(x, 0.0) for x in (0.25, 0.50, 0.78, 1.05, 1.25)]
    shifted = [bev.MetricPoint(point.x, point.y + 0.12) for point in base]
    base_corridor, base_detail = rb.build_three_line_corridor(_blank(), base)
    shifted_corridor, shifted_detail = rb.build_three_line_corridor(_blank(), shifted)
    assert base_corridor.valid, base_detail
    assert shifted_corridor.valid, shifted_detail
    assert len(base_corridor.points) == len(shifted_corridor.points)
    for original, moved in zip(base_corridor.points, shifted_corridor.points):
        assert abs(moved.x - original.x) < 1e-6
        assert abs((moved.y - original.y) - 0.12) < 1e-6

    _base_lane, base_paths = rb.corridor_to_track_paths(base_corridor, 1)
    _shifted_lane, shifted_paths = rb.corridor_to_track_paths(shifted_corridor, 2)
    for role in (
        "left_track_boundary", "left_lane_center", "track_center",
        "right_lane_center", "right_track_boundary",
    ):
        original = getattr(base_paths, role).path
        moved = getattr(shifted_paths, role).path
        for original_point, moved_point in zip(original, moved):
            assert abs((moved_point.y - original_point.y) - 0.12) < 1e-6


def test_three_line_start_pose_preserves_observed_offset_and_heading():
    """A diagonal track reports its own closest pose, not the vehicle pose."""

    heading = math.radians(28.0)
    tangent = np.asarray((math.cos(heading), math.sin(heading)))
    normal = np.asarray((-tangent[1], tangent[0]))
    closest = 0.14 * normal
    yellow = [
        bev.MetricPoint(*(closest + distance * tangent))
        for distance in (0.22, 0.45, 0.70, 0.95, 1.20)
    ]
    corridor, detail = rb.build_three_line_corridor(_blank(), yellow)

    assert corridor.valid, detail
    assert np.linalg.norm(np.asarray(detail["start_point"]) - closest) < 0.01
    assert abs(bev.normalize_angle(detail["start_heading_rad"] - heading)) < 0.02


# ── 끊기지 않게 하는 폴백과 차수 ────────────────────────────

def test_centroid_fallback_keeps_a_path_when_boundaries_are_gone():
    """경계도 노란선도 없을 때 **아무것도 안 내보내면 안 된다.**

    판제는 직전 값을 붙들고 그대로 이탈한다. 도로 화소의 무게중심이라도 따르면
    적어도 고개는 돌린다.
    """
    # 화면을 가득 채운 도로 — 좌우가 다 잘려 경계가 하나도 안 남는다
    mask = _blank()
    mask[bev.IMAGE_HEIGHT // 2:, :] = 255
    samples = rb.extract_boundary_samples(mask)
    assert not samples["left"].points and not samples["right"].points

    result, detail = rb.build_lane_result_from_corridor(mask)
    assert result.center.valid, detail
    assert detail["degraded"] == "centroid"
    for name in ("left", "right", "line1", "line2"):
        assert getattr(result, name).valid


def test_degraded_flag_is_absent_when_boundaries_are_good():
    """정상일 때는 degraded 가 붙지 않아야 한다 — 판제가 구분할 수 있어야 한다."""
    _result, detail = rb.build_lane_result_from_corridor(_draw_road())
    assert "degraded" not in detail


def test_centroid_follows_where_the_road_is():
    """무게중심이 도로가 치우친 쪽을 가리켜야 고개를 돌릴 수 있다."""
    mask = _blank()
    mask[bev.IMAGE_HEIGHT // 2:, : bev.IMAGE_WIDTH // 2] = 255   # 왼쪽 절반만 도로
    points = rb.extract_centroid_samples(mask)
    assert points
    assert np.median([p.y for p in points]) > 0.0                # 왼쪽이 +y


def test_degree_ladder_handles_an_s_curve():
    """2 차는 S 자에서 무너진다(실측 55 mm). 3 차까지 열어 둔다."""
    curve = lambda x: 0.6 * x ** 3 - 1.2 * x ** 2 + 0.5 * x
    points = [bev.MetricPoint(x, curve(x)) for x in np.linspace(0.3, 2.0, 30)]
    coefficients, x_range, detail = rb.fit_corridor_centre([(points, 0.0, "y")])
    assert detail["order"] == 3, detail
    xs = np.linspace(*x_range, 40)
    error = np.max(np.abs(np.polyval(coefficients, xs) - curve(xs)))
    assert error < 0.01, error


def test_degree_steps_down_when_data_is_thin():
    """표본이 적거나 구간이 짧으면 낮은 차수로 떨어져야 한다 — 과적합 방지."""
    points = [bev.MetricPoint(0.5 + 0.02 * i, 0.0) for i in range(10)]
    _c, _r, detail = rb.fit_corridor_centre(
        [(points, 0.0, "y")], min_points=5, min_span_m=0.10)
    assert detail["order"] == 1, detail


class CorridorToFiveLinesTest(unittest.TestCase):
    """Filling five paths must not change the three that already existed."""

    @staticmethod
    def _corridor(count=6):
        points = tuple(
            rc.CorridorPoint(x=0.20 + 0.20 * index, y=0.0,
                             left_clearance_m=0.36, right_clearance_m=0.34)
            for index in range(count)
        )
        return rc.RoadCorridorResult(True, points, 0.9, (), True, (0.8, 0.0))

    def test_centre_and_boundaries_match_the_three_line_mapping(self):
        corridor = self._corridor()
        lane3, white3 = rb.corridor_to_three_lines(corridor, 1)
        lane5, white5 = rb.corridor_to_five_lines(corridor, 1)
        self.assertEqual(lane5.valid, lane3.valid)
        for a, b in zip(lane3.path, lane5.path):
            self.assertAlmostEqual(a.x, b.x, places=9)
            self.assertAlmostEqual(a.y, b.y, places=9)
        for side in ("left", "right"):
            for a, b in zip(getattr(white3, side).path, getattr(white5, side).path):
                self.assertAlmostEqual(a.x, b.x, places=9)
                self.assertAlmostEqual(a.y, b.y, places=9)

    def test_three_line_mapping_leaves_the_other_paths_invalid(self):
        _lane, white = rb.corridor_to_three_lines(self._corridor(), 1)
        for field in ("center", "line1", "line2"):
            self.assertFalse(getattr(white, field).valid)

    def test_five_line_mapping_fills_every_path(self):
        _lane, white = rb.corridor_to_five_lines(self._corridor(), 1)
        for field in ("left", "right", "center", "line1", "line2"):
            self.assertTrue(getattr(white, field).valid, field)

    def test_canonical_track_roles_have_unambiguous_names(self):
        lane, paths = rb.corridor_to_track_paths(self._corridor(), 1)
        self.assertTrue(lane.valid)
        for field in (
            "left_track_boundary", "left_lane_center", "track_center",
            "right_lane_center", "right_track_boundary",
        ):
            self.assertTrue(getattr(paths, field).valid, field)
        self.assertAlmostEqual(paths.left_lane_center.path[0].y, +0.18, places=6)
        self.assertAlmostEqual(paths.right_lane_center.path[0].y, -0.17, places=6)

    def test_derived_lanes_sit_inside_the_boundaries(self):
        """Planning checks containment with left/right before using a rung."""

        _lane, white = rb.corridor_to_five_lines(self._corridor(), 1)
        for index in range(len(white.center.path)):
            left = white.left.path[index].y
            right = white.right.path[index].y
            for field in ("center", "line1", "line2"):
                y = getattr(white, field).path[index].y
                self.assertLessEqual(y, left + 1e-9, field)
                self.assertGreaterEqual(y, right - 1e-9, field)

    def test_lane_centres_use_the_measured_clearance_not_a_nominal_width(self):
        """The road is not symmetric under the car, so the halves differ."""

        _lane, white = rb.corridor_to_five_lines(self._corridor(), 1)
        self.assertAlmostEqual(white.line1.path[0].y, +0.18, places=6)
        self.assertAlmostEqual(white.line2.path[0].y, -0.17, places=6)

    def test_invalid_corridor_yields_no_paths(self):
        corridor = rc.RoadCorridorResult(False, (), 0.0, (), False, (0.0, 0.0))
        lane, white = rb.corridor_to_five_lines(corridor, 1)
        self.assertFalse(lane.valid)
        for field in ("left", "right", "center", "line1", "line2"):
            self.assertFalse(getattr(white, field).valid)
