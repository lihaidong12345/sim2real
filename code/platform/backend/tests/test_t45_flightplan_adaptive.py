"""票45 环飞航线场景自适应单测：三层候选生成 / 实心楼屋顶环 / 开阔场景不回退 / 室内细步半径 / 证据时间戳。

背景实锤（批C 开图票）：scene_import flight_plan 固定模板——outdoor 一律从 r=6 往下试、
无包络约束，南楼 6.9×3.3m 实心楼被 12m 大环整体套在楼外（环心 y=2.0 都出盒）；
indoor 固定档 2.0→0.5 步距粗，hotel/office 在 0.6/0.5 触底。
"""
import json
import math
from datetime import datetime

import numpy as np
import pytest
import trimesh

from app.runners.scene_support import stamp_evidence
from scripts import scene_import_build as build


def _box(extents, center) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    m.apply_translation(center)
    return m


def _solid_building_mesh() -> trimesh.Trimesh:
    """南楼形态：6.93×3.29×4.5 实心楼体（poisson 闭合壳近似，无地板——真实重建 bbox=楼体）。"""
    return _box([6.93, 3.29, 4.5], [0, 0, 2.25]).subdivide_to_size(0.6)


def _open_yard_mesh() -> trimesh.Trimesh:
    """courtyard 形态：26×23 院内开阔、四周围墙高 3、无顶。"""
    parts = [_box([26, 23, 0.2], [0, 0, 0.1])]
    for dx, dy, ext in ((12.9, 0, [0.2, 23, 3]), (-12.9, 0, [0.2, 23, 3]),
                        (0, 11.4, [26, 0.2, 3]), (0, -11.4, [26, 0.2, 3])):
        parts.append(_box(ext, [dx, dy, 1.5]))
    return trimesh.util.concatenate([p.subdivide_to_size(0.6) for p in parts])


class TestOutdoorCandidates:
    def test_order_envelope_first_rooftop_second_orbit_last(self):
        mesh = _open_yard_mesh()
        cands = build._outdoor_ring_candidates(mesh)
        kinds = [c[2] for c in cands]
        assert kinds[0] == "envelope" and kinds[-1] == "orbit"
        assert kinds.index("envelope") < kinds.index("rooftop") < kinds.index("orbit")

    def test_envelope_cap_fits_bbox(self):
        mesh = _open_yard_mesh()
        cands = build._outdoor_ring_candidates(mesh)
        env = [c for c in cands if c[2] == "envelope"]
        # 短半轴 11.5 −包络 0.5 → cap=11(→6.0 封顶),高度档全保留(H=3>z 档下限)
        assert env[0] == (2.5, 6.0, "envelope", True)

    def test_solid_scene_envelope_layer_thin_rooftop_present(self):
        mesh = _solid_building_mesh()
        cands = build._outdoor_ring_candidates(mesh)
        env_caps = [c for c in cands if c[2] == "envelope"]
        roof = [c for c in cands if c[2] == "rooftop"]
        # 短半轴 1.645−0.5 → cap 对齐 0.5 网格=1.0,包络层只剩 r=1.0 一档
        assert {c[1] for c in env_caps} == {1.0}
        # 屋顶层 z=H+净空 优先档,半径上限=短半轴+2 → 3.5
        assert roof[0][:3] == (5.7, 3.5, "rooftop")


class TestAdaptiveFlightPlan:
    def test_open_scene_keeps_r6_envelope(self):
        """courtyard 不回退：开阔院内仍是 (z=2.5, r=6.0) 包络内环（与票21-44 行为一致）。"""
        plan = build.build_flight_plan(_open_yard_mesh(), np.zeros(3))
        assert plan["ring_kind"] == "envelope"
        assert plan["ring_radius_m"] == 6.0
        assert plan["ring_height_m"] == 2.5
        assert plan["min_ring_clearance_m"] >= build.CLEARANCE_MIN_M

    def test_solid_building_gets_rooftop_ring(self):
        """南楼不回退的病根本治：实心紧凑楼环内无自由空间 → 贴屋顶环（贴场景可辨）。"""
        plan = build.build_flight_plan(_solid_building_mesh(), np.zeros(3))
        assert plan["ring_kind"] == "rooftop"
        h = 4.5
        assert plan["ring_height_m"] == h + build.CLEARANCE_MIN_M
        assert plan["ring_radius_m"] <= 3.29 / 2 + build.ROOFTOP_RADIUS_MARGIN_M
        assert plan["min_ring_clearance_m"] >= build.CLEARANCE_MIN_M
        # 环横向跨度与楼体同量级(替代旧 12m 大环)
        xs = [w[0] for w in plan["waypoints_enu"]]
        assert max(xs) - min(xs) <= 2 * (3.29 / 2 + build.ROOFTOP_RADIUS_MARGIN_M) + 1e-6

    def test_plan_json_serializable_with_ring_kind(self):
        plan = build.build_flight_plan(_solid_building_mesh(), np.zeros(3))
        loaded = json.loads(json.dumps(plan, ensure_ascii=False))
        assert loaded["ring_kind"] == "rooftop"
        assert len(loaded["waypoints_enu"]) == 8  # 航点数固定 8,下游 v1/metrics/m2a 口径不动

    def test_wall_probe_absent_on_rooftop_ring(self):
        """屋顶环高度在楼顶之上,36 向水平探墙找不到撞面 → wall_probe=None(如实,非缺陷)。"""
        plan = build.build_flight_plan(_solid_building_mesh(), np.zeros(3))
        assert plan["wall_probe"] is None


class TestIndoorAdaptiveRadii:
    def test_radii_bounded_by_room_half_width(self):
        def room(w, d):
            parts = [_box([w, d, 0.2], [0, 0, 0.1])]
            for dx, dy, ext in ((w / 2 - 0.1, 0, [0.2, d, 2.7]), (-(w / 2 - 0.1), 0, [0.2, d, 2.7]),
                                (0, d / 2 - 0.1, [w, 0.2, 2.7]), (0, -(d / 2 - 0.1), [w, 0.2, 2.7])):
                parts.append(_box(ext, [dx, dy, 1.35]))
            return trimesh.util.concatenate([p.subdivide_to_size(1.0) for p in parts])

        radii = build.indoor_ring_radii(room(8.6, 4.2))
        assert radii[0] == 1.6  # 短半轴 2.1 −包络 0.5
        assert radii[-1] == build.INDOOR_CLEARANCE_MIN_M
        steps = {round(b - a, 2) for a, b in zip(radii, radii[1:])}
        assert steps == {-0.1}  # 0.1 细步
        tiny = build.indoor_ring_radii(room(1.2, 1.2))
        assert tiny[0] < build.INDOOR_CLEARANCE_MIN_M  # 极小户型给地板档不空手

    def test_indoor_plan_uses_adaptive_radius(self):
        def room(w, d):
            parts = [_box([w, d, 0.2], [0, 0, 0.1])]
            for dx, dy, ext in ((w / 2 - 0.1, 0, [0.2, d, 2.7]), (-(w / 2 - 0.1), 0, [0.2, d, 2.7]),
                                (0, d / 2 - 0.1, [w, 0.2, 2.7]), (0, -(d / 2 - 0.1), [w, 0.2, 2.7])):
                parts.append(_box(ext, [dx, dy, 1.35]))
            return trimesh.util.concatenate([p.subdivide_to_size(1.0) for p in parts])

        mesh = room(8.6, 4.2)
        plan = build.build_flight_plan(mesh, np.zeros(3), profile_name="indoor")
        assert plan["ring_kind"] == "indoor"
        assert plan["ring_radius_m"] in build.indoor_ring_radii(mesh)
        assert plan["ring_radius_m"] > 0.5  # 细步档优于旧固定档触底值(同净空校验下)


class TestStampEvidence:
    def test_format_and_determinism(self):
        ts = datetime(2026, 9, 15, 18, 41, 53)
        assert stamp_evidence("m3_scene", ts) == "m3_scene-0915-184153"
        assert stamp_evidence("m4f_ext", ts) == "m4f_ext-0915-184153"

    def test_matches_evidence_name_re(self):
        import re

        from app.runners.m2b import EVIDENCE_NAME_RE

        assert re.match(EVIDENCE_NAME_RE, stamp_evidence("m2b_loop"))

    def test_two_calls_within_same_second_identical(self):
        ts = datetime(2026, 9, 15, 9, 0, 0)
        assert stamp_evidence("m3_ring", ts) == stamp_evidence("m3_ring", ts)


class TestRingWaypointsInvariant:
    def test_eight_points_on_circle(self):
        pts = build.ring_waypoints(3.0, -2.0, 4.0, 5.0)
        assert len(pts) == 8
        for x, y, z in pts:
            assert math.hypot(x - 3.0, y + 2.0) == pytest.approx(4.0, abs=1e-3)  # 0.7071 近似 √2/2
            assert z == 5.0
