"""票85 出生/环候选「地面存在性」判据单测:洞≠自由空间。

背景实锤(2026-09-30,Kannonzaki):场心 (0,0) 水平 r<6m 无任何顶点(摄影测量空洞),
顶点净空判据在洞里处处「达标」(spawn 净空 9.84m)——默认环悬在洞上=用户所见
「航线在场景之外」。判据=候选点水平 GROUND_EVIDENCE_RADIUS_M 内须有
z∈[GROUND_Z_MIN_M, 候选z] 的网格顶点(承载面证据)。

判据形态说明(票面原文「向下射线命中网格」的碎片鲁棒化):精确射线对碎片化
摄影测量网格失效——courtyard 已飞 spawn/南楼环 8 点射线全 0 命中,用户手落
kannonzaki 环心 (50,-10) 射线也不命中(最近低顶点横向 2.17m)。实测分离度:
四场景已飞候选最近低顶点 ≤4.79m,kannonzaki 场心 42.5m,半径 12 居中。
"""
import numpy as np
import trimesh

from scripts import scene_import_build as build


def _box(extents, center) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    m.apply_translation(center)
    return m


def _yard(half: float = 15.0, hole: float = 0.0, wall_h: float = 3.0) -> trimesh.Trimesh:
    """courtyard 形态:半宽 half 的地板(z∈[0,0.2])+ 四周薄围墙;hole>0 时地板中央
    开 2*hole 宽方洞(洞里无任何低顶点,同 kannonzaki 场心形态)。"""
    if hole <= 0:
        floor = _box([2 * half, 2 * half, 0.2], [0, 0, 0.1])
        parts = [floor]
    else:
        w = half - hole
        parts = [
            _box([w, 2 * half, 0.2], [hole + w / 2, 0, 0.1]),
            _box([w, 2 * half, 0.2], [-(hole + w / 2), 0, 0.1]),
            _box([2 * hole, w, 0.2], [0, hole + w / 2, 0.1]),
            _box([2 * hole, w, 0.2], [0, -(hole + w / 2), 0.1]),
        ]
    for dx, dy, ext in ((half - 0.1, 0, [0.2, 2 * half, wall_h]),
                        (-(half - 0.1), 0, [0.2, 2 * half, wall_h]),
                        (0, half - 0.1, [2 * half, 0.2, wall_h]),
                        (0, -(half - 0.1), [2 * half, 0.2, wall_h])):
        parts.append(_box(ext, [dx, dy, wall_h / 2]))
    return trimesh.util.concatenate([p.subdivide_to_size(0.6) for p in parts])


def _nearest_lowband_dist(mesh: trimesh.Trimesh, x: float, y: float, z_top: float) -> float:
    v = np.asarray(mesh.vertices)
    m = (v[:, 2] > build.GROUND_Z_MIN_M) & (v[:, 2] <= z_top)
    d = np.hypot(v[m, 0] - x, v[m, 1] - y)
    return float(d.min())


class TestGroundEvidence:
    """判据本体:邻域顶点证据的有/无。"""

    def test_solid_plate_has_evidence(self):
        mesh = _yard()
        assert build._ground_evidence_ok(mesh, 0.0, 0.0, 1.5)
        assert build._ground_evidence_ok(mesh, 8.0, 0.0, 2.5)

    def test_void_center_has_no_evidence(self):
        mesh = _yard(half=45.0, hole=30.0)
        # 洞半宽 30m:场心半径 12 内无低顶点(洞沿 30m 外)
        assert not build._ground_evidence_ok(mesh, 0.0, 0.0, 1.5)
        assert not build._ground_evidence_ok(mesh, 2.0, 0.0, 1.5)

    def test_evidence_respects_z_band(self):
        """带判据的「低」端:高架结构(梁底 z=2)不算低空候选的地面证据。"""
        beams = [_box([0.4, 4.0, 1.0], [-10.0, 0.0, 2.5]),
                 _box([0.4, 4.0, 1.0], [10.0, 0.0, 2.5])]
        mesh = trimesh.util.concatenate([b.subdivide_to_size(0.6) for b in beams])
        assert not build._ground_evidence_ok(mesh, 0.0, 0.0, 1.5)  # 带内只有空气
        assert build._ground_evidence_ok(mesh, 0.0, 0.0, 3.5)      # 带抬到梁带即有

    def test_scatter_noise_is_not_ground(self):
        """证据数下限:孤立散点(同 kannonzaki (30,-8) 实测半径 12 内低带顶点=1)
        不构成地面——阈值降到 1 则通过(对照证明判据确由计数把关)。"""
        speck = _box([0.3, 0.3, 0.05], [0.0, 0.0, 0.02])  # 8 顶点 < 阈值 50
        assert not build._ground_evidence_ok(speck, 0.0, 0.0, 1.5)
        old = build.GROUND_EVIDENCE_MIN_VERTS
        try:
            build.GROUND_EVIDENCE_MIN_VERTS = 1
            assert build._ground_evidence_ok(speck, 0.0, 0.0, 1.5)
        finally:
            build.GROUND_EVIDENCE_MIN_VERTS = old


class TestHoleFlightPlan:
    """带洞场景端到端:十字候选落洞被拒 → 栅格补扫落到洞沿证据带内。"""

    def test_solid_yard_plan_unchanged(self):
        """实体院回归锁:出生场心 + 包络内环 (2.5, 6.0)——票45 口径零漂移。"""
        plan = build.build_flight_plan(_yard(), np.zeros(3))
        assert plan["spawn_enu"][:2] == [0.0, 0.0]
        assert plan["ring_kind"] == "envelope"
        assert plan["ring_radius_m"] == 6.0
        assert plan["ring_height_m"] == 2.5

    def test_hole_yard_spawn_rejects_void_center(self):
        mesh = _yard(half=45.0, hole=30.0)
        plan = build.build_flight_plan(mesh, np.zeros(3))
        sp = plan["spawn_enu"]
        # 场心/十字(≤2m)全被地面存在性判据拒:出生点不再落场心
        assert sp[:2] != [0.0, 0.0]
        # 栅格补扫落点:洞沿证据带内(|offset| 升序首个「洞沿 ≤R」的点),
        # 不深居洞中(洞沿距离 ≤ R + 容差)
        rim = 30.0 - max(abs(sp[0]), abs(sp[1]))
        assert rim <= build.GROUND_EVIDENCE_RADIUS_M + 1e-6, sp
        # 出生点自身地面证据达标
        assert _nearest_lowband_dist(mesh, sp[0], sp[1], sp[2]) <= build.GROUND_EVIDENCE_RADIUS_M

    def test_hole_yard_ring_center_grounded(self):
        mesh = _yard(half=45.0, hole=30.0)
        plan = build.build_flight_plan(mesh, np.zeros(3))
        cx, cy = plan["ring_center_enu"]
        z = plan["ring_height_m"]
        # 环心不落洞心:地面证据达标(洞沿 ≤R)
        assert _nearest_lowband_dist(mesh, cx, cy, z) <= build.GROUND_EVIDENCE_RADIUS_M
        assert plan["min_ring_clearance_m"] >= build.CLEARANCE_MIN_M
        assert plan["ring_kind"] == "envelope"

    def test_small_hole_in_continuous_ground_keeps_center(self):
        """小洞(6m,同 kannonzaki 场心洞径)嵌在连续地板上:洞沿 6m ≤ R=12,
        场心证据仍达标 → 行为不变(判据语义=「附近有承载面」,非「脚下无洞」)。"""
        mesh = _yard(hole=6.0)
        plan = build.build_flight_plan(mesh, np.zeros(3))
        assert plan["spawn_enu"][:2] == [0.0, 0.0]
        assert plan["ring_center_enu"] == [0.0, 0.0]
