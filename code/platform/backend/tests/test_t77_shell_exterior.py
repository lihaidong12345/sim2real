"""票77 封闭体外包络环单测:足印侵蚀核判定 / 深楼外移 / 开阔与薄楼不触发。

背景实锤(2026-09-29,南楼 scene 系):出生点 (0,0,1.5) 水平四向射线 0 命中(一层
开放拱廊)、向上 2 命中(楼板+经屋盖洞穿出,屋盖缺 55%)——射线奇偶投票在漏壳上
六向全「偶」判不出壳内,弃;改足印侵蚀核(高于出生带的结构投影→侵蚀→含中心
连通域→主导性→回胀包络)。南楼实测:核占 bbox 26%,spawn/环 5/8 在核内。
"""
import numpy as np
import trimesh

from scripts import scene_import_build as build


def _box(extents, center) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    m.apply_translation(center)
    return m


def _open_yard_mesh() -> trimesh.Trimesh:
    """courtyard 形态:26×23 院内开阔(无地板面)、四周 0.2m 薄围墙高 3。"""
    parts = [_box([26, 23, 0.2], [0, 0, 0.1])]
    for dx, dy, ext in ((12.9, 0, [0.2, 23, 3]), (-12.9, 0, [0.2, 23, 3]),
                        (0, 11.4, [26, 0.2, 3]), (0, -11.4, [26, 0.2, 3])):
        parts.append(_box(ext, [dx, dy, 1.5]))
    return trimesh.util.concatenate([p.subdivide_to_size(0.6) for p in parts])


def _solid_building_mesh() -> trimesh.Trimesh:
    """票45 南楼形态:6.93×3.29×4.5 实心楼(薄,侵蚀后核跨度<50%,不触发)。"""
    return _box([6.93, 3.29, 4.5], [0, 0, 2.25]).subdivide_to_size(0.6)


def _deep_building_mesh() -> trimesh.Trimesh:
    """票77 南楼实态:深楼(30×16×10 实心,侵蚀后核两轴跨度均≥50%,触发外包络)。"""
    return _box([30.0, 16.0, 10.0], [0, 0, 5.0]).subdivide_to_size(1.0)


class TestShellEnvelope:
    def test_open_yard_not_dominant(self):
        """开阔院:墙薄侵蚀即消失,中心无核 → 不触发(票45 行为原样)。"""
        assert build._shell_envelope(_open_yard_mesh(), build.SPAWN_Z_M) is None

    def test_thin_solid_building_not_dominant(self):
        """薄实心楼(3.29m 深):核 N 跨度 0.3/3.29 < 50% → 不触发,维持票45 屋顶环。"""
        assert build._shell_envelope(_solid_building_mesh(), build.SPAWN_Z_M) is None

    def test_deep_building_dominant(self):
        env = build._shell_envelope(_deep_building_mesh(), build.SPAWN_Z_M)
        assert env is not None
        env_mask, lo, cell = env
        assert env_mask.any()

    def test_exterior_radii_clear_envelope(self):
        env = build._shell_envelope(_deep_building_mesh(), build.SPAWN_Z_M)
        radii = build._exterior_radii(env)
        # 回胀包络 [±15,±8] 对中心最大延伸 hypot(15,8)=17.0 → r0=ceil(19/0.5)*0.5=19.0
        assert radii[0] == 19.0
        assert all(r > 17.0 for r in radii)


class TestShellFlightPlan:
    def test_deep_building_spawn_and_ring_outside(self):
        """深楼:出生点八向外扩落到包络外,环=exterior 且 8 点全在包络外。"""
        plan = build.build_flight_plan(_deep_building_mesh(), np.zeros(3))
        assert plan["ring_kind"] == "exterior"
        env = build._shell_envelope(_deep_building_mesh(), build.SPAWN_Z_M)
        env_mask, lo, cell = env
        top = 10.0 + build.SHELL_TOP_MARGIN_M
        for w in plan["waypoints_enu"]:
            assert w[2] > top or not build._env_contains(env, [w])[0], w
        sp = plan["spawn_enu"]
        assert not build._env_contains(env, [sp])[0]
        assert plan["min_ring_clearance_m"] >= build.CLEARANCE_MIN_M
        # 转场不斜穿包络:航点 0 与出生点同方位角(径向进出)
        ang_w0 = np.arctan2(plan["waypoints_enu"][0][1] - plan["ring_center_enu"][1],
                            plan["waypoints_enu"][0][0] - plan["ring_center_enu"][0])
        ang_sp = np.arctan2(sp[1] - plan["ring_center_enu"][1], sp[0] - plan["ring_center_enu"][0])
        assert abs((ang_w0 - ang_sp + np.pi) % (2 * np.pi) - np.pi) < 1e-6

    def test_open_yard_plan_unchanged(self):
        """开阔院回归:仍选 (z=2.5, r=6.0) 包络内环,出生场心——票45 口径零漂移。"""
        plan = build.build_flight_plan(_open_yard_mesh(), np.zeros(3))
        assert plan["ring_kind"] == "envelope"
        assert plan["ring_radius_m"] == 6.0
        assert plan["ring_height_m"] == 2.5
        assert plan["spawn_enu"][:2] == [0.0, 0.0]
        assert "shell_envelope_enu" not in plan

    def test_solid_building_keeps_rooftop(self):
        """薄实心楼回归:不触发封闭体分支,维持票45 屋顶环(贴场景可辨)。"""
        plan = build.build_flight_plan(_solid_building_mesh(), np.zeros(3))
        assert plan["ring_kind"] == "rooftop"
        assert "shell_envelope_enu" not in plan

    def test_plan_json_serializable(self):
        plan = build.build_flight_plan(_deep_building_mesh(), np.zeros(3))
        import json
        loaded = json.loads(json.dumps(plan, ensure_ascii=False))
        assert loaded["ring_kind"] == "exterior"
        assert len(loaded["waypoints_enu"]) == 8  # 航点数固定 8,下游口径不动


class TestGroundBase:
    """票76续:坡地场景地面基准修正(用户对质翻案实锤:南楼楼基悬空≈4m)。"""

    def _slope_scene(self) -> trimesh.Trimesh:
        """斜坡碎片(楼足印外侧,与楼投影留 ≥3m 间隙,z 最低≈0.8)+ 悬空楼块(楼基 z=4)。

        板放足印外侧:真实南楼楼底无板(采集不到),包络内只有楼体——合成场景须同构;
        板窄(8m)以保楼核在 bbox 的两轴跨度占比 ≥50%(主导性)。"""
        plate_w = _box([8.0, 20.0, 0.4], [-22.0, 0, 1.0])
        plate_w.apply_transform(trimesh.transformations.rotation_matrix(np.radians(2), [0, 1, 0]))
        plate_e = _box([8.0, 20.0, 0.4], [22.0, 0, 1.2])
        building = _box([30.0, 16.0, 10.0], [0, 0, 9.0])  # 楼基 z=4
        return trimesh.util.concatenate(
            [plate_w.subdivide_to_size(1.0), plate_e.subdivide_to_size(1.0),
             building.subdivide_to_size(1.0)])

    def test_slope_scene_drops_building_to_ground(self):
        mesh = self._slope_scene()
        # drop 前先取墙根基准(与 apply_ground_base 同式),drop 后它应贴 0
        env = build._shell_envelope(mesh, build.SPAWN_Z_M)
        env_m, lo, cell = env
        sel = env_m[np.clip(((mesh.vertices[:, 1] - lo[1]) / cell).astype(int), 0, env_m.shape[0] - 1),
                    np.clip(((mesh.vertices[:, 0] - lo[0]) / cell).astype(int), 0, env_m.shape[1] - 1)]
        z_env = mesh.vertices[sel, 2]
        base_before = float(np.percentile(z_env[z_env > build.SPAWN_Z_M], 1))
        assert base_before >= 4.0  # 楼体悬空(合成基 z=4)
        drop = build.apply_ground_base(mesh)
        assert drop is not None and abs(drop[2] + base_before) < 0.5  # 墙根落 0

    def test_open_yard_no_ground_drop(self):
        assert build.apply_ground_base(_open_yard_mesh()) is None

    def test_already_grounded_no_drop(self):
        assert build.apply_ground_base(_deep_building_mesh()) is None
