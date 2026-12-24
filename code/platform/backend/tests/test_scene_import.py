"""scene_import 单测(票据 21):参数校验/构建管线/坐标与净空口径/SDF 组装。

构建用合成数据:盒体 mesh + 带色点云,不依赖真实重建产物。
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest
import trimesh
from PIL import Image as PILImage

from app.runners.scene_import import validate_params
from scripts import scene_import_build as build


def _room_mesh(cx: float, cy: float) -> trimesh.Trimesh:
    """合成「房间」场景:14×14 地板 + 4 面墙(高 4),整体中心 (cx,cy),细分到 0.6m 边长
    (模拟重建网格顶点密度;纯 8 顶点盒体会让顶点净空/探墙射线全失真)。"""
    def box(extents, center):
        m = trimesh.creation.box(extents=extents)
        m.apply_translation(center)
        return m

    parts = [box([14, 14, 0.2], [cx, cy, 0.1])]
    for dx, dy, ext in ((6.9, 0.0, [0.2, 14, 4]), (-6.9, 0.0, [0.2, 14, 4]),
                        (0.0, 6.9, [14, 0.2, 4]), (0.0, -6.9, [14, 0.2, 4])):
        parts.append(box(ext, [cx + dx, cy + dy, 2.2]))
    return trimesh.util.concatenate([p.subdivide_to_size(0.6) for p in parts])


@pytest.fixture
def recon_workspace(tmp_path: Path) -> Path:
    """伪造 scene_reconstruct 工作区:房间场景(原系中心 (5,-3))+ 带色 fused 点云 + 2 个碰撞 chunk。"""
    ws = tmp_path / "assets" / "reconstruct" / "fakeroom-12345678"
    dense = ws / "dense"
    dense.mkdir(parents=True)

    mesh = _room_mesh(5.0, -3.0)
    mesh.export(dense / "meshed-poisson-simplified.ply")

    pts = mesh.sample(8000)
    rng = np.random.default_rng(7)
    colors = rng.integers(0, 255, size=(len(pts), 3), dtype=np.uint8)
    # 结构化 dtype 写 PLY 点(27B/行:xyz+rgb;np.concatenate 会把 uint8 提升为 float32,勿用)
    rec = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                    ("nx", "<f4"), ("ny", "<f4"), ("nz", "<f4"),
                    ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    arr = np.zeros(len(pts), dtype=rec)
    arr["x"], arr["y"], arr["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    arr["red"], arr["green"], arr["blue"] = colors[:, 0], colors[:, 1], colors[:, 2]
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(pts)}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property float nx\nproperty float ny\nproperty float nz\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
    )
    (dense / "fused.ply").write_bytes(header.encode("ascii") + arr.tobytes())

    coll = dense / "collision"
    coll.mkdir()
    m = trimesh.creation.box(extents=[1.0, 1.0, 1.0])
    m.apply_translation([10.0, -5.0, 0.5])
    m.export(coll / "part_000.obj")
    m.export(coll / "part_001.obj")
    (ws / "report.json").write_text(json.dumps({"dataset": "fakeroom", "mode": "known_poses"}), encoding="utf-8")
    return ws


class TestValidateParams:
    def test_ok(self, tmp_path: Path, recon_workspace: Path):
        cfg = validate_params({"workspace": "fakeroom-12345678"}, tmp_path)
        assert cfg.scene_name == "fakeroom_recon"
        assert cfg.scene_dir == tmp_path / "assets" / "scenes" / "fakeroom_recon"
        assert cfg.dataset == "fakeroom"

    def test_missing_workspace(self, tmp_path: Path):
        with pytest.raises(ValueError, match="workspace 参数非法"):
            validate_params({}, tmp_path)

    def test_missing_products(self, tmp_path: Path):
        (tmp_path / "assets" / "reconstruct" / "empty-11111111").mkdir(parents=True)
        with pytest.raises(ValueError, match="重建产物缺失"):
            validate_params({"workspace": "empty-11111111"}, tmp_path)

    def test_bad_scene_name(self, tmp_path: Path, recon_workspace: Path):
        with pytest.raises(ValueError, match="scene_name 非法"):
            validate_params({"workspace": "fakeroom-12345678", "scene_name": "Bad Name"}, tmp_path)


class TestBuildScene:
    def test_full_build(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        report = build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "fakeroom-12345678")

        # 产物齐全
        for rel in ("visual.glb", "model/model.sdf", "model/model.config", "model/meshes/visual.obj",
                    "model/meshes/collision/part_000.obj", "model/meshes/collision/part_001.obj",
                    "worlds/fakeroom_recon.sdf", "flight_plan.json", "meta.json"):
            assert (scene_dir / rel).is_file(), rel

        # 坐标口径:xy 居中(原系中心 (5,-3))、地板 z=0
        meta = report["meta"]
        assert meta["frame_offset"] == pytest.approx([-5.0, 3.0, 0.0], abs=0.3)
        assert meta["bbox_local_m"]["min"] == pytest.approx([-7.0, -7.0, 0.0], abs=0.3)
        assert meta["bbox_local_m"]["max"] == pytest.approx([7.0, 7.0, 4.2], abs=0.3)
        assert meta["collision_chunks"] == 2
        assert meta["vertex_colored"] is True

        # 碰撞 chunk 同变换(原中心 (10,-5,0.5) + offset)
        off = np.asarray(meta["frame_offset"])
        chunk = trimesh.load(scene_dir / "model/meshes/collision/part_000.obj", force="mesh")
        assert chunk.bounds.mean(axis=0) == pytest.approx(np.array([10.0, -5.0, 0.5]) + off, abs=1e-6)

    def test_glb_has_vertex_colors(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t")
        glb = trimesh.load(scene_dir / "visual.glb", force="mesh")
        assert glb.visual.kind == "vertex"
        rgba = np.asarray(glb.visual.vertex_colors)
        assert rgba.shape[1] == 4 and (rgba[:, :3] > 0).any()

    def test_model_sdf_coacd_collisions(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t")
        sdf = (scene_dir / "model" / "model.sdf").read_text(encoding="utf-8")
        assert sdf.count("<collision name=\"coacd_") == 2
        assert "<uri>meshes/visual.obj</uri>" in sdf  # C16:视觉走 OBJ,不走 glb
        assert "<static>true</static>" in sdf

    def test_world_sdf_conventions(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t")
        world = (scene_dir / "worlds" / "fakeroom_recon.sdf").read_text(encoding="utf-8")
        assert '<world name="fakeroom_recon">' in world
        assert "spherical_coordinates" in world  # 假 GPS 起算点(同 v1)
        assert "ground_plane" in world  # 地面兜底

    def test_flight_plan_geometry(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        report = build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t")
        plan = report["plan"]
        assert len(plan["waypoints_enu"]) == 8
        r = plan["ring_radius_m"]
        z = plan["ring_height_m"]
        cx, cy = plan["ring_center_enu"]
        for x, y, zz in plan["waypoints_enu"]:
            assert math.hypot(x - cx, y - cy) == pytest.approx(r, abs=1e-3)
            assert zz == pytest.approx(z, abs=1e-6)
            assert zz > 0  # 地上
        # 盒体 4×3×2:环心净空大,wall_probe 应找到撞面
        assert plan["wall_probe"] is not None
        assert plan["wall_probe"]["hit_distance_m"] >= 2.0

    def test_plan_bbox_written(self, tmp_path: Path, recon_workspace: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t")
        plan = json.loads((scene_dir / "flight_plan.json").read_text(encoding="utf-8"))
        assert plan["bbox_local_m"]["dims"] == pytest.approx([14.0, 14.0, 4.2], abs=0.6)


class TestPlyReader:
    def test_reads_points_and_colors(self, recon_workspace: Path):
        xyz, rgb = build.read_binary_ply_points(recon_workspace / "dense" / "fused.ply")
        assert xyz.shape[1] == 3
        assert rgb is not None and rgb.shape[1] == 3
        assert rgb.dtype == np.uint8

    def test_rejects_ascii(self, tmp_path: Path):
        p = tmp_path / "ascii.ply"
        p.write_text("ply\nformat ascii 1.0\nelement vertex 0\nend_header\n", encoding="ascii")
        with pytest.raises(ValueError, match="binary_little_endian"):
            build.read_binary_ply_points(p)


# ================= 票据 24:replica 直连模式 =================


def _colored_room_mesh(subdiv: float = 2.0) -> trimesh.Trimesh:
    """合成「带顶点色的室内房间」网格(票据 24 replica 直连输入形态):
    8.6×4.2×2.7 房间 + 一张桌子(家具=真实障碍),顶点色红,粗细分到 subdiv 米控面数。"""
    def box(extents, center):
        m = trimesh.creation.box(extents=extents)
        m.apply_translation(center)
        return m

    parts = [box([8.6, 4.2, 0.2], [0, 0, 0.1])]
    for dx, dy, ext in ((4.2, 0.0, [0.2, 4.2, 2.7]), (-4.2, 0.0, [0.2, 4.2, 2.7]),
                        (0.0, 2.0, [8.6, 0.2, 2.7]), (0.0, -2.0, [8.6, 0.2, 2.7])):
        parts.append(box(ext, [dx, dy, 1.35]))
    parts.append(box([1.2, 0.8, 0.75], [1.5, 0.5, 0.375]))
    mesh = trimesh.util.concatenate([p.subdivide_to_size(subdiv) for p in parts])
    rgba = np.zeros((len(mesh.vertices), 4), dtype=np.uint8)
    rgba[:, 0], rgba[:, 3] = 200, 255
    mesh.visual = trimesh.visual.ColorVisuals(mesh=mesh, vertex_colors=rgba)
    return mesh


def _colored_room_ply(path: Path, subdiv: float = 2.0) -> trimesh.Trimesh:
    mesh = _colored_room_mesh(subdiv)
    mesh.export(path)
    return mesh


def _simple_concave_ply(path: Path) -> trimesh.Trimesh:
    """最小可飞凹形场景 ply:地板板 + 一堵墙(两盒拼合)。

    CoACD 耗时随几何凹性而非纯面数(1068 面房间 68s vs 24 面两盒 0.3s,实测),
    全构建测试用本场景保秒级;航线档测试另用房间网格直调 build_flight_plan。"""
    floor = trimesh.creation.box(extents=[8.0, 6.0, 0.2])
    floor.apply_translation([0.0, 0.0, 0.1])
    wall = trimesh.creation.box(extents=[0.2, 6.0, 2.7])
    wall.apply_translation([3.5, 0.0, 1.35])
    mesh = trimesh.util.concatenate([floor, wall])
    rgba = np.zeros((len(mesh.vertices), 4), dtype=np.uint8)
    rgba[:, 0], rgba[:, 3] = 200, 255
    mesh.visual = trimesh.visual.ColorVisuals(mesh=mesh, vertex_colors=rgba)
    mesh.export(path)
    return mesh


@pytest.fixture
def replica_ply(tmp_path: Path) -> Path:
    """房间网格(航线/减面测试用)。"""
    ply = tmp_path / "datasets" / "replica" / "fake_0" / "mesh.ply"
    ply.parent.mkdir(parents=True)
    _colored_room_ply(ply)
    return ply


@pytest.fixture
def simple_ply(tmp_path: Path) -> Path:
    """凹形网格(全构建测试用,CoACD 秒级)。"""
    ply = tmp_path / "datasets" / "replica" / "simple_0" / "mesh.ply"
    ply.parent.mkdir(parents=True)
    _simple_concave_ply(ply)
    return ply


class TestValidateParamsReplica:
    def test_replica_ok(self, tmp_path: Path, replica_ply: Path):
        cfg = validate_params({"source": "replica", "replica_scene": "fake_0"}, tmp_path)
        assert cfg.scene_name == "replica_fake_0"
        assert cfg.mesh_ply == replica_ply
        assert cfg.dataset == "replica/fake_0"
        assert cfg.scene_dir == tmp_path / "assets" / "scenes" / "replica_fake_0"

    def test_replica_custom_scene_name(self, tmp_path: Path, replica_ply: Path):
        cfg = validate_params({"source": "replica", "replica_scene": "fake_0", "scene_name": "hotel_two"}, tmp_path)
        assert cfg.scene_name == "hotel_two"

    def test_replica_missing_mesh(self, tmp_path: Path):
        with pytest.raises(ValueError, match="Replica 网格缺失"):
            validate_params({"source": "replica", "replica_scene": "nope"}, tmp_path)

    def test_replica_bad_scene(self, tmp_path: Path):
        with pytest.raises(ValueError, match="replica_scene 参数非法"):
            validate_params({"source": "replica", "replica_scene": "Bad Scene"}, tmp_path)

    def test_bad_source(self, tmp_path: Path):
        with pytest.raises(ValueError, match="source 参数非法"):
            validate_params({"source": "wat"}, tmp_path)

    def test_replica_decimate_range(self, tmp_path: Path, replica_ply: Path):
        with pytest.raises(ValueError, match="decimate_faces"):
            validate_params({"source": "replica", "replica_scene": "fake_0", "decimate_faces": 1000}, tmp_path)


class TestDecimateMesh:
    def test_reduces_and_keeps_colors(self):
        mesh = _colored_room_mesh(subdiv=0.2)
        dec, did = build.decimate_mesh(mesh, 3000)
        assert did and len(dec.faces) <= 3000
        assert dec.visual.kind == "vertex"

    def test_skip_when_below_target(self):
        mesh = _colored_room_mesh(subdiv=2.0)
        same, did = build.decimate_mesh(mesh, 500_000)
        assert not did and same is mesh

    def test_iterates_when_single_pass_stalls(self, monkeypatch):
        """单轮减面停在中间档(hautefort 4M 面实测 150k 目标只到 201k)→ 迭代到达目标。"""
        real = trimesh.Trimesh.simplify_quadric_decimation
        calls = {"n": 0}

        def lazy_first_pass(self, face_count):
            calls["n"] += 1
            if calls["n"] == 1:  # 首轮只减 1 面=模拟停在中间档
                return real(self, face_count=len(self.faces) - 1)
            return real(self, face_count=face_count)

        monkeypatch.setattr(trimesh.Trimesh, "simplify_quadric_decimation", lazy_first_pass)
        mesh = _colored_room_mesh(subdiv=0.2)
        dec, did = build.decimate_mesh(mesh, 1000)
        assert did and calls["n"] >= 2 and len(dec.faces) <= 1000

    def test_iteration_stops_on_no_progress(self, monkeypatch):
        """拓扑下限减不动(每轮结果恒定=零进展)→ 防死循环退出,返回当前最优。"""
        real = trimesh.Trimesh.simplify_quadric_decimation
        calls = {"n": 0}
        stuck = {"mesh": None}

        def stuck_pass(self, face_count):
            calls["n"] += 1
            if stuck["mesh"] is None:  # 首轮减半(仍>目标),其后恒定面数=零进展
                stuck["mesh"] = real(self, face_count=len(self.faces) // 2)
            return stuck["mesh"].copy()

        monkeypatch.setattr(trimesh.Trimesh, "simplify_quadric_decimation", stuck_pass)
        mesh = _colored_room_mesh(subdiv=0.2)
        dec, did = build.decimate_mesh(mesh, 10)
        assert did and calls["n"] == 2 and len(dec.faces) < len(mesh.faces)


class TestBuildSceneReplica:
    def test_full_build(self, tmp_path: Path, simple_ply: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "replica_simple_0"
        report = build.build_scene_replica(simple_ply, scene_dir, "replica_simple_0", coacd_threshold=0.25)

        for rel in ("visual.glb", "model/model.sdf", "model/model.config", "model/meshes/visual.obj",
                    "worlds/replica_simple_0.sdf", "flight_plan.json", "meta.json"):
            assert (scene_dir / rel).is_file(), rel

        meta = report["meta"]
        assert meta["source_kind"] == "replica_direct"
        assert meta["dataset"] == "replica/simple_0"
        assert meta["vertex_colored"] is True
        chunks = sorted((scene_dir / "model" / "meshes" / "collision").glob("part_*.obj"))
        shells = sorted((scene_dir / "model" / "meshes" / "collision").glob("shell_*.obj"))
        assert meta["collision_chunks"] == len(chunks) + len(shells) >= 1

        # 碰撞体 = 全凸包、零盒基元(C16 替换本体);chunk OBJ 带法线(dartsim C 坑)
        sdf = (scene_dir / "model" / "model.sdf").read_text(encoding="utf-8")
        assert sdf.count("<box>") == 0
        assert sdf.count('<collision name="coacd_') == len(chunks) + len(shells)
        for c in [*chunks, *shells]:
            assert "vn " in c.read_text(encoding="ascii", errors="ignore"), c.name

        # 地板 z=0 坐标口径(原始 ply 地板在 -0.1)
        assert meta["bbox_local_m"]["min"][2] == pytest.approx(0.0, abs=0.1)

        glb = trimesh.load(scene_dir / "visual.glb", force="mesh")
        assert glb.visual.kind == "vertex"

    def test_plan_indoor_profile(self, replica_ply: Path):
        mesh = build.load_replica_mesh(replica_ply)
        mesh.apply_translation(build.compute_frame(mesh))
        plan = build.build_flight_plan(mesh, np.zeros(3), profile_name="indoor")
        assert plan["profile"] == "indoor"
        assert plan["ring_radius_m"] <= 2.0
        # 高度档自适应:环高不得超过最高候选档(0.8H)
        assert plan["ring_height_m"] <= build.indoor_heights(mesh)[0] + 1e-9
        assert plan["min_ring_clearance_m"] >= build.INDOOR_CLEARANCE_MIN_M
        assert plan["speed_mps"] == build.SPEED_INDOOR_MPS
        # 家具(桌子 bbox x[0.9,2.1] y[0.1,0.9] z[0,0.75])不得吞环上航点
        # (高带航点可悬于桌上方,净空 ≥0.5 由规划器硬判;此处只判几何含入)
        for x, y, z in plan["waypoints_enu"]:
            assert not (0.9 <= x <= 2.1 and 0.1 <= y <= 0.9 and z <= 0.75), (x, y, z)
        assert plan["wall_probe"] is not None
        assert 1.0 <= plan["wall_probe"]["hit_distance_m"] <= 10.0

    def test_plan_rejects_spawn_inside_sparse_table(self):
        """office_0 实飞实锤回归:减面平坦区顶点稀疏 → 顶点近似把凸包内部误判净空。

        高桌(顶 z=1.5,仅 8 顶点)立于房间中央:spawn (0,0,1.2) 在桌体内,但最近顶点
        (桌角,0.78m)让顶点净空「达标」;surface 采样 + 凸包含入判定必须拒绝并另选址。
        """
        mesh = _colored_room_mesh(subdiv=2.0)
        table = trimesh.creation.box(extents=[1.2, 0.8, 1.5])  # 不细分:平坦大面+稀疏顶点
        table.apply_translation([0.0, 0.0, 0.75])
        mesh = trimesh.util.concatenate([mesh, table])

        # 陷阱自证:纯顶点近似(旧后端)会把 spawn 选进桌体
        vertex_tree = __import__("scipy.spatial", fromlist=["cKDTree"]).cKDTree(mesh.vertices)
        d = float(vertex_tree.query(np.array([[0.0, 0.0, 1.2]]))[0][0])
        assert d >= build.INDOOR_PROBE_CLEARANCE  # 顶点口径误判净空足够

        plan = build.build_flight_plan(mesh, np.zeros(3), profile_name="indoor")
        sp = np.array([plan["spawn_enu"]], dtype=np.float64)
        wps = np.array(plan["waypoints_enu"], dtype=np.float64)
        # 出生点与环上航点均不得在桌体(bbox 判)内
        for p, name in ((sp[0], "spawn"), *[(w, f"wp{i}") for i, w in enumerate(wps)]):
            in_table = (abs(p[0]) <= 0.6 and abs(p[1]) <= 0.4 and p[2] <= 1.5)
            assert not in_table, f"{name} 落在桌体内:{p}"

    def test_coacd_report_written(self, tmp_path: Path, simple_ply: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "replica_simple_0"
        build.build_scene_replica(simple_ply, scene_dir, "replica_simple_0", coacd_threshold=0.25)
        rep = json.loads(
            (scene_dir / "model" / "meshes" / "collision" / "coacd_report.json").read_text(encoding="utf-8"))
        assert rep["parts"] >= 1 and rep["in_faces"] > 0
        assert rep["air_filler_filter"]["kept"] >= 1


class TestAirFillerFilter:
    """贴面过滤(票据 24 实锤:CoACD 分块凸包吞室内空气,物理上无路可飞)。"""

    def _surface_tree(self, mesh: trimesh.Trimesh):
        return build.surface_clearance_tree(mesh)

    def test_slab_kept_air_filler_dropped(self, tmp_path: Path):
        # 场景 = 一面薄墙(竖板);贴墙薄块保留,悬空大盒(远离一切表面)剔除
        wall = trimesh.creation.box(extents=[0.1, 4.0, 2.7])
        wall.apply_translation([0.0, 0.0, 1.35])
        scene_mesh = wall
        tree = self._surface_tree(scene_mesh)

        slab = trimesh.creation.box(extents=[0.12, 3.8, 2.5])  # 紧贴墙(厚 0.12)
        slab.apply_translation([0.0, 0.0, 1.35])
        air_filler = trimesh.creation.box(extents=[1.5, 2.5, 2.4])  # 中心 (2,0,1.2),悬空,三轴皆大
        air_filler.apply_translation([2.0, 0.0, 1.2])
        f_slab = build._hug_frac(slab, tree)
        f_air = build._hug_frac(air_filler, tree)
        assert f_slab >= build.HUG_FRAC_MIN
        assert f_air < build.HUG_FRAC_MIN

    def test_filter_deletes_dropped_objs(self, tmp_path: Path, simple_ply: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "replica_simple_0"
        build.build_scene_replica(simple_ply, scene_dir, "replica_simple_0", coacd_threshold=0.25)
        coll = scene_dir / "model" / "meshes" / "collision"
        rep = json.loads((coll / "coacd_report.json").read_text(encoding="utf-8"))
        kept_files = len(list(coll.glob("part_*.obj")))
        assert rep["air_filler_filter"]["kept"] == kept_files
        # 简单场景(地板+墙)全部贴面,过滤不应误伤
        assert rep["air_filler_filter"]["dropped"] == 0
        sdf = (scene_dir / "model" / "model.sdf").read_text(encoding="utf-8")
        assert sdf.count('<collision name="coacd_') == kept_files + len(list(coll.glob("shell_*.obj")))

    def test_shell_hulls_guaranteed(self, tmp_path: Path, simple_ply: Path):
        """结构壳:墙/地/顶碰撞几何化保证(票据 24 终版——墙块被过滤时壳仍兜底)。"""
        scene_dir = tmp_path / "assets" / "scenes" / "replica_simple_0"
        build.build_scene_replica(simple_ply, scene_dir, "replica_simple_0", coacd_threshold=0.25)
        coll = scene_dir / "model" / "meshes" / "collision"
        shells = sorted(coll.glob("shell_*.obj"))
        assert len(shells) >= 1
        names = {p.stem.removeprefix("shell_").split("_")[0] for p in shells}
        assert "floor" in names  # 地板壳必在(落地出生面)
        for p in shells:
            m = trimesh.load(p, force="mesh", process=False)
            assert "vn " in p.read_text(encoding="ascii", errors="ignore")  # dartsim 法线要求
            assert m.is_convex


class TestVisualMeshTexture:
    """票44 visual_mesh:纹理网格覆盖顶点色 glb(几何/碰撞/航线仍以 simplified 为准)。"""

    @pytest.fixture
    def textured_glb(self, recon_workspace: Path) -> Path:
        m = trimesh.creation.box(extents=[3.0, 3.0, 3.0])
        m.apply_translation([5.0, -3.0, 1.5])  # 与 simplified 房间同域
        img = PILImage.new("RGB", (4, 4), (180, 60, 30))
        uv = np.full((len(m.vertices), 2), 0.5)
        m.visual = trimesh.visual.TextureVisuals(uv=uv, image=img)
        p = recon_workspace / "dense" / "visual_textured.glb"
        m.export(p)
        return p

    def test_validate_params_pass_through(self, tmp_path: Path, recon_workspace: Path, textured_glb: Path):
        cfg = validate_params({"workspace": "fakeroom-12345678", "visual_mesh": "dense/visual_textured.glb"}, tmp_path)
        assert cfg.visual_mesh == textured_glb

    def test_validate_params_defaults_none(self, tmp_path: Path, recon_workspace: Path):
        assert validate_params({"workspace": "fakeroom-12345678"}, tmp_path).visual_mesh is None

    def test_validate_params_missing_file(self, tmp_path: Path, recon_workspace: Path):
        with pytest.raises(ValueError, match="visual_mesh 纹理网格不存在"):
            validate_params({"workspace": "fakeroom-12345678", "visual_mesh": "dense/nope.glb"}, tmp_path)

    def test_build_scene_uses_texture(self, tmp_path: Path, recon_workspace: Path, textured_glb: Path):
        scene_dir = tmp_path / "assets" / "scenes" / "fakeroom_recon"
        report = build.build_scene(recon_workspace, scene_dir, "fakeroom_recon", "fakeroom", "t",
                                   visual_mesh=textured_glb)
        meta = report["meta"]
        assert meta["visual_source"] == "texture"
        assert meta["vertex_colored"] is False
        assert meta["textured_faces"] == 12  # 盒体 12 三角

        # glb 加载回来带纹理材质(几何=纹理盒,非 simplified 房间)
        scene = trimesh.load(scene_dir / "visual.glb", force="scene")
        assert scene.geometry
        kinds = {g.visual.kind for g in scene.geometry.values()}
        assert "texture" in kinds

        # 几何/航线/bbox 仍以 simplified 房间为基准(盒子不改变这些口径)
        assert meta["bbox_local_m"]["min"] == pytest.approx([-7.0, -7.0, 0.0], abs=0.3)
        assert (scene_dir / "flight_plan.json").is_file()
        # Gazebo 灰模 OBJ 仍从 simplified 导出
        assert (scene_dir / "model" / "meshes" / "visual.obj").is_file()
        obj = (scene_dir / "model" / "meshes" / "visual.obj").read_text(encoding="ascii", errors="ignore")
        assert "vn " in obj
