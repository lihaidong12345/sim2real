"""票 128a · hautefort 结构化基准接入单测（dog_loop 数据键 / coverage 门限 / 环线契约）。

覆盖三处数据键约定：
  1. dog_loop.json `walk_z_max` → coverage_plan.walkability_grid 逐场景地面门限
     （缺省 0.3 = kannonzaki plane 口径零变化；hautefort 街面 z p50≈0.43）。
  2. dog_loop.json `ground_plane` → scene_l0.build_scene mesh 模式兜底 plane 显式开关
     （双层场景:街面高于 plane 时 ray_ground 读成 plane 层 → 狗嵌面出生;
       hautefort 终态走 hfield 不用此键,键语义以合成场景桩锁定）。
  3. hautefort 场景数据契约（hfield 环线/许可三键/碰撞件）。

walkability_grid/默认兜底分支需 mujoco（base 跳过,venv 探针同口径复验）。
"""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
ROOT = M4P.parents[4]


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))  # coverage_plan 内部 import scene_l0 同目录平铺
    spec = importlib.util.spec_from_file_location(f"m4p_t128a_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t128a_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def l0():
    return _load("scene_l0")


@pytest.fixture(scope="module")
def cov():
    return _load("coverage_plan")


# ---- 1. walk_z_max 逐场景门限（mujoco） ----

def test_walkability_grid_walk_z_max_param(cov):
    """walkability_grid 门限参数化:同一栅格,0.3 vs 0.8 门限的收窄单调性
    （hautefort 街面 z −0.2~0.5,0.8 门限应保留街面、0.3 只剩边角）。"""
    mujoco = pytest.importorskip("mujoco")
    scene_l0 = _load("scene_l0")
    objs = scene_l0.ground_probe_objs("hautefort")
    copy_dir = scene_l0.ensure_collision_copy("hautefort", "b2")
    model, data = scene_l0._load_probe_model("hautefort", objs, copy_dir)
    lo, hi = scene_l0.scene_bbox("hautefort")
    # 3 元 bbox：walkability_grid 以 hi[2]+1 为射线起点（签名随 t128 walk_z_max 漂移到
    # 3 元；同 coverage_plan 调用方口径，z 向不外扩）
    bbox = (lo - [4.0, 4.0, 0.0], hi + [4.0, 4.0, 0.0])
    walk_loose, _, meta = cov.walkability_grid(model, data, bbox, res=1.0, walk_z_max=0.8)
    walk_strict, _, _ = cov.walkability_grid(model, data, bbox, res=1.0, walk_z_max=0.3)
    assert meta["res"] == 1.0
    assert int(walk_loose.sum()) >= int(walk_strict.sum()) > 0


# ---- 2. ground_plane 数据键（cfg override 路径;合成场景桩,无 mujoco） ----

def _fake_scene(tmp_path, dog_loop: dict | None):
    scenes = tmp_path / "assets" / "scenes" / "fake_scene"
    (scenes / "model" / "meshes" / "collision").mkdir(parents=True)
    # 闭立方体（0.4m，缩在 bbox 角）12 面：零体积/单面 mesh 被 MuJoCo 编译期拒绝或靠
    # 采样点压线的边缘几何通过（t128a 挂账"环境敏感"实锤）；盒体避开 (0.5,0.5) 采样点
    # → 探针无命中 → 覆盖率 0%<95% → 兜底开（与"空旷盒凸包"注释语义一致）
    (scenes / "model" / "meshes" / "collision" / "part_000.obj").write_text(
        "v 0 0 0\nv .4 0 0\nv 0 .4 0\nv 0 0 .4\nv .4 .4 0\nv .4 0 .4\nv 0 .4 .4\nv .4 .4 .4\n"
        "f 4 6 8\nf 4 8 7\n"    # top z=0.4
        "f 1 3 5\nf 1 5 2\n"    # bottom z=0
        "f 1 7 3\nf 1 4 7\n"    # x=0
        "f 2 5 8\nf 2 8 6\n"    # x=0.4
        "f 1 2 6\nf 1 6 4\n"    # y=0
        "f 3 8 5\nf 3 7 8\n")   # y=0.4
    (scenes / "meta.json").write_text(json.dumps({
        "scene": "fake_scene",
        "bbox_local_m": {"min": [0, 0, 0], "max": [1, 1, 1]}}))
    if dog_loop is not None:
        (scenes / "dog_loop.json").write_text(json.dumps(dog_loop))
    return tmp_path / "assets" / "scenes"


def test_build_scene_ground_plane_cfg_override(l0, tmp_path, monkeypatch):
    """dog_loop ground_plane=false → 兜底 plane 关,不走覆盖率探针(无 mujoco 依赖)。"""
    root = _fake_scene(tmp_path, {"ground_plane": False})
    monkeypatch.setattr(l0, "scenes_root", lambda: root)
    info = l0.build_scene("fake_scene", mode="mesh")
    assert info["ground_plane"] is False
    assert info["n_geoms"] == len(info["objs"])  # 无 plane 追加


def test_build_scene_ground_plane_default_unchanged(l0, tmp_path, monkeypatch):
    """无 ground_plane 键 → 自动判定路径保留(覆盖率探针需 mujoco;base 跳过)。"""
    pytest.importorskip("mujoco")
    root = _fake_scene(tmp_path, None)
    monkeypatch.setattr(l0, "scenes_root", lambda: root)
    info = l0.build_scene("fake_scene", mode="mesh")
    # 探针采样 (0.5,0.5) 在盒体外 → 无命中 → 覆盖率 0%<95% → 兜底开
    assert info["ground_plane"] is True
    assert info["n_geoms"] == len(info["objs"]) + 1


# ---- 3. hautefort 场景数据契约 ----

def test_hautefort_scene_contract(l0):
    cfg = l0.load_dog_cfg("hautefort")
    assert cfg is not None
    # 票 135 台地重建:混合世界(l0_ground=terrain+地面型凸包剔除,131 机制)——
    # 旧 hfield 模式(凸包射线采样,−0.29m 系统差/2.8m 悬崖根因)退役,历史留 cfg spawn_note
    assert cfg.get("l0_mode") is None  # mode 回默认 mesh
    assert cfg["l0_ground"] == "terrain"
    assert cfg["cull_ground_hulls"] is True
    assert 3.0 < cfg["walk_z_max"] <= 3.5  # 票209 台地街面(z 2.4~3.0)入域门限;
    # 0.8=北环对账历史口径(dog_loop note 留档),0.8 曾把台地整片拒出缺省掩码
    # (甜甜圈/双孤岛=plan_custom 409 根因,t268 三源对账定一)
    assert len(cfg["waypoints_enu"]) == 8  # 椭圆环 8 点
    assert cfg["loop"] is True

    meta = l0.load_meta("hautefort")
    assert meta["license"] == "CC BY 4.0"
    assert "hautefort" in meta["credits"].lower()
    assert meta["source_url"].startswith("https://sketchfab.com/")
    assert meta["collision_chunks"] == len(l0.collision_obj_paths("hautefort"))

    plan = json.loads((l0.scenes_root() / "hautefort" / "coverage_patrol.json").read_text("utf-8"))
    assert plan["profile"] == "coverage_patrol"
    assert len(plan["waypoints_enu"]) == 40  # 环×5 圈（L3 dump 数据集计划）
    walk_npz = l0.scenes_root() / "hautefort" / "coverage_walk.npz"
    assert walk_npz.is_file()
