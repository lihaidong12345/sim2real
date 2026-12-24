"""票56 Mill19 真任务接入测试——足迹分析纯逻辑 + 出货物理代理资产集成校验。

两部分:
  纯逻辑:footprint() 合成楼体恢复 OBB(yaw/半轴/楼顶/opac 实心判据/确定性)、
          稀疏 junk 簇被连通域+密度阈值剔除;
  集成(资产在盘才跑):mill19 四件套过 validate_scene_dir、flight_plan 结构与
          OBB 对质、waypoints↔flight_plan 同源对质、model/world SDF 内容纪律
          (零 plugin/spherical 同源/带法线 OBJ)、meta 合并后注册仍 meshless、
          m2b 容量预检(密化 ≤50 点/体素帽)与障碍点云采样钳制。
"""
import importlib.util
import json
import math
import re
from pathlib import Path

import numpy as np
import pytest

BACKEND = Path(__file__).resolve().parents[1]
ROOT = BACKEND.parents[2]
SCRIPTS = BACKEND / "scripts"
ASSETS = BACKEND / "app" / "runners" / "assets"
SCENE_DIR = ROOT / "assets" / "scenes" / "mill19_building"
WPS_PATH = ROOT / "assets" / "waypoints" / "mill19-ring.waypoints"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


m19 = _load("mill19_world_build", SCRIPTS / "mill19_world_build.py")

# ---------- 足迹分析纯逻辑(合成数据,不依赖 PLY) ----------


def _synthetic_building(with_ghost: bool = True):
    rng = np.random.default_rng(56)
    yaw = math.radians(30.0)
    u = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-math.sin(yaw), math.cos(yaw)])
    c = np.array([10.0, 60.0])
    t = rng.uniform(-100.0, 100.0, 40_000)
    s = rng.uniform(-8.0, 8.0, 40_000)
    y = rng.uniform(0.5, 26.0, 40_000)
    xz = c[None, :] + t[:, None] * u + s[:, None] * n
    pts = np.column_stack([xz[:, 0], y, xz[:, 1]])
    opac = np.full(len(pts), 0.9)
    if with_ghost:  # 楼顶上方低透明 ghost(opac<0.5 不得抬楼顶)
        gxz = c[None, :] + rng.uniform(-80, 80, 2_000)[:, None] * u
        pts = np.vstack([pts, np.column_stack([gxz[:, 0], rng.uniform(26.5, 27.9, 2_000), gxz[:, 1]])])
        opac = np.concatenate([opac, np.full(2_000, 0.2)])
    return pts, opac, c, yaw


def test_footprint_recovers_obb():
    pts, opac, c, yaw_deg = _synthetic_building()
    fp = m19.footprint(pts, opac)
    assert abs(fp["yaw_deg"] - math.degrees(yaw_deg)) < 1.0
    # 极值口径:半轴 = 真半轴 + 半格 + 余量(采样满格时端部贴近真值)
    assert fp["half_u_m"] == pytest.approx(100 + m19.CELL / 2 + m19.MARGIN, abs=4)
    assert fp["half_n_m"] == pytest.approx(8 + m19.CELL / 2 + m19.MARGIN, abs=4)
    assert 25.5 <= fp["roof_m"] <= 26.6  # ghost(opac 0.2)不得抬楼顶
    assert m19.footprint(pts, opac) == fp  # 确定性


def test_footprint_drops_sparse_junk_cluster():
    pts, opac, _, _ = _synthetic_building()
    rng = np.random.default_rng(7)
    # 100m 外稀疏簇(40×40m 洒 60 点,8-28m 高):密度阈值+连通域必须剔除
    j = np.column_stack([rng.uniform(300, 340, 60), rng.uniform(8, 28, 60), rng.uniform(500, 540, 60)])
    pts2 = np.vstack([pts, j])
    opac2 = np.concatenate([opac, np.full(60, 0.9)])
    fp0 = m19.footprint(pts, opac)
    fp1 = m19.footprint(pts2, opac2)
    # junk 簇每格 <1 点远低于密度阈值:几何结果不变(仅 band_points 输入计数含它)
    fp0.pop("band_points")
    fp1.pop("band_points")
    assert fp1 == fp0
    assert abs(fp0["center"][0] - 10.0) < 30 and abs(fp0["center"][1] - 60.0) < 30  # 选中的是楼


# ---------- 集成:出货资产在盘才跑 ----------

_REQUIRED = [
    SCENE_DIR / "model" / "model.sdf",
    SCENE_DIR / "worlds" / "mill19_building.sdf",
    SCENE_DIR / "flight_plan.json",
    SCENE_DIR / "model" / "meshes" / "visual.obj",
    SCENE_DIR / "model" / "meshes" / "collision" / "shell_building.obj",
    WPS_PATH,
]
_HAS_ASSETS = all(p.is_file() for p in _REQUIRED)
_skip_no_assets = pytest.mark.skipif(not _HAS_ASSETS, reason="mill19 物理代理资产未构建(先跑 mill19_world_build.py)")


@_skip_no_assets
def test_mill19_scene_dir_valid():
    from app.runners.scene_support import validate_scene_dir

    assert validate_scene_dir("mill19_building", ROOT) == SCENE_DIR


@_skip_no_assets
def test_flight_plan_structure():
    from app.runners.scene_support import ground_spawn, is_indoor_plan, load_flight_plan

    from app.runners.scene_support import load_flight_plan

    plan = load_flight_plan(SCENE_DIR / "flight_plan.json")
    assert plan["scene"] == "mill19_building"
    assert plan["ring_kind"] == "orbit" and not is_indoor_plan(plan)  # 户外 → GPS 定位
    assert len(plan["waypoints_enu"]) == 8
    assert plan["min_ring_clearance_m"] >= m19.MIN_RING_CLEARANCE
    sp = ground_spawn(plan)
    assert sp[2] == 0.2  # 落地出生
    cx, cy = plan["ring_center_enu"]
    for x, y, z in plan["waypoints_enu"]:
        assert z == plan["ring_height_m"]
        assert math.hypot(x - cx, y - cy) == pytest.approx(plan["ring_radius_m"], abs=0.01)
    # 环心=楼心(meta physics.obb 对质,gazebo y=−z_p)
    obb = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))["physics"]["obb"]
    assert (cx, cy) == pytest.approx((obb["center"][0], -obb["center"][1]), abs=0.01)


@_skip_no_assets
def test_waypoints_match_flight_plan():
    from app.runners.scene_support import load_flight_plan
    from app.services.waypoints import parse_text

    plan = load_flight_plan(SCENE_DIR / "flight_plan.json")
    wf = parse_text(WPS_PATH.read_text(encoding="utf-8"), "mill19-ring")
    assert wf.scene == "mill19_building"
    assert len(wf.wps) == len(plan["waypoints_enu"])
    for w, (x, y, z) in zip(wf.wps, plan["waypoints_enu"]):
        assert math.dist((w.x, w.y, w.z), (x, y, z)) < 0.01  # 单一天真源:同环数值
    # ORIGIN 与 world spherical_coordinates 同源(防误飞/LLA mission 前提)
    world = (SCENE_DIR / "worlds" / "mill19_building.sdf").read_text(encoding="utf-8")
    m = re.search(r"<latitude_deg>([^<]+)</latitude_deg>.*?<longitude_deg>([^<]+)</longitude_deg>"
                  r".*?<elevation>([^<]+)</elevation>", world, re.S)
    assert tuple(float(v) for v in m.groups()) == pytest.approx(wf.origin)


@_skip_no_assets
def test_model_and_world_sdf_discipline():
    sdf = (SCENE_DIR / "model" / "model.sdf").read_text(encoding="utf-8")
    assert "meshes/visual.obj" in sdf and "meshes/collision/shell_building.obj" in sdf
    world = (SCENE_DIR / "worlds" / "mill19_building.sdf").read_text(encoding="utf-8")
    assert "<plugin" not in world  # C33/票39 红线:world 不得声明 plugin 系统
    assert "<size>1600.0 1600.0</size>" in world  # 大平面地面(mill19 档)
    assert "<static>true</static>" in sdf
    # OBJ 带法线且法线数=顶点数(dartsim:法线数≠顶点数即 submesh ignore,实飞 segfault 实证)
    obj = (SCENE_DIR / "model" / "meshes" / "visual.obj").read_text(encoding="utf-8")
    nv = len(re.findall(r"^v ", obj, re.M))
    nf = len(re.findall(r"^f ", obj, re.M))
    nvn = len(re.findall(r"^vn ", obj, re.M))
    assert (nv, nf, nvn) == (8, 12, 8)
    # gazebo y=−z_p(负半区)、z 从 0 起地板
    verts = [(float(a), float(b), float(c))
             for a, b, c in re.findall(r"^v ([-\d.]+) ([-\d.]+) ([-\d.]+)", obj, re.M)]
    assert min(v[1] for v in verts) < 0  # gazebo y=−z_p(负半区)
    assert min(v[2] for v in verts) == pytest.approx(0.0, abs=1e-6)  # 地板 z=0


@_skip_no_assets
def test_meta_merged_and_registry_stays_meshless():
    meta = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))
    assert "splat" in meta and "bbox_platform_m" in meta  # splat 域原样
    assert "physics" in meta and "flight" in meta  # 票56 域并入
    # 票58 修订:mill19 出根 visual.glb(mesh+splat 双档,splat 仍默认呈现档);
    # 旧「根 glb 缺席」政策由本断言接替——glb 在盘且 public 副本同步
    assert (SCENE_DIR / "visual.glb").exists()
    assert (ROOT / "code/platform/frontend/public/assets/replica/mill19_building.glb").exists()

    from app.services import scene_registry

    orig = scene_registry.project_root
    scene_registry.project_root = lambda: ROOT
    try:
        entry = next(e for e in scene_registry.scan_platform_scenes() if e["name"] == "mill19_building")
    finally:
        scene_registry.project_root = orig
    assert entry["status"] == "ready"
    assert entry["meta"]["renderer"] == "replica" and "splat" in entry["meta"]
    assert entry["meta"]["glb"] == "/assets/replica/mill19_building.glb"  # 票58:mesh 档可用
    assert entry["meta"]["mesh"]["present"]["default"] == "splat"  # splat 默认不回退


@_skip_no_assets
def test_m2b_capacity_precheck(monkeypatch):
    """mill19-ring 必须在 m2b 链容量内:密化 ≤50 点(FSM 上限)、体素 ≤96M、z 地板。"""
    from app.runners.scene_support import load_flight_plan

    mod = _load("m2b_make_route_params", ASSETS / "m2b_make_route_params.py")
    plan = load_flight_plan(SCENE_DIR / "flight_plan.json")
    sp = plan["spawn_enu"]
    monkeypatch.setenv("M2B_SPAWN", f"{sp[0]},{sp[1]},{sp[2]}")
    frame, spawn = mod.resolve_spawn()
    wps = [(w[0] - frame[0], w[1] - frame[1], w[2] - frame[2])
           for w in mod.parse_waypoints(WPS_PATH)]
    wps = mod.prepend_approach(wps, spawn)
    wps = mod.densify(wps)
    assert len(wps) <= mod.MAX_WP
    assert min(w[2] for w in wps) >= mod.Z_FLOOR
    env_yaml, res, sx, sy, sz = mod.envelope_params(wps)
    assert (sx * sy * sz) / res**3 <= mod.VOXEL_CAP


@_skip_no_assets
def test_obstacle_cloud_sampling_clamped():
    """m2b Plan B 障碍点云:代理盒表面积采样,钳 [5k, 120k],planner 帧平移=−spawn。"""
    from app.runners.scene_support import load_flight_plan

    cloud = _load("m2b_scene_cloud", ASSETS / "m2b_scene_cloud.py")
    v, f = cloud.load_obj_mesh(SCENE_DIR / "model" / "meshes" / "visual.obj")
    tri = v[f]
    area = float(0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1).sum())
    n_target = int(round(area / cloud.STEP_M**2))
    pts = cloud.sample_surface(v, f, n_target, np.random.default_rng(cloud.SEED))
    assert cloud.MIN_PTS <= len(pts) <= cloud.MAX_PTS
    plan = load_flight_plan(SCENE_DIR / "flight_plan.json")
    sp = np.asarray(plan["spawn_enu"])
    assert np.abs((pts - sp[None, :])).max() < 500  # 平移量级合理(planner 帧)



def test_m2b_script_pub_v1_shape():
    """票56 定案:大环 REPLAN 风暴/泄漏均属 ego-planner third_party(挂账),脚本发布器
    保持 v1 原样(m2b 航线尺度收编到 apron 级,见票56 收官记录)。"""
    sh = (ASSETS / "m2b_route_flight.sh").read_text(encoding="utf-8")
    assert 'python3 obstacle_pub.py "$EVW/obstacles.csv" --rate 1.0' in sh
    assert "timeout 5 python3" not in sh and "obstacle_pub_scene" not in sh
