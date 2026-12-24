"""票65 纯壳过滤测试——pure_shell_filter 纯逻辑(合成楼体,无 PLY 依赖)+ 出货资产断言。

纯逻辑:合成两段高低跨楼(墙 0→24m + 24m 顶面 + 低段 8m 顶面)+ 四类干扰
(盒外环带树冠/屋面设备簇/贴地堆物/檐口合法出挑)逐类验证杀伤与保留;
集成(资产在盘才跑):visual.glb 换轴回平台系后「OBB 邻域外顶点占比」≈0(票65 验收②),
meta.mesh.crop.pure_shell 过滤统计在档。

口径备忘:格为 2m 平面格,合成干扰必须与楼体平面分离(同格混合会让 p5 基面互相污染,
真实云中屋面设备/堆物天然与屋顶面同格,杀伤靠「浮动格基面 ±band」;贴墙堆物靠 F1 环带)。
"""
import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

BACKEND = Path(__file__).resolve().parents[1]
ROOT = BACKEND.parents[2]
SCRIPTS = BACKEND / "scripts"
SCENE_DIR = ROOT / "assets" / "scenes" / "mill19_building"
GLB_PATH = SCENE_DIR / "visual.glb"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


m58 = _load("mill19_mesh_build_t65", SCRIPTS / "mill19_mesh_build.py")

GEO = {  # 合成 OBB:yaw 0°,长轴沿 x(平台系 xz 平面,y 竖直)
    "c": np.array([0.0, 0.0]), "u_ax": np.array([1.0, 0.0]), "n_ax": np.array([0.0, 1.0]),
    "half_u": 50.0, "half_n": 10.0, "roof": 24.0,
}


def _synth_building(rng: np.random.Generator) -> np.ndarray:
    """平面内两段高低跨:高段(u≥−10)墙 0→24m+24m 顶面;低段(u<−10)墙+8m 顶面。"""
    pts = []
    u = rng.uniform(-10, 50, 6000)
    pts.append(np.column_stack([u, np.full(6000, 24.0) + rng.normal(0, 0.1, 6000), rng.uniform(-10, 10, 6000)]))
    u = rng.uniform(-50, -10, 4000)
    pts.append(np.column_stack([u, np.full(4000, 8.0) + rng.normal(0, 0.1, 4000), rng.uniform(-10, 10, 4000)]))
    for side in (-1, 1):  # 全长南北长墙(高段到 24m,低段墙同在,点法全高抽样)
        u = rng.uniform(-50, 50, 2000)
        pts.append(np.column_stack([u, rng.uniform(1, 24, 2000), np.full(2000, side * 10.0) + rng.normal(0, 0.05, 2000)]))
    return np.vstack(pts)


def _synth_clutter(rng: np.random.Generator) -> dict[str, np.ndarray]:
    out = {}
    # 盒外树冠两片:远片 1.6-1.9m(F1 杀),贴檐片 0.3-1.0m 高段 6-10m(F3 不伤=合法出挑)
    z = 10.0 + rng.uniform(1.6, 1.9, 400)
    out["tree_far"] = np.column_stack([rng.uniform(-48, 48, 400), rng.uniform(2, 10, 400), z])
    z = 10.0 + rng.uniform(0.3, 1.0, 400)
    out["tree_near_high"] = np.column_stack([rng.uniform(-48, 48, 400), rng.uniform(6, 10, 400), z])
    # 环带贴墙低物(堆物/矮丛):0.4-1.4m 远,y 1-3(F3 杀);贴墙面 0.2m 内护住不剔
    out["pile"] = np.column_stack([rng.uniform(-45, 45, 600), rng.uniform(1, 3, 600),
                                   10.0 + rng.uniform(0.4, 1.4, 600)])
    # 檐口出挑(合法):y 23-24,距墙 0.3-1.0m(留)
    out["cornice"] = np.column_stack([rng.uniform(-48, 48, 200), rng.uniform(23, 24, 200),
                                      10.0 + rng.uniform(0.3, 1.0, 200)])
    # 屋面设备簇:20 簇 × 20 点(σ0.6,y 24.8-26.5)——密集簇,真实 nub 密度口径
    cen = rng.uniform(-40, 40, (20, 2))
    eu = np.repeat(cen[:, 0], 20) + rng.normal(0, 0.6, 400)
    ez = np.repeat(cen[:, 1], 20) * 0.4 + rng.normal(0, 0.6, 400)
    out["equip"] = np.column_stack([eu, 24.0 + rng.uniform(0.8, 2.5, 400), ez])
    return out


def test_pure_shell_kills_clutter_keeps_shell():
    """干扰逐类对账:远树冠/屋面设备/环带低物被剔;近檐高丛/檐口出挑/两段屋顶+墙全保。"""
    rng = np.random.default_rng(65)
    cl = _synth_clutter(rng)
    pts = np.vstack([_synth_building(rng)] + list(cl.values()))
    keep, st = m58.pure_shell_filter(pts, GEO, ring_keep=1.5, roof_band=0.5, low_max=6.0)
    P = pts[keep]

    assert st["ring_out_removed"] >= 250, st          # 远树冠片
    assert st["roof_trim_removed"] > 0, st            # 设备簇上段
    assert st["ring_low_removed"] >= 400, st          # 环带低物
    # 保留面:两段屋顶+墙主体
    assert (np.abs(P[:, 1] - 24.0) < 0.6).sum() > 4500
    assert (np.abs(P[:, 1] - 8.0) < 0.6).sum() > 2500
    wall = (np.abs(np.abs(P[:, 2]) - 10.0) < 0.4)
    assert wall.sum() > 2500
    # 屋面设备:>26m(平格自证上限 base+1m 之外)清空;24.6-26 为拍板口径内的
    # 亚米级残留(设备基座平格,见票65 档「已知残留」);环带 y≤6 且离墙>0.3m 低物清空
    assert (P[:, 1] > 26.0).sum() <= 10
    assert (P[:, 1] > 25.4).sum() <= 150
    ring_far = np.abs(P[:, 2]) > 10.3
    assert (ring_far & (P[:, 1] < 5.5)).sum() <= 20
    # 高处环带保留:近檐高丛(6-10m)与檐口出挑(23-24m)大半存活
    assert ((P[:, 2] > 10.3) & (P[:, 1] > 6.5) & (P[:, 1] < 10.5)).sum() > 150
    assert ((P[:, 2] > 10.3) & (P[:, 1] > 22.5)).sum() > 120


def test_pure_shell_keep_low_escape_hatch():
    """keep_low 逃生口:环带低物保留,其余刀口照常。"""
    rng = np.random.default_rng(66)
    cl = _synth_clutter(rng)
    pts = np.vstack([_synth_building(rng)] + list(cl.values()))
    keep, st = m58.pure_shell_filter(pts, GEO, ring_keep=1.5, roof_band=0.5, low_max=6.0, keep_low=True)
    assert st["ring_low_removed"] == 0
    assert ((pts[keep][:, 2] > 10.05) & (pts[keep][:, 1] < 5.5)).sum() > 400


def test_pure_shell_building_never_mass_killed():
    """防误伤红线:纯楼体(无干扰)在默认参数下存活 ≥98%(含高低跨交界台阶墙)。"""
    rng = np.random.default_rng(67)
    build = _synth_building(rng)
    keep, _ = m58.pure_shell_filter(build, GEO, ring_keep=1.5, roof_band=0.5, low_max=6.0)
    assert keep.mean() >= 0.98


# ---------- 集成(资产在盘才跑) ----------


@pytest.mark.skipif(not GLB_PATH.is_file(), reason="visual.glb 未构建(先跑 mill19_mesh_build.py 两段)")
def test_glb_vertices_near_obb_neighborhood():
    """票65 验收②:glb 顶点(换轴回平台系)在「OBB 实体 +1.5m 环带」外占比 ≈0。

    F1 已在源点云剔盒外 >1.5m;Poisson/抽稀面片可外凸 ~0.5m,阈放宽至 3m;
    若坐标链错位(票56 量级 50m+)此占比必然爆表——与 t58 框架级红线互为冗余。"""
    trimesh = pytest.importorskip("trimesh")
    meta = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))
    obb = meta["mesh"]["obb_check"]["reference_obb"]
    scene = trimesh.load(GLB_PATH)
    V = np.vstack([scene.geometry[n].vertices for n in ("variant_coarse", "variant_mid", "variant_fine")])
    P = np.stack([V[:, 0], V[:, 2], -V[:, 1]], 1)  # gazebo → platform(票56)
    a = math.radians(obb["yaw_deg"])
    d = P[:, [0, 2]] - np.array(obb["center"])
    du = d @ np.array([math.cos(a), math.sin(a)])
    dn = d @ np.array([-math.sin(a), math.cos(a)])
    y = P[:, 1]
    out = np.sqrt(np.maximum(np.abs(du) - obb["half_u_m"], 0) ** 2
                  + np.maximum(np.abs(dn) - obb["half_n_m"], 0) ** 2
                  + np.maximum(y - obb["roof_m"], 0) ** 2)
    frac = float((out > 3.0).mean())
    assert frac < 0.005, f"OBB 邻域外顶点占比 {frac * 100:.2f}% > 0.5%(纯壳过滤失效或坐标链错位)"


@pytest.mark.skipif(not GLB_PATH.is_file(), reason="visual.glb 未构建")
def test_meta_records_pure_shell_stats():
    meta = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))
    ps = meta["mesh"]["crop"].get("pure_shell")
    assert isinstance(ps, dict), "meta.mesh.crop.pure_shell 缺失(重跑 poisson 段)"
    assert ps["ring_keep_m"] == 1.5 and ps["roof_band_m"] == 0.5
    assert ps["ring_out_removed"] >= 0 and ps["roof_trim_removed"] >= 0
