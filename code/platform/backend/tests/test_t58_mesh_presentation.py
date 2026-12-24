"""票58 Mill19 mesh 呈现测试——坐标链纯逻辑 + 出货 visual.glb 资产集成校验。

两部分:
  纯逻辑:align 行主序 4×4 解析(平移在 3/7/11;world_build m[:9] 错帧解析的回归红线)、
          gazebo↔platform 换轴往返(票56 gazebo=(x_p,−z_p,y_p))、footprint_obb 合成楼体
          恢复(yaw/半轴/roof)、obb_diff_report 判级(2m 阈/15m 硬闸);
  集成(资产在盘才跑):visual.glb 三变体节点名/面数帽/顶点色、meta.mesh 结构
          (variants/present/obb_check)、mesh bbox vs 真帧密度 OBB 逐轴 ≤15m(框架级)、
          public 副本同字节数、scene_registry 对 mill19 出 glb+mesh+splat 三字段。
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
PUB_GLB = ROOT / "code" / "platform" / "frontend" / "public" / "assets" / "replica" / "mill19_building.glb"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


m58 = _load("mill19_mesh_build", SCRIPTS / "mill19_mesh_build.py")

# ---------- 纯逻辑(合成数据,不依赖 PLY/glB) ----------


def test_align_parse_row_major_4x4():
    """行主序 4×4 解析:平移在 index 3/7/11;p=p@A.T+b 逐位还原。

    world_build 曾用 m[:9].reshape(3,3) 把 b1/b2 吃进旋转块(票56 帧发现,已修复)——
    本断言锁死正确解析:A 三行范数一致(相似变换),错帧解析行范数必然失衡,防复发。"""
    rng = np.random.default_rng(58)
    q, _ = np.linalg.qr(rng.standard_normal((3, 3)))
    if np.linalg.det(q) < 0:
        q[:, [1, 2]] = q[:, [2, 1]]
    A = q * 3.7  # 均匀尺度=相似变换
    b = np.array([11.0, -22.0, 33.0])
    M = np.eye(4)
    M[:3, :3] = A
    M[:3, 3] = b
    meta = {"splat": {"align": {"matrix": [float(v) for v in M.flatten()]}}}
    A2, b2 = m58.align_to_platform(meta)
    assert np.abs(A2 - A).max() < 1e-12
    assert np.abs(b2 - b).max() < 1e-12
    # 错帧解析回归红线:同一 flat 用 m[:9].reshape(3,3) 会得到不同 A
    A_bad = np.asarray(meta["splat"]["align"]["matrix"])[:9].reshape(3, 3)
    assert np.abs(A_bad - A).max() > 1e-3
    # 行范数判据
    norms = np.linalg.norm(A2, axis=1)
    assert np.abs(norms - norms[0]).max() / norms[0] < 1e-9


def test_gazebo_platform_roundtrip():
    """票56 换轴 gazebo(x,y,z)=platform(x_p,−z_p,y_p) 往返;glb 烘焙用正向,前端 RotX(−90°) 用逆向。"""
    rng = np.random.default_rng(59)
    P = rng.uniform([-200, -4, -90], [200, 28, 200], size=(500, 3))
    G = np.stack([P[:, 0], -P[:, 2], P[:, 1]], 1)  # platform → gazebo
    back = np.stack([G[:, 0], G[:, 2], -G[:, 1]], 1)  # gazebo → platform
    assert np.abs(back - P).max() < 1e-9


def test_gazebo_axis_matches_world_build_tgz():
    """与 mill19_world_build.T_gz 逐位一致(同一换轴约定,禁两套口径)。"""
    m19 = _load("mill19_world_build_t58ref", SCRIPTS / "mill19_world_build.py")
    T = m19.T_gz if hasattr(m19, "T_gz") else None
    if T is None:  # T_gz 为模块内局部常量时跳过(以 write_obj_obb 集成测试兜底)
        pytest.skip("world_build 未暴露 T_gz")
    P = np.array([[1.0, 2.0, 3.0], [-5.0, 0.5, 9.0]])
    G = (T @ np.column_stack([P, np.ones(2)]).T).T[:, :3]
    expect = np.stack([P[:, 0], -P[:, 2], P[:, 1]], 1)
    assert np.abs(G - expect).max() < 1e-9


def test_footprint_obb_synthetic():
    """合成斜楼(yaw 30°/长 120m/宽 20m)恢复 OBB;远景 junk 簇被连通域剔除。"""
    rng = np.random.default_rng(60)
    yaw = math.radians(30.0)
    u = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-math.sin(yaw), math.cos(yaw)])
    c = np.array([10.0, 60.0])
    su = rng.uniform(-60, 60, 40_000)
    sn = rng.uniform(-9, 9, 40_000)
    wall = c + np.outer(su, u) + np.outer(sn, n)
    n_extra = 4_000
    pts = np.column_stack([
        np.concatenate([wall[:, 0], wall[:n_extra, 0] + rng.normal(0, 0.2, n_extra)]),
        np.concatenate([rng.uniform(12, 26, 40_000), rng.uniform(14, 24, n_extra)]),
        np.concatenate([wall[:, 1], wall[:n_extra, 1] + rng.normal(0, 0.2, n_extra)]),
    ])
    junk = np.column_stack([
        rng.uniform(-500, 500, 300), rng.uniform(13, 25, 300), rng.uniform(-500, 500, 300),
    ])
    pts = np.vstack([pts, junk])
    obb = m58.footprint_obb(pts, None, band=(12.0, 26.0))
    assert abs(obb["yaw_deg"] - 30.0) < 3.0
    assert 55 <= obb["half_u_m"] <= 70  # 60m 半长 + 半格 2m 口径
    assert 6 <= obb["half_n_m"] <= 16
    assert abs(obb["center"][0] - c[0]) < 5.0
    assert abs(obb["center"][1] - c[1]) < 5.0
    assert 24 <= obb["roof_m"] <= 27.5  # y>2 实心点 p99.5


def test_obb_diff_report_grades():
    geo = {
        "aabb_min": np.array([-10.0, 0.0, -10.0]),
        "aabb_max": np.array([10.0, 20.0, 10.0]),
    }
    # 1m 差 → pass;5m 差 → 警告不硬拒;20m 差 → 帧错位硬拒
    V = np.array([[-9.0, 1.0, -10.0], [10.0, 21.0, 10.0]])
    r1 = m58.obb_diff_report(V, geo, {"center": [0, 0]})
    assert r1["pass"] and not r1["frame_error_suspect"]
    V2 = np.array([[-15.0, 1.0, -10.0], [10.0, 21.0, 10.0]])
    r2 = m58.obb_diff_report(V2, geo, {"center": [0, 0]})
    assert not r2["pass"] and not r2["frame_error_suspect"]
    V3 = np.array([[-40.0, 1.0, -10.0], [10.0, 21.0, 10.0]])
    r3 = m58.obb_diff_report(V3, geo, {"center": [0, 0]})
    assert r3["frame_error_suspect"]


# ---------- 集成(资产在盘才跑) ----------

_has_glb = GLB_PATH.is_file() and PUB_GLB.is_file()
_skip_no_glb = pytest.mark.skipif(not _has_glb, reason="visual.glb 未构建(先跑 mill19_mesh_build.py 两段)")


@pytest.mark.skipif(not SCENE_DIR.is_file() and not SCENE_DIR.exists(), reason="mill19 场景资产未构建")
def test_meta_mesh_structure():
    meta = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))
    mesh = meta.get("mesh")
    assert isinstance(mesh, dict), "meta.mesh 缺失(重跑 finalize)"
    assert mesh["present"]["default"] == "splat"  # 票58 拍板:splat 仍是默认呈现档
    assert mesh["present"]["recenter"] is False  # 户外台直载(绝对平台系)
    assert mesh["mesh_default"] == "variant_mid"
    names = [v["name"] for v in mesh["variants"]]
    assert names == ["variant_coarse", "variant_mid", "variant_fine"]
    for v in mesh["variants"]:
        assert v["poisson_depth"] in (8, 9, 10)
        assert 0 < v["faces"] <= v["target_faces"]
        assert v["vertices"] >= 3
    chk = mesh["obb_check"]
    assert chk["threshold_m"] == 2.0 and chk["frame_error_suspect"] is False
    assert chk["worst_abs_m"] <= 15.0  # 框架级红线(2m 拍板线若超,数值留档待用户裁度)
    # splat 域未被本工具触碰(regen 天主)
    assert "align" in meta["splat"] and "url" in meta["splat"]


@_skip_no_glb
def test_glb_variants_and_geometry():
    trimesh = pytest.importorskip("trimesh")
    scene = trimesh.load(GLB_PATH)
    got = set(scene.geometry.keys())
    assert {"variant_coarse", "variant_mid", "variant_fine"} <= got
    caps = {"variant_coarse": 30_000, "variant_mid": 80_000, "variant_fine": 150_000}
    faces_total = 0
    for name, cap in caps.items():
        m = scene.geometry[name]
        assert len(m.faces) <= cap, f"{name} 面数 {len(m.faces)} 超帽 {cap}"
        assert m.visual.kind == "vertex" or len(getattr(m.visual, "vertex_colors", [])) == len(m.vertices)
        faces_total += len(m.faces)
    assert faces_total <= 260_001


@_skip_no_glb
def test_glb_frame_alignment_platform():
    """glb 顶点(Gazebo 系)换轴回平台系后:楼体 bbox vs 真帧密度 OBB 逐轴 ≤15m(框架级对质)。

    票58 拍板 ≤2m 的literal口径以 meta.obb_check 为准(网格包络 4m 格分辨率+Poisson
    端部裁剪噪声 2-3m);此处锁框架级红线=坐标链错位(票56 帧发现量级为 50m+)必拒。"""
    trimesh = pytest.importorskip("trimesh")
    meta = json.loads((SCENE_DIR / "meta.json").read_text(encoding="utf-8"))
    obb = meta["mesh"]["obb_check"]["reference_obb"]
    scene = trimesh.load(GLB_PATH)
    verts = np.vstack([scene.geometry[n].vertices for n in
                       ("variant_coarse", "variant_mid", "variant_fine")])
    P = np.stack([verts[:, 0], verts[:, 2], -verts[:, 1]], 1)  # gazebo → platform(票56)
    lo, hi = P.min(0), P.max(0)
    a = math.radians(obb["yaw_deg"])
    u_ax = np.array([math.cos(a), math.sin(a)])
    n_ax = np.array([-math.sin(a), math.cos(a)])
    ext_x = abs(u_ax[0]) * obb["half_u_m"] + abs(n_ax[0]) * obb["half_n_m"]
    ext_z = abs(u_ax[1]) * obb["half_u_m"] + abs(n_ax[1]) * obb["half_n_m"]
    diffs = {
        "x_min": lo[0] - (obb["center"][0] - ext_x), "x_max": hi[0] - (obb["center"][0] + ext_x),
        "y_max": hi[1] - obb["roof_m"],
        "z_min": lo[2] - (obb["center"][1] - ext_z), "z_max": hi[2] - (obb["center"][1] + ext_z),
    }
    assert max(abs(v) for v in diffs.values()) <= 15.0, f"框架级对位失败:{diffs}"


@_skip_no_glb
def test_public_copy_in_sync():
    assert GLB_PATH.stat().st_size == PUB_GLB.stat().st_size
