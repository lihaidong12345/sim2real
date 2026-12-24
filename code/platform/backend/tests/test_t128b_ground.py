"""票 128b · kannonzaki 碰撞/地面清理单测（双源地形地面资产 / l0_ground 混合世界 / dog_cfg 覆盖）。

覆盖三处契约：
  1. ground_terrain.npz 资产契约（双源口径：src ∈ {0,1,2}、网格形状、域覆盖活动区）——纯
     numpy，base 常跑。
  2. dog_loop.json `l0_ground: "terrain"` → 混合世界 = 凸包结构 + 地形 hfield（无 plane）；
     缺省（无键）→ 既有路径逐位零变化（ground_plane 自动判定 + 无 hfield 块）——mujoco。
  3. SceneVelocityEnv `dog_cfg` 备用配置：spawn/航点来自覆盖文件，主 dog_loop.json 不动
     ——mujoco。

mujoco 项 base 跳过，venv 探针同口径复验（t128a 惯例）。
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t128b_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t128b_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def l0():
    return _load("scene_l0")


# ---- 1. 地面资产契约（无 mujoco） ----

def test_ground_npz_contract(l0):
    """地面资产：src 账面（0 兜底 / 1 观测 / 2 壳底桥接 / 3 apron 外推）、heights∈[0,1]、
    域覆盖 scene bbox ∪ 出生坪 ∪ 全部 dog 配置航点。"""
    gt = l0.load_ground_terrain("kannonzaki")
    assert gt["nrow"] == gt["heights"].shape[0] and gt["ncol"] == gt["heights"].shape[1]
    assert gt["src"].shape == gt["heights"].shape
    assert set(np.unique(gt["src"])).issubset({0, 1, 2, 3})
    assert gt["heights"].min() >= 0.0 and gt["heights"].max() <= 1.0 + 1e-6
    assert gt["z_max"] >= 1.0
    obs = float((gt["src"] == 1).mean())
    assert obs > 0.05, f"观测主源占比异常低: {obs:.1%}"
    # 票 131：apron 外推必须存在（边界闭合），否则重建地面仍是断崖
    apron = float((gt["src"] == 3).mean())
    assert apron > 0.05, f"apron 占比异常低: {apron:.1%}"
    lo, hi = l0.scene_bbox("kannonzaki")
    cfgs = [l0.load_dog_cfg("kannonzaki")]
    for name in ("dog_stress.json", "dog_stress_b.json"):
        p = l0.scenes_root() / "kannonzaki" / name
        if p.is_file():
            cfgs.append(json.loads(p.read_text(encoding="utf-8")))
    pts = np.asarray([cfg["spawn_enu"][:2] for cfg in cfgs if cfg.get("spawn_enu")]
                     + [w[:2] for cfg in cfgs for w in cfg.get("waypoints_enu", [])])[:, :2]
    assert gt["lo"][0] <= min(lo[0], pts[:, 0].min()) + 1e-6
    assert gt["hi"][0] >= max(hi[0], pts[:, 0].max()) - 1e-6
    assert gt["lo"][1] <= min(lo[1], pts[:, 1].min()) + 1e-6
    assert gt["hi"][1] >= max(hi[1], pts[:, 1].max()) - 1e-6


def test_ground_npz_boundary_is_continuous(l0):
    """票 131：重建地面边界必须连续（apron 接上 plane z0）——
    出生坪保持 plane 语义、全域最大相邻高差 ≤0.6m（旧资产边界 p50 0.89m 断崖）。"""
    gt = l0.load_ground_terrain("kannonzaki")
    z = gt["heights"].astype(np.float64) * gt["z_max"]
    step = np.zeros_like(z)
    for ax in (0, 1):
        for sh in (1, -1):
            step = np.maximum(step, np.abs(z - np.roll(z, sh, axis=ax)))
    assert float(step.max()) <= 0.6, f"地面相邻高差 {step.max():.2f}m > 0.6m"
    cfg = l0.load_dog_cfg("kannonzaki")
    ix = int(round((cfg["spawn_enu"][0] - gt["lo"][0]) / gt["res"]))
    iy = int(round((cfg["spawn_enu"][1] - gt["lo"][1]) / gt["res"]))
    assert gt["src"][iy, ix] == 0, "出生坪应保持 plane 语义（src=0）"
    assert abs(float(z[iy, ix])) < 0.05, f"出生坪地面 z={z[iy, ix]:.2f} 应≈0"
    assert (gt["src"] == 1).sum() > 1000, "观测地面格数异常"


def test_ground_npz_terrain_supports_battery(l0):
    """炮台区（x 50~72, y −32~−8,125 底册全场最优地形区）须有观测地形支撑——
    资产退化成全零平面 = 双源提取失效,压测失去地形真实性前提。"""
    gt = l0.load_ground_terrain("kannonzaki")
    res, lo = gt["res"], gt["lo"]
    iy0, iy1 = int((-32 - lo[1]) / res), int((-8 - lo[1]) / res)
    ix0, ix1 = int((50 - lo[0]) / res), int((72 - lo[0]) / res)
    sub_z, sub_src = gt["heights"][iy0:iy1, ix0:ix1] * gt["z_max"], gt["src"][iy0:iy1, ix0:ix1]
    assert (sub_src == 1).mean() > 0.30, f"炮台区观测覆盖 {(sub_src == 1).mean():.1%} < 30%"
    assert float(np.percentile(sub_z[sub_src == 1], 50)) > 0.3, "炮台区地形中位高程异常低"


# ---- 2. l0_ground 混合世界（mujoco） ----

def test_l0_ground_default_unchanged(l0):
    """缺省（无 l0_ground 键）= 既有路径零变化：无 hfield 块、ground_plane 自动判定。"""
    pytest.importorskip("mujoco")
    cfg = l0.load_dog_cfg("kannonzaki")
    assert "l0_ground" not in cfg, "kannonzaki 主 dog_loop.json 不得启用 terrain（压测走 dog_stress.json）"
    info = l0.build_scene("kannonzaki", mode="mesh", cfg=cfg)
    assert "hfield" not in info
    assert info["ground_plane"] is True
    assert info["n_geoms"] == len(info["objs"]) + 1


def test_l0_ground_terrain_hybrid_world(l0):
    """l0_ground=terrain：凸包结构 + 地形 hfield 并存、无 plane、域校验通过。"""
    pytest.importorskip("mujoco")
    cfg = dict(l0.load_dog_cfg("kannonzaki") or {})
    cfg["l0_ground"] = "terrain"
    info = l0.build_scene("kannonzaki", mode="mesh", cfg=cfg)
    assert info["l0_ground"] == "terrain" and info["ground_plane"] is False
    hf = info["hfield"]
    assert hf["nrow"] > 1 and hf["ncol"] > 1 and hf["z_max"] >= 1.0
    assert "m4p_hf_kannonzaki" in info["asset_extra"]
    assert "m4p_ground_plane" not in info["extra"]
    assert f'margin="{l0.HFIELD_MARGIN:.3f}"' in info["extra"]  # B1 诊断：hfield 接触预判壳
    assert info["n_geoms"] == len(info["objs"]) + 1
    # 混合世界可装配：hfield 数据填充 + 地面射线命中（炮台区高程 >0）
    import mujoco
    import os
    xml = f"""<mujoco model="m4p_t128b_probe">
  <compiler angle="radian" meshdir="." autolimits="true"/>
  <asset>{info["asset_extra"]}</asset>
  <worldbody>{info["extra"]}</worldbody>
</mujoco>"""
    copy_dir = l0.ensure_collision_copy("kannonzaki", "b2")
    p = copy_dir.parent / f"m4p_t128b_probe_{os.getpid()}.xml"
    p.write_text(xml, encoding="utf-8")
    try:
        model = mujoco.MjModel.from_xml_path(str(p))
    finally:
        p.unlink(missing_ok=True)
    hid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_HFIELD, "m4p_hf_kannonzaki")
    assert hid >= 0
    # A1 对齐契约：hfield geom pos 必须等于 npz bbox 中心（MuJoCo 以 geom pos 为网格中心）。
    # 不设 pos 时物理地面覆盖 [-half,half]，kannonzaki 会整体偏移 (6.38,-4.10)≈7.6m。
    gt = l0.load_ground_terrain("kannonzaki")
    expect_center = ((gt["lo"] + gt["hi"]) / 2)[:2]
    gid_hf = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "m4p_hf_kannonzaki")
    assert gid_hf >= 0
    np.testing.assert_allclose(model.geom_pos[gid_hf][:2], expect_center, atol=1e-6)
    np.testing.assert_allclose(np.asarray(hf["center"]), expect_center, atol=1e-9)
    model.hfield_data[:] = hf["heights"].ravel().astype(np.float64)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    gid = np.array([-1], dtype=np.int32)
    grp = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    for x, y, z_expect in ((60.0, -20.0, (0.2, 3.5)), (77.7, -20.6, (0.0, 0.01))):
        d = mujoco.mj_ray(model, data, np.array([x, y, 10.0]), np.array([0, 0, -1.0]),
                          grp, True, -1, gid)
        assert d >= 0, f"({x},{y}) 地面射线未命中"
        z_hit = 10.0 - d
        assert z_expect[0] <= z_hit <= z_expect[1], f"({x},{y}) 地面 z={z_hit:.2f} 不在预期档"


def test_l0_ground_terrain_missing_asset_message(l0):
    """无 ground_terrain.npz 的场景启用 terrain → 报错信息指路（防呆）。"""
    pytest.importorskip("mujoco")
    cfg = dict(l0.load_dog_cfg("kannonzaki") or {})
    cfg["l0_ground"] = "terrain"
    real = l0.scenes_root() / "kannonzaki" / "ground_terrain.npz"
    swapped = real.with_suffix(".npz.bak")
    real.rename(swapped)
    try:
        with pytest.raises(FileNotFoundError, match="ground_terrain"):
            l0.build_scene("kannonzaki", mode="mesh", cfg=cfg)
    finally:
        swapped.rename(real)


# ---- 3. dog_cfg 备用配置（mujoco） ----

def test_env_dog_cfg_override(tmp_path):
    """dog_cfg：spawn/航点取备用文件,主 dog_loop.json 不参与。"""
    pytest.importorskip("mujoco")
    from env_scene import SceneVelocityEnv
    import scene_l0
    stress = scene_l0.scenes_root() / "kannonzaki" / "dog_stress.json"
    if not stress.is_file():
        pytest.skip("dog_stress.json 未落盘（128c 压测资产）")
    env = SceneVelocityEnv(robot="b2", scene="kannonzaki", dog_cfg="dog_stress.json")
    main = json.loads((scene_l0.scenes_root() / "kannonzaki" / "dog_loop.json")
                      .read_text(encoding="utf-8"))
    stress_cfg = json.loads(stress.read_text(encoding="utf-8"))
    assert env.default_spawn[:2] == [float(v) for v in stress_cfg["spawn_enu"][:2]]
    assert env.default_waypoints == [[float(p[0]), float(p[1])] for p in stress_cfg["waypoints_enu"]]
    assert env.default_waypoints != [[float(p[0]), float(p[1])] for p in main["waypoints_enu"]]
