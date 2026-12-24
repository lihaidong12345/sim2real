"""票 131 续刀 · 净空环方案①单测（地面型凸包剔除契约）。

覆盖三处契约：
  1. 剔除判据纯函数（min_z ≤ 地面+0.3 且 max_z ≤ 地面+1.2 → 剔除；墙/悬挑保留）。
  2. dog_stress.json / dog_stress_b.json 数据键（l0_ground=terrain + cull_ground_hulls=true，
     主 dog_loop.json 不带键 = 缺省不删碰撞件）。
  3. build_scene 集成（mujoco，base 跳过 venv 复验）——剔除后 geom 数下降、
     info.culled_ground_hulls 账面与拷贝目录完整性（拷贝仍全量）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t131_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t131_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def l0():
    return _load("scene_l0")


# ---- 1. 判据纯函数（合成 OBJ，无 mujoco） ----

def _mk_obj(tmp_path: Path, name: str, zs: list[float]) -> Path:
    p = tmp_path / f"{name}.obj"
    p.write_text("\n".join(f"v 0.0 0.0 {z}" for z in zs) + "\n", encoding="utf-8")
    return p


def test_cull_predicate(tmp_path, l0):
    gt = {"lo": np.array([0.0, 0.0]), "hi": np.array([10.0, 10.0]),
          "res": 1.0, "nrow": 11, "ncol": 11, "z_max": 2.0,
          "heights": np.full((11, 11), 0.5)}  # 地面 = 1.0m
    # 地面碎片：min 贴地、顶低矮 → 剔除
    objs = [_mk_obj(tmp_path, "ground_frag", [0.8, 1.9])]
    kept, culled = l0.cull_ground_hulls(objs, gt)
    assert culled == ["ground_frag"] and not kept
    # 墙体：min 贴地但顶超裕量 → 保留
    kept, culled = l0.cull_ground_hulls([_mk_obj(tmp_path, "wall", [0.7, 3.5])], gt)
    assert kept and not culled
    # 悬挑：min 高挂（不贴地出生）→ 保留
    kept, culled = l0.cull_ground_hulls([_mk_obj(tmp_path, "canopy", [2.0, 2.6])], gt)
    assert kept and not culled
    # 域外质心 → 地面按 0（兜底语义），埋地壳裙剔除
    p = tmp_path / "buried.obj"
    p.write_text("v 50.0 50.0 -0.5\nv 50.1 50.0 0.4\n", encoding="utf-8")
    kept, culled = l0.cull_ground_hulls([p], gt)
    assert culled == ["buried"]


def test_cull_margins_constant(l0):
    assert l0.CULL_MIN_MARGIN == 0.3 and l0.CULL_MAX_MARGIN == 1.2


# ---- 2. 数据键契约（无 mujoco） ----

def test_dog_stress_cull_key(l0):
    for name in ("dog_stress.json", "dog_stress_b.json"):
        cfg = json.loads((l0.scenes_root() / "kannonzaki" / name).read_text(encoding="utf-8"))
        assert cfg.get("l0_ground") == "terrain", f"{name} 缺 l0_ground=terrain"
        assert cfg.get("cull_ground_hulls") is True, f"{name} 缺 cull_ground_hulls=true"
    main_cfg = l0.load_dog_cfg("kannonzaki")
    assert "cull_ground_hulls" not in (main_cfg or {}), "主 dog_loop.json 不得带剔除键"


def test_cull_real_scene_accounting(l0):
    """kannonzaki 实账：685 件中剔除 54 件（2026-10-27 实测口径），131 点名阻塞件
    至少命中 part_001/002/042/094/095/096/097（part_054/106 顶高 1.36/1.83m 超裕量保留）。"""
    gt = l0.load_ground_terrain("kannonzaki")
    objs = l0.collision_obj_paths("kannonzaki")
    kept, culled = l0.cull_ground_hulls(objs, gt)
    assert len(objs) == 685 and len(culled) == 54 and len(kept) == 631
    for n in ("part_001", "part_002", "part_042", "part_094", "part_095", "part_096", "part_097"):
        assert n in culled, f"点名阻塞件 {n} 未剔除"
    kept_stems = [p.stem for p in kept]
    assert "part_054" in kept_stems and "part_106" in kept_stems


# ---- 3. build_scene 集成（mujoco） ----

def test_build_scene_with_cull(l0):
    pytest.importorskip("mujoco")
    cfg = dict(l0.load_dog_cfg("kannonzaki") or {})
    cfg["l0_ground"] = "terrain"
    info_off = l0.build_scene("kannonzaki", mode="mesh", cfg=cfg)  # 缺省 = 不剔
    assert info_off["culled_ground_hulls"] == []
    assert "part_001" in [p.stem for p in info_off["objs"]]
    cfg["cull_ground_hulls"] = True
    info_on = l0.build_scene("kannonzaki", mode="mesh", cfg=cfg)
    assert len(info_on["culled_ground_hulls"]) == 54
    assert len(info_on["objs"]) == 631
    assert "m4p_kannonzaki_0" in info_on["asset_extra"]  # geom 引用从保留件重建
    # 拷贝目录仍全量（ensure_collision_copy 不受剔除影响）
    copy_dir = l0.ensure_collision_copy("kannonzaki", "b2")
    assert len(list(copy_dir.glob("part_*.obj"))) == 685
