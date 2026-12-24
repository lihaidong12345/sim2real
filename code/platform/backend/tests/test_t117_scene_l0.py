"""票 117 刀 1 · scene_l0 纯逻辑单测（MJCF 字符串生成 / 场景发现 / dog_loop 数据契约）。

不含 mujoco 装载（模型级验证走 venv 探针/评测脚本）；XML 生成与数据约定在此锁定。
"""
import importlib.util
import sys
from pathlib import Path

import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(f"m4p_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def l0():
    return _load("scene_l0")


# ---- 场景发现与数据契约 ----

def test_list_scenes_contains_ready_six(l0):
    scenes = l0.list_scenes()
    assert {"replica_office_0", "kannonzaki"} <= set(scenes)


def test_collision_obj_paths_exclude_airfiller(l0):
    objs = l0.collision_obj_paths("replica_office_0")
    names = [p.name for p in objs]
    assert names, "office_0 应有碰撞凸包"
    assert not any(n.startswith("airfiller_") for n in names)
    assert any(n.startswith("shell_") for n in names)


def test_ground_probe_objs_exclude_ceiling(l0):
    objs = l0.collision_obj_paths("replica_office_0")
    probe = l0.ground_probe_objs("replica_office_0")
    assert len(probe) < len(objs)  # shell_ceiling 被排除
    assert not any(p.stem.startswith("shell_ceiling") for p in probe)


def test_load_dog_cfg_contract(l0):
    for scene in ("replica_office_0", "kannonzaki"):
        cfg = l0.load_dog_cfg(scene)
        assert cfg is not None, f"{scene} 应有 dog_loop.json"
        assert len(cfg["spawn_enu"]) == 3
        wps = cfg["waypoints_enu"]
        assert len(wps) >= 4 and all(len(p) == 2 for p in wps)
        assert cfg.get("loop") is True


def test_unknown_scene_raises(l0):
    with pytest.raises(FileNotFoundError):
        l0.collision_obj_paths("no_such_scene")


# ---- MJCF 生成 ----

def test_mesh_xml_groups_and_plane(l0):
    objs = l0.collision_obj_paths("replica_office_0")
    asset, world = l0.mesh_xml("s", objs, ground_plane=True)
    assert "<mesh name=" in asset
    assert 'file="m4p_scene_s/' in asset
    assert 'name="m4p_ground_plane"' in world
    # 天花板 → group 5（地面射线不可见，碰撞照常），其余 group 1
    assert 'group="5"' in world
    assert 'group="1"' in world
    assert world.count("<geom ") == len(objs) + 1


def test_mesh_xml_no_plane_when_covered(l0):
    objs = l0.collision_obj_paths("replica_office_0")
    _, world = l0.mesh_xml("s", objs, ground_plane=False)
    assert "m4p_ground_plane" not in world


def test_hfield_xml_attrs(l0):
    a, w = l0.hfield_xml("s", 5.0, 3.0, 2.0, 100, 60)
    assert 'nrow="100"' in a and 'ncol="60"' in a
    assert 'size="5.000 3.000 2.000 0.001"' in a
    assert 'type="hfield"' in w


def test_mesh_xml_scene_name_in_ids(l0):
    objs = l0.collision_obj_paths("replica_office_0")[:2]
    asset, world = l0.mesh_xml("demo", objs, False)
    assert 'name="m4p_demo_0"' in world and 'mesh="m4p_demo_0"' in world
