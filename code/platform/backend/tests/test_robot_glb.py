"""票92 层级 glb 节点结构断言：b2/go2 产物与 URDF joint 树对应、可驱动关节节点+轴 extras 在位。

只解析 glb 的 JSON chunk（不依赖 Blender/three.js）；管线=tools/robot2glb/convert_robots.py（--mode tree）。
"""
import json
import struct
from pathlib import Path

import pytest

GLB_DIR = Path(__file__).resolve().parents[2] / "frontend" / "public" / "assets" / "robots" / "glb"
LEGS = ("FR", "FL", "RR", "RL")
JOINTS = {f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "calf")}


def gltf_json(name: str) -> dict:
    data = (GLB_DIR / f"{name}.glb").read_bytes()
    assert data[:4] == b"glTF", f"{name}: 非 glb"
    chunk_len = struct.unpack("<I", data[12:16])[0]
    return json.loads(data[20 : 20 + chunk_len])


def children_map(g: dict) -> dict[str | int, list]:
    out: dict[str | int, list] = {}
    for i, n in enumerate(g["nodes"]):
        for c in n.get("children", []):
            out.setdefault(c, []).append(i)
    return out


@pytest.mark.parametrize("name", ["b2", "go2"])
def test_joint_nodes_and_axes(name):
    g = gltf_json(name)
    joint_nodes = {n["name"]: n for n in g["nodes"] if "urdf_joint" in n.get("extras", {})}
    assert set(joint_nodes) == JOINTS, f"{name}: 可驱动关节节点应为 12 个 URDF joint 名，实得 {sorted(joint_nodes)}"
    for jn, n in joint_nodes.items():
        axis = n["extras"]["urdf_axis"]
        assert len(axis) == 3 and pytest.approx(sum(v * v for v in axis), abs=1e-6) == 1.0, f"{name}/{jn}: 轴非单位向量"
        part = jn.split("_")[1]
        want = [1.0, 0.0, 0.0] if part == "hip" else [0.0, 1.0, 0.0]
        assert axis == pytest.approx(want), f"{name}/{jn}: 轴 {axis} ≠ URDF {want}"


@pytest.mark.parametrize("name", ["b2", "go2"])
def test_joint_tree_nesting(name):
    """层级断言：thigh_joint 的父=同名 hip_joint，calf_joint 的父=同名 thigh_joint（URDF 链 base→hip→thigh→calf）。"""
    g = gltf_json(name)
    cmap = children_map(g)
    idx_by_name = {n.get("name"): i for i, n in enumerate(g["nodes"])}
    for leg in LEGS:
        thigh = idx_by_name[f"{leg}_thigh_joint"]
        parents = cmap.get(thigh, [])
        assert len(parents) == 1, f"{name}/{leg}: thigh 节点应有唯一父"
        assert g["nodes"][parents[0]]["name"] == f"{leg}_hip_joint"
        calf = idx_by_name[f"{leg}_calf_joint"]
        assert [g["nodes"][p]["name"] for p in cmap.get(calf, [])] == [f"{leg}_thigh_joint"]


@pytest.mark.parametrize("name", ["b2", "go2"])
def test_meshes_under_leaf_chain(name):
    """腿链末端（calf 子级/自身）应挂有网格节点——旧坏导出四腿叠位=变换丢失，此处以层级挂载为准。"""
    g = gltf_json(name)
    cmap = children_map(g)
    idx_by_name = {n.get("name"): i for i, n in enumerate(g["nodes"])}
    assert g.get("meshes"), f"{name}: glb 无网格"
    total_mesh_nodes = sum(1 for n in g["nodes"] if "mesh" in n)
    assert total_mesh_nodes >= 12, f"{name}: 网格节点过少（{total_mesh_nodes}），疑似实例变换/层级丢失"
    for leg in LEGS:
        calf = idx_by_name[f"{leg}_calf_joint"]
        assert cmap.get(calf), f"{name}/{leg}: calf 链下无子节点（腿网格缺失）"
