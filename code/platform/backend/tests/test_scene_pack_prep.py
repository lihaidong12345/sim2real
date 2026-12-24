"""scene_pack_prep 单测(票78 工序②③;票79):米制核验/溯源解析/备料产物。

合成 glb(盒体场景)跑全链(CoACD 跳过——真实分解耗时另实测),不依赖源档。
"""
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from scripts import scene_pack_prep as prep


def _box_scene() -> trimesh.Scene:
    """两盒体场景(模拟多 mesh 源档):12×8 地板 + 2×2×6 塔,Z-up。"""
    floor = trimesh.creation.box(extents=[12, 8, 0.2])
    floor.apply_translation([0, 0, 0.1])
    tower = trimesh.creation.box(extents=[2, 2, 6])
    tower.apply_translation([3, 1, 3.0])
    return trimesh.Scene({"floor": floor, "tower": tower})


@pytest.fixture
def pack_glb(tmp_path: Path) -> Path:
    p = tmp_path / "pack.glb"
    _box_scene().export(p)
    return p


def test_metric_check_bounds():
    ok = prep.metric_check(np.array([[0.0, 0.0, -0.5], [145.9, 65.2, 17.4]]))
    assert ok["dims"] == [145.9, 65.2, 17.9]
    with pytest.raises(ValueError, match="米制核验"):
        prep.metric_check(np.array([[0.0, 0.0, 0.0], [145900.0, 65200.0, 17400.0]]))  # mm 误标
    with pytest.raises(ValueError, match="米制核验"):
        prep.metric_check(np.array([[0.0, 0.0, 0.0], [0.05, 0.03, 0.02]]))  # km 误标量级


def test_pack_provenance_parses_gltf_chunk(pack_glb: Path):
    prov = prep.pack_provenance(pack_glb)
    assert prov["source_up_axis"] == "y"
    assert prov["source_unit"] == "m"
    assert prov["meshes"] == 2
    assert isinstance(prov["extensions_used"], list)
    assert "metric_bbox_m" not in prov  # 溯源只记源档,量核验另字段


def test_scene_geometry_concatenates(pack_glb: Path):
    scene = prep.load_pack(pack_glb)
    mesh = prep.scene_geometry(scene)
    assert len(mesh.faces) == 24  # 两盒各 12 三角


def test_prepare_workspace_roundtrip(tmp_path: Path, pack_glb: Path):
    ws = tmp_path / "assets" / "reconstruct" / "pack-test"
    summary = prep.prepare_workspace(pack_glb, ws, target_faces=100_000, run_coacd=False)
    dense = ws / "dense"
    ply = dense / "meshed-poisson-simplified.ply"
    assert ply.is_file()
    mesh = trimesh.load(ply, force="mesh", process=False)
    assert len(mesh.faces) == summary["faces_simplified"] == 24
    assert summary["faces_source"] == 24
    assert summary["decimated"] is False  # 24 面 < 目标,不触发减面
    # bbox 与源一致(减面不改几何;归一后 Z-up 塔顶 z=6,地面板 0.2 内含)
    assert summary["metric_bbox_m"]["dims"] == [12.0, 8.0, 6.0]
    prov = json.loads((dense / "source_pack.json").read_text(encoding="utf-8"))
    assert prov["faces_simplified"] == 24
    assert prov["generator"]
    assert not (dense / "collision").exists()  # skip 路径不出 chunk


def test_prepare_workspace_decimates_and_caps(tmp_path: Path):
    """超门限触发减面且减后不超(票78 门限语义);target 过小保底非空由 decimate_mesh 负责。"""
    scene = _box_scene()
    floor = trimesh.creation.box(extents=[12, 8, 0.2]).subdivide_to_size(0.05)  # ~9.6万面
    big = trimesh.Scene({"floor": floor, "tower": scene.geometry["tower"]})
    src = tmp_path / "big.glb"
    big.export(src)
    ws = tmp_path / "ws-big"
    summary = prep.prepare_workspace(src, ws, target_faces=50_000, run_coacd=False)
    assert summary["faces_source"] > 50_000
    assert 0 < summary["faces_simplified"] <= 50_000
    assert summary["decimated"] is True


def test_bake_visual_yup_source_to_platform(tmp_path):
    """票79 翻案核心(v2 契约):规范声明 Y-up 的源 → 平台约定(z=高度、恒等节点)。

    场景:盒体沿 y 站立(extents [1,2,1],y∈[-1,1] = glTF 合规直立),节点带平移
    (5,0,0)。烘焙后:图变换+R_x(+90°) 全烘进顶点,raw 高度走 z、节点无旋转。"""
    import struct

    box = trimesh.creation.box(extents=[1, 2, 1])  # glTF y-up 直立:y∈[-1,1]
    T = np.eye(4)
    T[:3, 3] = [5.0, 0.0, 0.0]
    src_scene = trimesh.Scene()
    src_scene.add_geometry(box, node_name="root", geom_name="box", transform=T)
    src = tmp_path / "yup.glb"
    src_scene.export(src)

    dst = tmp_path / "baked.glb"
    summary = prep.bake_visual(src, dst)
    assert summary["baked_nodes"] == 1

    baked = trimesh.load(dst, force="scene", process=False)
    for node in baked.graph.nodes_geometry:
        Tf, _ = baked.graph[node]
        assert np.allclose(np.asarray(Tf), np.eye(4), atol=1e-9)  # 恒等节点
    b = np.asarray(baked.bounds)
    assert np.allclose(b[1] - b[0], [1, 1, 2], atol=1e-6)  # 高度走 z(平台约定)
    assert np.allclose(b[:, 0], [4.5, 5.5], atol=1e-6)  # 平移保留
    assert np.allclose(b[0, 2], -1.0, atol=1e-6) and np.allclose(b[1, 2], 1.0, atol=1e-6)

    # glTF 原始系数值口径:节点无 matrix/rotation 键
    data = dst.read_bytes()
    off = 12
    while off + 8 <= len(data):
        clen, ctype = struct.unpack_from("<II", data, off)
        if ctype == 0x4E4F534A:
            doc = json.loads(data[off + 8:off + 8 + clen].decode("utf-8"))
            assert not any("matrix" in n or "rotation" in n for n in doc.get("nodes", []))
            break
        off += 8 + clen


def test_bake_visual_identity_yup_source(tmp_path):
    """恒等节点的 Y-up 源:只施加 R_x(+90°)(y=up→z=up),顶点烘死。"""
    box = trimesh.creation.box(extents=[2, 4, 2])  # y∈[-2,2] 直立
    src_scene = trimesh.Scene({"box": box})
    src = tmp_path / "yup-plain.glb"
    src_scene.export(src)
    dst = tmp_path / "baked.glb"
    summary = prep.bake_visual(src, dst)
    assert summary["baked_nodes"] == 1  # R_x(+90°) 本身就要烘
    baked = trimesh.load(dst, force="scene", process=False)
    b = np.asarray(baked.bounds)
    assert np.allclose(b[1] - b[0], [2, 2, 4], atol=1e-6)  # 高度 4 走 z
    assert np.allclose(b[0, 2], -2.0, atol=1e-6)
