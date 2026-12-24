"""票 132 · ray_ground 薄物二次探底在 hfield 世界读 0 的修复回归。

背景（票 132 Q1 反向发现③）：ray_ground 把 z>walk_thresh 的首中当「悬空薄物」向下二次
探底；hfield 是连续地形不是薄物，二次射线从 hfield 内部起射会命中 hfield 自身底面
z=0（0≤walk_thresh 误判「板下可走层」）→ 抬升地形整列被读成 0（kannonzaki 混合世界
ground_z/出生高度伪影；hautefort 资产构建层同病灶另册）。

修复 = 首中 geom 为 hfield 时直接取顶面。位级纪律：
  - plane/兜底 z=0 场景、mesh 场景（无 hfield geom）行为逐位不变（本文件同步锁旧语义）；
  - 命中即返回只看**首中**类型——薄板悬在 hfield 上方时仍走二次探底（mesh 语义不变）。

（需 mujoco，base 套件 importorskip；随 venv 侧 5 文件口径运行。）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

import scene_l0  # noqa: E402

mujoco = pytest.importorskip("mujoco")


def _hfield_model(extra_world: str = ""):
    """5×5 节点 hfield（x/y 半径 1m，z_max=1m，节点距 0.5m，中心节点在世界原点）。"""
    xml = f"""
<mujoco>
  <asset><hfield name="hf" nrow="5" ncol="5" size="1.0 1.0 1.0 0.001"/></asset>
  <worldbody>
    <geom name="hf" type="hfield" hfield="hf"/>
{extra_world}  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    return m, d


# ---- 修复面：hfield 首中直接取顶面 ----

def test_ray_ground_hfield_raised_column_returns_surface():
    """中心列 hfield 表面 0.6 > walk_thresh：修复前二次探底从 hfield 内部穿到底面返回
    0.0（bug 实证：raw ray_down from 0.59 = 0.0）；修复后 = 表面 z。"""
    m, d = _hfield_model()
    m.hfield_data[:] = 0.0
    m.hfield_data.reshape(5, 5)[2, 2] = 0.6
    mujoco.mj_forward(m, d)
    # bug 机制存证：从 hfield 内部起射的竖直射线命中其自身底面 z=0
    assert scene_l0.ray_down(m, d, 0.0, 0.0, 0.59) == pytest.approx(0.0, abs=1e-6)
    assert scene_l0.ray_ground(m, d, 0.0, 0.0, 5.0) == pytest.approx(0.6, abs=1e-3)


def test_ray_ground_hfield_low_column_unchanged():
    """低列（0.2 ≤ walk_thresh）走首中即返回的既有分支，行为不变。"""
    m, d = _hfield_model()
    m.hfield_data[:] = 0.2
    mujoco.mj_forward(m, d)
    assert scene_l0.ray_ground(m, d, 0.0, 0.0, 5.0) == pytest.approx(0.2, abs=1e-3)


def test_ray_ground_hfield_with_plane_floor_still_surface():
    """hfield+plane 混合世界（kannonzaki 同构）：抬升列读 hfield 面，不许落到 plane 0。"""
    m, d = _hfield_model('    <geom name="fl" type="plane" size="5 5 0.1"/>\n')
    m.hfield_data[:] = 0.0
    m.hfield_data.reshape(5, 5)[2, 2] = 0.6
    mujoco.mj_forward(m, d)
    assert scene_l0.ray_ground(m, d, 0.0, 0.0, 5.0) == pytest.approx(0.6, abs=1e-3)


def test_ray_ground_plate_over_hfield_still_digs():
    """首中=mesh 薄板时二次探底语义不变（修复只看首中类型）：板下列返回板顶
    （MuJoCo 射线命中起始 geom 自身内底面 0.475>0.3 → 取顶；修复前后同值）；
    无板列照读 hfield 0.2。"""
    m, d = _hfield_model('    <geom name="plate" type="box" size="0.5 0.5 0.025" pos="0 0 0.5"/>\n')
    m.hfield_data[:] = 0.2
    mujoco.mj_forward(m, d)
    assert scene_l0.ray_ground(m, d, 0.0, 0.0, 5.0) == pytest.approx(0.525, abs=1e-3)
    assert scene_l0.ray_ground(m, d, 0.9, 0.9, 5.0) == pytest.approx(0.2, abs=1e-3)


# ---- 位级纪律：mesh/plane 世界零变化（旧语义锁） ----

def test_ray_ground_mesh_world_unchanged():
    """mesh 世界语义锁（修复前后逐位同值）：
    - 薄板悬空@0.5（首中 0.525>0.3，二次探底命中板自身内底 0.475>0.3）→ 返回板顶；
    - 落地厚块（内底 0.0≤0.3）→ 返回 0（「板下可走层」分支——既有行为如实锁，
      结构脚印读 0 是 ray_ground 历史口径，非本票刀口）。"""
    xml = """
<mujoco>
  <worldbody>
    <geom name="fl" type="plane" size="5 5 0.1"/>
    <geom name="plate" type="box" size="0.5 0.5 0.025" pos="0 0 0.5"/>
    <geom name="block" type="box" size="0.5 0.5 0.5" pos="2 0 0.5"/>
  </worldbody>
</mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    assert scene_l0.ray_ground(m, d, 0.0, 0.0, 5.0) == pytest.approx(0.525, abs=1e-3)
    assert scene_l0.ray_ground(m, d, 2.0, 0.0, 5.0) == pytest.approx(0.0, abs=1e-6)
    assert scene_l0.ray_ground(m, d, 4.0, 4.0, 5.0) == pytest.approx(0.0, abs=1e-6)


# ---- 集成：kannonzaki 混合世界（真实资产） ----

def test_ray_ground_kannonzaki_belt_reads_hfield():
    """真实 kannonzaki 混合世界（dog_stress 压测配置：cull 后 kept 凸包 + 双源 hfield）：
    带区抬升列的 ray_ground 必须读 hfield 面（票 132：修复前摔点 gz=0.00 / 带区 0.72
    读 0.487）；出生坪（z≈0 ≤ walk_thresh）不受修复影响。"""
    l0 = scene_l0
    import json as _json

    stress = l0.scenes_root() / "kannonzaki" / "dog_stress.json"
    cfg = _json.loads(stress.read_text(encoding="utf-8"))
    info = l0.build_scene("kannonzaki", mode="mesh", robot_key="b2", cfg=cfg)
    assert info.get("l0_ground") == "terrain", "kannonzaki 主配置应为混合世界（dog_stress）"
    import os

    xml = f"""<mujoco model="m4p_t132_probe">
  <compiler angle="radian" meshdir="." autolimits="true"/>
  <asset>{info["asset_extra"]}</asset>
  <worldbody>{info["extra"]}</worldbody>
</mujoco>"""
    copy_dir = l0.ensure_collision_copy("kannonzaki", "b2")
    p = copy_dir.parent / f"m4p_t132_probe_{os.getpid()}.xml"
    p.write_text(xml, encoding="utf-8")
    try:
        model = mujoco.MjModel.from_xml_path(str(p))
    finally:
        p.unlink(missing_ok=True)
    gt = l0.load_ground_terrain("kannonzaki")
    model.hfield_data[:] = gt["heights"].ravel().astype(np.float64)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    grp = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    lo, res = np.asarray(gt["lo"], float), float(gt["res"])

    def npz_z(x: float, y: float) -> float:
        ix = int(round((x - lo[0]) / res))
        iy = int(round((y - lo[1]) / res))
        return float(gt["heights"][iy, ix] * float(gt["z_max"]))

    # 带区两列（wp4→wp5 失败线邻域，kept 凸包占据=0 的开放带）：
    # 修复前 = 0.487/0.00 伪影（票 132 Q1），修复后 = hfield 面（±0.1 内）
    for x, y in ((70.56, -26.5), (69.0, -27.5)):
        z = l0.ray_ground(model, data, float(x), float(y), 12.0, geomgroup=grp)
        expect = npz_z(x, y)
        assert z is not None and z > 0.4, f"({x},{y}) 带区地面读数 {z} 仍是被二次探底压扁的伪影"
        assert abs(z - expect) <= 0.1, f"({x},{y}) 带区读数 {z:.3f} 偏离 hfield {expect:.3f}"
    # 出生坪：z≈0，修复前后同值（位级纪律）
    z_spawn = l0.ray_ground(model, data, 77.7, -20.6, 12.0, geomgroup=grp)
    assert z_spawn is not None and abs(z_spawn) <= 0.01
