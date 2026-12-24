"""票 205 刀 14 · cmd 契约 4 通道（psi_d 腿向参考）单测（棒九十二拍板采纳）。

覆盖：五构造点 shape==(4,)/psi_d 语义（crab aim 方位·carrot 后方位·unicycle tgt 方位）/
done 零指令/dist→0 退化两分支/cmd[0..2] 通道纪律不变（wy≡0 crab·vy≡0 unicycle）。
psi_d=当前瞄准方位——gait 侧腿向参考（票 205 克隆件 M-H3 消费面）；RL 消费面只读
[0..2]（golden bitwise 锚=t220/verify_nav_contract.py 程序化证明，此处为结构面）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    # waypoint_nav 依赖同包 cmds（CMD_LOW/HIGH）——把包目录挂上 sys.path 供其 import
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def nav():
    return _load("waypoint_nav")


# ---- shape：五构造点全 4 通道 ----

def test_cmd_shape_four_channels_crab(nav):
    f = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig())
    f.reset(0.0, 0.0, 0.0)
    out = f.update(1.0, 0.5, 0.0, 0.3, 0.0)
    assert out["cmd"].shape == (4,)
    assert out["nav_mode"] == "crab"


def test_cmd_shape_four_channels_pivot(nav):
    # 静止+体后目标 → crab v2 枢转分支
    f = nav.WaypointFollower([[-5.0, 0.0]], cfg=nav.PursuitConfig())
    f.reset(0.0, 0.0, 0.0)
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert out["cmd"].shape == (4,) and out["nav_mode"] == "pivot"


def test_cmd_shape_four_channels_pivot_arc(nav):
    # 停摆弧线助挂分支
    f = nav.WaypointFollower([[-5.0, 0.0]],
                             cfg=nav.PursuitConfig(pivot_stall_steps=50, arc_vx=0.3))
    f.reset(0.0, 0.0, 0.0)
    for _ in range(120):
        out = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert out["cmd"].shape == (4,) and out["nav_mode"] == "pivot_arc"


def test_cmd_shape_four_channels_unicycle(nav):
    f = nav.WaypointFollower([[5.0, 1.0]], cfg=nav.PursuitConfig(steer="unicycle"))
    f.reset(0.0, 0.0, 0.0)
    out = f.update(0.0, 0.0, 0.0, 0.3, 0.0)
    assert out["cmd"].shape == (4,) and out["nav_mode"] == "unicycle"


def test_cmd_shape_four_channels_done(nav):
    f = nav.WaypointFollower([[0.3, 0.0]], cfg=nav.PursuitConfig())
    f.reset(0.0, 0.0, 0.0)
    out = f.update(0.0, 0.0, 0.0)
    assert out["done"] and out["cmd"].shape == (4,)
    assert np.array_equal(out["cmd"], np.zeros(4))   # done=全零含 psi_d


# ---- psi_d 语义 ----

def test_psi_d_crab_aim_bearing(nav):
    # crab：psi_d=瞄准方位（无 lookahead=tgt 方位）
    f = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig())
    f.reset(0.0, 0.0, 0.0)
    out = f.update(1.0, 0.5, 0.0, 0.3, 0.0)
    assert out["cmd"][3] == pytest.approx(np.arctan2(0.0 - 0.5, 10.0 - 1.0), abs=1e-12)


def test_psi_d_crab_carrot_bearing(nav):
    # lookahead 开：psi_d=carrot 后 aim 方位≠tgt 方位（票 181 刀 1e 瞄准方向消费面）
    f = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig(lookahead_m=3.0))
    f.reset(1.0, 0.5, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = f.update(1.0, 0.5, 0.0, 0.3, 0.0)
    # 段 (0,0)→(10,0) 投影 (1,0)，remain 9>3 → carrot=(4,0)
    assert out["cmd"][3] == pytest.approx(np.arctan2(0.0 - 0.5, 4.0 - 1.0), abs=1e-12)
    assert out["cmd"][3] != pytest.approx(np.arctan2(0.0 - 0.5, 10.0 - 1.0), abs=1e-6)


def test_psi_d_unicycle_tgt_bearing(nav):
    f = nav.WaypointFollower([[5.0, 1.0]], cfg=nav.PursuitConfig(steer="unicycle"))
    f.reset(0.0, 0.0, 0.0)
    out = f.update(0.0, 0.0, 0.0, 0.3, 0.0)
    assert out["cmd"][3] == pytest.approx(np.arctan2(1.0, 5.0), abs=1e-12)


def test_psi_d_degenerate_crab_psiv(nav):
    # dist→0（tolerance=0=不抵达）：crab 分支 psi_d=psi_v（步 10 后=速度航向）
    f = nav.WaypointFollower([[0.0, 0.0]], cfg=nav.PursuitConfig(tolerance=0.0))
    f.reset(0.0, 0.0, 0.5)
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.5, 0.2, 0.1)
    assert not out["done"] and out["nav_mode"] == "crab"
    assert out["cmd"][3] == pytest.approx(np.arctan2(0.1, 0.2), abs=1e-12)


def test_psi_d_degenerate_unicycle_yaw(nav):
    f = nav.WaypointFollower([[0.0, 0.0]],
                             cfg=nav.PursuitConfig(steer="unicycle", tolerance=0.0))
    f.reset(0.0, 0.0, 0.7)
    out = f.update(0.0, 0.0, 0.7)
    assert not out["done"] and out["nav_mode"] == "unicycle"
    assert out["cmd"][3] == pytest.approx(0.7, abs=1e-12)


# ---- cmd[0..2] 通道纪律不变 ----

def test_legacy_channels_discipline_unchanged(nav):
    # crab wy≡0 / unicycle vy≡0（扩通道不改变既有通道构造）
    fc = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig())
    fc.reset(0.0, 0.0, 0.0)
    oc = fc.update(1.0, 0.5, 0.0, 0.3, 0.0)
    assert oc["cmd"][2] == 0.0
    fu = nav.WaypointFollower([[5.0, 1.0]], cfg=nav.PursuitConfig(steer="unicycle"))
    fu.reset(0.0, 0.0, 0.0)
    ou = fu.update(0.0, 0.0, 0.0, 0.3, 0.0)
    assert ou["cmd"][1] == 0.0
