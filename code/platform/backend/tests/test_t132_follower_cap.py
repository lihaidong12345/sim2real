"""票 132 主刀 F3 · 跟随器 wyaw_cap（unicycle wyaw 上限杠杆）。

覆盖（预注册 .scratch/sim2real-v3/132/prereg_throat_f3.md a 节）：
  1. 默认 wyaw_cap=0 = 既有口径（clip 到 CMD_HIGH[2]=0.6），显式 0 与缺省逐位一致。
  2. wyaw_cap=0.3：unicycle 长转体段 wyaw 钉 0.3（对症 5/5 转体态 roll 侧翻形态）。
  3. cap 只动 unicycle 分支（crab 转体态 wyaw 仍到 0.6）；vx 通道不受 cap 影响。
  4. 越界 fail-fast。
（WaypointFollower 纯 numpy，base 套件可直接跑；无 mujoco 依赖。）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

from cmds import CMD_HIGH  # noqa: E402
from waypoint_nav import PursuitConfig, WaypointFollower, _wrap  # noqa: E402


def _uni_follower(**kw):
    """unicycle 跟随器，目标在体后偏北（|herr|>90°，转体态）。"""
    cfg = PursuitConfig(v_cmd=0.5, steer="unicycle", **kw)
    f = WaypointFollower([[-1.0, 5.0]], cfg=cfg)  # 狗 (0,0) 朝东 → herr≈101°
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    return f


def test_default_cap_zero_is_legacy():
    f0 = _uni_follower()
    f1 = _uni_follower(wyaw_cap=0.0)
    c0 = f0.update(0.0, 0.0, 0.0)["cmd"]
    c1 = f1.update(0.0, 0.0, 0.0)["cmd"]
    np.testing.assert_array_equal(c0, c1)  # 缺省 = 显式 0 逐位一致
    assert c0[2] == pytest.approx(CMD_HIGH[2])  # 既有口径：长转体 wyaw 钉 0.6


def test_cap_clamps_unicycle_wyaw():
    f = _uni_follower(wyaw_cap=0.3)
    cmd = f.update(0.0, 0.0, 0.0)["cmd"]
    assert cmd[2] == pytest.approx(0.3), f"wcap 应钉 0.3，实测 {cmd[2]}"
    assert cmd[2] == pytest.approx(0.3)  # 转体态上限 = cap 本身
    # 温和域（|herr| < cap/yaw_gain≈9.6°）：wyaw = 1.8·herr 未触 cap，不受影响
    f2 = _uni_follower(wyaw_cap=0.3)
    herr = _wrap(np.arctan2(5.0, -1.0) - np.radians(96.0))  # ≈5.3°
    nav = f2.update(0.0, 0.0, float(np.radians(96.0)))
    assert nav["heading_err"] == pytest.approx(herr, abs=1e-9)
    assert nav["cmd"][2] == pytest.approx(1.8 * herr, abs=1e-9)


def test_cap_unicycle_only_and_vx_untouched():
    # crab 分支：转体态 wyaw 仍到 CMD_HIGH[2]（cap 不生效）
    cfg = PursuitConfig(v_cmd=0.5, steer="crab", crab_turn_deg=100.0,
                        crab_resume_deg=60.0, wyaw_cap=0.3)
    f = WaypointFollower([[-1.0, 5.0]], cfg=cfg)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    f._crab_turning = True
    cmd = f.update(0.0, 0.0, 0.0)["cmd"]
    assert cmd[2] == pytest.approx(CMD_HIGH[2])
    # unicycle：cap 只压 wyaw，vx（弧线地板域）不受影响
    fu0 = _uni_follower(turn_vx_floor=0.25)
    fu1 = _uni_follower(turn_vx_floor=0.25, wyaw_cap=0.3)
    v0 = fu0.update(0.0, 0.0, 0.0)["cmd"][0]
    v1 = fu1.update(0.0, 0.0, 0.0)["cmd"][0]
    assert v0 == pytest.approx(0.25) and v1 == pytest.approx(0.25)


def test_cap_validation():
    with pytest.raises(ValueError, match="wyaw_cap"):
        PursuitConfig(steer="unicycle", wyaw_cap=0.8)  # > CMD_HIGH[2]
    with pytest.raises(ValueError, match="wyaw_cap"):
        PursuitConfig(steer="unicycle", wyaw_cap=-0.1)
