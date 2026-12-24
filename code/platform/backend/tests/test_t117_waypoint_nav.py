"""票 117 刀 2 · 航点跟随器纯逻辑单测（无 mujoco，miniconda 直跑，同 test_m4_platform 约定）。

覆盖：直线推进/抵达推进/航向差转向/近距减速/指令钳幅/环线计圈/终点零指令/cross-track 口径。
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


def _follower(nav, wps, loop=False, **kw):
    return nav.WaypointFollower(wps, cfg=nav.PursuitConfig(**kw), loop=loop)


# ---- 基本推进 ----

def test_drive_toward_east_reaches_waypoint(nav):
    f = _follower(nav, [[5.0, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    # 朝正东、理想速度=指令 → 逐步逼近
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(2000):
        out = f.update(x, y, yaw)
        vx, _, wz = out["cmd"][:3]   # 票 205 刀 14：4 通道契约（psi_d 非运动通道）
        x += vx * 0.02
        yaw += wz * 0.02
        if out["done"]:
            break
    assert out["done"]
    assert out["reached"] == [0]


def test_turn_toward_heading_then_drive(nav):
    # unicycle 律（经典 pure pursuit；crab 为默认，此测试锁定其独立行为）
    f = _follower(nav, [[-5.0, 0.0]], steer="unicycle")  # 正后方 → 180° 航向差
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = f.update(0.0, 0.0, 0.0)
    # 大航向差 → vx 压到 0（cos<0）、wyaw 拉满转向（180° wrap 可左可右）
    assert out["cmd"][0] < 0.1
    assert abs(out["cmd"][2]) > 0.4
    # 转到位后 vx 恢复
    out = f.update(0.0, 0.0, np.pi)
    assert out["cmd"][0] > 0.4
    assert abs(out["cmd"][2]) < 0.1


def test_crab_steers_velocity_vector(nav):
    # crab 律：速度航向差 → cmd_vy（同号）、cmd_wyaw 恒 0（不激发噪声通道）
    f = _follower(nav, [[10.0, 10.0]], steer="crab", v_gain=1.2)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    # 当前速度朝东 (1,0)，目标 NE（+45°）→ err>0 → vy>0（左移）
    out = f.update(0.0, 0.0, 0.0, 1.0, 0.0)
    assert out["cmd"][1] > 0.2
    assert out["cmd"][2] == 0.0
    # 反向速度差 → vy 反号
    out = f.update(0.0, 0.0, 0.0, 1.0, 0.0)
    f2 = _follower(nav, [[10.0, -10.0]], steer="crab")
    f2.reset(0.0, 0.0, 0.0)
    f2.set_start_segment([0.0, 0.0])
    out2 = f2.update(0.0, 0.0, 0.0, 1.0, 0.0)
    assert out2["cmd"][1] < -0.2
    # vy 钳幅到指令域
    assert abs(out["cmd"][1]) <= nav.CMD_HIGH[1] + 1e-9


def test_cmd_within_domain(nav):
    f = _follower(nav, [[100.0, 100.0], [-100.0, -100.0]])
    f.reset(0.0, 0.0, 0.0)
    for yaw in np.linspace(-np.pi, np.pi, 13):
        out = f.update(0.0, 0.0, float(yaw))
        # 票 205 刀 14：钳幅域=RL 3 通道（cmd[3]=psi_d 方位参考非 RL 域，不入钳幅）
        assert np.all(out["cmd"][:3] >= nav.CMD_LOW - 1e-9)
        assert np.all(out["cmd"][:3] <= nav.CMD_HIGH + 1e-9)


# ---- 推进与计圈 ----

def test_waypoint_advance_in_order(nav):
    f = _follower(nav, [[0.5, 0.0], [1.0, 0.0], [1.5, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(3000):
        if f.done:
            break
        out = f.update(x, y, yaw)
        x += out["cmd"][0] * 0.02
    assert f.reached == [0, 1, 2]
    assert f.done


def test_loop_counts_laps(nav):
    wps = [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]]
    f = _follower(nav, wps, loop=True)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    # 理想单机沿航点走 2 圈
    x, y, yaw = 0.0, 0.0, 0.0
    out = None
    for _ in range(40000):
        out = f.update(x, y, yaw)
        vx = out["cmd"][0]
        tgt = np.asarray(wps[out["wp_index"]])
        d = tgt - np.array([x, y])
        if np.hypot(*d) > 0.05:
            yaw = float(np.arctan2(d[1], d[0]))
            x += float(vx * 0.02 * np.cos(yaw))
            y += float(vx * 0.02 * np.sin(yaw))
        if out["laps"] >= 2:
            break
    assert out["laps"] >= 1


def test_done_returns_zero_cmd(nav):
    f = _follower(nav, [[0.1, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = f.update(0.0, 0.0, 0.0)  # 已在容差内 → 抵达 → done
    assert out["done"]
    assert np.allclose(out["cmd"], 0.0)


# ---- cross-track 口径 ----

def test_cross_track_measures_perpendicular(nav):
    f = _follower(nav, [[10.0, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = f.update(5.0, 0.3, 0.0)
    assert abs(out["cross_track"] - 0.3) < 1e-9
    # 超过段末投影点 → 钳到端点距离
    out = f.update(11.0, 0.0, 0.0)
    assert abs(out["cross_track"] - 1.0) < 1e-9


def test_slow_radius_decays_speed(nav):
    f = _follower(nav, [[0.5, 0.0]], v_cmd=0.5, slow_radius=1.0, tolerance=0.1)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    near = f.update(0.2, 0.0, 0.0)["cmd"][0]   # dist 0.3 → 减速
    far = f.update(0.0, 0.0, 0.0)["cmd"][0]    # dist 0.5 → 全速? slow_radius=1 → 0.25
    assert near < 0.2
    assert abs(far - 0.25) < 1e-9


# ---- crab v2 转体对齐（票 130 缺陷 E 修复配套：体后目标 strafe 域不可达 → wyaw 转体） ----

def test_crab_v2_turns_when_target_behind(nav):
    # 体朝东、目标正西（速度 ≈0 → psi_v 退回体朝向）→ |err|=180° > 100° → 转体指令
    f = _follower(nav, [[-5.0, 0.0]])                    # 默认 crab + crab_turn_deg=100
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):                                  # 越过 10 步 warmup
        out = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(out["heading_err"]) > np.radians(100.0)
    assert out["cmd"][0] == 0.0 and out["cmd"][1] == 0.0
    assert abs(out["cmd"][2]) > 0.4                      # wyaw 转体拉满
    # 转体到位（航向差 <60°）→ 滞回退出、恢复 crab（wyaw 归 0）
    out = f.update(0.0, 0.0, np.pi)
    assert out["cmd"][2] == 0.0
    assert out["cmd"][0] > 0.4                           # crab 恢复：v_cmd 直行


def test_crab_v2_hysteresis_keeps_turning_through_deadband(nav):
    # 进入转体后，航向差在 60~100° 之间不得退出（防抖）
    f = _follower(nav, [[-5.0, 0.0]], crab_turn_deg=100.0, crab_resume_deg=60.0)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(out["cmd"][2]) > 0.4                      # 转体中
    out = f.update(0.0, 0.0, np.radians(80.0))           # err=100°→80°，仍在滞回带
    assert abs(out["cmd"][2]) > 0.4, "滞回带内不得退出转体"
    out = f.update(0.0, 0.0, np.radians(130.0))          # err=50° <60° → 退出
    assert out["cmd"][2] == 0.0


def test_crab_v2_disabled_keeps_legacy_semantics(nav):
    # crab_turn_deg=None = 既有 crab 口径：体后目标 wyaw 恒 0、vy 饱和、vx 地板 0.3
    f = _follower(nav, [[-5.0, 0.0]], crab_turn_deg=None)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert out["cmd"][2] == 0.0
    assert out["cmd"][1] == pytest.approx(-0.4)          # vy 饱和（死锁态，历史行为留档）
    assert out["cmd"][0] > 0.1


def test_crab_v2_aligned_strafe_not_disrupted(nav):
    # 经典蟹行位姿：体朝东、速度航向已对准西目标 → err≈0，不得触发转体
    f = _follower(nav, [[-5.0, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.0, -0.4, 0.0)         # 速度朝西
    assert out["cmd"][2] == 0.0
    assert abs(out["heading_err"]) < np.radians(10.0)
    assert out["cmd"][0] > 0.4                           # 前进指令不被压


def test_unicycle_turn_vx_floor(nav):
    # turn_vx_floor：|航向差|>90° 时 vx 抬到地板（弧线转，绕开未训的原地转）；
    # 默认 0 = 既有口径（test_turn_toward_heading_then_drive 锁定 vx<0.1）
    f = _follower(nav, [[-5.0, 0.0]], steer="unicycle", turn_vx_floor=0.25)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = f.update(0.0, 0.0, 0.0)        # err=180° → 弧线地板
    assert out["cmd"][0] == pytest.approx(0.25)
    assert abs(out["cmd"][2]) > 0.4      # 转体照常
    out = f.update(0.0, 0.0, np.pi)      # 对准后不干预
    assert out["cmd"][0] > 0.4
    # floor 0 → 原地转（既有口径）
    f2 = _follower(nav, [[-5.0, 0.0]], steer="unicycle")
    f2.reset(0.0, 0.0, 0.0)
    f2.set_start_segment([0.0, 0.0])
    assert f2.update(0.0, 0.0, 0.0)["cmd"][0] < 0.1
