"""票 181 · 定距前瞻+启动护盾+枢转停摆助挂 纯逻辑单测（无 mujoco，同 test_t117 约定）。

覆盖：缺省关=既有口径逐位不变 / 启动护盾时间窗 / carrot 瞄准(短段退回) /
停摆判定（进展守卫+运动复位）/ 指令域钳幅 / 遥测 nav_mode。域常数锚定见 waypoint_nav 头注。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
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


NEW_LEVERS = dict(lookahead_m=3.0, startup_shield_steps=250, arc_vx=0.3,
                  pivot_stall_steps=150)


# ---- 缺省关闸：既有口径逐位不变 ----

def _scripted_trace(nav, **kw):
    """W1 失败签名式脚本输入（启动抖动+悬停翻号），返回逐步 cmd 列表。"""
    f = _follower(nav, [[20.0, 0.0]], **kw)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    out = []
    for k in range(300):
        speed = 0.31 if k % 3 else 0.04          # speed 在 0.1 门限两侧抖（悬停签名）
        vy = speed * (1 if k % 2 else -1)         # 速度航向噪声 ±90° 摆
        o = f.update(0.5, 0.3, 0.0, speed, vy)
        out.append(o["cmd"].copy())
    return out


def test_default_off_is_legacy_byte_identical(nav):
    a = _scripted_trace(nav)                                    # 全缺省
    c = _scripted_trace(nav, lookahead_m=0.0, startup_shield_steps=0,
                        pivot_stall_steps=0)                    # 新参全关=既有口径
    assert len(a) == len(c) and all(np.array_equal(x, y) for x, y in zip(a, c))


def test_new_flags_off_keeps_legacy_pivot_semantics(nav):
    # 体后+静止：杠杆全关时保持既有 crab v2 纯枢转（vx=vy=0）
    f = _follower(nav, [[-5.0, 0.0]], lookahead_m=0.0, startup_shield_steps=0,
                  pivot_stall_steps=0)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        o = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(o["cmd"][2]) > 0.4 and o["cmd"][0] == 0.0
    assert o["nav_mode"] == "pivot"


# ---- 刀 1a：启动 psi_v 护盾（纯时间窗） ----

def test_startup_shield_ignores_drift_noise(nav):
    # 护盾窗内（步 10..250）速度航向 ±90° 噪摆不入误差环（psi_v=体朝向）
    f = _follower(nav, [[20.0, 0.0]], startup_shield_steps=250)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(100):
        o = f.update(0.0, 0.0, 0.0, 0.2, 0.2)     # 速度航向 +45°,体朝向 0°
    assert abs(o["heading_err"]) < np.radians(5)  # err 用体朝向（≈0°,非 45°）
    # 窗后回既有速度门 → 速度航向入环
    for _ in range(160):
        o = f.update(0.0, 0.0, 0.0, 0.2, 0.2)
    assert abs(o["heading_err"] + np.radians(45)) < np.radians(3)


def test_startup_shield_default_is_legacy(nav):
    # 缺省 0=既有口径：speed>0.1 即用速度航向
    f = _follower(nav, [[20.0, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        o = f.update(0.0, 0.0, 0.0, 0.2, 0.2)
    assert abs(o["heading_err"] + np.radians(45)) < np.radians(3)


# ---- 刀 1b：定距前瞻 carrot ----

def test_lookahead_amplifies_aim_on_long_segment(nav):
    # 长段（spawn→wp0 20m）+横偏 3m:carrot 瞄 3m 前方点 → err=atan(3/3)=45°;
    # 既有口径瞄远航点 → err=atan(3/10)≈16.7°——放大 ~2.7×
    wps = [[20.0, 0.0]]
    f_new = _follower(nav, wps, lookahead_m=3.0)
    f_old = _follower(nav, wps)
    for f in (f_new, f_old):
        f.reset(10.0, 3.0, 0.0)                   # 段上投影 (10,0),横偏 3m
        f.set_start_segment([0.0, 0.0])
    o_new = f_new.update(10.0, 3.0, 0.0, 0.5, 0.0)
    o_old = f_old.update(10.0, 3.0, 0.0, 0.5, 0.0)
    assert abs(o_new["heading_err"]) > np.radians(35)
    assert abs(o_old["heading_err"]) < np.radians(20)
    # dist/推进口径不变（仍量真航点）
    assert o_new["wp_dist"] == pytest.approx(o_old["wp_dist"])


def test_lookahead_reverts_at_segment_end(nav):
    # 剩余段长 ≤lookahead → 退回航点本体=既有转角行为逐位同
    wps = [[5.0, 0.0]]
    f_new = _follower(nav, wps, lookahead_m=3.0)
    f_old = _follower(nav, wps)
    for f in (f_new, f_old):
        f.reset(4.0, 1.0, 0.0)                    # 投影距段末 1m<3m
        f.set_start_segment([0.0, 0.0])
    o_new = f_new.update(4.0, 1.0, 0.0, 0.5, 0.0)
    o_old = f_old.update(4.0, 1.0, 0.0, 0.5, 0.0)
    assert np.array_equal(o_new["cmd"], o_old["cmd"])


def test_lookahead_off_is_legacy(nav):
    a = _follower(nav, [[20.0, 0.0]])
    b = _follower(nav, [[20.0, 0.0]], lookahead_m=0.0)
    for f in (a, b):
        f.reset(10.0, 3.0, 0.0)
        f.set_start_segment([0.0, 0.0])
    assert np.array_equal(a.update(10.0, 3.0, 0.0, 0.5, 0.0)["cmd"],
                          b.update(10.0, 3.0, 0.0, 0.5, 0.0)["cmd"])


# ---- 刀 2：枢转停摆助挂 ----

def test_pivot_stall_switches_to_arc_assist(nav):
    # 停摆签名：speed≈0 + 净转体 0 持续一窗（150 步,自进入枢转的静止步起算）→ 切弧线助挂
    f = _follower(nav, [[-5.0, 0.0]], pivot_stall_steps=150, arc_vx=0.3)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        o = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert o["nav_mode"] == "pivot" and o["cmd"][0] == 0.0
    first_arc = None
    for k in range(300):
        o = f.update(0.0, 0.0, 0.0, 0.01, 0.0)        # 静止+不转
        if o["nav_mode"] == "pivot_arc":
            first_arc = k
            break
        assert o["nav_mode"] == "pivot", f"step {k} 异常 {o['nav_mode']}"
    assert first_arc is not None and first_arc <= 150, "窗口满应判停摆"
    assert o["cmd"][0] == pytest.approx(0.3) and abs(o["cmd"][2]) > 0.4
    for _ in range(30):
        o = f.update(0.0, 0.0, 0.0, 0.01, 0.0)
    assert o["nav_mode"] == "pivot_arc" and o["cmd"][0] == pytest.approx(0.3)


def test_pivot_progress_blocks_false_assist(nav):
    # 工作枢转：0.05rad/s 单向净进展（滚动窗 150 步=0.15rad≥守卫 0.05）→ 不误判
    f = _follower(nav, [[-5.0, 0.0]], pivot_stall_steps=150)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    yaw = 0.0
    for k in range(600):
        yaw += 0.001                                   # 0.05rad/s 单向（工作枢转速率）
        o = f.update(0.0, 0.0, yaw, 0.01, 0.0)
        assert o["nav_mode"] == "pivot", f"step {k} 误判停摆"


def test_pivot_stall_reset_by_motion(nav):
    # 停摆 streak 被运动打断 → 滚动窗清空,不助挂
    f = _follower(nav, [[-5.0, 0.0]], pivot_stall_steps=150)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        o = f.update(0.0, 0.0, 0.0, 0.0, 0.0)
    for k in range(149):
        o = f.update(0.0, 0.0, 0.0, 0.01 if k < 100 else 0.2, 0.0)  # 尾段动起来
    assert o["nav_mode"] == "pivot" and o["cmd"][0] == 0.0
    assert f._stall_hist == []


# ---- 指令域与校验 ----

def test_new_lever_cmds_within_domain(nav):
    f = _follower(nav, [[20.0, 0.0], [-20.0, 0.0]], **NEW_LEVERS)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for yaw in np.linspace(-np.pi, np.pi, 25):
        o = f.update(0.0, 0.0, float(yaw), 0.2, 0.0)
        # 票 205 刀 14：钳幅域=RL 3 通道（cmd[3]=psi_d 方位参考非 RL 域）
        assert np.all(o["cmd"][:3] >= nav.CMD_LOW - 1e-9)
        assert np.all(o["cmd"][:3] <= nav.CMD_HIGH + 1e-9)


def test_config_validation(nav):
    for kw in (dict(startup_shield_steps=-1), dict(lookahead_m=-0.1),
               dict(lookahead_m=60.0), dict(arc_vx=2.0), dict(pivot_stall_steps=-5)):
        with pytest.raises(ValueError):
            nav.PursuitConfig(**kw)


def test_nav_mode_telemetry_present(nav):
    f = _follower(nav, [[5.0, 0.0]])
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    assert f.update(0.0, 0.0, 0.0)["nav_mode"] == "crab"
    f2 = _follower(nav, [[5.0, 0.0]], steer="unicycle")
    f2.reset(0.0, 0.0, 0.0)
    f2.set_start_segment([0.0, 0.0])
    assert f2.update(0.0, 0.0, 0.0)["nav_mode"] == "unicycle"
