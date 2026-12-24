"""票 214 · pure_pursuit 跟随律纯逻辑单测（无 mujoco，同 test_t117_waypoint_nav 约定）。

覆盖（票 213 定案④验收口径）：vy≡0 结构性 / 巡航与 v_min 地板 / r_reach 抵达推进与
终点站定 / 原地枢转带 |wyaw|∈[0.60,0.90] 与滞回退出 / wyaw 行走弧线 clip ±1.0 /
环线计圈 / 旧 crab·unicycle 分支零触碰（既有缺省语义逐位不变）。
"""
import importlib.util
import math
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


def _pp(nav, wps, **kw):
    """pure_pursuit 跟随器（票 213 定案④缺省参数，同 b2_rl_sar profile follower 节）。"""
    cfg_kw = dict(v_cmd=0.6, steer="pure_pursuit", v_min=0.45, tolerance=1.0,
                  lookahead_m=2.5, yaw_gain=1.8, pivot_enter_deg=45.0,
                  pivot_exit_deg=30.0, pivot_wyaw_lo=0.6, pivot_wyaw_hi=0.9,
                  cmd_low=np.array([0.0, 0.0, -1.0]), cmd_high=np.array([0.75, 0.4, 1.0]))
    cfg_kw.update(kw)
    return nav.WaypointFollower(wps, cfg=nav.PursuitConfig(**cfg_kw))


def test_vy_structurally_zero(nav):
    """vy≡0（决策④）：行走/枢转/done 三态 cmd[1] 恒 0。"""
    f = _pp(nav, [[10.0, 0.0]])
    for pos in [((0.0, 0.0), 0.0), ((5.0, 0.3), 0.05)]:  # 行走段
        r = f.update(pos[0][0], pos[0][1], pos[1])
        assert r["cmd"][1] == 0.0
        assert r["nav_mode"] == "pure_pursuit"
    f2 = _pp(nav, [[0.0, 10.0]])  # 目标正后方（|err|≈180°）→ 枢转
    r = f2.update(0.0, 0.0, 0.0)
    assert r["nav_mode"] == "pivot"
    assert r["cmd"][0] == 0.0 and r["cmd"][1] == 0.0
    f3 = _pp(nav, [[0.5, 0.0]])
    r3 = f3.update(0.0, 0.0, 0.0)
    assert r3["done"] and np.allclose(r3["cmd"], 0.0)  # done 站定全零


def test_cruise_and_vmin_floor(nav):
    """巡航 vx=v_cmd；近点减速带地板 v_min=0.45（不落入 ≤0.30 站立死区）。"""
    f = _pp(nav, [[20.0, 0.0]])
    r = f.update(0.0, 0.0, 0.0)
    assert r["cmd"][0] == pytest.approx(0.6)
    # slow_radius=1.2 缺省下抵达阈 1.0 前最慢 0.5（地板不触达=防御性）；
    # 放宽减速半径使地板生效：dist=1.05 → 0.6·1.05/2.0=0.315 → 钳 0.45
    f2 = _pp(nav, [[20.0, 0.0]], slow_radius=2.0)
    r2 = f2.update(18.95, 0.0, 0.0)
    assert 20.0 - 18.95 > f2.cfg.tolerance  # 未抵达
    assert r2["cmd"][0] == pytest.approx(0.45)


def test_reach_radius_and_done_stand(nav):
    """r_reach=1.0 抵达推进；终点抵达 done=全零站定；旧 tolerance=0.6 语义不再适用。"""
    f = _pp(nav, [[0.9, 0.0], [5.0, 0.0]])
    r = f.update(0.0, 0.0, 0.0)  # dist(0→wp0)=0.9 < 1.0 → 推进到 wp1
    assert f.i == 1 and r["wp_index"] == 1
    f2 = _pp(nav, [[3.0, 0.0]])
    r2 = f2.update(2.4, 0.0, 0.0)  # dist=0.6 < 1.0 → done 站定
    assert r2["done"] and np.allclose(r2["cmd"], 0.0)


def test_pivot_band_and_hysteresis(nav):
    """大航向差原地枢转：vx=0、vy≡0、|wyaw|∈[0.60,0.90] 且符号正确；<30° 滞回退出。"""
    f = _pp(nav, [[0.0, 10.0]])  # 目标在正后方
    r = f.update(0.0, 0.0, 0.0)
    assert r["nav_mode"] == "pivot"
    assert 0.6 <= r["cmd"][2] <= 0.9 and r["cmd"][0] == 0.0
    # 转到 |err|=40°（<45° 入口阈但在滞回带内）→ 保持枢转
    yaw = math.pi / 2 - math.radians(40.0)
    r2 = f.update(0.0, 0.0, yaw)
    assert r2["nav_mode"] == "pivot"
    # 转到 |err|=25°（<30° 退出阈）→ 退出行走弧线
    yaw2 = math.pi / 2 - math.radians(25.0)
    r3 = f.update(0.0, 0.0, yaw2)
    assert r3["nav_mode"] == "pure_pursuit"
    assert r3["cmd"][2] != 0.0  # 弧线 wyaw 闭环纠偏
    # 负向枢转符号
    f2 = _pp(nav, [[0.0, -10.0]])
    r4 = f2.update(0.0, 0.0, 0.0)
    assert r4["nav_mode"] == "pivot" and -0.9 <= r4["cmd"][2] <= -0.6


def test_wyaw_clip_and_arc_turn(nav):
    """行走弧线 wyaw=clamp(kp_yaw·wrap(ψd−ψ), ±1.0)；巡航带内 v_cmd 钳幅。"""
    f = _pp(nav, [[0.0, 10.0]], pivot_enter_deg=179.0, pivot_exit_deg=170.0)
    yaw = math.pi / 2 - math.radians(80.0)  # |err|=80° < 入口阈 → 弧线
    r = f.update(0.0, 0.0, yaw)
    assert r["nav_mode"] == "pure_pursuit"
    assert r["cmd"][2] == pytest.approx(1.0)  # 1.8·1.396=2.51 → clip 1.0
    band = _pp(nav, [[20.0, 0.0]], v_cmd=0.9)  # 带外任务值钳入上界 0.75
    assert band.cfg.v_cmd == pytest.approx(0.75)


def test_loop_lap_count(nav):
    """环线计圈与航点推进语义同旧（抵达口径换 r_reach 而已）。"""
    wps = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]
    f = nav.WaypointFollower(wps, cfg=_pp(nav, wps).cfg, loop=True)
    f.reset(0.0, 0.0, 0.0)
    f.update(0.5, 0.0, 0.0)  # dist→wp0=0.5 < 1.0 → arrival → i=1
    assert f.i == 1 and f.laps == 0
    f.i = len(wps)  # 强制推进到环回边界（纯逻辑测试计圈分支）
    f.update(0.4, 0.4, 0.0)  # dist→wp0(i%4)=0.566 < 1.0 → arrival → 环回计圈
    assert f.laps == 1 and f.i == 0


def test_legacy_modes_untouched(nav):
    """旧 crab/unicycle 分支零触碰：缺省 steer=crab、既有字段缺省值逐位不变。"""
    cfg = nav.PursuitConfig()
    assert cfg.steer == "crab" and cfg.tolerance == 0.6 and cfg.slow_radius == 1.2
    assert cfg.v_min == 0.0 and cfg.pivot_enter_deg == 0.0  # 新字段缺省=零变化
    f = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig())
    r = f.update(0.0, 0.0, 0.0)
    assert r["nav_mode"] == "crab" and r["cmd"][2] == 0.0
    fu = nav.WaypointFollower([[10.0, 0.0]], cfg=nav.PursuitConfig(steer="unicycle"))
    ru = fu.update(0.0, 0.0, 0.0)
    assert ru["nav_mode"] == "unicycle" and ru["cmd"][1] == 0.0


def test_validation_fail_fast(nav):
    """pure_pursuit 必配项缺省即拒绝构造（宁可拒绝，不静默退化）。"""
    with pytest.raises(ValueError):
        nav.PursuitConfig(steer="pure_pursuit")  # v_min/pivot/Ld 全缺省 0
    with pytest.raises(ValueError):
        nav.PursuitConfig(steer="pure_pursuit", v_min=0.45, lookahead_m=2.5,
                          pivot_enter_deg=20.0, pivot_exit_deg=30.0)  # exit>=enter
    with pytest.raises(ValueError):
        nav.PursuitConfig(steer="pure_pursuit", v_min=0.45, lookahead_m=2.5,
                          pivot_enter_deg=45.0, pivot_exit_deg=30.0,
                          pivot_wyaw_lo=0.9, pivot_wyaw_hi=0.6)  # 带倒挂
