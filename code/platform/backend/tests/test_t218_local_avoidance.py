"""票 218 · 切片②单测：静态路障注入（scene_l0/env_scene）与局部实时避障（local_avoidance.py）。

覆盖票 217 定案 3/4 与工程红线②③④：
- 红线③：DWA 原语集结构禁止死区/拖脚区；前瞻 3.0 m 无障时 100% 透传 M1 pure_pursuit 逐位一致；
- 滑动占据窗 10m×10m 裁剪、2.5s 短时记忆衰减、脚下地面与头顶悬空滤除；
- 未建图障碍触发受限频次重规划（冷却 ≥1.0s）+ DWA 合法原语绕行；
- 红线②：紧邻悬崖（unknown/lethal）绕障永不侵入先验防跌落禁区；
- 通道完全封死 → 站定 [0,0,0] 持续 ≥3.0s 上报 blocked 终局；
- scene_l0 静态路障规范化与 XML 自动落地生成；
- 引擎段（code/.venv 跑，backend venv 缺 mujoco 自动 skip）：hautefort 正面广场注入实体路障
  真物理落地 + DepthLidar3DEngine(static_scene_cache=True) 实时扫出命中。
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

PKG_DIR = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

import scene_l0  # noqa: E402
from global_planner import plan_route  # noqa: E402
from local_avoidance import (  # noqa: E402
    LocalAvoidanceConfig,
    LocalAvoidanceController,
    SlidingOccupancyWindow,
)
from traversability import STATE_FREE, build_traversability  # noqa: E402
from waypoint_nav import PursuitConfig, WaypointFollower  # noqa: E402


def _make_pp_follower(wps: list[list[float]], start_xy: tuple[float, float]) -> WaypointFollower:
    cfg = PursuitConfig(
        v_cmd=0.6,
        steer="pure_pursuit",
        v_min=0.45,
        tolerance=1.0,
        slow_radius=1.2,
        lookahead_m=2.5,
        yaw_gain=1.8,
        pivot_enter_deg=45.0,
        pivot_exit_deg=30.0,
        pivot_wyaw_lo=0.60,
        pivot_wyaw_hi=0.90,
        cmd_low=np.array([0.0, 0.0, -1.0]),
        cmd_high=np.array([0.75, 0.4, 1.0]),
    )
    fl = WaypointFollower(wps, cfg=cfg, loop=False)
    fl.reset(start_xy[0], start_xy[1], 0.0)
    fl.set_start_segment([start_xy[0], start_xy[1]])
    return fl


def _make_corridor_tmap(x_lo=0.0, x_hi=18.0, y_lo=-3.0, y_hi=3.0, z=2.75):
    xs = np.arange(x_lo, x_hi + 1e-6, 0.15, dtype=np.float32)
    ys = np.arange(y_lo, y_hi + 1e-6, 0.15, dtype=np.float32)
    xx, yy = np.meshgrid(xs, ys)
    pts = np.stack([xx.ravel(), yy.ravel(), np.full_like(xx, z).ravel()], axis=-1)
    traj = np.array([[0.0, 2.0, 0.0, z + 0.55], [1.0, 16.0, 0.0, z + 0.55]])
    return build_traversability(pts, trajectory=traj)


def _assert_b2_legal_cmd(cmd: np.ndarray):
    """红线③断言：vy≡0；要么前进 vx∈[0.45,0.75]，要么原地枢转 vx=0 & |w|∈[0.60,0.95]，要么站定 (0,0,0)。"""
    vx, vy, w = float(cmd[0]), float(cmd[1]), float(cmd[2])
    assert abs(vy) < 1e-9, f"vy 必须恒 0，收到 {vy}"
    if vx == 0.0:
        assert w == 0.0 or (0.60 - 1e-6 <= abs(w) <= 0.95 + 1e-6), f"原地枢转落入拖脚死区: w={w}"
    else:
        assert 0.45 - 1e-6 <= vx <= 0.75 + 1e-6, f"前进速度落入死区或超限: vx={vx}"


# ---- 红线③：配置守卫 + 无障 100% 透传 ----

def test_config_redline_b2_primitives():
    cfg = LocalAvoidanceConfig()
    assert cfg.window_m == 10.0 and cfg.res == 0.15 and cfg.decay_s == 2.5
    assert cfg.lookahead_clear_m == 3.0 and cfg.blocked_timeout_s == 3.0
    with pytest.raises(ValueError, match="红线③"):
        LocalAvoidanceConfig(v_candidates=(0.25, 0.55))  # 死区禁止
    with pytest.raises(ValueError, match="红线③"):
        LocalAvoidanceConfig(pivot_w_candidates=(-0.3, 0.7))  # 拖脚区禁止


def test_sliding_window_height_filter_and_decay():
    cfg = LocalAvoidanceConfig()
    win = SlidingOccupancyWindow(cfg, prior_tmap=None)
    # 地面点 (z = base_z - 0.52)、头顶悬空点 (z = base_z + 0.90)、有效障碍点 (z = base_z + 0.10)
    bz = 3.30
    ground_pts = np.array([[3.0, 0.0, bz - 0.52]] * 5, dtype=np.float32)
    overhang_pts = np.array([[3.0, 0.0, bz + 0.90]] * 5, dtype=np.float32)
    obs_pts = np.array([[3.0, 0.0, bz + 0.10]] * 4, dtype=np.float32)
    far_pts = np.array([[8.0, 0.0, bz + 0.10]] * 5, dtype=np.float32)  # 超出 10×10 窗口半宽 5m
    pts = np.concatenate([ground_pts, overhang_pts, obs_pts, far_pts], axis=0)

    n = win.update(pts, 0.0, 0.0, bz, t_sim=1.0)
    assert n == 1  # 仅 (3.0, 0.0) 一格命中，地面/悬空/超窗均滤除
    # 1.5s 后仍记忆（< 2.5s 衰减窗）
    win.prune(0.0, 0.0, t_sim=2.5)
    assert len(win) == 1
    # 2.6s 后过期清除（> 2.5s）
    win.prune(0.0, 0.0, t_sim=3.6)
    assert len(win) == 0


def test_no_obstacle_exact_passthrough_m1_pure_pursuit():
    tmap = _make_corridor_tmap()
    wps = [[4.0, 0.0], [8.0, 0.0], [12.0, 0.0]]
    fl_ref = _make_pp_follower(wps, (2.0, 0.0))
    fl_av = _make_pp_follower(wps, (2.0, 0.0))
    ctrl = LocalAvoidanceController(fl_av, prior_tmap=tmap, goals_enu=[[12.0, 0.0]])

    for step in range(10):
        x = 2.0 + step * 0.2
        r_ref = fl_ref.update(x, 0.0, 0.05, 0.5, 0.0)
        r_av = ctrl.step(x, 0.0, 0.05, 0.5, 0.0, t_sim=step * 0.02)
        assert r_av["avoid_mode"] == "passthrough"
        assert not r_av["blocked"]
        assert np.allclose(r_av["cmd"], r_ref["cmd"], atol=1e-12)


# ---- 局部绕障重规划、红线②防跌落与封路 blocked 终局 ----

def test_local_replan_detour_and_b2_legal_commands():
    tmap = _make_corridor_tmap(x_lo=0.0, x_hi=18.0, y_lo=-4.0, y_hi=4.0, z=2.75)
    plan = plan_route(tmap, (2.0, 0.0), [(15.0, 0.0)])
    assert plan["ok"]
    fl = _make_pp_follower(plan["waypoints_enu"], (2.0, 0.0))
    ctrl = LocalAvoidanceController(fl, prior_tmap=tmap, goals_enu=[[15.0, 0.0]])

    # 在路径正前方 x=6.0, y∈[-0.6, 0.6] 注入一个 1.2m 宽未建图障碍
    oy = np.arange(-0.6, 0.61, 0.10, dtype=np.float32)
    oz = np.arange(3.0, 3.6, 0.15, dtype=np.float32)
    yy, zz = np.meshgrid(oy, oz)
    obs_pts = np.stack([np.full_like(yy, 6.0).ravel(), yy.ravel(), zz.ravel()], axis=-1)

    # 模拟狗在 x=3.8, y=0.0 扫到前方障碍
    ctrl.update_scan(obs_pts, 3.8, 0.0, 3.30, t_sim=1.0)
    res = ctrl.step(3.8, 0.0, 0.0, 0.5, 0.0, t_sim=1.0)
    assert ctrl.replan_count == 1
    assert not res["blocked"]
    _assert_b2_legal_cmd(res["cmd"][:3])
    # 重规划航点必须绕开 y=0 障碍区（出现 |y| > 1.0 的绕行点）
    wps = np.asarray(ctrl.active_waypoints)
    assert np.abs(wps[:, 1]).max() > 1.0
    # 冷却期内（0.5s 后）不再重复重规划
    ctrl.step(4.0, 0.1, 0.1, 0.5, 0.0, t_sim=1.5)
    assert ctrl.replan_count == 1


def test_anti_cliff_prior_mask_prevents_cliff_detour():
    """红线②：南侧 y<-0.8 为凌空悬崖（unknown），障碍挡在 y∈[-0.5, 0.5] → 绕行与 DWA 必向北侧安全区偏转。"""
    # 仅 y ∈ [-1.0, 5.0] 有地面，y < -1.0 为凌空 unknown
    tmap = _make_corridor_tmap(x_lo=0.0, x_hi=16.0, y_lo=-1.0, y_hi=5.0, z=2.75)
    plan = plan_route(tmap, (2.0, 0.4), [(13.0, 0.4)])
    assert plan["ok"]
    fl = _make_pp_follower(plan["waypoints_enu"], (2.0, 0.4))
    ctrl = LocalAvoidanceController(fl, prior_tmap=tmap, goals_enu=[[13.0, 0.4]])

    # 障碍挡在 x=5.5, y∈[-0.4, 0.8]（南侧近悬崖无绕行空间，只能向北 y>1.5 绕）
    oy = np.arange(-0.4, 0.81, 0.10, dtype=np.float32)
    oz = np.arange(3.0, 3.6, 0.15, dtype=np.float32)
    yy, zz = np.meshgrid(oy, oz)
    obs_pts = np.stack([np.full_like(yy, 5.5).ravel(), yy.ravel(), zz.ravel()], axis=-1)

    ctrl.update_scan(obs_pts, 3.5, 0.4, 3.30, t_sim=1.0)
    res = ctrl.step(3.5, 0.4, 0.0, 0.5, 0.0, t_sim=1.0)
    assert ctrl.replan_count == 1
    assert not res["blocked"]
    _assert_b2_legal_cmd(res["cmd"][:3])
    # 所有重规划航点必须严格落在 STATE_FREE（且向北 y>1.3 绕行，绝不掉下南侧悬崖）
    wps = np.asarray(ctrl.active_waypoints)
    assert wps[:, 1].max() > 1.3
    for wx, wy in wps:
        assert tmap.is_free_xy(float(wx), float(wy)), f"航点 {(wx, wy)} 越入先验禁区/悬崖"


def test_corridor_sealed_triggers_standstill_and_blocked_terminal():
    """票 217 验收 ③b：整条通道被宽障碍彻底封死 → 狗站定 [0,0,0]，持续 ≥3.0s 上报 blocked。"""
    tmap = _make_corridor_tmap(x_lo=0.0, x_hi=16.0, y_lo=-2.2, y_hi=2.2, z=2.75)
    plan = plan_route(tmap, (2.0, 0.0), [(13.0, 0.0)])
    assert plan["ok"]
    fl = _make_pp_follower(plan["waypoints_enu"], (2.0, 0.0))
    ctrl = LocalAvoidanceController(fl, prior_tmap=tmap, goals_enu=[[13.0, 0.0]])

    # 跨整条通道的宽路障 x=6.0, y∈[-2.4, 2.4]
    oy = np.arange(-2.4, 2.41, 0.10, dtype=np.float32)
    oz = np.arange(3.0, 3.7, 0.15, dtype=np.float32)
    yy, zz = np.meshgrid(oy, oz)
    wall_pts = np.stack([np.full_like(yy, 6.0).ravel(), yy.ravel(), zz.ravel()], axis=-1)

    blocked_hit_t = None
    for k in range(220):  # 4.4s @ 50Hz
        t = 1.0 + k * 0.02
        if k % 5 == 0:
            ctrl.update_scan(wall_pts, 4.0, 0.0, 3.30, t_sim=t)
        res = ctrl.step(4.0, 0.0, 0.0, 0.0, 0.0, t_sim=t)
        assert np.allclose(res["cmd"][:3], 0.0)  # 封路期间恒站定 [0,0,0]
        if res["blocked"]:
            blocked_hit_t = t
            break
    assert blocked_hit_t is not None
    assert 3.9 <= blocked_hit_t <= 4.15  # 1.0 + 3.0s 精确触发
    assert res["avoid_mode"] == "blocked"


def test_escape_when_spawned_inside_dwa_band():
    """2026-12-02 死锁修复（用户拍板 Q5B）：机体出生即处于 r_local_dwa_inflate 带内
    （实证：front_plaza 出生点距 proxy OBB 面 0.465m < 0.56m，会话 20261202_224536
    开局 3.02s 终局 blocked）→ 旧硬带判据对推演首点（距当前位仅 v*dt≈0.05m）必然
    全灭 → 结构性死锁无逃生原语。逃生口径：带内放行「不接近」推演（距最近新增障碍
    ≥ 当前距离-escape_slack），狗走出带后自动恢复硬带口径；红线②先验校验不参与放宽。
    对照组 test_corridor_sealed（带外封路）行为不变——blocked 终局语义保留。"""
    tmap = _make_corridor_tmap(x_lo=0.0, x_hi=16.0, y_lo=-3.0, y_hi=3.0, z=2.75)
    plan = plan_route(tmap, (2.0, 0.0), [(13.0, 0.0)])
    assert plan["ok"]
    fl = _make_pp_follower(plan["waypoints_enu"], (2.0, 0.0))
    ctrl = LocalAvoidanceController(fl, prior_tmap=tmap, goals_enu=[[13.0, 0.0]])
    cfg = LocalAvoidanceConfig()

    # 障碍带 x=2.45（出生点 (2.0,0.0) 距其 0.45m < 0.56 DWA 带），跨 y∈[-1.5,1.5]，
    # 两端留绕行空间（先验走廊覆盖 y∈[-2.9,2.9]，膨胀带至 ±2.15 后仍有可走缝）——
    # 逃生出带后重规划可绕行，全链验证「逃生→出带→重规划成功→继续导航」。
    oy = np.arange(-1.5, 1.51, 0.10, dtype=np.float32)
    oz = np.arange(3.0, 3.6, 0.15, dtype=np.float32)
    yy, zz = np.meshgrid(oy, oz)
    obs_pts = np.stack([np.full_like(yy, 2.45).ravel(), yy.ravel(), zz.ravel()], axis=-1)
    ctrl.update_scan(obs_pts, 2.0, 0.0, 3.30, t_sim=1.0)

    def d_min(px, py):
        return float(np.min(np.hypot(obs_pts[:, 0] - px, obs_pts[:, 1] - py)))

    assert d_min(2.0, 0.0) < cfg.r_local_dwa_inflate  # 前置：出生即在带内

    x, y, yaw = 2.0, 0.0, 0.0
    for k in range(400):  # 8s @ 50Hz：旧口径下 t≈4.0s 必现 blocked 终局
        t = 1.0 + k * 0.02
        if k % 5 == 0:
            ctrl.update_scan(obs_pts, x, y, 3.30, t_sim=t)
        res = ctrl.step(x, y, yaw, 0.0, 0.0, t_sim=t)
        _assert_b2_legal_cmd(res["cmd"][:3])  # 逃生全程红线③原语域不破
        cmd = res["cmd"]
        vx, wy = float(cmd[0]), float(cmd[2])
        yaw += wy * 0.02
        x += vx * math.cos(yaw) * 0.02
        y += vx * math.sin(yaw) * 0.02
        if res["blocked"]:
            break
    assert not res["blocked"], "出生在带内应经逃生原语走出带，而非 3s 终局 blocked"
    assert d_min(x, y) > cfg.r_local_dwa_inflate, \
        f"8s 后仍留在带内（d={d_min(x, y):.2f}m）——逃生未生效"


# ---- scene_l0 静态路障规范化与 XML ----

def test_scene_l0_obstacles_normalize_and_xml():
    obs = [
        {"type": "box", "pos": [1.0, -16.0], "size": [1.2, 0.8, 0.9], "yaw_deg": 30},
        {"type": "cylinder", "pos": [5.0, -16.0], "size": [0.5, 1.0]},  # [r, h] 兼容
    ]
    gt = {
        "lo": np.array([-10.0, -25.0]), "hi": np.array([10.0, 5.0]),
        "res": 1.0, "nrow": 31, "ncol": 21, "z_max": 3.0,
        "heights": np.full((31, 21), 2.75 / 3.0, dtype=np.float32),
    }
    xml, resolved = scene_l0.obstacles_xml(obs, gt=gt)
    assert 'name="m4p_obs_0"' in xml and 'type="box"' in xml and 'group="1"' in xml
    assert 'name="m4p_obs_1"' in xml and 'type="cylinder"' in xml
    assert len(resolved) == 2
    assert abs(resolved[0]["ground_z"] - 2.75) < 1e-3
    assert abs(resolved[0]["center_z"] - (2.75 + 0.45)) < 1e-3
    assert abs(resolved[1]["size"][0] - 1.0) < 1e-3  # diameter = 2*r
    with pytest.raises(ValueError):
        scene_l0.normalize_obstacles([{"type": "sphere", "pos": [0, 0], "size": [1, 1, 1]}])
    with pytest.raises(ValueError):
        scene_l0.normalize_obstacles([{"type": "box", "pos": [0, 0], "size": [0.01, 1, 1]}])


# ---- 真 MuJoCo 引擎验证：路障物理落地 + 3D 雷达 static_scene_cache 直接扫出 ----

def test_engine_obstacle_physics_and_lidar3d_detection():
    mujoco = pytest.importorskip("mujoco")
    repo_root = Path(__file__).resolve().parents[4]
    if not (repo_root / "assets" / "scenes" / "hautefort" / "ground_terrain.npz").is_file():
        pytest.skip("hautefort 场景资产缺席")

    from env_scene import SceneVelocityEnv
    from lidar3d import DepthLidar3DEngine, Lidar3DParams

    # 在 hautefort 正面广场 (-2.0, -16.0) 正东 3.5m 处放一个 1.2×0.8×0.9m 静态箱体路障
    obs_spec = [{"type": "box", "pos": [1.5, -16.0], "size": [1.2, 0.8, 0.9], "yaw_deg": 0.0}]
    env = SceneVelocityEnv(robot="b2", scene="hautefort", obstacles=obs_spec,
                           dr_cfg={"friction": None, "mass": None, "pd": None, "torque": None})
    _, info = env.reset(options={"spawn": [-2.0, -16.0, 0.0]})
    gid = mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_GEOM, "m4p_obs_0")
    assert gid >= 0
    assert int(env.model.geom_group[gid]) == 1
    assert 2.2 <= float(env.obstacles[0]["ground_z"]) <= 3.1

    # 用 patrol_light + static_scene_cache=True 扫一帧，验证路障前表面被高速扫出命中
    p = Lidar3DParams.from_json({"tier": "patrol_light"})
    eng = DepthLidar3DEngine(env.model, p)
    try:
        d = env.data
        eye = np.array([float(d.qpos[0]), float(d.qpos[1]), float(d.qpos[2]) + 0.10])
        fr = eng.scan(d, eye, 0.0)
        pts = fr["hit_xyz"]
        # 路障箱体覆盖 x ∈ [0.9, 2.1], y ∈ [-16.4, -15.6], z ∈ [gz, gz+0.9]
        gz = float(env.obstacles[0]["ground_z"])
        on_box = (
            (pts[:, 0] >= 0.80) & (pts[:, 0] <= 2.20)
            & (pts[:, 1] >= -16.50) & (pts[:, 1] <= -15.50)
            & (pts[:, 2] >= gz + 0.15) & (pts[:, 2] <= gz + 0.95)
        )
        assert int(on_box.sum()) >= 30, f"3D 雷达未扫出注入路障，仅 {int(on_box.sum())} 点"
    finally:
        eng.close()
