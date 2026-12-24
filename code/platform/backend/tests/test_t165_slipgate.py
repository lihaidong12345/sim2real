"""票 165 · 滑移门控腿式里程计单测(163 候选②;预注册冻结于票 165 票面)。

覆盖契约:
  1. 无滑移 ⇒ 与 161 主口径(leg_odometry_dead_reckoning)逐位一致(同一 D
     表达式+同一布尔选择钉扎)。
  2. 4 足 stance 单足滑移 ⇒ 剔滑移足,剩余足观测精确回收真值(cmd=0 下只能
     来自 FK);161 主口径同轨迹被污染(对照)。
  3. 3 足 stance 剔 1 ⇒ 剩 2 足均值精确回收;残差幅度分带钉扎(s/3<τ<s·2/3)。
  4. 2 足 stance 单足滑移 ⇒ 双双越限(各 |s|/2)⇒ 剔后 <2 足回退 cmd ⇒ 全程
     与 gyro_dead_reckoning_scaled 逐位一致;_slip_flags 标记位钉扎。
  5. 通道缺省 ⇒ 逐位退回 scaled(旧集零变化,_slip_flags 返回 None)。
纯合成数据,base 环境可跑(无 mujoco/trimesh 依赖)。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t165_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_dr_cal = _load("slam_dr_cal")

FEET = [(0.2, 0.15, 0.0), (0.2, -0.15, 0.0), (-0.2, 0.15, 0.0), (-0.2, -0.15, 0.0)]


def _inp(K=50, dt=0.02, gyro=None, cmd=None, feet_contact=None, feet_pos_body=None):
    t = np.arange(K) * dt
    if cmd is None:
        cmd = np.zeros((K, 3))
    if gyro is None:
        gyro = np.zeros((K, 3))
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                            dists=-np.ones((K, 4)), range_m=12.0,
                            cmd_dt=np.concatenate([[dt], np.diff(t)]),
                            cmd_twist=cmd, gyro=gyro,
                            feet_contact=feet_contact, feet_pos_body=feet_pos_body)


def _feet_from_truth(truth_xy, truth_yaw, feet_world, slide=None):
    """真值位姿 + 足世界点(可选逐拍世界系滑移 slide[i]=(sx,sy) 或 None)
    → 足端体系坐标 (K,4,3)(FK 正演;滑移=足世界位置每拍平移 slide)。"""
    K = len(truth_yaw)
    out = np.zeros((K, len(feet_world), 3))
    for k in range(K):
        c, s = np.cos(truth_yaw[k]), np.sin(truth_yaw[k])
        for i, p in enumerate(feet_world):
            d = np.asarray(p[:2], dtype=np.float64) - truth_xy[k]
            if slide is not None and slide[i] is not None:
                d = d + np.asarray(slide[i], dtype=np.float64) * k
            out[k, i, :2] = [c * d[0] + s * d[1], -s * d[0] + c * d[1]]
    return out


# ---- 1. 无滑移 ⇒ 与 161 主口径逐位一致 ------------------------------------------

def test_slipgate_no_slip_bitwise_equals_leg_odometry():
    """直线/自转/变 stance 混合无滑移轨迹:slipgate 与主口径 array_equal。"""
    K, dt, d = 90, 0.02, 0.01
    truth_xy = np.zeros((K, 2))
    truth_yaw = np.zeros(K)
    truth_xy[:30, 0] = np.arange(30) * d                   # 直线段
    truth_yaw[30:60] = np.arange(30) * 0.01                # 原地自转段
    truth_xy[60:, 0] = 29 * d + np.arange(30) * d          # 复直线段
    truth_xy[60:, 1] = np.arange(30) * d * 0.5             # 斜线
    r = _feet_from_truth(truth_xy, truth_yaw, FEET)
    fc = np.ones((K, 4))
    fc[30:60, 0] = 0.0                                     # 自转段 FR/RL 离地(2 足)
    fc[60:, 2] = 0.0                                       # 末段 3 足
    gyro = np.zeros((K, 3))
    gyro[1:, 2] = np.diff(truth_yaw) / dt                  # 传感器与真值率一致
    inp = _inp(K=K, dt=dt, gyro=gyro, feet_contact=fc, feet_pos_body=r)
    a = slam_dr_cal.leg_odometry_dead_reckoning_slipgate(inp)
    b = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    assert np.array_equal(a, b)
    flags = slam_dr_cal._slip_flags(inp)
    assert flags.shape == (K - 1, 4) and not flags.any()


# ---- 2/3. 剔滑移足 ⇒ 精确回收真值 ----------------------------------------------

def test_slipgate_excludes_slipping_foot_four_stance():
    """4 足 stance 单足滑移(s=0.03:滑移足残差 3s/4=0.0225>τ,余 0.0075<τ)
    ⇒ 剔滑移足后观测精确;161 主口径同轨迹被污染(每拍 s/4)。"""
    K, dt, d = 50, 0.02, 0.01
    truth_xy = np.stack([np.arange(K) * d, np.zeros(K)], axis=1)
    truth_yaw = np.zeros(K)
    slide = [None, (-0.03, 0.0), None, None]               # FR 世界系滑移
    r = _feet_from_truth(truth_xy, truth_yaw, FEET, slide)
    fc = np.ones((K, 4))
    cmd = np.zeros((K, 3))                                 # cmd=0 ⇒ 回收只能来自 FK
    inp = _inp(K=K, dt=dt, cmd=cmd, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning_slipgate(inp)
    assert np.allclose(poses[:, 0], np.arange(K) * d, atol=1e-12)
    assert np.allclose(poses[:, 1], 0.0, atol=1e-12)
    leg = slam_dr_cal.leg_odometry_dead_reckoning(inp)     # 无门控被滑移污染
    assert abs(leg[-1, 0] - (K - 1) * d) > 0.3
    flags = slam_dr_cal._slip_flags(inp)
    assert flags[1:, 1].all() and not flags[:, [0, 2, 3]].any()


def test_slipgate_three_stance_trims_to_two():
    """3 足 stance(FL/FR/RR)单足滑移(s=0.024:滑移足 2s/3=0.016>τ,
    余 s/3=0.008<τ)⇒ 剩 2 足均值精确回收。"""
    K, dt, d = 50, 0.02, 0.01
    truth_xy = np.stack([np.arange(K) * d, np.zeros(K)], axis=1)
    truth_yaw = np.zeros(K)
    slide = [None, (-0.024, 0.0), None, None]
    r = _feet_from_truth(truth_xy, truth_yaw, FEET, slide)
    fc = np.tile([1.0, 1.0, 0.0, 1.0], (K, 1))
    cmd = np.zeros((K, 3))
    inp = _inp(K=K, dt=dt, cmd=cmd, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning_slipgate(inp)
    assert np.allclose(poses[:, 0], np.arange(K) * d, atol=1e-12)
    assert np.allclose(poses[:, 1], 0.0, atol=1e-12)
    leg = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    assert abs(leg[-1, 0] - (K - 1) * d) > 0.3


# ---- 4. 2 足 stance 双双越限 ⇒ 回退 cmd -----------------------------------------

def test_slipgate_two_stance_both_flagged_falls_back_cmd():
    """2 足 stance 单足滑移(各残差 |s|/2=0.015>τ 双双标记)⇒ 剔后 <2 足
    回退 cmd ⇒ 全程与 scaled 逐位一致;标记位钉扎 [FL,RR]。"""
    K, dt = 40, 0.02
    truth_xy = np.stack([np.arange(K) * 0.008, np.zeros(K)], axis=1)
    truth_yaw = np.zeros(K)
    slide = [None, None, None, (-0.03, 0.0)]               # RR 滑移
    r = _feet_from_truth(truth_xy, truth_yaw, FEET, slide)
    fc = np.tile([1.0, 0.0, 0.0, 1.0], (K, 1))
    cmd = np.zeros((K, 3))
    cmd[:, 0] = 0.4
    inp = _inp(K=K, dt=dt, cmd=cmd, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning_slipgate(inp)
    assert np.array_equal(poses, slam_dr_cal.gyro_dead_reckoning_scaled(inp))
    flags = slam_dr_cal._slip_flags(inp)
    assert flags[:, 0].all() and flags[:, 3].all() \
        and not flags[:, [1, 2]].any()


# ---- 5. 通道缺省 ⇒ 逐位退回 ------------------------------------------------------

def test_slipgate_bitwise_fallback_without_feet():
    """feet_contact None ⇒ 逐位退回 scaled(旧集零变化);_slip_flags 返回 None。"""
    rng = np.random.default_rng(11)
    inp = _inp(K=80, gyro=rng.normal(0, 0.02, (80, 3)))
    assert slam_dr_cal._slip_flags(inp) is None
    assert np.array_equal(slam_dr_cal.leg_odometry_dead_reckoning_slipgate(inp),
                          slam_dr_cal.gyro_dead_reckoning_scaled(inp))
