"""票 166 · 全 3D 姿态面腿式里程计单测(163 候选①;预注册冻结于票 166 票面)。

覆盖契约:
  1. 平姿态(roll=pitch=0)退化 ⇒ 与 161 主口径数值一致(1e-12 带内;BLAS
     累加序不保证逐位,逐位契约由退回面承担)。
  2. 恒定斜坡+匹配俯仰 ⇒ att3d 精确回收真值水平位移(全姿态旋转面对世界固定
     足观测严格无偏);161 平面近似同轨迹被 r_z·sin(tilt) 残差污染(对照,
     预期 ~1mm/拍量级累积)——且该误差跨足共模,滑移门控(票 165)结构性
     不可见,att3d 为其对症面。
  3. 缺 attitude 通道(旧数据集)⇒ 逐位退回 leg_odometry_dead_reckoning。
  4. 缺足端/gyro 通道 ⇒ 逐位退回 gyro_dead_reckoning_scaled。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t166_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_dr_cal = _load("slam_dr_cal")

FEET_NOM = [(0.2, 0.15, -0.3), (0.2, -0.15, -0.3),
            (-0.2, 0.15, -0.3), (-0.2, -0.15, -0.3)]


def _inp(K=50, dt=0.02, gyro=None, cmd=None, attitude=None,
         feet_contact=None, feet_pos_body=None):
    t = np.arange(K) * dt
    if cmd is None:
        cmd = np.zeros((K, 3))
    if gyro is None:
        gyro = np.zeros((K, 3))
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                            dists=-np.ones((K, 4)), range_m=12.0,
                            cmd_dt=np.concatenate([[dt], np.diff(t)]),
                            cmd_twist=cmd, gyro=gyro, attitude=attitude,
                            feet_contact=feet_contact, feet_pos_body=feet_pos_body)


def _feet_body(truth_xy, truth_z, truth_yaw, roll, pitch, feet_world):
    """真值位姿(含 z/roll/pitch)+ 足世界固定点 → 足端体系坐标 (K,4,3)。

    独立 FK 正演(自建 R=Rz Ry Rx,不依赖 _att_row,避免循环验证)。"""
    K = len(truth_yaw)
    out = np.zeros((K, len(feet_world), 3))
    for k in range(K):
        cy, sy = np.cos(truth_yaw[k]), np.sin(truth_yaw[k])
        cp, sp = np.cos(pitch[k]), np.sin(pitch[k])
        cr, sr = np.cos(roll[k]), np.sin(roll[k])
        R = (np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
             @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
             @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]))
        for i, p in enumerate(feet_world):
            out[k, i] = R.T @ (np.asarray(p) - [truth_xy[k, 0], truth_xy[k, 1],
                                                truth_z[k]])
    return out


# ---- 1. 平姿态退化 ⇒ 与主口径数值一致 -------------------------------------------

def test_att3d_flat_degenerates_to_leg_odometry():
    """直线/自转/变 stance 混合平姿态轨迹:att3d 与主口径 allclose(1e-12)。"""
    K, dt, d = 90, 0.02, 0.01
    truth_xy = np.zeros((K, 2))
    truth_yaw = np.zeros(K)
    truth_xy[:30, 0] = np.arange(30) * d
    truth_yaw[30:60] = np.arange(30) * 0.01
    truth_xy[60:, 0] = 29 * d + np.arange(30) * d
    truth_xy[60:, 1] = np.arange(30) * d * 0.5
    r = _feet_body(truth_xy, np.zeros(K), truth_yaw, np.zeros(K), np.zeros(K),
                   [(x, y, -0.3) for x, y, _ in FEET_NOM])
    fc = np.ones((K, 4))
    fc[30:60, 0] = 0.0
    fc[60:, 2] = 0.0
    gyro = np.zeros((K, 3))
    gyro[1:, 2] = np.diff(truth_yaw) / dt
    att = np.zeros((K, 2))
    inp = _inp(K=K, dt=dt, gyro=gyro, attitude=att, feet_contact=fc,
               feet_pos_body=r)
    a = slam_dr_cal.leg_odometry_dead_reckoning_att3d(inp)
    b = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    assert np.allclose(a, b, atol=1e-12)
    assert np.allclose(a[:, :2], truth_xy, atol=1e-9)   # 两口径均精确回收


# ---- 2. 恒定斜坡 ⇒ att3d 精确回收,平面近似被污染 --------------------------------

def test_att3d_slope_exact_recovery():
    """α=15° 恒定坡+匹配俯仰(pitch=−α,体 z⊥坡面):att3d 逐位回收真值 xy;
    161 平面近似残差 ≈1mm/拍量级累积(99 拍 ≈0.1m)。"""
    K, dt, s = 100, 0.02, 0.01
    alpha = np.radians(15.0)
    pitch = np.full(K, -alpha)                          # 体 z 轴垂直坡面
    roll = np.zeros(K)
    truth_yaw = np.zeros(K)
    truth_xy = np.stack([np.arange(K) * s * np.cos(alpha), np.zeros(K)], axis=1)
    truth_z = np.arange(K) * s * np.sin(alpha)
    cp, sp = np.cos(-alpha), np.sin(-alpha)
    R0 = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])  # Ry(−α)
    feet_world = [tuple(R0 @ np.asarray(nom, dtype=np.float64))    # 首拍位形世界固定
                  for nom in FEET_NOM]
    r = _feet_body(truth_xy, truth_z, truth_yaw, roll, pitch, feet_world)
    fc = np.ones((K, 4))
    cmd = np.zeros((K, 3))                              # cmd=0 ⇒ 回收只能来自 FK
    inp = _inp(K=K, dt=dt, cmd=cmd, attitude=np.stack([roll, pitch], axis=1),
               feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning_att3d(inp)
    assert np.allclose(poses[:, 0], truth_xy[:, 0], atol=1e-9)
    assert np.allclose(poses[:, 1], 0.0, atol=1e-9)
    assert np.allclose(poses[:, 2], 0.0, atol=1e-12)    # yaw=gyro 不动
    leg = slam_dr_cal.leg_odometry_dead_reckoning(inp)  # 平面近似被坡上残差污染
    assert abs(leg[-1, 0] - truth_xy[-1, 0]) > 0.005


# ---- 3/4. 退回级联 ---------------------------------------------------------------

def test_att3d_fallback_without_attitude():
    """attitude None(旧数据集)+ 足端在 ⇒ 逐位退回 161 主口径。"""
    rng = np.random.default_rng(7)
    K = 60
    fc = np.tile([1.0, 1.0, 0.0, 1.0], (K, 1))
    r = _feet_body(np.zeros((K, 2)), np.zeros(K), np.zeros(K), np.zeros(K),
                   np.zeros(K), FEET_NOM)
    inp = _inp(K=K, gyro=rng.normal(0, 0.02, (K, 3)), attitude=None,
               feet_contact=fc, feet_pos_body=r)
    assert np.array_equal(slam_dr_cal.leg_odometry_dead_reckoning_att3d(inp),
                          slam_dr_cal.leg_odometry_dead_reckoning(inp))


def test_att3d_fallback_without_feet():
    """feet_contact None ⇒ 逐位退回 scaled(旧集零变化)。"""
    rng = np.random.default_rng(13)
    inp = _inp(K=80, gyro=rng.normal(0, 0.02, (80, 3)))
    assert np.array_equal(slam_dr_cal.leg_odometry_dead_reckoning_att3d(inp),
                          slam_dr_cal.gyro_dead_reckoning_scaled(inp))
