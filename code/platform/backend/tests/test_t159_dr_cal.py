"""票 159(票 136 A 档)· gyro-DR 标定件单测(slam_dr_cal + slam_eval.ate_split)。

覆盖契约:
  1. 零变化契约——gyro_dead_reckoning_scaled(alpha=1/bias=0) 与现役
     gyro_dead_reckoning 逐位一致(np.array_equal,合成回放)。
  2. A1 静止重标定——合成静止窗回收注入零偏(误差 ≤10%);无静止窗返回 None
     (完整环三数据集 0 静止窗的机制面镜像)。
  3. A2 尺度标定——合成数据回收注入尺度(α 偏差 ≤2%);标定形估计器用冻结 α
     后轨迹尺度误差同步回收。
  4. A3 分账——ate_split 平移分量与 ate() 逐位一致;零误差轨迹全零;
     纯 yaw 偏差只进 yaw_deg 分量。
纯合成数据,base 环境可跑(无 mujoco/trimesh 依赖)。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t159_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_pose = _load("slam_pose")
slam_eval = _load("slam_eval")
slam_dr_cal = _load("slam_dr_cal")


def _synth_inp(K: int = 400, dt: float = 0.1, bias=(0.0, 0.0, 0.0),
               seed: int = 3, static_span: tuple[int, int] | None = None,
               static_bias=(0.0, 0.0, 0.0)) -> object:
    """合成回放:直线+转弯巡航;可选静止窗(窗内 gyro=纯零偏)。"""
    rng = np.random.default_rng(seed)
    t = np.arange(K) * dt
    cmd = np.zeros((K, 3))
    cmd[:, 0] = 0.4 + 0.05 * np.sin(np.arange(K) * 0.05)
    cmd[:, 2] = 0.0                      # crab 律 wyaw≡0
    cmd[100:180, 0] = 0.1
    cmd[100:180, 2] = 0.3                # 一段转向
    w_true = np.zeros(K)                 # 间隔真角速度(cmd 无转体语义,合成直接给)
    w_true[100:180] = 0.3
    if static_span is not None:
        a, b = static_span
        cmd[a:b] = 0.0
        w_true[a:b] = 0.0
    b3 = np.asarray(bias, dtype=float)
    gyro = w_true[:, None] + b3[None, :] + rng.normal(0, 1e-4, (K, 3))
    if static_span is not None:
        a, b = static_span
        gyro[a:b] = np.asarray(static_bias)[None, :] + rng.normal(0, 1e-4, (b - a, 3))
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                            dists=-np.ones((K, 4)), range_m=12.0,
                            cmd_dt=np.concatenate([[dt], np.diff(t)]),
                            cmd_twist=cmd, gyro=gyro)


# ---- 1. 零变化契约 ----

def test_scaled_identity_bitwise_equal():
    """alpha=(1,1)/bias=0 ⇒ 与现役 gyro_dead_reckoning 逐位一致。"""
    inp = _synth_inp(bias=(0.01, -0.005, 0.008))
    ref = slam_pose.gyro_dead_reckoning(inp)
    out = slam_dr_cal.gyro_dead_reckoning_scaled(inp)
    assert out.shape == ref.shape
    assert np.array_equal(out, ref)


def test_scaled_bias_changes_yaw_only_direction():
    """去偏后 yaw 通道变化、alpha=1 平移指令不变(烟测)。"""
    inp = _synth_inp(bias=(0.0, 0.0, 0.05))
    base = slam_pose.gyro_dead_reckoning(inp)
    deb = slam_dr_cal.gyro_dead_reckoning_scaled(inp, bias=(0.0, 0.0, 0.05))
    assert np.allclose(deb[:, 2], base[:, 2] - 0.05 * 0.1 * np.arange(len(base)))


# ---- 2. A1 静止重标定 ----

def test_static_bias_recovered_within_10pct():
    """合成静止窗回收注入零偏(误差 ≤10% 预注册判据)。"""
    b_true = (0.002, -0.003, 0.0017)     # rad/s(≈0.115°/s z 轴,超过注入族量级以可测)
    inp = _synth_inp(bias=b_true, static_span=(300, 380), static_bias=b_true)
    out = slam_dr_cal.static_bias_estimate(inp)
    assert out is not None
    assert out["n_intervals"] == 80
    assert np.allclose(out["bias"], b_true, rtol=0.10, atol=1e-5)


def test_static_bias_none_when_no_static():
    """无静止窗 ⇒ None(完整环 0 静止窗的机制面)。"""
    inp = _synth_inp(bias=(0.001, 0.0, 0.002))
    assert slam_dr_cal.static_bias_estimate(inp) is None


# ---- 3. A2 尺度标定 ----

class _FakeRep:
    """最小 ReplayData 形状(est/truth 字段面)。

    真值 = cmd 乘注入尺度 + 分段恒转率积分;gyro 通道 = 真值角速度(零偏零噪),
    使估计器 yaw 跟住真值——端到端只剩尺度一项误差源。"""

    def __init__(self, ax=1.06, ay=0.94, K=600, dt=0.1):
        rng = np.random.default_rng(5)
        t = np.arange(K) * dt
        cmd = np.zeros((K, 3))
        cmd[:, 0] = 0.4 + 0.05 * np.sin(np.arange(K) * 0.03)
        cmd[:, 1] = 0.02 * rng.standard_normal(K).clip(-0.05, 0.05)
        w = 0.25 * (np.arange(K) > K // 3) - 0.25 * (np.arange(K) > 2 * K // 3)
        cmd_dt = np.concatenate([[dt], np.diff(t)])
        yaw = np.concatenate([[0.0], np.cumsum(w[1:] * dt)])
        xy = np.zeros((K, 2))
        vx_t = cmd[:, 0] * ax
        vy_t = cmd[:, 1] * ay
        for k in range(1, K):
            ym = 0.5 * (yaw[k - 1] + yaw[k])
            xy[k, 0] = xy[k - 1, 0] + (vx_t[k] * np.cos(ym) - vy_t[k] * np.sin(ym)) * dt
            xy[k, 1] = xy[k - 1, 1] + (vx_t[k] * np.sin(ym) + vy_t[k] * np.cos(ym)) * dt
        est = slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                               dists=-np.ones((K, 4)), range_m=12.0,
                               cmd_dt=cmd_dt, cmd_twist=cmd,
                               gyro=np.column_stack([np.zeros(K), np.zeros(K), w]))
        truth = slam_io.Truth(t=t, pose=np.column_stack([xy, yaw]))
        self.est, self.truth = est, truth
        self.ax, self.ay = ax, ay


def test_cmd_scale_recovered_within_2pct():
    """合成注入尺度(1.06/0.94)回收,偏差 ≤2%(预注册判据)。"""
    rep = _FakeRep(ax=1.06, ay=0.94)
    cal = slam_dr_cal.calibrate_cmd_scale(rep)
    assert abs(cal["alpha_x"] - 1.06) / 1.06 < 0.02
    assert abs(cal["alpha_y"] - 0.94) / 0.94 < 0.02


def test_cmd_scale_alpha_y_unobservable_when_vy_zero():
    """unicycle 巡航 cmd_vy≡0(现役环实测恒零)⇒ αy 返回 None(不可观守卫,
    票 159 勘面:三数据集 Σvy²=0),αx 正常。"""
    rep = _FakeRep(ax=1.03, ay=0.94)
    rep.est.cmd_twist[:, 1] = 0.0                    # vy 恒零(vy 分量不进真值构造无关)
    rep.truth.pose[:, :2] = 0.0
    vy_t = rep.est.cmd_twist[:, 0] * rep.ax
    dt = rep.est.cmd_dt
    yaw = rep.truth.pose[:, 2]
    for k in range(1, len(yaw)):
        ym = 0.5 * (yaw[k - 1] + yaw[k])
        rep.truth.pose[k, 0] = rep.truth.pose[k - 1, 0] + vy_t[k] * np.cos(ym) * dt[k]
        rep.truth.pose[k, 1] = rep.truth.pose[k - 1, 1] + vy_t[k] * np.sin(ym) * dt[k]
    cal = slam_dr_cal.calibrate_cmd_scale(rep)
    assert cal["alpha_y"] is None
    assert abs(cal["alpha_x"] - rep.ax) / rep.ax < 0.02


def test_scaled_estimator_closes_loop_with_frozen_scale():
    """冻结 α 喂回估计器,终点位置误差大幅小于未标定(端到端;yaw 已由零偏 gyro
    跟住真值,唯一误差源=尺度)。"""
    rep = _FakeRep(ax=1.06, ay=0.94)
    cal = slam_dr_cal.calibrate_cmd_scale(rep)
    est_raw = slam_dr_cal.gyro_dead_reckoning_scaled(rep.est)
    est_cal = slam_dr_cal.gyro_dead_reckoning_scaled(
        rep.est, alpha=(cal["alpha_x"], cal["alpha_y"]))
    e_raw = np.linalg.norm(est_raw[-1, :2] - rep.truth.pose[-1, :2])
    e_cal = np.linalg.norm(est_cal[-1, :2] - rep.truth.pose[-1, :2])
    assert e_cal < 0.1 * e_raw


# ---- 4. A3 分账 ----

def test_ate_split_trans_matches_ate():
    """ate_split 平移分量与 ate() 逐位一致(同码路径)。"""
    rng = np.random.default_rng(7)
    ref = np.cumsum(rng.normal(0, 0.1, (200, 2)), axis=0)
    ref = np.column_stack([ref, np.cumsum(rng.normal(0, 0.01, 200))])
    est = ref + np.column_stack([rng.normal(0, 0.05, (200, 2)), rng.normal(0, 0.02, 200)])
    errs, stats = slam_eval.ate(est, ref, "se2")
    split = slam_eval.ate_split(est, ref, "se2")
    assert np.array_equal(split["errs_trans"], errs)
    assert split["trans"] == stats


def test_ate_split_zero_and_yaw_only():
    """零误差轨迹全零;纯 yaw 偏差不进平移分量。"""
    ref = np.zeros((50, 3)); ref[:, 0] = np.arange(50) * 0.1
    split0 = slam_eval.ate_split(ref.copy(), ref)
    assert split0["trans"]["rmse"] == 0.0 and split0["yaw_deg"]["rmse"] == 0.0
    est = ref.copy(); est[:, 2] += np.deg2rad(5.0)
    sp = slam_eval.ate_split(est, ref)
    assert sp["trans"]["rmse"] == 0.0
    assert 4.9 < sp["yaw_deg"]["rmse"] <= 5.0 or abs(sp["yaw_deg"]["rmse"] - 5.0) < 0.5
