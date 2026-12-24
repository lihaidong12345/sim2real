"""票 160 · IMU 通道语义审计 + 世界率 DR + 50Hz 子采样 + 136-B 门控估计器单测。

覆盖契约:
  1. 通道语义钉扎——体轴→世界航向率 Euler 换算:合成轨迹正演 body ω,换算回收
     ψ̇(1e-8);平坦退化为 ψ̇=gz;万向锁守卫退回 gz 不炸。
  2. 世界率 DR——姿态缺省/gyro 缺省逐级退回 scaled(逐位);合成坡上耦合场景:
     体轴 gz 积分漂移 vs worldrate 精确回收 ψ̇。
  3. 50Hz→10Hz 子采样——恒率信号下 5 拍合并均值 = 直接 0.5s 块均值(逐位)。
  4. ScanDumper 姿态通道——缺省不落(旧集 npz 键面不变);携带时 roll/pitch
     roundtrip;load_replay 对无姿态旧 npz 返回 attitude=None。
  5. 136-B scan_yaw_gated——门控拒绝离群 δyaw(防拖坏);一致拍弱增益收敛;
     gyro 缺失退回 cmd wyaw 预测。
纯合成数据,base 环境可跑(无 mujoco/trimesh 依赖)。
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t160_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_pose = _load("slam_pose")
slam_dr_cal = _load("slam_dr_cal")


_NOARR = object()


def _inp(K=400, dt=0.1, gyro=_NOARR, attitude=None, cmd=None):
    t = np.arange(K) * dt
    if cmd is None:
        cmd = np.zeros((K, 3))
        cmd[:, 0] = 0.4
    if gyro is _NOARR:
        gyro = np.zeros((K, 3))
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                            dists=-np.ones((K, 4)), range_m=12.0,
                            cmd_dt=np.concatenate([[dt], np.diff(t)]),
                            cmd_twist=cmd, gyro=gyro, attitude=attitude)


# ---- 1. 通道语义钉扎:Euler 换算 ------------------------------------------------

def _body_rates(psi_dot, phi, theta, phi_dot=0.0, theta_dot=0.0):
    """ZYX Euler 正演:已知世界航向率/欧拉角速度 → 体轴 ω。"""
    return np.stack([phi_dot - psi_dot * np.sin(theta),
                     theta_dot * np.cos(phi) + psi_dot * np.sin(phi) * np.cos(theta),
                     -theta_dot * np.sin(phi) + psi_dot * np.cos(phi) * np.cos(theta)],
                    axis=-1)


def test_body_to_world_yaw_rate_roundtrip():
    """坡上耦合正演→换算回收 ψ̇(1e-8)。"""
    rng = np.random.default_rng(11)
    K = 500
    psi_dot = 0.3 + 0.2 * np.sin(np.arange(K) * 0.01)
    phi = 0.25 * np.sin(np.arange(K) * 0.02)                     # 横滚 ±14°
    theta = 0.2 + 0.1 * np.sin(np.arange(K) * 0.03)              # 俯仰 6~17°
    theta_dot = np.gradient(theta, 0.01)
    w_body = _body_rates(psi_dot, phi, theta, theta_dot=theta_dot)
    rec = slam_dr_cal.body_to_world_yaw_rate(w_body, phi, theta)
    assert np.allclose(rec, psi_dot, atol=1e-8)


def test_flat_ground_semantics_psi_dot_equals_gz():
    """钉扎点:φ=θ=0 ⇒ ψ̇=gz(CSV wz 与 gyro gz 平地同语义,坡上分离)。"""
    g = np.array([[0.1, -0.2, 0.35], [0.0, 0.0, -0.1]])
    phi = np.zeros(2)
    theta = np.zeros(2)
    assert np.allclose(slam_dr_cal.body_to_world_yaw_rate(g, phi, theta), g[:, 2])


def test_gimbal_lock_guard_returns_gz():
    """|θ|≥89.5° 守卫:退回 gz,不产生 inf/nan。"""
    g = np.array([[0.0, 0.3, 0.1]])
    out = slam_dr_cal.body_to_world_yaw_rate(g, np.array([0.1]), np.array([np.radians(90)]))
    assert np.isfinite(out).all() and out[0] == g[0, 2]


# ---- 2. 世界率 DR ---------------------------------------------------------------

def test_worldrate_fallback_bitwise():
    """姿态缺省/gyro 缺省 ⇒ 与 gyro_dead_reckoning_scaled 逐位一致(旧集零变化)。"""
    rng = np.random.default_rng(5)
    inp = _inp(gyro=rng.normal(0, 0.01, (400, 3)))
    a = slam_dr_cal.gyro_dead_reckoning_worldrate(inp, alpha=(0.95, 1.0), bias=(0, 0, 0.003))
    b = slam_dr_cal.gyro_dead_reckoning_scaled(inp, alpha=(0.95, 1.0), bias=(0, 0, 0.003))
    assert np.array_equal(a, b)
    inp2 = _inp(gyro=None)
    assert np.array_equal(slam_dr_cal.gyro_dead_reckoning_worldrate(inp2),
                          slam_dr_cal.gyro_dead_reckoning_scaled(inp2))


def test_worldrate_recovers_yaw_on_sloped_arc():
    """合成坡上弧线:体轴 gz≠ψ̇(耦合项),worldrate DR 回收真值 yaw、体轴积分漂移。"""
    K, dt = 400, 0.1
    t = np.arange(K) * dt
    psi_dot = np.full(K, 0.3)
    theta = 0.15 * np.sin(2 * np.pi * t / 4.0)                   # 俯仰振荡(坡上)
    theta_dot = np.gradient(theta, dt)
    phi = np.full(K, 0.2)                                        # 定横滚 11.5°
    w_body = _body_rates(psi_dot, phi, theta, theta_dot=theta_dot)
    cmd = np.zeros((K, 3))
    cmd[:, 0] = 0.4
    inp = _inp(K=K, dt=dt, gyro=w_body, attitude=np.stack([phi, theta], 1), cmd=cmd)
    truth_yaw = np.cumsum(np.concatenate([[0.0], psi_dot[:-1] * dt]))
    p_world = slam_dr_cal.gyro_dead_reckoning_worldrate(inp)
    p_body = slam_dr_cal.gyro_dead_reckoning_scaled(inp)
    err_world = np.abs(p_world[:, 2] - truth_yaw).max()
    err_body = np.abs(p_body[:, 2] - truth_yaw).max()
    assert err_world < 1e-9
    assert err_body > 0.05                                       # 体轴口径确有漂移
    # 平移守卫:路程 ≈ vx·T(圆轨迹净位移无意义,查累计路程)
    seg = np.linalg.norm(np.diff(p_world[:, :2], axis=0), axis=1).sum()
    assert np.isfinite(p_world[:, :2]).all() and abs(seg - 0.4 * (K - 1) * dt) < 1e-6


# ---- 3. 50Hz→10Hz 子采样 ---------------------------------------------------------

def test_subsample_every_n_matches_block_mean():
    """恒率信号:5 拍合并均值 = 直接块均值(逐位);cmd_dt = n×dt;残段并入末拍。"""
    K, dt = 103, 0.02                                            # 末尾 3 拍残段
    rng = np.random.default_rng(7)
    gyro = rng.normal(0, 0.05, (K, 3))
    cmd = rng.normal(0.4, 0.01, (K, 3))
    cmd[:, 1] = 0.0
    att = np.stack([rng.normal(0, 0.05, K), rng.normal(0, 0.05, K)], 1)
    inp = _inp(K=K, dt=dt, gyro=gyro, attitude=att, cmd=cmd)
    sub = slam_dr_cal.subsample_every_n(inp, 5)
    assert len(sub.t) == 22                                      # 0,5,...,100(21)+102 末拍
    # 与真实 10Hz dump 同构:首拍 = t0 基准单行,之后每拍 5 行,残段 2 行
    assert np.isclose(sub.cmd_dt[0], dt)
    assert np.allclose(sub.cmd_dt[1:-1], 5 * dt)
    assert np.isclose(sub.cmd_dt[-1], 2 * dt)                    # 残段 2 拍(101..102)
    assert np.allclose(sub.gyro[0], gyro[0], atol=1e-12)
    blk = np.stack([gyro[5 * (j - 1) + 1:5 * j + 1].mean(axis=0) for j in range(1, 21)])
    assert np.allclose(sub.gyro[1:21], blk, atol=1e-12)
    assert np.allclose(sub.gyro[21], gyro[101:103].mean(axis=0), atol=1e-12)
    blk_cmd = np.stack([cmd[5 * (j - 1) + 1:5 * j + 1].mean(axis=0) for j in range(1, 21)])
    assert np.allclose(sub.cmd_twist[1:21], blk_cmd, atol=1e-12)
    assert np.allclose(sub.attitude[:21], att[0:101:5])          # 区间末端行
    assert sub.row_index[-1] == K - 1


# ---- 4. ScanDumper 姿态通道 -------------------------------------------------------

def test_dumper_attitude_channel_old_and_new():
    """缺省不落(键面与旧集一致);携带时 roll/pitch roundtrip。"""
    import tempfile
    params = type("P", (), {"ray_angles": lambda self, a: np.linspace(0, 1, 4),
                            "layers": [1], "range_m": 12.0})()
    with tempfile.TemporaryDirectory() as td:
        d0 = slam_io.ScanDumper(params)
        d0.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3))
        p0 = d0.save(Path(td) / "old.npz")
        with np.load(p0, allow_pickle=False) as z:
            assert "roll" not in z.files and "pitch" not in z.files
            assert "has_attitude" not in json.loads(str(z["meta"]))
        d1 = slam_io.ScanDumper(params)
        d1.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3),
               attitude=np.array([0.05, -0.12]))
        p1 = d1.save(Path(td) / "new.npz")
        with np.load(p1, allow_pickle=False) as z:
            assert json.loads(str(z["meta"]))["has_attitude"] is True
            assert np.isclose(z["roll"][0], 0.05, atol=1e-7)
            assert np.isclose(z["pitch"][0], -0.12, atol=1e-7)


def test_load_replay_old_npz_attitude_none(tmp_path):
    """无姿态通道旧 npz:load_replay 返回 attitude=None(旧数据集零变化)。"""
    K, N = 6, 4
    t = np.arange(K) * 0.1
    cols = slam_io.TRAJ_COLUMNS
    rows = ["t,x,y,z,yaw,cmd_vx,cmd_vy,cmd_wyaw,vx,vy,wz,wp_index,wp_dist,cross_track,tilt_deg"]
    for k in range(K):
        rows.append(",".join(str(v) for v in
                             [t[k], 0.0, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0, 0.3, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0]))
    (tmp_path / "trajectory_ep0.csv").write_text("\n".join(rows), encoding="utf-8")
    angles = np.linspace(0, 1, N)
    np.savez(tmp_path / "scans_ep0.npz",
             dists=-np.ones((K, N), dtype=np.float32), t=t,
             row_index=np.arange(K), angles=angles,
             gyro=np.zeros((K, 3), dtype=np.float32),
             meta=np.array(json.dumps({"range_m": 12.0})))
    rep = slam_io.load_replay(tmp_path)
    assert rep.est.attitude is None and rep.est.gyro is not None
    assert len(rep.est.t) == K


# ---- 5. 136-B scan_yaw_gated ------------------------------------------------------

def _fake_icp_factory(deltas):
    """icp_odometry 替身:按给定每拍 δyaw 序列生成累积位姿。"""
    yaw = np.concatenate([[0.0], np.cumsum(deltas)])
    poses = np.stack([np.zeros_like(yaw), np.zeros_like(yaw), yaw], axis=1)
    return lambda inp, cfg=None: poses


def test_scan_yaw_gated_rejects_outlier(monkeypatch):
    """离群 δyaw 拍被门控拒绝(yaw 保持 gyro 预测);一致拍弱增益拉动。"""
    K, dt = 60, 0.1
    gyro = np.zeros((K, 3))
    gyro[:, 2] = 0.2                                             # gyro 预测 0.02 rad/拍
    inp = _inp(K=K, dt=dt, gyro=gyro)
    deltas = np.full(K - 1, 0.02)
    deltas[30] = 1.0                                             # 单拍离群(57°)
    monkeypatch.setattr(slam_pose, "icp_odometry", _fake_icp_factory(deltas))
    rep = slam_pose.ScanYawReport()
    poses = slam_pose.scan_yaw_gated(inp, k_gain=0.5, gate_deg=8.0, report=rep)
    assert rep.n_reject == 1 and rep.n_accept == K - 2
    assert np.isclose(poses[30, 2], 30 * 0.02)                   # 离群拍未污染
    assert np.isclose(poses[-1, 2], 0.02 + (K - 2) * 0.02, atol=1e-9)


def test_scan_yaw_gated_weak_gain_converges(monkeypatch):
    """一致偏差(每拍 ICP 比 gyro 多 0.01):弱增益按 K 比例吸收。"""
    K, dt = 50, 0.1
    gyro = np.zeros((K, 3))
    gyro[:, 2] = 0.1                                             # 预测 0.01 rad/拍
    inp = _inp(K=K, dt=dt, gyro=gyro)
    deltas = np.full(K - 1, 0.02)                                # ICP 0.02 rad/拍
    monkeypatch.setattr(slam_pose, "icp_odometry", _fake_icp_factory(deltas))
    poses = slam_pose.scan_yaw_gated(inp, k_gain=0.15, gate_deg=8.0)
    # 每拍增量 = 0.01 + 0.15*(0.02-0.01) = 0.0115
    assert np.isclose(poses[-1, 2], (K - 1) * 0.0115, atol=1e-9)


def test_scan_yaw_gated_no_gyro_uses_cmd_wyaw(monkeypatch):
    """gyro 缺失:预测通道退回 cmd wyaw。"""
    K, dt = 30, 0.1
    cmd = np.zeros((K, 3))
    cmd[:, 0] = 0.4
    cmd[:, 2] = 0.5
    inp = _inp(K=K, dt=dt, gyro=None, cmd=cmd)
    deltas = np.full(K - 1, 0.05)
    monkeypatch.setattr(slam_pose, "icp_odometry", _fake_icp_factory(deltas))
    poses = slam_pose.scan_yaw_gated(inp, k_gain=0.15, gate_deg=8.0)
    # δg = cmd_wyaw·dt = 0.05 = δi ⇒ 增量保持 0.05
    assert np.isclose(poses[-1, 2], (K - 1) * 0.05, atol=1e-9)


def test_methods_registry_has_b_tier():
    """B 档估计器入 METHODS 派发表。"""
    assert "scan_yaw_gated" in slam_pose.METHODS
