"""票 168 · 磁力计等效航向通道 + 互补融合腿式里程计单测。

覆盖契约:
  1. MagSim——零偏 U(±bias_deg) 每实例一次+逐扫描白噪声,同 seed 逐位复现
     (确定性),异 seed 不同;wrap 到 (−π,π];读数带零偏+噪声即非真值。
  2. ScanDumper mag_yaw 通道——缺省不落(旧集 npz 键面不变);携带时落盘 +
     meta.has_mag_yaw;load_replay 对旧 npz 返回 None(与新 npz 读出逐位同)。
  3. 退回级联——K=0 与 161 主口径逐位(0.0·wrap 无操作);缺 mag_yaw ⇒ 逐位
     退回 leg_odometry_dead_reckoning;缺足端/gyro ⇒ 逐位退回 scaled。
  4. 融合机理——gyro 恒定零偏直线任务:主口径 yaw 线性漂移位置弧线,融合
     (理想磁力计 b=0/σ=0) yaw 拉回、ATE 严格改善。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t168_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_dr_cal = _load("slam_dr_cal")


# ---- 1. MagSim -------------------------------------------------------------------

def test_magsim_deterministic_and_biased():
    """同 seed 逐位复现;零偏每实例一次(常数);噪声逐拍 iid;wrap (−π,π]。"""
    a, b = slam_io.MagSim({"bias_deg": 2.0, "noise_deg": 1.0}, seed=7), \
        slam_io.MagSim({"bias_deg": 2.0, "noise_deg": 1.0}, seed=7)
    assert a.bias == b.bias and abs(a.bias) <= np.deg2rad(2.0)
    ya = [a.measure(0.3) for _ in range(50)]
    yb = [b.measure(0.3) for _ in range(50)]
    assert ya == yb                                  # 逐位复现
    assert all(-np.pi < y <= np.pi for y in ya)      # wrap 带
    assert any(y != 0.3 for y in ya)                 # 带噪声 ⇒ 非真值
    c = slam_io.MagSim({"bias_deg": 2.0, "noise_deg": 1.0}, seed=8)
    assert [c.measure(0.3) for _ in range(50)] != ya  # 异 seed 不同流
    d = slam_io.MagSim({"bias_deg": 0.0, "noise_deg": 0.0}, seed=7)
    # 理想档:wrap 代数恒等含 1e−16 级浮点残差,钉扎到该带
    assert all(abs(y - 0.3) < 1e-12 for y in [d.measure(0.3) for _ in range(10)])


# ---- 2. ScanDumper mag_yaw 通道 ---------------------------------------------------

_PARAMS = type("P", (), {"ray_angles": lambda self, a: np.linspace(0, 1, 4),
                         "layers": [1], "range_m": 12.0})()


def test_dumper_mag_channel_old_and_new(tmp_path):
    """缺省不落(键面与旧集一致);携带时落盘 + meta.has_mag_yaw + 值 roundtrip。"""
    d0 = slam_io.ScanDumper(_PARAMS)
    d0.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3))
    p0 = d0.save(tmp_path / "old.npz")
    with np.load(p0, allow_pickle=False) as z:
        assert "mag_yaw" not in z.files
        assert "has_mag_yaw" not in json.loads(str(z["meta"]))
    d1 = slam_io.ScanDumper(_PARAMS)
    d1.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3), mag_yaw=1.234)
    p1 = d1.save(tmp_path / "new.npz")
    with np.load(p1, allow_pickle=False) as z:
        assert json.loads(str(z["meta"]))["has_mag_yaw"] is True
        assert np.allclose(z["mag_yaw"][0], 1.234, atol=1e-7)


def test_load_replay_mag_yaw_roundtrip_and_old_none(tmp_path):
    """旧 npz ⇒ mag_yaw None;新 npz ⇒ 读出逐位同(旧集零变化/新集可用)。"""
    K, N = 6, 4
    t = np.arange(K) * 0.1
    rows = ["t,x,y,z,yaw,cmd_vx,cmd_vy,cmd_wyaw,vx,vy,wz,wp_index,wp_dist,cross_track,tilt_deg"]
    for k in range(K):
        rows.append(",".join(str(v) for v in
                             [t[k], 0.0, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0, 0.3, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0]))
    (tmp_path / "trajectory_ep0.csv").write_text("\n".join(rows), encoding="utf-8")
    base = dict(dists=-np.ones((K, N), dtype=np.float32), t=t,
                row_index=np.arange(K), angles=np.linspace(0, 1, N),
                gyro=np.zeros((K, 3), dtype=np.float32),
                meta=np.array(json.dumps({"range_m": 12.0})))
    np.savez(tmp_path / "scans_ep0.npz", **base)
    assert slam_io.load_replay(tmp_path).est.mag_yaw is None
    mag = np.linspace(-2.0, 2.0, K).astype(np.float32)
    np.savez(tmp_path / "scans_ep0.npz", **base, mag_yaw=mag)
    assert np.array_equal(slam_io.load_replay(tmp_path).est.mag_yaw, mag.astype(np.float64))


# ---- 3. 估计器退回级联 ------------------------------------------------------------

def _inp(K=400, dt=0.02, gyro=None, cmd=None, feet_contact=None,
         feet_pos_body=None, mag_yaw=None):
    t = np.arange(K) * dt
    if cmd is None:
        cmd = np.zeros((K, 3))
        cmd[:, 0] = 0.4
    if gyro is None:
        gyro = np.zeros((K, 3))
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=np.zeros(4),
                            dists=-np.ones((K, 4)), range_m=12.0,
                            cmd_dt=np.concatenate([[dt], np.diff(t)]),
                            cmd_twist=cmd, gyro=gyro,
                            feet_contact=feet_contact, feet_pos_body=feet_pos_body,
                            mag_yaw=mag_yaw)


def test_magyaw_fallback_cascade():
    """K=0 ⇒ 逐位=161 主口径;缺 mag_yaw ⇒ 逐位退回;缺足端 ⇒ 退回 scaled。"""
    rng = np.random.default_rng(3)
    K = 300
    gyro = rng.normal(0.0, 0.01, (K, 3))
    fc = (rng.random((K, 4)) > 0.3).astype(np.float64)
    fxyz = rng.normal(0.0, 0.1, (K, 4, 3))
    mag = rng.normal(0.0, 0.05, K)
    inp_full = _inp(K=K, gyro=gyro, feet_contact=fc, feet_pos_body=fxyz, mag_yaw=mag)
    main = slam_dr_cal.leg_odometry_dead_reckoning(inp_full)
    assert np.array_equal(slam_dr_cal.leg_odometry_dead_reckoning_magyaw(inp_full, K=0.0), main)
    assert np.array_equal(
        slam_dr_cal.leg_odometry_dead_reckoning_magyaw(
            _inp(K=K, gyro=gyro, feet_contact=fc, feet_pos_body=fxyz)), main)
    scaled = slam_dr_cal.gyro_dead_reckoning_scaled(_inp(K=K, gyro=gyro, mag_yaw=mag))
    assert np.array_equal(
        slam_dr_cal.leg_odometry_dead_reckoning_magyaw(_inp(K=K, gyro=gyro, mag_yaw=mag)),
        scaled)


# ---- 4. 融合机理 ------------------------------------------------------------------

def test_magyaw_fusion_recover_straight_line():
    """gyro 恒定零偏直线任务:主口径 yaw 漂移位置弧线;理想磁力计融合拉回。"""
    K, dt, v, bias = 500, 0.02, 0.5, 0.05            # 10s,5m,零偏 0.05 rad/s
    gyro = np.zeros((K, 3))
    gyro[:, 2] = bias
    cmd = np.zeros((K, 3))
    cmd[:, 0] = v
    fc = np.zeros((K, 4))                            # 全程 <2 stance ⇒ cmd 回退口径
    fxyz = np.zeros((K, 4, 3))                       # 通道面非 None(消费面),观测走 cmd
    truth = np.column_stack([np.linspace(0, v * (K - 1) * dt, K),
                             np.zeros(K), np.zeros(K)])
    main = slam_dr_cal.leg_odometry_dead_reckoning(_inp(K=K, gyro=gyro, cmd=cmd,
                                                        feet_contact=fc,
                                                        feet_pos_body=fxyz))
    fused = slam_dr_cal.leg_odometry_dead_reckoning_magyaw(
        _inp(K=K, gyro=gyro, cmd=cmd, feet_contact=fc, feet_pos_body=fxyz,
             mag_yaw=np.zeros(K)), K=0.1)
    import importlib.util as _u
    spec = _u.spec_from_file_location("m4p_t168_se", str(
        Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
        / "slam_eval.py"))
    se = _u.module_from_spec(spec)
    spec.loader.exec_module(se)
    ate_main = se.ate(main, truth, "se2")[1]["rmse"]
    ate_fused = se.ate(fused, truth, "se2")[1]["rmse"]
    # 理想磁力计(b=0/σ=0)互补律稳态滞后 =(1−K)/K·bias·dt≈4.5e−3 rad ⇒ 近直线
    assert ate_fused < 0.1 * ate_main
    # 磁力计带 1° 零偏:融合收敛到零偏邻域,仍显著优于未校正主口径
    fused_b = slam_dr_cal.leg_odometry_dead_reckoning_magyaw(
        _inp(K=K, gyro=gyro, cmd=cmd, feet_contact=fc, feet_pos_body=fxyz,
             mag_yaw=np.full(K, np.deg2rad(1.0))), K=0.1)
    ate_fused_b = se.ate(fused_b, truth, "se2")[1]["rmse"]
    assert ate_fused_b < 0.5 * ate_main
