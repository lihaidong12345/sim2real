"""票 161 · 136-C 足端通道 + stance 腿式里程计/全足 ZUPT 单测。

覆盖契约:
  1. ScanDumper 足端通道——缺省不落(旧集 npz 键面不变);携带时 feet_contact/
     feet_xyz_body roundtrip + meta.has_feet;load_replay 对旧 npz 返回 None。
  2. 旧集兼容——足端通道 None ⇒ 两估计器逐位退回 gyro_dead_reckoning_scaled。
  3. stance 正运动学回收——直线平移精确回收;纯自转平移恒零(R(yaw) 两端点
     处理正确);单足拍回退 cmd。
  4. 全足 ZUPT——四足全 stance 拍平移增量置零,其余拍 cmd。
  5. 50Hz→10Hz 子采样足端通道——contact 块内全称量词(min),pos 取末行。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t161_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_dr_cal = _load("slam_dr_cal")


def _inp(K=400, dt=0.02, gyro=None, cmd=None, feet_contact=None, feet_pos_body=None):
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
                            feet_contact=feet_contact, feet_pos_body=feet_pos_body)


# ---- 1. ScanDumper 足端通道 -------------------------------------------------------

_PARAMS = type("P", (), {"ray_angles": lambda self, a: np.linspace(0, 1, 4),
                         "layers": [1], "range_m": 12.0})()


def test_dumper_feet_channel_old_and_new(tmp_path):
    """缺省不落(键面与旧集一致);携带时成对落盘 + meta.has_feet + 值 roundtrip。"""
    d0 = slam_io.ScanDumper(_PARAMS)
    d0.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3))
    p0 = d0.save(tmp_path / "old.npz")
    with np.load(p0, allow_pickle=False) as z:
        assert "feet_contact" not in z.files and "feet_xyz_body" not in z.files
        assert "has_feet" not in json.loads(str(z["meta"]))
    d1 = slam_io.ScanDumper(_PARAMS)
    fc = np.array([1.0, 0.0, 1.0, 1.0])
    fx = np.arange(12, dtype=np.float64).reshape(4, 3) * 0.01
    d1.add(3, 0.1, np.arange(4, dtype=np.float32), gyro=np.zeros(3),
           feet_contact=fc, feet_pos_body=fx)
    p1 = d1.save(tmp_path / "new.npz")
    with np.load(p1, allow_pickle=False) as z:
        assert json.loads(str(z["meta"]))["has_feet"] is True
        assert np.allclose(z["feet_contact"][0], fc, atol=1e-7)
        assert np.allclose(z["feet_xyz_body"][0], fx, atol=1e-7)


def test_load_replay_old_npz_feet_none(tmp_path):
    """无足端通道旧 npz:load_replay 返回 None(旧数据集零变化),估计器可退回。"""
    K, N = 6, 4
    t = np.arange(K) * 0.1
    rows = ["t,x,y,z,yaw,cmd_vx,cmd_vy,cmd_wyaw,vx,vy,wz,wp_index,wp_dist,cross_track,tilt_deg"]
    for k in range(K):
        rows.append(",".join(str(v) for v in
                             [t[k], 0.0, 0.0, 0.0, 0.0, 0.4, 0.0, 0.0, 0.3, 0.0, 0.0,
                              0.0, 0.0, 0.0, 0.0]))
    (tmp_path / "trajectory_ep0.csv").write_text("\n".join(rows), encoding="utf-8")
    np.savez(tmp_path / "scans_ep0.npz",
             dists=-np.ones((K, N), dtype=np.float32), t=t,
             row_index=np.arange(K), angles=np.linspace(0, 1, N),
             gyro=np.zeros((K, 3), dtype=np.float32),
             meta=np.array(json.dumps({"range_m": 12.0})))
    rep = slam_io.load_replay(tmp_path)
    assert rep.est.feet_contact is None and rep.est.feet_pos_body is None
    # 退回逐位:两估计器 == gyro_dead_reckoning_scaled
    a = slam_dr_cal.leg_odometry_dead_reckoning(rep.est)
    b = slam_dr_cal.zupt_dead_reckoning(rep.est)
    c = slam_dr_cal.gyro_dead_reckoning_scaled(rep.est)
    assert np.array_equal(a, c) and np.array_equal(b, c)


# ---- 2. stance 正运动学回收(主口径) ---------------------------------------------

def _feet_from_truth(truth_xy, truth_yaw, feet_world):
    """真值位姿 + 足世界固定点 → 足端体系坐标 (K,4,3)(FK 正演,足序 FL/FR/RL/RR)。"""
    K = len(truth_yaw)
    out = np.zeros((K, len(feet_world), 3))
    for k in range(K):
        c, s = np.cos(truth_yaw[k]), np.sin(truth_yaw[k])
        for i, p in enumerate(feet_world):
            d = np.asarray(p[:2], dtype=np.float64) - truth_xy[k]
            out[k, i, :2] = [c * d[0] + s * d[1], -s * d[0] + c * d[1]]
    return out


def test_leg_odometry_recovers_straight_translation():
    """定航向直线平移:双足 stance,腿式里程计逐位回收真值位移(cmd 不被消费)。"""
    K, dt, d = 50, 0.02, 0.01
    truth_xy = np.stack([np.arange(K) * d, np.zeros(K)], axis=1)
    truth_yaw = np.zeros(K)
    feet = [(0.2, 0.15, 0.0), (0.2, -0.15, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]
    r = _feet_from_truth(truth_xy, truth_yaw, feet)
    fc = np.tile([1.0, 1.0, 0.0, 0.0], (K, 1))          # 前两足全程 stance
    cmd = np.zeros((K, 3))                              # cmd=0 ⇒ 回收只能来自 FK
    inp = _inp(K=K, dt=dt, cmd=cmd, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    assert np.allclose(poses[:, 0], np.arange(K) * d, atol=1e-12)
    assert np.allclose(poses[:, 1], 0.0, atol=1e-12)


def test_leg_odometry_pure_rotation_zero_translation():
    """原地自转:双足 stance 世界固定,FK 观测平移恒零(R(yaw) 端点角处理钉扎)。"""
    K, dt = 60, 0.02
    delta = 0.01                                        # 每拍自转 rad
    truth_yaw = np.arange(K) * delta
    feet = [(0.3, 0.0, 0.0), (-0.3, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]
    r = _feet_from_truth(np.zeros((K, 2)), truth_yaw, feet)
    fc = np.tile([1.0, 1.0, 0.0, 0.0], (K, 1))
    gyro = np.zeros((K, 3))
    gyro[:, 2] = delta / dt                             # 区间均值口径
    inp = _inp(K=K, dt=dt, gyro=gyro, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    assert np.allclose(poses[:, 2], truth_yaw, atol=1e-12)
    assert np.allclose(poses[:, :2], 0.0, atol=1e-12)


def test_leg_odometry_single_stance_foot_falls_back_cmd():
    """单足拍(<2 足)回退 cmd:全程单足 ⇒ 与 scaled 基线逐位一致。"""
    K, dt = 30, 0.02
    fc = np.tile([1.0, 0.0, 0.0, 0.0], (K, 1))
    r = np.zeros((K, 4, 3))
    inp = _inp(K=K, dt=dt, feet_contact=fc, feet_pos_body=r)
    a = slam_dr_cal.leg_odometry_dead_reckoning(inp)
    b = slam_dr_cal.gyro_dead_reckoning_scaled(inp)
    assert np.array_equal(a, b)


def test_stance_mask_interval_semantics():
    """掩码行 k-1 ↔ 区间 [k-1,k]:两端点均触地才算 stance。"""
    fc = np.array([[1, 1, 1, 1], [1, 1, 1, 1], [0, 1, 1, 1], [1, 1, 1, 1]],
                  dtype=np.float64)
    m = slam_dr_cal._stance_mask(fc)
    assert m.shape == (3, 4)
    assert m[0].all()                                    # 行0 = fc0&fc1 全触地
    assert not m[1][0] and m[1][1:].all()                # 行1 = fc1&fc2:足0 离地
    assert not m[2][0] and m[2][1:].all()                # 行2 = fc2&fc3:足0 仍受 fc2=0 传染


# ---- 3. 全足 ZUPT(对照口径) ------------------------------------------------------

def test_zupt_zeroes_full_stance_intervals():
    """四足全 stance 拍平移增量置零;非全 stance 拍 = cmd 增量(scaled 逐位)。"""
    K, dt = 40, 0.02
    rng = np.random.default_rng(3)
    gyro = rng.normal(0, 0.01, (K, 3))
    cmd = np.zeros((K, 3))
    cmd[:, 0] = 0.4
    fc = np.zeros((K, 4))
    fc[20:] = 1.0                                       # 扫描 20 起全足触地
    r = np.zeros((K, 4, 3))
    inp = _inp(K=K, dt=dt, gyro=gyro, cmd=cmd, feet_contact=fc, feet_pos_body=r)
    poses = slam_dr_cal.zupt_dead_reckoning(inp)
    base = slam_dr_cal.gyro_dead_reckoning_scaled(inp)
    # 掩码行 j = fc[j]&fc[j+1] ⇒ 首个全 stance 区间 = k=21(行20);
    # k=1..20(行0..19)无全 stance,与基线逐位一致
    assert np.array_equal(poses[:21], base[:21])
    # 后程全 stance:平移冻结在 poses[20],yaw 照走 gyro
    assert np.allclose(poses[21:, 0], poses[20, 0], atol=1e-15)
    assert np.allclose(poses[21:, 1], poses[20, 1], atol=1e-15)
    assert np.array_equal(poses[21:, 2], base[21:, 2])
    # 全程全 stance ⇒ 平移恒零
    fc_all = np.ones((K, 4))
    poses2 = slam_dr_cal.zupt_dead_reckoning(
        _inp(K=K, dt=dt, gyro=gyro, cmd=cmd, feet_contact=fc_all, feet_pos_body=r))
    assert np.allclose(poses2[:, :2], 0.0, atol=1e-15)
    assert np.array_equal(poses2[:, 2], base[:, 2])


def test_zupt_fallback_bitwise_without_feet():
    """feet_contact None ⇒ 逐位退回 scaled(旧集零变化)。"""
    rng = np.random.default_rng(9)
    inp = _inp(K=80, gyro=rng.normal(0, 0.02, (80, 3)))
    assert np.array_equal(slam_dr_cal.zupt_dead_reckoning(inp),
                          slam_dr_cal.gyro_dead_reckoning_scaled(inp))
    assert np.array_equal(slam_dr_cal.leg_odometry_dead_reckoning(inp),
                          slam_dr_cal.gyro_dead_reckoning_scaled(inp))


# ---- 4. 子采样足端通道 ------------------------------------------------------------

def test_subsample_carries_feet_channels():
    """contact = 块内全称量词(min);pos = 末行;缺通道原样 None。"""
    K, n = 11, 5                                        # 块 [0],[1..5],[6..10]
    fc = np.ones((K, 4))
    fc[3, 1] = 0.0                                      # 落在块 [1..5] 内单拍离地
    fc[8, 2] = 0.0
    fxyz = np.arange(K * 4 * 3, dtype=np.float64).reshape(K, 4, 3) * 0.001
    inp = _inp(K=K, feet_contact=fc, feet_pos_body=fxyz)
    sub = slam_dr_cal.subsample_every_n(inp, n)
    assert sub.feet_contact is not None and sub.feet_pos_body is not None
    assert sub.feet_contact.shape == (3, 4)
    assert sub.feet_contact[0].all()                    # 块 [0]:全触地
    assert not sub.feet_contact[1][1]                   # 块 [1..5] 内 fc[3,1]=0 ⇒ min 0
    assert not sub.feet_contact[2][2]                   # 块 [6..10] 内 fc[8,2]=0
    assert np.array_equal(sub.feet_pos_body, fxyz[[0, 5, 10]])
    inp_none = _inp(K=K)
    sub2 = slam_dr_cal.subsample_every_n(inp_none, n)
    assert sub2.feet_contact is None and sub2.feet_pos_body is None
