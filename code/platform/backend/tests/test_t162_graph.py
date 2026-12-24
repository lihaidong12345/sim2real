"""票 162 · 136-D 离线回环 + SE(2) 位姿图单测。

覆盖契约:
  1. 关键帧按累计里程取点(首末强制)。
  2. 无回环边/无扫描 ⇒ 零变化(与基线逐位一致;插值恒等)。
  3. 回环边满足度 + 合成方环回收:解析雅可比对有限差分、LM 代价单调降、
     单条回环边下 ATE 严格改善、回环残差下降。
  4. 回环接受门:配准诊断不达标 ⇒ 拒绝(不静默置信);同地静止扫描 ⇒ 接受。
  5. 零真值隔离:EstInput 无位姿/速度真值字段(与 t127 白名单同规)。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t162_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_graph = _load("slam_graph")
slam_eval = _load("slam_eval")


def _inp(K=400, dt=0.02, hits=False, angles=None):
    t = np.arange(K) * dt
    if angles is None:
        angles = np.linspace(0.0, 2 * np.pi, 16, endpoint=False)
    # 各向异性距离:避免全等射线在旋转搜索下形成转置歧义(合成测试专用)
    dists = (5.0 + 0.3 * np.arange(len(angles)))[None, :] * np.ones((K, 1)) \
        if hits else np.full((K, len(angles)), -1.0)
    return slam_io.EstInput(t=t, row_index=np.arange(K), angles=angles, dists=dists,
                            range_m=12.0, cmd_dt=np.full(K, dt),
                            cmd_twist=np.zeros((K, 3)), gyro=np.zeros((K, 3)))


def _square_truth(n=5, side=10.0):
    """方环真值 (4n+1,3):每边 n 步,闭合回首点。"""
    pts = []
    for seg in range(4):
        a = seg * np.pi / 2
        normal = np.array([np.cos(a + np.pi / 2), np.sin(a + np.pi / 2)])
        base = side * np.array([np.cos(a), np.sin(a)])
        for k in range(n):
            pts.append(base + normal * (2.0 * side / n * k))
    pts = np.asarray(pts)
    pts = np.vstack([pts, pts[0]])
    yaw = np.arctan2(np.gradient(pts[:, 1]), np.gradient(pts[:, 0]))
    return np.column_stack([pts, yaw])


def _drift_odom(truth, yaw_bias=0.006):
    """真值 → 航向累积漂移的里程计(位置按漂移后航向重积分)。"""
    odom = np.zeros_like(truth)
    x = y = th = 0.0
    for i in range(1, len(truth)):
        th += (truth[i, 2] - truth[i - 1, 2]) + yaw_bias
        step = np.hypot(truth[i, 0] - truth[i - 1, 0], truth[i, 1] - truth[i - 1, 1])
        x += np.cos(th) * step
        y += np.sin(th) * step
        odom[i] = (x, y, th)
    return odom


# ---- 1. 关键帧 -------------------------------------------------------------------

def test_keyframe_spacing_and_ends():
    poses = np.column_stack([np.arange(100) * 0.1, np.zeros(100), np.zeros(100)])
    kf = slam_graph.keyframe_indices(poses, 0.25)
    assert kf[0] == 0 and kf[-1] == 99
    assert np.all(np.diff(kf) > 0)
    s = poses[kf, 0]
    assert np.all(np.diff(s) >= 0.25 - 1e-9)
    # 间距过大时逐帧全取
    assert len(slam_graph.keyframe_indices(poses, 0.0)) == 100
    assert len(slam_graph.keyframe_indices(poses[:1], 0.25)) == 1


# ---- 2. 零变化契约 ---------------------------------------------------------------

def test_no_loop_no_scan_zero_change():
    inp = _inp(hits=False)
    odom = np.column_stack([np.arange(len(inp.t)) * 0.01, np.zeros(len(inp.t)),
                            np.zeros(len(inp.t))])
    rep = slam_graph.GraphReport()
    out = slam_graph.pose_graph_slam(inp, odom, report=rep)
    assert rep.n_loops == 0
    assert np.array_equal(out, odom)          # 逐位,不是 allclose


def test_interpolate_identity_and_no_loop_optimizer():
    truth = _square_truth()
    odom = _drift_odom(truth)
    kf = slam_graph.keyframe_indices(odom, 0.25)
    full = slam_graph.interpolate_full(_inp(len(odom)), odom, kf, odom[kf])
    assert np.allclose(full, odom, atol=1e-12, rtol=0)
    opt = slam_graph.optimize_pose_graph(odom[kf], [], kf=kf)
    assert np.allclose(opt, odom[kf], atol=1e-12, rtol=0)


# ---- 3. 位姿图数学 ---------------------------------------------------------------

def test_edge_jacobian_matches_finite_difference():
    rng = np.random.default_rng(3)
    pi = np.array([1.0, -2.0, 0.4])
    pj = np.array([2.5, -1.2, -0.7])
    T = slam_eval.se2_mat(0.6, 0.3, 0.2)
    J = slam_graph._edge_jac(pi, pj, T)
    eps = 1e-6
    for c in range(6):
        d = np.zeros(6)
        d[c] = eps
        rp = slam_graph._edge_residual(pi + d[:3], pj + d[3:], T)
        rm = slam_graph._edge_residual(pi - d[:3], pj - d[3:], T)
        assert np.allclose((rp - rm) / (2 * eps), J[:, c], atol=1e-5)


def test_synthetic_loop_recovery():
    """方环 + 线性平移漂移 + 单条无噪回环边:图优化应显著回收 ATE。"""
    truth = _square_truth()
    odom = truth.copy()
    odom[:, 0] += 0.03 * np.arange(len(truth))
    odom[:, 1] += 0.01 * np.arange(len(truth))
    T_true = slam_eval.se2_mul(slam_eval.se2_inv(slam_eval.se2_mat(*truth[-1])),
                               slam_eval.se2_mat(*truth[0]))
    loops = [{"i": len(truth) - 1, "j": 0, "T_ij": T_true}]
    rep = slam_graph.GraphReport()
    opt = slam_graph.optimize_pose_graph(odom, loops, kf=np.arange(len(truth)), report=rep)
    _, st0 = slam_eval.ate(odom, truth, "se2")
    _, st1 = slam_eval.ate(opt, truth, "se2")
    assert st1["rmse"] < 0.75 * st0["rmse"]               # 回环确实回收误差
    assert rep.cost_history[-1] < rep.cost_history[0]      # LM 代价单调降
    # 回环边残差下降(边被更好地满足)
    r0 = slam_graph._edge_residual(odom[-1], odom[0], T_true)
    r1 = slam_graph._edge_residual(opt[-1], opt[0], T_true)
    assert np.linalg.norm(r1) < np.linalg.norm(r0)


# ---- 4. 回环接受门 ---------------------------------------------------------------

def test_loop_gate_rejects_bad_match(monkeypatch):
    """配准诊断超门 ⇒ 拒绝,不静默置信。"""
    inp = _inp(K=4000, hits=True)
    odom = np.column_stack([np.arange(len(inp.t)) * 1e-3, np.zeros(len(inp.t)),
                            np.zeros(len(inp.t))])
    kf = np.array([0, 2000, 3999])
    bad = {"pose": np.array([0.0, 0.0, 0.0]), "med_m": 0.5, "inlier": 0.1,
           "score": 0.0, "corr_m": 5.0, "corr_deg": 90.0}
    monkeypatch.setattr(slam_graph, "_match_scan", lambda *a, **k: bad)
    rep = slam_graph.GraphReport()
    edges = slam_graph.detect_loops(inp, odom, kf, report=rep)
    assert edges == [] and rep.n_loops == 0
    assert rep.n_rejected == rep.n_candidates > 0


def test_loop_gate_accepts_same_place():
    """静止同地扫描(时间差足够)→ 配准零修正、接受;图优化保持位姿不变。"""
    K = 4000
    dt = 0.02
    inp = _inp(K=K, dt=dt, hits=True)       # 所有帧扫描相同=同地
    odom = np.column_stack([np.zeros(K), np.zeros(K), np.zeros(K)])
    kf = np.array([0, K // 2, K - 1])       # ≥3 关键帧(detect_loops 跳过前两帧)
    rep = slam_graph.GraphReport()
    edges = slam_graph.detect_loops(inp, odom, kf, report=rep)
    assert len(edges) >= 1 and rep.n_loops == len(edges)
    assert all(e["med_m"] < 0.08 and e["inlier"] >= 0.6 for e in edges)
    assert all(np.hypot(*e["T_ij"][:2, 2]) < 0.1 for e in edges)  # 同地:近零相对位移
    opt = slam_graph.optimize_pose_graph(odom[kf], edges, kf=kf)
    # 同地位姿应保持在 ~0 邻域(接受门的 0.04m 级配准残差允许微动,但不该跳变)
    assert np.abs(opt[:, :2]).max() < 0.1


# ---- 5. 零真值隔离面 -------------------------------------------------------------

def test_est_input_has_no_truth_pose_fields():
    fields = set(slam_io.EstInput.__dataclass_fields__)
    for banned in ("x", "y", "z", "yaw", "pose", "truth", "vx", "vy", "wz"):
        assert banned not in fields
