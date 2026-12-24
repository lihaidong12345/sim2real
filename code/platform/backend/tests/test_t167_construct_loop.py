"""票 167 · 构造性回环先验(计划拓扑边)单测。

覆盖契约:
  1. 环周期检测:展开圈次计划 p=8;单程计划 p=0 ⇒ 零构造边 ⇒ 逐位基线
     (零变化契约)。
  2. 边构造:跨圈对 (m, m+p·k) 每对一条全收(计数/行号在关键帧集内/恒等
     T_ij/construct σ 信息对角);"constructive" 标记 ⇒ _make_edges 选 construct σ,
     不标记 ⇒ w_loop(162 路径逐位不变钉扎)。
  3. 漂移螺旋回收:合成圆环计划 + yaw 漂移里程计,构造边图优化后 ATE 严格
     改善(先验替代检测的机制面有效性)。
  4. 零真值隔离:EstInput 无位姿/速度真值字段(与 t127 白名单同规,t162 同款)。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t167_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


slam_io = _load("slam_io")
slam_graph = _load("slam_graph")
slam_eval = _load("slam_eval")


def _ring_plan(r=2.0, laps=3, n=8):
    """n 点正多边形环 × laps 圈展开计划(40 点计划同构,0.1 量级坐标)。"""
    ang = np.arange(n) * 2 * np.pi / n
    ring = np.stack([r * np.cos(ang), r * np.sin(ang)], axis=1)
    return np.tile(ring, (laps, 1))


def _odom_from_truth(truth, drift_deg_per_lap=0.0, lap_len=None):
    """真值轨迹 → yaw 漂移里程计:每步增量按漂移角旋转后重积分(真实 DR 形态,
    yaw 漂移→位置螺旋);yaw 列 = 真值 + 累加漂移。"""
    est = truth.copy()
    if drift_deg_per_lap and lap_len:
        s = slam_eval.cum_arclength(truth[:, :2])
        delta = np.deg2rad(drift_deg_per_lap) * s / lap_len
        est[:, 2] = truth[:, 2] + delta
        dp = np.diff(truth[:, :2], axis=0)
        c, sn = np.cos(delta[:-1]), np.sin(delta[:-1])
        rot = np.stack([c * dp[:, 0] - sn * dp[:, 1], sn * dp[:, 0] + c * dp[:, 1]], axis=1)
        est[1:, :2] = np.cumsum(rot, axis=0)
    return est


def _inp_for(odom, dt=0.02):
    K = len(odom)
    t = np.arange(K) * dt
    return slam_io.EstInput(t=t, row_index=np.arange(K),
                            angles=np.linspace(0, 2 * np.pi, 16, endpoint=False),
                            dists=np.full((K, 16), -1.0), range_m=12.0,
                            cmd_dt=np.full(K, dt), cmd_twist=np.zeros((K, 3)),
                            gyro=np.zeros((K, 3)))


def test_ring_period_and_no_period_fallback():
    """环周期检测:展开计划 p=8;单程计划 p=0 ⇒ 零边 ⇒ 逐位基线(零变化契约)。"""
    plan = _ring_plan(laps=3)
    assert slam_graph.detect_ring_period(plan) == 8
    one_way = plan[:20]                       # 单程:无周期
    assert slam_graph.detect_ring_period(one_way) == 0
    odom = _odom_from_truth(np.column_stack([
        plan, np.arctan2(np.gradient(plan[:, 1], 0.1), np.gradient(plan[:, 0], 0.1))]))
    kf = slam_graph.keyframe_indices(odom, 0.25)
    assert slam_graph.constructive_loop_edges(odom, kf, one_way, [0.0, 0.0]) == []
    out = slam_graph.pose_graph_constructive(_inp_for(odom), one_way, [0.0, 0.0], odom)
    assert np.array_equal(out, odom)          # 逐位基线


def test_edge_construction_count_identity_and_sigma():
    """跨圈对每对一条全收;恒等 T_ij;construct σ;行号在关键帧集内。"""
    plan = _ring_plan(r=2.0, laps=3, n=8)     # 24 点,p=8,圈对 = C(3,2)×8 = 24
    truth = np.column_stack([plan, np.zeros(len(plan))])
    odom = _odom_from_truth(truth)
    kf = slam_graph.keyframe_indices(odom, 0.25)
    rep = slam_graph.GraphReport()
    edges = slam_graph.constructive_loop_edges(odom, kf, plan, [0.0, 0.0],
                                               slam_graph.GraphConfig(), report=rep)
    assert len(edges) == 24 and rep.n_loops == 24
    kf_set = set(int(k) for k in kf)
    cfg = slam_graph.GraphConfig()
    w_expect = np.array([1.0 / cfg.construct_sigma_t ** 2, 1.0 / cfg.construct_sigma_t ** 2,
                         1.0 / np.deg2rad(cfg.construct_sigma_th_deg) ** 2])
    for e in edges:
        assert e["i"] in kf_set and e["j"] in kf_set and e["i"] != e["j"]
        assert np.array_equal(e["T_ij"], np.eye(3))
        assert e["constructive"] is True and np.array_equal(e["w"], w_expect)
        assert e["j"] - e["i"] != 0
    # 跨圈对构成:同 ring wp、lap_gap ≥1
    for e in edges:
        assert e["lap_gap"] >= 1 and (e["j_plan"] - e["m_plan"]) % 8 == 0


def test_make_edges_sigma_selection_162_unchanged():
    """_make_edges 按 constructive 标记选 σ:不标记 ⇒ w_loop 逐位(162 钉扎)。"""
    cfg = slam_graph.GraphConfig()
    poses = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 1.0, 0.5]])
    kf = np.arange(3)
    loop_plain = {"i": 0, "j": 2, "T_ij": np.eye(3)}
    loop_const = {"i": 0, "j": 2, "T_ij": np.eye(3), "constructive": True}
    e_plain = slam_graph._make_edges(poses, kf, [loop_plain], cfg)
    e_const = slam_graph._make_edges(poses, kf, [loop_const], cfg)
    w_loop = np.array([1.0 / cfg.loop_sigma_t ** 2, 1.0 / cfg.loop_sigma_t ** 2,
                       1.0 / np.deg2rad(cfg.loop_sigma_th_deg) ** 2])
    w_const = np.array([1.0 / cfg.construct_sigma_t ** 2, 1.0 / cfg.construct_sigma_t ** 2,
                        1.0 / np.deg2rad(cfg.construct_sigma_th_deg) ** 2])
    assert np.array_equal(e_plain[-1]["w"], w_loop)
    assert np.array_equal(e_const[-1]["w"], w_const)


def test_drift_spiral_recovery():
    """机制面有效性:漂移螺旋里程计 + 构造边 ⇒ ATE 严格改善(先验替代检测)。"""
    plan = _ring_plan(r=2.0, laps=4, n=8)
    lap_len = 8 * 2 * 2.0 * np.sin(np.pi / 8)           # 正八边形周长
    yaw = np.arctan2(np.gradient(plan[:, 1], 0.1), np.gradient(plan[:, 0], 0.1))
    truth = np.column_stack([plan, yaw])
    odom = _odom_from_truth(truth, drift_deg_per_lap=15.0, lap_len=lap_len)
    inp = _inp_for(odom)
    base_ate = slam_eval.ate(odom, truth, "se2")[1]["rmse"]
    est = slam_graph.pose_graph_constructive(inp, plan, [0.0, 0.0], odom)
    est_ate = slam_eval.ate(est, truth, "se2")[1]["rmse"]
    # 螺旋被回环边显著拉回(段内相对增量保留漂移=interpolate_full 契约,
    # 残差量级与实集一致;钉扎=严格改善 >25%,不钉扎过量级)
    assert est_ate < 0.75 * base_ate


def test_estinput_isolation_surface_unchanged():
    """零真值隔离:EstInput 字段面无位姿/速度真值(t127 白名单同规)。"""
    fields = {f.name for f in slam_io.EstInput.__dataclass_fields__.values()}
    assert not ({"x", "y", "z", "yaw", "vx", "vy", "wz", "pose", "truth"} & fields)
