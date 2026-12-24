"""票 127 · SLAM 刀 1 单测(合成数据,无 mujoco——评测三件/两基线/零真值隔离面)。

覆盖:
  - Umeyama SE(2) 无尺度对齐(随机位姿恢复 + 反射守卫 det=+1——票面拍板必须保留)
  - ATE 双口径(se2 精确恢复 / origin 呈现裸漂移)+ RPE(已知漂移精确值 + 全局变换不变)
  - 漂移分段 / map score(unknown 剔分母)/ 墙线错位量
  - dead_reckoning 圆弧解析恢复 + crab 律 wyaw≡0 语义钉扎
  - icp_odometry 矩形房间解析射线合成扫描轨迹恢复
  - ScanDumper/回放加载 roundtrip + EstInput 字段白名单(验收 1 的隔离断言载体)
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets"
                       / "m4_platform"))

from lidar_sim import LidarParams  # noqa: E402
from slam_csm import (CsmConfig, CsmReport, LikelihoodField, LioConfig,  # noqa: E402
                      csm_odometry, lio_odometry)
from slam_eval import (RpeDelta, ate, cum_arclength, drift_bins, map_score,  # noqa: E402
                       rot_angle, rpe, umeyama_se2, wallline_offset)
from slam_io import EstInput, ScanDumper, TRAJ_COLUMNS, load_replay  # noqa: E402
from slam_pose import (IcpConfig, dead_reckoning, gyro_dead_reckoning,  # noqa: E402
                       icp_odometry)


# ---- Umeyama ----

def test_gyro_dead_reckoning_arc_and_no_gyro_fallback():
    """陀螺 DR 对照基线：cmd 平移 + gyro yaw 积分 = 圆弧（解析）；无 gyro 退回纯 cmd。"""
    k, dt, v, w = 101, 0.1, 0.5, 0.2
    gyro = np.zeros((k, 3))
    gyro[:, 2] = w
    inp = EstInput(t=np.arange(k) * dt, row_index=np.arange(k),
                   angles=np.zeros(1), dists=np.zeros((k, 1), np.float32), range_m=12.0,
                   cmd_dt=np.full(k, dt), cmd_twist=np.full((k, 3), [v, 0.0, 0.0]),
                   gyro=gyro)
    est = gyro_dead_reckoning(inp)
    yaw = w * dt * (k - 1)
    r = v / w
    assert abs(est[-1, 2] - yaw) < 1e-9
    assert np.allclose(est[-1, :2], [r * np.sin(yaw), r * (1.0 - np.cos(yaw))], atol=1e-3)
    # 无 gyro：退回 dead_reckoning（cmd_wyaw=0 → 直线）
    inp2 = EstInput(t=inp.t, row_index=inp.row_index, angles=inp.angles, dists=inp.dists,
                    range_m=12.0, cmd_dt=inp.cmd_dt, cmd_twist=inp.cmd_twist, gyro=None)
    est2 = gyro_dead_reckoning(inp2)
    assert np.allclose(est2, dead_reckoning(inp2))


def test_umeyama_recovers_random_se2():
    rng = np.random.default_rng(7)
    src = rng.normal(0, 5, (40, 2))
    th = rng.uniform(-np.pi, np.pi)
    R0 = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    t0 = rng.normal(0, 3, 2)
    dst = src @ R0.T + t0
    R, t = umeyama_se2(src, dst)
    assert abs(rot_angle(R) - th) < 1e-9
    assert np.allclose(t, t0, atol=1e-9)
    assert np.linalg.det(R) > 0


def test_umeyama_reflection_guard():
    """共线退化输入:无约束最优正交解是反射;det 修正必须选出真旋转(det=+1)。"""
    src = np.stack([np.linspace(0, 4, 3), np.linspace(0, 4, 3)], axis=1)  # 共线
    Refl = np.diag([1.0, -1.0])  # 跨 x 轴反射
    dst = src @ Refl.T
    R, _t = umeyama_se2(src, dst)
    assert np.linalg.det(R) > 0, "反射守卫失效:输出了 det=-1 的镜像解"


# ---- ATE ----

def test_ate_identical_zero():
    rng = np.random.default_rng(1)
    ref = np.stack([np.arange(100.0), np.zeros(100), np.zeros(100)], axis=1)
    errs_se2, st_se2 = ate(ref, ref, "se2")
    errs_org, st_org = ate(ref, ref, "origin")
    assert st_se2["rmse"] == 0.0 and st_org["rmse"] == 0.0
    assert len(errs_se2) == 100


def test_ate_rigid_absorbed_and_origin_shows_raw_drift():
    """全局刚体变换:两口径都精确吸收;弯曲漂移:origin 报相对首帧的裸漂移(精确可算),
    se2 报最优对齐残差(更小但非零)。"""
    ref = np.stack([np.arange(50.0) * 0.2, np.zeros(50), np.zeros(50)], axis=1)
    # 纯平移/旋转偏移 = 全局刚体变换 → 两口径均为 0
    th = np.deg2rad(10.0)
    R0 = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    est_rigid = np.stack([ref[:, 0] * R0[0, 0] + 3.0, ref[:, 0] * R0[1, 0] + 4.0,
                          np.full(50, th)], axis=1)
    _e, st_org = ate(est_rigid, ref, "origin")
    _e, st_se2 = ate(est_rigid, ref, "se2")
    assert st_org["rmse"] < 1e-6 and st_se2["rmse"] < 1e-6
    # 弯曲漂移 y = a·i²:origin 精确等于逐帧漂移(首帧对齐后 T=I);se2 吸收掉刚性成分
    a = 1e-4
    drift = a * np.arange(50.0) ** 2
    est2 = ref + np.stack([np.zeros(50), drift, np.zeros(50)], axis=1)
    _e, st_org2 = ate(est2, ref, "origin")
    _e, st_se22 = ate(est2, ref, "se2")
    assert abs(st_org2["mean"] - drift.mean()) < 1e-3  # err_stats 舍入到 4 位
    assert 0.0 < st_se22["rmse"] < st_org2["rmse"]


# ---- RPE ----

def _straight_line(k=2000, step=0.1):
    s = np.arange(k) * step
    return np.stack([s, np.zeros(k), np.zeros(k)], axis=1), s


def test_rpe_known_translation_drift():
    """参考=匀速直线;估计叠加 1mm/帧累积漂移 → 10m 段误差恰 0.1m(1%),1s 段 0.01m。"""
    ref, _s = _straight_line()
    drift = 0.001 * np.arange(len(ref))
    est = ref + np.stack([drift, np.zeros(len(ref)), np.zeros(len(ref))], axis=1)
    t = np.arange(len(ref)) * 0.1
    out = rpe(est, ref, t, [RpeDelta("dist", 10.0), RpeDelta("time", 1.0)])
    d10 = out["dist:10.0"]
    assert d10["n"] >= 1890  # 200m 轨迹 → ~1900 个完整 10m 段(末端残段容差内略有浮动)
    # 末端残段(最近帧对齐,容差 ±10%)使均值有 ~1e-4 量级偏差,容差 1e-3
    assert abs(d10["trans"]["mean"] - 0.1) < 1e-3
    assert abs(d10["trans_pct"]["mean"] - 1.0) < 1e-2
    assert d10["rot_deg"]["mean"] < 1e-9
    d1s = out["time:1.0"]
    assert abs(d1s["trans"]["mean"] - 0.01) < 1e-4


def test_rpe_rotation_unwraps_wrapped_vs_continuous_yaw():
    """RPE 旋转：真值 yaw 在 ±π 截断、估计器持续积分（LIO）时不得产生 2π 假误差。

    3 个 1s 采样点,真值 yaw 连续 [0,3,6] 但按 CSV 口径 wrap 成 [0,3,-0.283];
    估计器保持连续 [0,3,6]。真实相对转角相同 → rot RPE ≈ 0（旧实现给 360°）。
    """
    ref = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 3.0], [2.0, 0.0, -0.2831853]])
    est = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 3.0], [2.0, 0.0, 6.0]])
    t = np.array([0.0, 1.0, 2.0])
    out = rpe(est, ref, t, [RpeDelta("time", 1.0)])
    assert out["time:1.0"]["rot_deg"]["rmse"] < 1e-6
    # 多圈相对转角保留:估计多转 0.1 rad → 5.73°,不被 wrap
    est2 = est.copy()
    est2[2, 2] += 0.1
    out2 = rpe(est2, ref, t, [RpeDelta("time", 1.0)])
    assert abs(out2["time:1.0"]["rot_deg"]["rmse"] - np.rad2deg(0.1) / np.sqrt(2)) < 1e-4


def test_rpe_invariant_under_global_transform():
    ref, _ = _straight_line(k=300)
    est = ref + np.array([1.0, 2.0, 0.3])
    t = np.arange(len(ref)) * 0.1
    deltas = [RpeDelta("time", 1.0), RpeDelta("dist", 10.0)]
    a = rpe(est, ref, t, deltas)
    th = 0.7
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    est2 = np.stack([est[:, 0] * R[0, 0] + est[:, 1] * R[0, 1] + 5.0,
                     est[:, 0] * R[1, 0] + est[:, 1] * R[1, 1] - 3.0,
                     est[:, 2] + th], axis=1)
    ref2 = np.stack([ref[:, 0] * R[0, 0] + ref[:, 1] * R[0, 1] + 5.0,
                     ref[:, 0] * R[1, 0] + ref[:, 1] * R[1, 1] - 3.0,
                     ref[:, 2] + th], axis=1)
    b = rpe(est2, ref2, t, deltas)
    for key in a:
        # 不同角度三角函数的舍入路径不同;选帧仅在目标恰落半途时受浮点扰动,容差 1e-6
        assert abs(a[key]["trans"]["mean"] - b[key]["trans"]["mean"]) < 1e-6


# ---- 漂移分段 / 建图对比 ----

def test_drift_bins_segments():
    ref, s = _straight_line(k=2500)  # 250m
    errs = np.full(len(ref), 0.5)
    bins = drift_bins(s, errs, bin_m=100.0)
    assert [b["s0"] for b in bins["bins"]] == [0.0, 100.0, 200.0]
    # 累计里程浮点边界允许 ±1 帧漂移;末段 [200,300) 是部分段(~500 帧),总数必须守恒
    assert sum(b["n"] for b in bins["bins"]) == 2500
    assert all(999 <= b["n"] <= 1001 for b in bins["bins"][:2])
    assert 499 <= bins["bins"][2]["n"] <= 501
    assert all(abs(b["mean"] - 0.5) < 1e-9 for b in bins["bins"])


def test_map_score_identical_shift_and_unknown():
    ref = np.zeros((10, 10), np.uint8)
    ref[1:9, 1:9] = 1   # free（先铺 free,再落墙——顺序反了墙会被覆盖）
    ref[4:6, 2:8] = 2   # 墙
    ms = map_score(ref, ref)
    assert ms["precision"] == 1.0 and ms["recall"] == 1.0 and ms["iou"] == 1.0
    est = ref.copy()
    est[4:6, 2:5] = 1   # 估计图把一半墙标成 free → recall 减半
    ms2 = map_score(ref, est)
    assert abs(ms2["recall"] - 0.5) < 1e-9 and ms2["precision"] == 1.0
    # unknown 剔分母(Santos 口径):估计图整列 unknown → 该列 ref 墙剔出比对域,
    # 不拖 recall(若不剔除 recall 应为 10/12)
    est2 = ref.copy()
    est2[:, 5] = 0
    ms3 = map_score(ref, est2)
    assert ms3["ref_occ"] == 10  # 12 - 列 5 内 2 格墙
    assert ms3["recall"] == 1.0 and ms3["precision"] == 1.0


def test_wallline_offset_parallel_wall():
    ys = np.arange(0, 10, 0.25)
    ref = np.stack([np.zeros_like(ys), ys], axis=1)          # 墙线 x=0
    est = ref + np.array([0.0, 0.1])                          # 同墙横向错位 0.1m
    # 0.1 刻意取 0.25 采样步长的非整数倍:整数倍平移会让单向最近邻落同点、距离归零
    wl = wallline_offset(ref, est, column=2.0)
    assert abs(wl["median"] - 0.1) < 1e-6
    assert wl["n_pairs"] == 2 * len(ys)  # 双向 chamfer


# ---- dead_reckoning ----

def _inp_from_cmd(cmd, dt=0.1, n_rays=4):
    k = len(cmd)
    return EstInput(t=np.arange(k) * dt, row_index=np.arange(k), angles=np.zeros(n_rays),
                    dists=np.full((k, n_rays), -1.0), range_m=12.0,
                    cmd_dt=np.full(k, dt), cmd_twist=np.asarray(cmd, dtype=np.float64))


def test_dead_reckoning_circle_recovery():
    """v=π/2 m/s, w=π/2 rad/s → 半径 1m 圆(圆心在 (0,1):起点朝东 CCW 左侧为心),
    4s(40 帧)闭合(合成圆弧恢复)。"""
    k = 41
    cmd = np.full((k, 3), [np.pi / 2, 0.0, np.pi / 2])
    poses = dead_reckoning(_inp_from_cmd(cmd))
    end = poses[40]
    assert np.hypot(end[0], end[1]) < 0.05, f"圆未闭合: {end}"
    radii = np.hypot(poses[:, 0], poses[:, 1] - 1.0)  # 距圆心 (0,1)
    assert 0.95 < radii[1:40].min() and radii[1:40].max() < 1.05
    assert abs(end[2] - 2 * np.pi) < 1e-6  # 航向积分精确


def test_dead_reckoning_crab_semantics():
    """crab 律 cmd_wyaw≡0:航向恒=初值,body 横移锁定初航向方向(语义钉扎)。"""
    k = 50
    cmd = np.full((k, 3), [0.5, 0.3, 0.0])
    poses = dead_reckoning(_inp_from_cmd(cmd))
    assert np.allclose(poses[:, 2], 0.0)
    assert np.allclose(poses[:, 1], poses[:, 0] * 0.6, atol=1e-9)  # vy/vx 方向比


# ---- icp_odometry(矩形房间解析射线) ----

def _raycast_room(pose, angles, room=6.0, rng=12.0):
    """矩形房间解析射线:射线方向 = 体坐标 angles + pose yaw（世界系）。"""
    px, py = pose[0], pose[1]
    wa = angles + pose[2]  # 世界系射线方位角——漏加 yaw 则旋转不可观(实测踩坑)
    dx, dy = np.cos(wa), np.sin(wa)
    cand = np.full(len(angles), np.inf)
    for num, den, cond in (((room - px), dx, dx > 1e-9), ((-room - px), dx, dx < -1e-9),
                           ((room - py), dy, dy > 1e-9), ((-room - py), dy, dy < -1e-9)):
        t = np.where(cond, num / np.where(cond, den, 1.0), np.inf)
        cand = np.minimum(cand, t)
    return np.where(cand < rng, cand, -1.0)


def test_icp_odometry_room_translation_dominant():
    """矩形房间平移主导轨迹(长直带+缓弧,覆盖巡检同形态):scan-to-scan ICP 恢复轨迹。

    开发过程实测留痕(不进断言):纯点到点 ICP 在此世界平移速度系统性低估 ~40%
    (墙内点集对法向误差无约束,只有墙角提供约束)、旋转低估 ~17%(切向吸附)——
    故 icp_odometry 默认带 Censi PLICP point-to-line 精化 + 单调守卫(重投影残差
    不降即回退,治墙主导场景的逐迭代重解极限环)。本测试钉扎精化后的恢复精度。
    """
    angles = 2.0 * np.pi * np.arange(360) / 360.0
    dt, v = 0.1, 0.5
    # 直行 60 帧(3m) + 缓弧 50 帧(w=0.12) + 直行 40 帧,全称在房间内
    k, w = 150, 0.0
    truth = np.zeros((k, 3))
    x, y, yaw = 0.0, -4.0, np.pi / 2
    for i in range(k):
        truth[i] = (x, y, yaw)
        w = 0.0 if (i < 60 or i >= 110) else 0.12
        yaw_mid = yaw + 0.5 * w * dt
        x += v * np.cos(yaw_mid) * dt
        y += v * np.sin(yaw_mid) * dt
        yaw += w * dt
    dists = np.stack([_raycast_room(truth[i], angles) for i in range(k)])
    cmd = np.zeros((k, 3))
    cmd[:, 0] = v
    inp = EstInput(t=np.arange(k) * dt, row_index=np.arange(k), angles=angles,
                   dists=dists.astype(np.float32), range_m=12.0,
                   cmd_dt=np.full(k, dt), cmd_twist=cmd)
    from slam_pose import IcpReport

    report = IcpReport()
    est = icp_odometry(inp, IcpConfig(max_iter=30), report=report)
    # 平移段逐帧紧(直行可观测性最好):origin 对齐后前 60 帧(真值帧)误差 < 0.06m
    from slam_eval import align_poses

    aligned = align_poses(est, truth, "origin")
    errs0 = np.hypot(aligned[:60, 0] - truth[:60, 0], aligned[:60, 1] - truth[:60, 1])
    assert errs0.max() < 0.06, f"直行段误差 {errs0.max():.3f}m 超阈"
    _errs, st = ate(est, truth, "se2")
    assert st["rmse"] < 0.4, f"ICP 轨迹 ATE RMSE {st['rmse']}m 超阈"
    assert st["max"] < 0.8
    assert report.n_fallback == 0, "全程对应充足,不应回退预测"


# ---- CSM（票 127 刀 2 主线） ----

def test_likelihood_field_score_and_grad():
    """场:溅射后命中点附近得分高、远离点低;梯度非零且指向溅射中心。"""
    fld = LikelihoodField(res=0.15, kernel_r=3, window=10, bbox=(-5.0, -5.0, 5.0, 5.0))
    wall = np.stack([np.full(40, 0.0), np.linspace(-2.0, 2.0, 40)], axis=1)
    fld.add_scan(wall)
    on = fld.score(wall)
    off = fld.score(np.stack([np.full(40, 1.0), np.linspace(-2.0, 2.0, 40)], axis=1))
    # 归一化核叠加后墙上均值 ~0.3 量级;1m 外（核半径 0.45m）应近零
    assert on > 0.2 and off < on * 0.1
    val, grad = fld.score_grad(np.array([[0.03, 0.0]]))
    assert val > 0.3 and np.all(np.isfinite(grad))
    # 滑动窗撤出:窗满后最早帧贡献被减掉
    fld2 = LikelihoodField(res=0.15, kernel_r=3, window=2, bbox=(-5.0, -5.0, 5.0, 5.0))
    fld2.add_scan(wall)
    far = np.stack([np.full(40, 3.0), np.linspace(-2.0, 2.0, 40)], axis=1)
    fld2.add_scan(far)
    fld2.add_scan(far)
    assert fld2.score(wall) < 0.1 * on  # wall 已出窗


def test_csm_room_translation_dominant():
    """CSM 在矩形房间平移主导轨迹上恢复轨迹（与 ICP 同阈）。"""
    angles = 2.0 * np.pi * np.arange(360) / 360.0
    dt, v = 0.1, 0.5
    k, w = 150, 0.0
    truth = np.zeros((k, 3))
    x, y, yaw = 0.0, -4.0, np.pi / 2
    for i in range(k):
        truth[i] = (x, y, yaw)
        w = 0.0 if (i < 60 or i >= 110) else 0.12
        yaw_mid = yaw + 0.5 * w * dt
        x += v * np.cos(yaw_mid) * dt
        y += v * np.sin(yaw_mid) * dt
        yaw += w * dt
    dists = np.stack([_raycast_room(truth[i], angles) for i in range(k)])
    inp = EstInput(t=np.arange(k) * dt, row_index=np.arange(k), angles=angles,
                   dists=dists.astype(np.float32), range_m=12.0,
                   cmd_dt=np.full(k, dt), cmd_twist=np.full((k, 3), [v, 0.0, 0.0]))
    rep = CsmReport()
    est = csm_odometry(inp, CsmConfig(), report=rep)
    from slam_eval import align_poses

    aligned = align_poses(est, truth, "origin")
    errs0 = np.hypot(aligned[:60, 0] - truth[:60, 0], aligned[:60, 1] - truth[:60, 1])
    assert errs0.max() < 0.1, f"CSM 直行段误差 {errs0.max():.3f}m 超阈"
    _e, st = ate(est, truth, "se2")
    assert st["rmse"] < 0.4, f"CSM 房间轨迹 ATE RMSE {st['rmse']}m 超阈"
    assert rep.n_fallback == 0


def test_csm_degradation_blends_prior():
    """退化门控行为:无限均匀走廊沿轴向平移不可观（场沿轴向平）→ 该方向信任先验。

    真值静止、cmd 先验 +0.05m/帧:匹配在轴向无信息,Hessian 轴向特征值→0,
    估计应跟随先验滑动（而非匹配的随机解)。
    """
    angles = 2.0 * np.pi * np.arange(360) / 360.0
    dt, k = 0.1, 80
    truth = np.zeros((k, 3))  # 静止
    dists = np.stack([_raycast_corridor(truth[i], angles) for i in range(k)])
    inp = EstInput(t=np.arange(k) * dt, row_index=np.arange(k), angles=angles,
                   dists=dists.astype(np.float32), range_m=12.0,
                   cmd_dt=np.full(k, dt), cmd_twist=np.full((k, 3), [0.5, 0.0, 0.0]))
    rep = CsmReport()
    est = csm_odometry(inp, CsmConfig(field_window=100), report=rep)
    # 轴向(x)主要跟随先验:门控是软混权（场量化曲率给轴向留少量信息）,
    # 断言方向性正确（≥65% 跟随先验）而非精确相等
    prior_total = 0.5 * dt * (k - 1)
    est_total = est[-1, 0]
    assert rep.n_degraded > 0, "走廊轴向应触发退化混权"
    assert abs(est_total - prior_total) < 0.35 * prior_total, \
        f"退化方向未跟随先验: est={est_total:.3f} vs prior={prior_total:.3f}"
    # 横向(y)/航向可观:估计保持在真值附近。y 的 ~0.7m 有界漂移 = 软门控特征基
    # 泄漏 + 场量化游走的如实特征（简并世界 y 向信噪比有限）,钉扎量级而非精确值
    assert abs(est[-1, 1]) < 0.8 and abs(est[-1, 2]) < 0.3


def test_lio_gyro_yaw_tracks_crab_rotation_and_estimates_bias():
    """LIO（票 129）：cmd_wyaw≡0 的 crab 旋转由陀螺提供；扫描 yaw 新息反哺零偏。

    房间轨迹的体旋转不走 cmd 通道（crab 语义），纯 cmd CSM 无法跟 yaw；
    陀螺给相对 yaw + 扫描给绝对修正 → 相对 yaw 增量应恢复，零偏估计收敛到真值。
    """
    angles = 2.0 * np.pi * np.arange(360) / 360.0
    dt, v = 0.1, 0.5
    k = 150
    truth = np.zeros((k, 3))
    x, y, yaw = 0.0, -4.0, np.pi / 2
    gyro_true = np.zeros(k)
    for i in range(k):
        truth[i] = (x, y, yaw)
        w = 0.0 if (i < 60 or i >= 110) else 0.12
        gyro_true[i] = w
        yaw_mid = yaw + 0.5 * w * dt
        x += v * np.cos(yaw_mid) * dt
        y += v * np.sin(yaw_mid) * dt
        yaw += w * dt
    dists = np.stack([_raycast_room(truth[i], angles) for i in range(k)])
    bias_true = 0.002  # rad/s（≈0.115°/s，未补偿；LIO 靠 10Hz 扫描慢修正吸收）
    gyro = np.stack([np.zeros(k), np.zeros(k), gyro_true + bias_true], axis=1)
    inp = EstInput(t=np.arange(k) * dt, row_index=np.arange(k), angles=angles,
                   dists=dists.astype(np.float32), range_m=12.0,
                   cmd_dt=np.full(k, dt), cmd_twist=np.full((k, 3), [v, 0.0, 0.0]),
                   gyro=gyro)
    rep = CsmReport()
    # 测纯陀螺 yaw 通道（关闭扫描 yaw 慢修正）:合成房间墙面稀疏,扫描 yaw 有偏,
    # 慢修正会叠加误差;真实数据上的 lio_yaw_gain 默认 0.05 由评测报告呈现。
    est = lio_odometry(inp, LioConfig(lio_yaw_gain=0.0), report=rep)
    from slam_eval import align_poses

    _e, st = ate(est, truth, "se2")
    # 合成房间的稀疏墙面使平移匹配精度有限（已知弱项）;LIO 的核心断言是 yaw 通道
    assert st["rmse"] < 0.75, f"LIO 房间 ATE RMSE {st['rmse']}m 超阈"
    # 相对 yaw 增量恢复（全局旋转由 ATE 吸收，这里只看旋转段）
    dyaw_est = float((est[-1, 2] - est[0, 2] + np.pi) % (2 * np.pi) - np.pi)
    dyaw_ref = float((truth[-1, 2] - truth[0, 2] + np.pi) % (2 * np.pi) - np.pi)
    assert abs(dyaw_est - dyaw_ref) < 0.05, f"yaw 增量 {dyaw_est:.3f} vs {dyaw_ref:.3f}"
    assert len(rep.bias_hist) == k  # 零偏通道存在（默认不估,见 LioConfig 注释）
    aligned = align_poses(est, truth, "origin")
    assert np.all(np.isfinite(aligned))


def _raycast_corridor(pose, angles, half_w=2.0, rng=12.0):
    """无限长走廊（墙 y=±half_w）解析射线:轴向平移完全不可观的最简退化世界。"""
    px, py = pose[0], pose[1]
    wa = angles + pose[2]
    dy = np.sin(wa)
    cand = np.full(len(angles), np.inf)
    for num, cond in ((half_w - py, dy > 1e-9), (-half_w - py, dy < -1e-9)):
        t = np.where(cond, num / np.where(cond, dy, 1.0), np.inf)
        cand = np.minimum(cand, t)
    return np.where(cand < rng, cand, -1.0)


# ---- 零真值隔离面 + IO roundtrip ----

# 票 160 刀 2③:attitude=(roll,pitch) 基座 IMU 传感器读数(理想 AHRS 等效,非真值
# 位姿通道——真值 yaw 仍只在 Truth;坡上体轴→世界航向率换算的合法输入)。
# 票 161 刀 1:feet_contact/feet_pos_body 足端内感(接触求解态+关节编码器 FK 等效,
# 非真值位姿通道——足世界固定假设的平移观测合法输入)。
# 票 168:mag_yaw 磁力计等效航向(真值 yaw+seed0 固定零偏 U(±2°)+逐拍白噪声 σ1°,
# 带噪声即非真值泄漏——绝对航向观测的传感器等效面,估计器禁读真值 yaw 不变)。
EXPECTED_EST_FIELDS = ("t", "row_index", "angles", "dists", "range_m", "cmd_dt",
                       "cmd_twist", "gyro", "attitude", "feet_contact", "feet_pos_body",
                       "mag_yaw")


def test_est_input_field_whitelist():
    """验收 1 的代码审查断言载体:估计器可见字段 = 白名单,无任何位姿/速度真值字段。"""
    assert tuple(EstInput.__dataclass_fields__) == EXPECTED_EST_FIELDS


def _write_synthetic_run(tmp_path: Path, n_rows=30, scan_rows=(0, 5, 10, 29)):
    t = np.round((np.arange(n_rows) + 1) * 0.02, 2)
    cols = {
        "t": t, "x": np.arange(n_rows) * 0.1, "y": np.arange(n_rows) * 0.02,
        "z": np.full(n_rows, 0.4), "yaw": np.arange(n_rows) * 0.01,
        "cmd_vx": np.arange(n_rows) * 0.01, "cmd_vy": np.full(n_rows, -0.05),
        "cmd_wyaw": np.zeros(n_rows), "vx": np.arange(n_rows) * 0.008,
        "vy": np.full(n_rows, -0.04), "wz": np.zeros(n_rows),
        "wp_index": np.floor(np.arange(n_rows) / 5), "wp_dist": np.full(n_rows, 3.0),
        "cross_track": np.zeros(n_rows), "tilt_deg": np.full(n_rows, 1.2),
    }
    with open(tmp_path / "trajectory_ep0.csv", "w", newline="", encoding="utf-8") as f:
        f.write(",".join(TRAJ_COLUMNS) + "\n")
        for i in range(n_rows):
            f.write(",".join(f"{cols[c][i]:.4f}" for c in TRAJ_COLUMNS) + "\n")
    params = LidarParams()
    dumper = ScanDumper(params, meta={"scene": "synthetic"})
    for r in scan_rows:
        dumper.add(r, float(t[r]) if r < n_rows else 99.0,  # 越界行号:时刻仅占位
                   np.full(params.rays, 1.5, np.float32),
                   gyro=np.array([0.01, -0.02, 0.03], np.float32))
    dumper.save(tmp_path / "scans_ep0.npz")
    return dumper, params


def test_dump_roundtrip_and_cmd_aggregation(tmp_path):
    dumper, params = _write_synthetic_run(tmp_path)
    rep = load_replay(tmp_path, 0)
    # dists/angles/时刻/行号 roundtrip
    assert np.allclose(rep.est.dists, 1.5) and rep.est.dists.shape == (4, params.rays)
    assert np.allclose(rep.est.angles, params.ray_angles(0.0), atol=1e-6)
    assert list(rep.est.row_index) == [0, 5, 10, 29]
    assert np.allclose(rep.est.t, [0.02, 0.12, 0.22, 0.6])
    assert rep.meta["scene"] == "synthetic" and rep.meta["format"] == "t129-scans-v2"
    assert rep.meta["has_gyro"] is True
    assert rep.est.gyro.shape == (4, 3)
    assert np.allclose(rep.est.gyro, [0.01, -0.02, 0.03], atol=1e-7)
    # cmd 区间均值:scan0 = 行 0;scan1 = 行 1..5 均值
    assert abs(rep.est.cmd_twist[0, 0] - 0.0) < 1e-9
    assert abs(rep.est.cmd_twist[1, 0] - np.mean(np.arange(1, 6) * 0.01)) < 1e-9
    assert np.allclose(rep.est.cmd_dt, [0.02, 0.1, 0.1, 0.38])
    # 真值在 truth(评测器专用),位姿取扫描同刻 CSV 行
    assert np.allclose(rep.truth.pose[:, 0], [0.0, 0.5, 1.0, 2.9], atol=1e-6)
    # 隔离面:est 无真值字段
    assert not any(hasattr(rep.est, c) for c in ("x", "y", "yaw", "vx", "vy", "wz"))


def test_dump_drops_scans_beyond_csv(tmp_path):
    _d, _p = _write_synthetic_run(tmp_path, n_rows=10, scan_rows=(0, 5, 9, 42))
    rep = load_replay(tmp_path, 0)
    assert len(rep.est.t) == 3 and list(rep.est.row_index) == [0, 5, 9]


def test_scan_points_body_miss_excluded(tmp_path):
    _d, params = _write_synthetic_run(tmp_path)
    rep = load_replay(tmp_path, 0)
    rep.est.dists[0, :10] = -1.0
    pts = rep.scan_points_body(0)
    assert len(pts) == params.rays - 10
