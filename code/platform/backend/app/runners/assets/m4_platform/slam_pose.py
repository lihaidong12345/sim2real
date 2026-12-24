# M4 平台自持训练包 · 扫描位姿估计器（票 127 刀 1 基建）
# 统一接口:estimate(inp: EstInput) -> (K,3) [x,y,yaw] 世界系,首帧恒 (0,0,0)。
# 输入只有扫描极坐标 + cmd 运动先验 + 时间——真值物理隔离在 EstInput 字段面之外
# （slam_io.load_replay;字段白名单单测钉扎）。全部 numpy-only（评测 venv 无 scipy）。
# 刀 1 两基线（survey §6）:
#   dead_reckoning —— 纯 cmd 航位推算（不读扫描）:漂移参照下界。crab 律 wyaw≡0 的
#     语义如实呈现:航向估计恒=初值,横移方向锁定初航向（真机体 crab 中会缓慢转动
#     航向,该基线因此如实快速发散——这正是「无感知纯指令积分」的诚实下界）。
#   icp_odometry  —— KISS-ICP 式 ICP 里程计（Vizzo RA-L 2023 哲学:
#     恒速初值 + 自适应关联阈值 + 局部体素地图,numpy 重写不拷码;官方仅声称 3D,
#     2D 稀疏扫描风险如实入册）+ Censi PLICP point-to-line 精化（survey §1
#     「精化可选」落地为默认:纯点到点在平面墙场景有「沿墙滑动」简并——两帧墙内
#     点集对法向位姿误差无约束,合成房间实测平移速度系统性低估 ~40%;旋转还被
#     切向吸附压低 ~17%。纯 scan-to-scan 在开阔场景更被表面采样稀疏饿死——
#     kannonzaki 实测 70 命中/帧、NN 地板 0.7m 超阈值 → 94.6% 帧回退,故对局部
#     体素地图匹配=KISS-ICP 本体结构）。初值=恒速模型非 cmd 先验——cmd 先验是
#     刀 2 主线方法的增益项,基线保持纯 KISS-ICP 口径以分离两路贡献。
# 对应关系不足/退化时回退恒速预测并计数（诚实降级,不静默置信）。
from dataclasses import dataclass, field

import numpy as np

from slam_eval import (se2_apply, se2_from_Rt, se2_inv, se2_mat, se2_mul,  # noqa: E402
                       rot_angle, umeyama_se2)
from slam_io import EstInput


def scan_points_body(dists_row: np.ndarray, angles: np.ndarray) -> np.ndarray:
    """一帧扫描命中点体坐标 (M,2)（miss 剔除）。"""
    hit = dists_row > 0
    return dists_row[hit, None] * np.stack([np.cos(angles[hit]),
                                            np.sin(angles[hit])], axis=1)


# ---- 基线 1:纯 cmd 航位推算 ----

def dead_reckoning(inp: EstInput) -> np.ndarray:
    """cmd 指令积分（body 系指令 → 世界系轨迹）;区间中点法积分。"""
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        vx, vy, w = inp.cmd_twist[k]
        yaw_mid = yaw + 0.5 * w * dt
        x += (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
        y += (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


# ---- 基线 2:KISS-ICP 式 ICP 里程计 ----

@dataclass
class IcpConfig:
    max_iter: int = 20          # 单帧最大迭代
    min_corr: int = 20          # 有效对应数下限（不足=退化,回退恒速预测）
    d_init: float = 1.0         # 初始关联阈值 m
    d_min: float = 0.3          # 自适应阈值下限 m（KISS-ICP 口径:下限放足够宽保 recover,
                                # 过窄会把坏预测锁死在错误对应上）
    d_cap: float = 2.0          # 自适应阈值上限 m
    d_k: float = 3.0            # 阈值 = clip(d_k·σ, d_min, d_cap),σ=近帧残差中位数标准差
    conv_trans: float = 1e-3    # 收敛门:平移增量 m
    conv_rot: float = 1e-3      # 收敛门:旋转增量 rad
    sigma_win: int = 10         # σ 滚动窗
    map_window: int = 30        # 局部地图滑动窗（帧,~3s）——KISS-ICP 本体即对局部体素
                                # 地图匹配;纯 scan-to-scan 在开阔场景被表面采样稀疏饿死
                                # （kannonzaki 实测:70 命中/帧、~1.4m 点距、NN 地板 0.7m
                                # > 阈值 0.3m → 94.6% 帧回退,如实踩坑）
    voxel: float = 0.05         # 局部地图体素去重 m——须≪感知结构尺度:kannonzaki 实测
                                # 命中全部 <0.7m 近场（草丛环,弧向点距 ~9mm）,0.5m 体素
                                # 把整环压进 2 格 → tgt<min_corr 全体回退（如实踩坑）
    normal_radius: float = 0.6  # point-to-line 法向估计邻域半径 m
    min_neighbors: int = 4      # 法向有效最小邻点数（不足该对应退回点到点）
    linearity_max: float = 0.15 # 法向线性度门控:散布矩阵最小/最大特征值比 ≤ 此值
                                # （线状表面）才启用 point-to-line——kannonzaki 近场环
                                # 邻域各向同性,无门控时 PCA 法向不适定 → p2l 解出野值
                                # 步、姿态瞬移（实测 46m）,如实踩坑
    max_step_trans: float = 1.0  # 单迭代平移步钳位 m（安全护栏）
    max_step_rot: float = 0.5    # 单迭代旋转步钳位 rad（安全护栏）


@dataclass
class IcpReport:
    n_fallback: int = 0                  # 对应不足回退预测的帧数
    d_max_hist: list = field(default_factory=list)
    resid_hist: list = field(default_factory=list)   # 每帧收敛残差中位数


@dataclass
class ScanYawReport:
    """scan_yaw_gated 审计面(票 136-B):门控拒绝拍数/接受拍数。"""
    n_reject: int = 0
    n_accept: int = 0


def _normals_for(q_all: np.ndarray, idx: np.ndarray, radius: float,
                 min_neighbors: int, linearity_max: float = 0.15):
    """仅为被匹配的目标点（idx）估计局部法向（邻域取自全图,批量 PCA）。

    返回 (n_hat (M,2), valid (M,) bool),与 idx 对齐;法向符号任意（点到线残差对
    符号不敏感）。valid 三门:邻域点数足、散布非零退化、**线性度**（最小/最大特征
    值比 ≤ linearity_max,即邻域线状）——近场环/团簇邻域各向同性,法向不适定,
    不门控则 p2l 解出野值步（实测姿态瞬移）。
    """
    sel = q_all[idx]                                          # (M,2)
    d2 = ((sel[:, None, :] - q_all[None, :, :]) ** 2).sum(axis=2)
    w = d2 <= radius * radius
    cnt = w.sum(axis=1)
    mean = (w @ q_all) / np.maximum(cnt, 1)[:, None]
    diff = q_all[None, :, :] - mean[:, None, :]               # (M,N,2)
    sc = np.einsum("ij,ijk,ijl->ikl", w.astype(np.float64), diff, diff)
    ev, evec = np.linalg.eigh(sc)                             # 升序,批量 2×2
    normal = evec[:, :, 0]
    valid = ((cnt >= min_neighbors) & (sc[:, 1, 1] + sc[:, 0, 0] > 1e-9)
             & (ev[:, 0] <= linearity_max * np.maximum(ev[:, 1], 1e-12)))
    return normal, valid


def _voxel_dedup(pts: np.ndarray, voxel: float) -> np.ndarray:
    """体素去重（每体素留首点,np.unique 向量化）。"""
    if len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _u, first = np.unique(keys, axis=0, return_index=True)
    return pts[np.sort(first)]


_S90 = np.array([[0.0, -1.0], [1.0, 0.0]])


def icp_odometry(inp: EstInput, cfg: IcpConfig = IcpConfig(),
                 report: IcpReport | None = None) -> np.ndarray:
    """KISS-ICP 式 ICP 里程计:恒速初值 + 自适应关联阈值 + 局部体素地图（滑动窗）
    + Censi PLICP point-to-line 精化 + 单调守卫。

    局部地图 = 近 map_window 帧扫描点（估计位姿变换到世界系）体素去重——纯
    scan-to-scan 在开阔场景被表面采样稀疏饿死（实测 94.6% 帧回退,配置注释留痕）。
    point-to-line 治平面墙「沿墙滑动」简并（点到点实测平移速度系统性低估 ~40%）;
    法向只为被匹配点估计（邻域取自局部地图）。单调守卫:重投影残差不降即回退上
    一步并停（治墙主导场景逐迭代重解 NN 的极限环）。对应不足回退恒速预测并计数。
    """
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    rep = report if report is not None else IcpReport()
    d_max = cfg.d_init
    resid_win: list[float] = []
    T_prev = se2_mat(0.0, 0.0, 0.0)     # 上一帧位姿
    delta = None                        # 恒速运动增量（SE(2)）
    window: list[np.ndarray] = [scan_points_body(inp.dists[0], inp.angles)]
    for k in range(1, len(inp.t)):
        src_body = scan_points_body(inp.dists[k], inp.angles)
        T_pred = se2_mul(T_prev, delta) if delta is not None else T_prev
        src = se2_apply(T_pred, src_body)
        T_cur = T_pred
        resid_med = None
        tgt_world = _voxel_dedup(np.concatenate(window), cfg.voxel)
        if len(src) >= cfg.min_corr and len(tgt_world) >= cfg.min_corr:
            # 单调守卫:重投影残差（NN 距离中位数）不降即回退上一步并停——墙主导场景下
            # 逐迭代重解 NN 会因切向量化噪声产生极限环,单调化后收敛到残差局部极小
            resid_prev = np.inf
            src_prev, T_cur_prev = src, T_cur
            n_hat = n_valid = None
            for _ in range(cfg.max_iter):
                d2 = ((src[:, None, :] - tgt_world[None, :, :]) ** 2).sum(axis=2)
                nn = d2.argmin(axis=1)
                d = np.sqrt(d2[np.arange(len(src)), nn])
                m = d < d_max
                if m.sum() < cfg.min_corr:
                    break
                resid = float(np.median(d[m]))
                if resid >= resid_prev * (1.0 - 1e-3):
                    src, T_cur = src_prev, T_cur_prev   # 回退未改善的最后一步
                    resid_med = resid_prev if np.isfinite(resid_prev) else resid
                    break
                resid_prev = resid
                src_prev, T_cur_prev, resid_med = src.copy(), T_cur, resid
                if n_hat is None:  # 法向一次估计（匹配集随迭代微变,复用足够）
                    matched = np.unique(nn[m])
                    n_hat, n_valid = _normals_for(tgt_world, matched,
                                                  cfg.normal_radius, cfg.min_neighbors,
                                                  cfg.linearity_max)
                    row_of = np.full(len(tgt_world), -1, dtype=np.int64)
                    row_of[matched] = np.arange(len(matched))
                    valid_of = np.zeros(len(tgt_world), dtype=bool)
                    valid_of[matched] = n_valid
                sel = m & valid_of[nn]
                if sel.sum() >= cfg.min_corr:
                    p, q, nv = src[sel], tgt_world[nn[sel]], n_hat[row_of[nn[sel]]]
                    c = p.mean(axis=0)
                    a = np.column_stack([nv, np.einsum("ij,ij->i", nv, (p - c) @ _S90)])
                    b = np.einsum("ij,ij->i", nv, p - q)
                    ata = a.T @ a
                    # LM 岭阻尼:单墙匹配集下方程组对某平移方向奇异——阻尼让不可观
                    # 方向保持预测值,可观方向正常收敛
                    ata[np.diag_indices(3)] += 1e-6 * np.maximum(np.diag(ata), 1.0)
                    x = np.linalg.solve(ata, -(a.T @ b))
                    th = float(np.clip(x[2], -cfg.max_step_rot, cfg.max_step_rot))
                    tn = np.hypot(x[0], x[1])
                    scale = min(1.0, cfg.max_step_trans / max(tn, 1e-12))
                    t_step = x[:2] * scale
                    R_step = np.array([[np.cos(th), -np.sin(th)],
                                       [np.sin(th), np.cos(th)]])
                    src = (src - c) @ R_step.T + c + t_step
                    # Δ = 平移(c+t-Rc) ∘ 旋转(th):p → R(p-c)+c+t
                    T_cur = se2_mul(se2_from_Rt(R_step, c + t_step - R_step @ c),
                                    T_cur)
                    if np.hypot(t_step[0], t_step[1]) < cfg.conv_trans \
                            and abs(th) < cfg.conv_rot:
                        break
                    continue
                # point-to-line 不可用（法向退化）→ 点到点 Umeyama 步
                R, t = umeyama_se2(src[m], tgt_world[nn[m]])
                src = src @ R.T + t
                T_cur = se2_mul(se2_from_Rt(R, t), T_cur)
                if np.hypot(t[0], t[1]) < cfg.conv_trans and abs(rot_angle(R)) < cfg.conv_rot:
                    break
        if resid_med is None:
            # 对应不足/迭代未产生有效步:诚实回退恒速预测
            rep.n_fallback += 1
            resid_med = d_max
        T_cur = _renormalize(T_cur)
        poses[k] = (T_cur[0, 2], T_cur[1, 2], rot_angle(T_cur[:2, :2]))
        delta = se2_mul(se2_inv(T_prev), T_cur)
        T_prev = T_cur
        window.append(se2_apply(T_cur, src_body))
        if len(window) > cfg.map_window:
            window.pop(0)
        resid_win.append(resid_med)
        sigma = float(np.std(resid_win[-cfg.sigma_win:]))
        d_max = float(np.clip(cfg.d_k * sigma, cfg.d_min, cfg.d_cap))
        rep.d_max_hist.append(d_max)
        rep.resid_hist.append(resid_med)
    return poses


def _renormalize(T: np.ndarray) -> np.ndarray:
    """旋转块重正交化（长链 ICP 累积数值漂移防护,零成本）。"""
    R = T[:2, :2]
    U, _S, Vt = np.linalg.svd(R)
    Rp = U @ Vt
    if np.linalg.det(Rp) < 0:
        Rp = U @ np.diag([1.0, -1.0]) @ Vt
    return se2_from_Rt(Rp, T[:2, 2])


def gyro_dead_reckoning(inp: EstInput) -> np.ndarray:
    """陀螺航位推算（票 129 P1 对照基线）：cmd 平移 + gyro yaw,不做扫描匹配。

    与 dead_reckoning 的差 = 仅 yaw 通道增量（量化「yaw 信号源 = IMU」的收益）;
    gyro 缺失时退回 dead_reckoning。
    """
    if inp.gyro is None:
        return dead_reckoning(inp)
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        vx, vy, _ = inp.cmd_twist[k]
        yaw_mid = yaw + 0.5 * w * dt
        x += (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
        y += (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


def scan_yaw_gated(inp: EstInput, k_gain: float = 0.15, gate_deg: float = 8.0,
                   cfg: IcpConfig = IcpConfig(),
                   report: "ScanYawReport | None" = None) -> np.ndarray:
    """票 136-B:扫描只喂 yaw 弱观测(协方差放大=弱增益 K+一致性门控),平移恒走 cmd。

    yaw 通道 = gyro 预测 + K·(δyaw_icp − δyaw_gyro)[门控通过拍];门控 = |δyaw_icp −
    δyaw_gyro| > gate_deg → 该拍拒绝(防「扫描 yaw 把陀螺 yaw 拖坏」,134 账面证据)。
    ICP 位姿序列只取 δyaw 单自由度,平移分量弃用(B 口径);平移 = cmd 积分(与
    gyro_dead_reckoning 同规,不乘尺度)。gyro 缺失时预测通道退回 cmd wyaw。
    预注册参数(票 160 立票面冻结):K=0.15,gate=8°/拍。"""
    icp_poses = icp_odometry(inp, cfg)
    rep = report if report is not None else ScanYawReport()
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        w_pred = float(inp.gyro[k, 2]) if inp.gyro is not None else float(inp.cmd_twist[k, 2])
        dg = w_pred * dt
        di = float(icp_poses[k, 2] - icp_poses[k - 1, 2])
        gate_open = abs(di - dg) <= np.radians(gate_deg)
        d = dg + (k_gain * (di - dg) if gate_open else 0.0)
        if gate_open:
            rep.n_accept += 1
        else:
            rep.n_reject += 1
        vx, vy, _ = inp.cmd_twist[k]
        yaw_mid = yaw + 0.5 * d
        x += vx * np.cos(yaw_mid) * dt - vy * np.sin(yaw_mid) * dt
        y += vx * np.sin(yaw_mid) * dt + vy * np.cos(yaw_mid) * dt
        yaw += d
        poses[k] = (x, y, yaw)
    return poses


# 方法注册（eval_slam.py 派发;刀 2 CSM 落地后同表挂入）
METHODS = {"dead_reckoning": dead_reckoning, "gyro_dead_reckoning": gyro_dead_reckoning,
           "icp_odometry": icp_odometry, "scan_yaw_gated": scan_yaw_gated}
