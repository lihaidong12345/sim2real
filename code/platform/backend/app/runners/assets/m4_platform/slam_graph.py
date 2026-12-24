# M4 平台自持训练包 · 离线事后配准 / SE(2) 位姿图优化（票 162 · 票 136-D,棒二十一）
# 职责:在票 161 主口径腿式里程计(leg_odometry_dead_reckoning)之上,离线叠加
#   回环检测 + SE(2) 位姿图优化,只服务出图交付物/离线回放评测,不进实时链。
#   零真值物理隔离沿用 slam_io.EstInput:估计路径只读扫描/指令/gyro/足端/时间。
# 管线(预注册冻结见票 162 立票面):
#   ① 关键帧 = 累计里程每 kf_spacing_m(0.25m)一帧,首末强制;里程计边 = 相邻关键帧
#      相对位姿(腿式里程计)。
#   ② 回环候选 = 估计位姿近邻(时间差 ≥loop_min_gap_s,距离 ≤loop_gate_m),每关键帧
#      最多 max_loops_per_kf 个、候选间时间差 ≥loop_cand_sep_s。
#   ③ 回环配准 = 候选处 ±submap_half 关键帧子图(当前位姿建 likelihood field)+ CSM
#      粗到细搜索 + GN 精化(复用 slam_csm 的场/搜索件,零真值)。
#   ④ 接受门(无真值):NN 中位残差/inlier/修正量三闸(见 GraphConfig 默认值)。
#   ⑤ 图优化 = SE(2) Gauss-Newton + LM,Huber 鲁棒核,首节点固定(规范自由度)。
#   ⑥ 全率轨迹 = 关键帧优化位姿 + 关键帧间里程计相对增量插值(保持局部一致)。
# 前置实测(票 162 数据节):本数据集为 4~5 圈小圆环(路径 49.6m,首末 1.7m),
#   回环机会充足;但 2D 单层扫描配准代价面偏平(±0.2m/±3° 与真值得分接近),
#   回环边带噪 ⇒ 鲁棒核 + 多边约束是必要项,门判如实(可负)。
# 纯 numpy,评测 venv(无 scipy)直跑。
from dataclasses import dataclass, field

import numpy as np

from slam_csm import LikelihoodField, CsmConfig, _polish, _search  # noqa: E402
from slam_dr_cal import leg_odometry_dead_reckoning  # noqa: E402
from slam_eval import cum_arclength, se2_apply, se2_inv, se2_mat, se2_mul  # noqa: E402
from slam_pose import scan_points_body  # noqa: E402


@dataclass
class GraphConfig:
    """预注册参数(票 162 立票面冻结,先于本模块实现)。"""
    kf_spacing_m: float = 0.25        # 关键帧间距(累计里程)
    loop_min_gap_s: float = 15.0      # 回环候选最小时间差(跨圈;本环单圈 ~25~29s)
    loop_gate_m: float = 3.5          # 回环候选估计距离门 m
    max_loops_per_kf: int = 2         # 每关键帧最多回环边数
    loop_cand_sep_s: float = 8.0      # 同关键帧候选之间的最小时间差 s
    submap_half: int = 1              # 候选处子图半窗(关键帧数;±1=±0.25m)
    field_res: float = 0.05           # likelihood field 分辨率 m
    field_kernel_r: int = 3           # 核半径(格)
    search_levels: tuple = ((0.4, np.deg2rad(8.0)), (0.1, np.deg2rad(2.0)),
                            (0.02, np.deg2rad(0.5)))
    search_steps: int = 4             # 每层 ±步数 → (2s+1)^3 候选/层
    polish_iters: int = 3             # 粗搜后 GN 精化步数
    gate_med_m: float = 0.08          # 接受门:配准后 NN 中位残差
    gate_inlier: float = 0.6          # 接受门:inlier 比(NN < gate_inlier_radius_m)
    gate_inlier_radius_m: float = 0.15
    gate_corr_m: float = 3.0          # 接受门:相对里程计先验的修正量上限 m
    gate_corr_deg: float = 60.0       # 接受门:修正量旋转上限 deg
    odom_sigma_t: float = 0.02        # 里程计边平移 σ m
    odom_sigma_th_deg: float = 0.3    # 里程计边旋转 σ deg
    loop_sigma_t: float = 0.2         # 回环边平移 σ m(带噪,见票面前置)
    loop_sigma_th_deg: float = 3.0    # 回环边旋转 σ deg
    # 票 167 构造性回环边 σ(票面预注册冻结,先于实现):σ_t=0.3m/σ_θ=5°
    construct_sigma_t: float = 0.3
    construct_sigma_th_deg: float = 5.0
    huber_delta: float = 3.0          # Huber 门(白化残差范数,=3σ)
    max_iters: int = 20               # LM 迭代上限
    tol: float = 1e-9                 # 相对代价改进收敛门


@dataclass
class GraphReport:
    n_keyframes: int = 0
    n_candidates: int = 0
    n_loops: int = 0
    n_rejected: int = 0
    loop_edges: list = field(default_factory=list)   # 逐边诊断(可 json 化)
    reject_reasons: dict = field(default_factory=dict)
    cost_history: list = field(default_factory=list)


# ---- 关键帧 / 插值 ---------------------------------------------------------------

def keyframe_indices(poses: np.ndarray, spacing_m: float = 0.25) -> np.ndarray:
    """按累计里程取关键帧(首末强制);poses (K,3) 世界系。"""
    poses = np.asarray(poses, dtype=np.float64)
    if len(poses) == 0:
        return np.zeros(0, dtype=np.int64)
    if len(poses) == 1:
        return np.zeros(1, dtype=np.int64)
    s = cum_arclength(poses[:, :2])
    if spacing_m <= 0:
        return np.arange(len(poses), dtype=np.int64)
    idx = [0]
    target = float(spacing_m)
    for k in range(1, len(poses)):
        if s[k] >= target:
            idx.append(k)
            target = s[k] + float(spacing_m)
    if idx[-1] != len(poses) - 1:
        idx.append(len(poses) - 1)
    return np.asarray(idx, dtype=np.int64)


def interpolate_full(inp, odom: np.ndarray, kf: np.ndarray,
                     kf_opt: np.ndarray) -> np.ndarray:
    """关键帧优化位姿 + 关键帧间里程计相对增量 → 全率轨迹 (K,3)。

    段内位姿 = T_opt[kf[a]] · (T_odom[kf[a]]^{-1} · T_odom[k]);局部增量与基线
    逐位一致,仅被关键帧位姿整体搬运。yaw 取优化位姿 + 里程计相对增量(保持基线
    连续角分支,避免矩阵反解在 ±π 处折返;零变化时逐位一致)。"""
    K = len(odom)
    out = np.zeros((K, 3), dtype=np.float64)
    for a in range(len(kf) - 1):
        i0, i1 = int(kf[a]), int(kf[a + 1])
        T_base = se2_mat(*odom[i0])
        T_base_inv = se2_inv(T_base)
        T_opt = se2_mat(*kf_opt[a])
        for k in range(i0, i1 + 1):
            T = se2_mul(T_opt, se2_mul(T_base_inv, se2_mat(*odom[k])))
            yaw = float(kf_opt[a, 2] + (odom[k, 2] - odom[i0, 2]))
            out[k] = (T[0, 2], T[1, 2], yaw)
    out[int(kf[-1])] = kf_opt[-1]      # 末帧显式落账(段内公式在端点也成立)
    return out


# ---- 回环检测 -------------------------------------------------------------------

def _wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _local_map(inp, poses: np.ndarray, kf: np.ndarray, pos: int,
               half: int) -> np.ndarray:
    """候选关键帧 pos 处 ±half 关键帧子图(世界系点;当前位姿)。"""
    nb = kf[max(0, pos - half):pos + half + 1]
    return np.concatenate([se2_apply(se2_mat(*poses[k]),
                                     scan_points_body(inp.dists[k], inp.angles))
                           for k in nb])


def _match_scan(inp, i: int, prior: np.ndarray, pts_world: np.ndarray,
                cfg: GraphConfig) -> dict | None:
    """扫描 i 对局部子图的粗到细配准(以 prior 为搜索中心);返回诊断或 None。"""
    src = scan_points_body(inp.dists[i], inp.angles)
    if len(src) < 10 or len(pts_world) < 10:
        return None
    pad = 4.0
    bbox = (float(pts_world[:, 0].min()) - pad, float(pts_world[:, 1].min()) - pad,
            float(pts_world[:, 0].max()) + pad, float(pts_world[:, 1].max()) + pad)
    fld = LikelihoodField(res=cfg.field_res, kernel_r=cfg.field_kernel_r,
                          window=10**9, bbox=bbox)
    fld.add_scan(pts_world)
    pose = np.asarray(prior, dtype=np.float64).copy()
    csm_cfg = CsmConfig()
    for step_xy, step_th in cfg.search_levels:
        pose, _score = _search(fld, src, pose, step_xy, step_th, cfg.search_steps)
    # 单调守卫:稀疏子图下 GN 精化可能因 Hessian 退化跳远,得分不升即保留粗搜解
    s_pre = fld.score(se2_apply(se2_mat(*pose), src))
    pose_p = _polish(fld, src, pose, csm_cfg, iters=cfg.polish_iters)
    if fld.score(se2_apply(se2_mat(*pose_p), src)) >= s_pre:
        pose = pose_p
    pts = se2_apply(se2_mat(*pose), src)
    d2 = ((pts[:, None, :] - pts_world[None, :, :]) ** 2).sum(axis=2)
    d = np.sqrt(d2.min(axis=1))
    return {"pose": pose, "med_m": float(np.median(d)),
            "inlier": float((d < cfg.gate_inlier_radius_m).mean()),
            "score": float(fld.score(pts)),
            "corr_m": float(np.hypot(*(pose[:2] - prior[:2]))),
            "corr_deg": float(np.degrees(_wrap(pose[2] - prior[2])))}


def detect_loops(inp, poses: np.ndarray, kf: np.ndarray,
                 cfg: GraphConfig = GraphConfig(),
                 report: GraphReport | None = None) -> list[dict]:
    """回环候选 + 配准 + 无真值接受门;返回边 [{i, j, T_ij, med_m, inlier, ...}]。

    i/j = 关键帧在全率轨迹中的行号;T_ij = 位姿 j 在 i 系下的实测相对位姿
    (3×3 SE(2))。拒绝原因逐类计数(如实降级,不静默)。"""
    rep = report if report is not None else GraphReport()
    poses = np.asarray(poses, dtype=np.float64)
    t = np.asarray(inp.t, dtype=np.float64)
    kf_pose = poses[kf]
    edges: list[dict] = []
    for oi, i in enumerate(kf):
        if oi < 2:
            continue
        d = np.hypot(kf_pose[:, 0] - kf_pose[oi, 0], kf_pose[:, 1] - kf_pose[oi, 1])
        gap = t[i] - t[kf]
        cand = np.where(gap >= cfg.loop_min_gap_s)[0]
        if len(cand) == 0:
            continue
        cand = cand[np.argsort(d[cand])]
        chosen: list[int] = []
        for o in cand:
            if d[o] > cfg.loop_gate_m:
                break
            if len(chosen) >= cfg.max_loops_per_kf:
                break
            if any(abs(t[kf[o]] - t[kf[c]]) < cfg.loop_cand_sep_s for c in chosen):
                continue
            chosen.append(int(o))
        for o in chosen:
            j = int(kf[o])
            rep.n_candidates += 1
            prior = poses[i]
            pts = _local_map(inp, poses, kf, o, cfg.submap_half)
            m = _match_scan(inp, i, prior, pts, cfg)
            if m is None:
                rep.n_rejected += 1
                rep.reject_reasons["no_scan"] = rep.reject_reasons.get("no_scan", 0) + 1
                continue
            reasons = []
            if m["med_m"] > cfg.gate_med_m:
                reasons.append("med")
            if m["inlier"] < cfg.gate_inlier:
                reasons.append("inlier")
            if m["corr_m"] > cfg.gate_corr_m or abs(m["corr_deg"]) > cfg.gate_corr_deg:
                reasons.append("corr")
            if reasons:
                rep.n_rejected += 1
                for r in reasons:
                    rep.reject_reasons[r] = rep.reject_reasons.get(r, 0) + 1
                continue
            T_ij = se2_mul(se2_inv(se2_mat(*poses[i])), se2_mat(*m["pose"]))
            edges.append({"i": int(i), "j": j, "T_ij": T_ij,
                          "med_m": m["med_m"], "inlier": m["inlier"],
                          "corr_m": m["corr_m"], "corr_deg": m["corr_deg"],
                          "score": m["score"], "gap_s": float(t[i] - t[j])})
            rep.n_loops += 1
    rep.loop_edges = [{k: (v.tolist() if isinstance(v, np.ndarray) else v)
                       for k, v in e.items()} for e in edges]
    return edges


# ---- SE(2) 位姿图优化 ------------------------------------------------------------

def _edge_residual(pi, pj, T_meas):
    """e = [R_ij^T(R_i^T(t_j−t_i) − t_ij), wrap(θ_j−θ_i−θ_ij)](3,)。"""
    c, s = np.cos(pi[2]), np.sin(pi[2])
    dx, dy = pj[0] - pi[0], pj[1] - pi[1]
    u = np.array([c * dx + s * dy, -s * dx + c * dy])
    Rm = T_meas[:2, :2]
    e_t = Rm.T @ (u - T_meas[:2, 2])
    e_th = _wrap(pj[2] - pi[2] - np.arctan2(Rm[1, 0], Rm[0, 0]))
    return np.array([e_t[0], e_t[1], e_th])


def _edge_jac(pi, pj, T_meas):
    """∂e/∂(t_i,θ_i,t_j,θ_j) (3,6);与 _edge_residual 同一参数化。"""
    c, s = np.cos(pi[2]), np.sin(pi[2])
    dx, dy = pj[0] - pi[0], pj[1] - pi[1]
    RmT = T_meas[:2, :2].T
    A = RmT @ np.array([[c, s], [-s, c]])
    du_dth = np.array([-s * dx + c * dy, -c * dx - s * dy])
    J = np.zeros((3, 6))
    J[:2, 0:2] = -A
    J[:2, 2] = RmT @ du_dth
    J[:2, 3:5] = A
    J[2, 2] = -1.0
    J[2, 5] = 1.0
    return J


def _assemble(poses, edges, cfg):
    """LM 正规方程:H (3(N−1))²/b + 代价;首节点固定。"""
    N = len(poses)
    nv = 3 * (N - 1)
    H = np.zeros((nv, nv), dtype=np.float64)
    b = np.zeros(nv, dtype=np.float64)
    cost = 0.0
    for e in edges:
        i, j = e["i"], e["j"]
        pi, pj = poses[i], poses[j]
        r = _edge_residual(pi, pj, e["T_ij"])
        J = _edge_jac(pi, pj, e["T_ij"])
        w = e["w"]                       # (3,) 信息对角
        rw = r * np.sqrt(w)
        s = float(np.linalg.norm(rw))
        if s <= cfg.huber_delta:
            rho, w_rob = 0.5 * s * s, 1.0
        else:
            rho = cfg.huber_delta * (s - 0.5 * cfg.huber_delta)
            w_rob = cfg.huber_delta / s
        cost += rho
        W = w * w_rob
        Jw = J * np.sqrt(W)[:, None]
        H_blk = Jw.T @ Jw
        b_blk = Jw.T @ (np.sqrt(W) * r)
        # 节点 i/j 的变量下标(节点 0 固定 → 无变量)
        ii = slice(3 * (i - 1), 3 * (i - 1) + 3) if i > 0 else None
        jj = slice(3 * (j - 1), 3 * (j - 1) + 3) if j > 0 else None
        if ii is not None and jj is not None:
            H[ii, ii] += H_blk[0:3, 0:3]
            H[ii, jj] += H_blk[0:3, 3:6]
            H[jj, ii] += H_blk[3:6, 0:3]
            H[jj, jj] += H_blk[3:6, 3:6]
            b[ii] += b_blk[0:3]
            b[jj] += b_blk[3:6]
        elif ii is not None:
            H[ii, ii] += H_blk[0:3, 0:3]
            b[ii] += b_blk[0:3]
        elif jj is not None:
            H[jj, jj] += H_blk[3:6, 3:6]
            b[jj] += b_blk[3:6]
    return H, b, cost


def _make_edges(poses_kf, kf, loops, cfg):
    """里程计边 + 回环边统一为 {i,j,T_ij,w};i/j = 关键帧节点下标。

    票 167:带 "constructive" 标记的边用 construct σ(计划拓扑先验边),
    其余(162 扫描匹配回环)用 loop σ——162 路径不标 ⇒ 逐位不变。"""
    node_of = {int(k): a for a, k in enumerate(kf)}
    w_odom = np.array([1.0 / cfg.odom_sigma_t ** 2, 1.0 / cfg.odom_sigma_t ** 2,
                       1.0 / np.deg2rad(cfg.odom_sigma_th_deg) ** 2])
    w_loop = np.array([1.0 / cfg.loop_sigma_t ** 2, 1.0 / cfg.loop_sigma_t ** 2,
                       1.0 / np.deg2rad(cfg.loop_sigma_th_deg) ** 2])
    w_const = np.array([1.0 / cfg.construct_sigma_t ** 2, 1.0 / cfg.construct_sigma_t ** 2,
                        1.0 / np.deg2rad(cfg.construct_sigma_th_deg) ** 2])
    edges = []
    for a in range(len(poses_kf) - 1):
        T = se2_mul(se2_inv(se2_mat(*poses_kf[a])), se2_mat(*poses_kf[a + 1]))
        edges.append({"i": a, "j": a + 1, "T_ij": T, "w": w_odom})
    for e in loops:
        edges.append({"i": node_of[e["i"]], "j": node_of[e["j"]],
                      "T_ij": e["T_ij"], "w": w_const if e.get("constructive") else w_loop})
    return edges


def optimize_pose_graph(poses_kf: np.ndarray, loops: list[dict],
                        cfg: GraphConfig = GraphConfig(),
                        report: GraphReport | None = None,
                        kf: np.ndarray | None = None) -> np.ndarray:
    """LM 求解 SE(2) 位姿图;无回环边时返回输入位姿(零变化契约,pytest 钉扎)。

    kf = 关键帧在全率轨迹中的行号(回环边的 i/j 用全率行号标识);缺省=节点序号。"""
    rep = report if report is not None else GraphReport()
    poses = np.asarray(poses_kf, dtype=np.float64).copy()
    if len(poses) < 2:
        return poses
    kf = np.arange(len(poses), dtype=np.int64) if kf is None else np.asarray(kf)
    edges = _make_edges(poses, kf, loops, cfg)
    lam = 1e-3
    cost = None
    for _ in range(cfg.max_iters):
        H, b, cost = _assemble(poses, edges, cfg)
        rep.cost_history.append(float(cost))
        if np.abs(b).max() < 1e-12:
            break
        diag = np.maximum(np.diag(H), 1e-9)
        improved = False
        for _try in range(6):
            Hs = H + np.diag(lam * diag + 1e-12)
            try:
                dx = np.linalg.solve(Hs, -b)
            except np.linalg.LinAlgError:
                lam *= 10.0
                continue
            if not np.isfinite(dx).all():
                lam *= 10.0
                continue
            trial = poses.copy()
            trial[1:] += dx.reshape(-1, 3)
            _H2, _b2, cost2 = _assemble(trial, edges, cfg)
            if cost2 < cost:
                rel = (cost - cost2) / max(cost, 1e-12)
                poses = trial
                lam = max(lam / 3.0, 1e-9)
                improved = True
                if rel < cfg.tol:
                    return poses
                break
            lam *= 10.0
        if not improved:
            break
    return poses


# ---- 主入口 ----------------------------------------------------------------------

def pose_graph_slam(inp, odom_poses: np.ndarray | None = None,
                    cfg: GraphConfig = GraphConfig(),
                    report: GraphReport | None = None) -> np.ndarray:
    """离线回环 + 位姿图优化 → 全率轨迹 (K,3)。

    基线=leg_odometry_dead_reckoning(票 161 主口径);无回环边/无扫描/关键帧 <2 时
    逐位返回基线(零变化契约)。不读 truth(EstInput 字段面同规)。"""
    rep = report if report is not None else GraphReport()
    odom = (leg_odometry_dead_reckoning(inp) if odom_poses is None
            else np.asarray(odom_poses, dtype=np.float64))
    kf = keyframe_indices(odom, cfg.kf_spacing_m)
    rep.n_keyframes = int(len(kf))
    if len(kf) < 2:
        return odom.copy()
    loops = detect_loops(inp, odom, kf, cfg, rep)
    if not loops:
        return odom.copy()
    kf_opt = optimize_pose_graph(odom[kf], loops, cfg, rep, kf=kf)
    return interpolate_full(inp, odom, kf, kf_opt)


# ---- 票 167 · 构造性回环先验(计划拓扑边,非真值非检测) -----------------------------
# 预注册冻结(票 167 立票面+执行预注册,先于实现/运行,2026-11-04 棒二十六):
#   边源 = 计划拓扑(巡检路线 = 合法任务输入,与航点控制器同一来源;禁真值筛边);
#   环周期 p = 最小 p>0 使 wps[m]≈wps[m+p](纯计划面;无周期 ⇒ 零边 ⇒ 逐位基线);
#   相位钟 = 161 主口径里程计弧长 s(k),全局尺度 g = s(末帧)/计划弧长 a_39,
#   锚点 a'_m = a_m·g——恒等边只需跨圈相位一致性,相位→航点绝对映射不进测量;
#   每计划点配最近关键帧(162 同款 0.25m),跨圈对 (m, m+p·k) k≥1 每对一边全收;
#   测量 = 恒等 T_ij = I(同 ring 航点同通行方向),σ 冻结 = 票面 0.3m/5°,
#   Huber/LM 沿用 162 惯例;里程计边与 162 逐位同(w_odom 不变)。

def detect_ring_period(plan_wps: np.ndarray, tol: float = 1e-6) -> int:
    """计划点列的最小环周期 p(wps[m]≈wps[m+p] 对全部可行 m;单程计划返回 0)。"""
    w = np.asarray(plan_wps, dtype=np.float64)
    n = len(w)
    for p in range(1, n):
        if n % p != 0:
            continue
        if np.allclose(w, np.roll(w, -p, axis=0), atol=tol):
            return p
    return 0


def constructive_loop_edges(odom: np.ndarray, kf: np.ndarray,
                            plan_wps: np.ndarray, spawn_xy,
                            cfg: GraphConfig = GraphConfig(),
                            report: GraphReport | None = None) -> list[dict]:
    """计划拓扑构造性回环边(票 167;非真值、非扫描检测)。

    plan_wps (M,2) = 执行序计划点(展开圈次,coverage_patrol 同形);spawn_xy (2,)
    = 出发点(计划 spawn_enu)。返回边列表:i/j = 关键帧全率行号,T_ij = 恒等
    (3×3),w = construct 信息对角,附 "constructive":True + gap_s/计划点对
    诊断(可 json 化)。无环周期/关键帧 <2 ⇒ [](零变化契约)。"""
    rep = report if report is not None else GraphReport()
    odom = np.asarray(odom, dtype=np.float64)
    w = np.asarray(plan_wps, dtype=np.float64)
    p = detect_ring_period(w)
    if p == 0 or len(kf) < 2:
        return []
    n = len(w)
    spawn = np.asarray(spawn_xy, dtype=np.float64).reshape(2)
    d = np.zeros(n)
    d[0] = float(np.hypot(*(w[0] - spawn)))
    d[1:] = np.hypot(*np.diff(w, axis=0).T)
    a = np.cumsum(d)                                   # 计划累计弧长 a_m
    s = cum_arclength(odom[:, :2])                     # 里程计弧长(相位钟)
    g = s[-1] / a[-1] if a[-1] > 1e-9 else 1.0
    a_tag = a * g
    s_kf = s[kf]
    idx = np.abs(s_kf[None, :] - a_tag[:, None]).argmin(axis=1)
    anchor = kf[idx]                                   # 每计划点的锚关键帧(全率行号)
    edges = []
    for m in range(n - p):
        for j in range(m + p, n, p):
            i_row, j_row = int(anchor[m]), int(anchor[j])
            if i_row == j_row:
                continue
            edges.append({"i": i_row, "j": j_row, "T_ij": np.eye(3),
                          "w": np.array([1.0 / cfg.construct_sigma_t ** 2,
                                         1.0 / cfg.construct_sigma_t ** 2,
                                         1.0 / np.deg2rad(cfg.construct_sigma_th_deg) ** 2]),
                          "constructive": True,
                          "m_plan": int(m), "j_plan": int(j),
                          "ring_wp": int(m % p), "lap_gap": int((j - m) // p)})
    rep.n_keyframes = int(len(kf))
    rep.n_candidates = len(edges)
    rep.n_loops = len(edges)
    rep.loop_edges = [{"i": e["i"], "j": e["j"], "ring_wp": e["ring_wp"],
                       "lap_gap": e["lap_gap"], "m_plan": e["m_plan"],
                       "j_plan": e["j_plan"]} for e in edges]
    return edges


def pose_graph_constructive(inp, plan_wps: np.ndarray, spawn_xy,
                            odom_poses: np.ndarray | None = None,
                            cfg: GraphConfig = GraphConfig(),
                            report: GraphReport | None = None) -> np.ndarray:
    """构造性回环先验图优化(票 167)→ 全率轨迹 (K,3)。

    基线=161 主口径 leg-DR;处理=里程计边 + 计划拓扑恒等回环边 → SE(2) LM
    (无扫描匹配/无 detect_loops——「先验替代检测」单变量隔离)。计划无环周期/
    零边/关键帧 <2 ⇒ 逐位返回基线(零变化契约)。不读 truth。"""
    rep = report if report is not None else GraphReport()
    odom = (leg_odometry_dead_reckoning(inp) if odom_poses is None
            else np.asarray(odom_poses, dtype=np.float64))
    kf = keyframe_indices(odom, cfg.kf_spacing_m)
    if len(kf) < 2:
        return odom.copy()
    edges = constructive_loop_edges(odom, kf, plan_wps, spawn_xy, cfg, rep)
    if not edges:
        return odom.copy()
    kf_opt = optimize_pose_graph(odom[kf], edges, cfg, rep, kf=kf)
    return interpolate_full(inp, odom, kf, kf_opt)
