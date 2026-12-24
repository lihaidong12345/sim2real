# M4 平台自持训练包 · SLAM 评测指标（票 127 刀 1 · 评测三件 numpy 实现）
# 口径 = survey §3（evo 源码级核实后的落参数版,一律 numpy-only——评测 venv 无 scipy）:
#   ATE  双口径:主 = SE(2) 无尺度 Umeyama 对齐（手写 np.linalg.svd,det 修正
#        D=diag(1,det(U@Vt)) 防反射——共线退化输入下 numpy 可能给出反射解,必须保留）;
#        辅 = align_origin（首帧位姿对齐,呈现裸累积漂移）。RMSE+mean/median/max/std。
#   RPE  Δ ∈ 时间 {1s,10s,30s} ∪ 路程 {10m,50m,100m}（evo 不支持秒单位是官方口径;
#        路程段按参考累计里程切,±10% 容差对齐最近帧）。SE(2) 相对运动误差对全局刚体
#        变换不变,故直接在原始估计轨迹上计算,无需对齐。平移报 m 与 %,旋转 deg 与
#        deg/100m。
#   漂移-距离曲线:x = 参考累计里程,y = 对齐后逐帧 ATE;另给每 100m 分段统计（900m→9 段,
#        退化区段标注在 eval_slam 图上）。
#   建图对比 = map score（Santos SSRR 2013）:同分辨率同 SE(2) 对齐后逐格比 occupied,
#        报 precision/recall/IoU,unknown 格剔分母（比对域 = 两图均非 unknown）;
#   辅指标「相邻带同名墙线错位量」:逐 x 柱占用格最近邻 |Δy|（带距 10m 横向漂移最灵敏
#        失效信号,先于 ATE 崩——真值参照版,无真值自洽变体留刀 2/3 按需）。
from dataclasses import dataclass

import numpy as np


# ---- SE(2) 基础（列向量约定:T = [[c,-s,x],[s,c,y],[0,0,1]]） ----

def se2_mat(x: float, y: float, yaw: float) -> np.ndarray:
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def se2_from_Rt(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    """R(2,2)+t(2,) → 3×3 SE(2) 齐次矩阵（显式装配,免 np.block 深度坑）。"""
    T = np.eye(3)
    T[:2, :2] = R
    T[:2, 2] = t
    return T


def se2_inv(T: np.ndarray) -> np.ndarray:
    R = T[:2, :2]
    out = np.eye(3)
    out[:2, :2] = R.T
    out[:2, 2] = -(R.T @ T[:2, 2])
    return out


def se2_mul(A: np.ndarray, B: np.ndarray) -> np.ndarray:
    return A @ B


def se2_apply(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    """(N,2) 点集经 T 变换。"""
    return pts @ T[:2, :2].T + T[:2, 2]


def rot_angle(R: np.ndarray) -> float:
    return float(np.arctan2(R[1, 0], R[0, 0]))


def umeyama_se2(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """SE(2) 刚体对齐（无尺度）:返回 R(2,2), t(2,) 使 dst ≈ src @ R.T + t。

    H = Σ dst_c src_c^T → SVD → R = U·diag(1,det(U@Vt))·Vt。det 修正防反射:
    共线/近退化输入下最优正交解可能是反射（det=-1）,物理位姿对齐必须限真旋转。
    """
    src = np.asarray(src, dtype=np.float64)
    dst = np.asarray(dst, dtype=np.float64)
    if len(src) < 2 or src.shape != dst.shape:
        raise ValueError(f"umeyama_se2 需 ≥2 对等长点,收到 {src.shape}/{dst.shape}")
    src_c = src - src.mean(axis=0)
    dst_c = dst - dst.mean(axis=0)
    H = dst_c.T @ src_c
    U, _S, Vt = np.linalg.svd(H)
    D = np.diag([1.0, float(np.sign(np.linalg.det(U @ Vt)))])
    R = U @ D @ Vt
    t = dst.mean(axis=0) - R @ src.mean(axis=0)
    return R, t


def align_poses(est: np.ndarray, ref: np.ndarray, align: str = "se2") -> np.ndarray:
    """估计轨迹 (K,3) 对齐到参考轨迹;返回对齐后 est (K,3)。

    se2    = 全程 Umeyama（主口径,ATE 评测标准做法）;
    origin = 首帧位姿差（T = ref_0 ∘ est_0^{-1}）,呈现未优化的裸累积漂移。
    """
    est = np.asarray(est, dtype=np.float64)
    ref = np.asarray(ref, dtype=np.float64)
    if align == "se2":
        R, t = umeyama_se2(est[:, :2], ref[:, :2])
        T = se2_from_Rt(R, t)
    elif align == "origin":
        T = se2_mul(se2_mat(*ref[0]), se2_inv(se2_mat(*est[0])))
    else:
        raise ValueError(f"align ∈ {('se2', 'origin')},收到 {align}")
    xy = se2_apply(T, est[:, :2])
    yaw = est[:, 2] + rot_angle(T[:2, :2])
    return np.stack([xy[:, 0], xy[:, 1], yaw], axis=1)


def err_stats(errs: np.ndarray) -> dict:
    errs = np.asarray(errs, dtype=np.float64)
    return {"rmse": round(float(np.sqrt(np.mean(errs ** 2))), 4),
            "mean": round(float(errs.mean()), 4),
            "median": round(float(np.median(errs)), 4),
            "max": round(float(errs.max()), 4),
            "std": round(float(errs.std()), 4)}


def ate(est: np.ndarray, ref: np.ndarray, align: str = "se2") -> tuple[np.ndarray, dict]:
    """绝对位姿误差:对齐后逐帧平移误差 ‖aligned_xy - ref_xy‖ + 统计。"""
    aligned = align_poses(est, ref, align)
    errs = np.linalg.norm(aligned[:, :2] - ref[:, :2], axis=1)
    return errs, err_stats(errs)


def ate_split(est: np.ndarray, ref: np.ndarray, align: str = "se2") -> dict:
    """ATE yaw/平移分账(票 159 · 票 136 A 档;additive,不触碰 ate() 既有口径)。

    平移 = 同 ate() 主口径;yaw = 对齐后航向差 wrap(-π,π) 报 deg。"""
    aligned = align_poses(est, ref, align)
    errs = np.linalg.norm(aligned[:, :2] - ref[:, :2], axis=1)
    dyaw = np.arctan2(np.sin(aligned[:, 2] - ref[:, 2]),
                      np.cos(aligned[:, 2] - ref[:, 2]))
    return {"trans": err_stats(errs), "yaw_deg": err_stats(np.degrees(dyaw)),
            "errs_trans": errs, "errs_yaw_deg": np.degrees(dyaw)}


# ---- RPE ----

@dataclass
class RpeDelta:
    kind: str    # "time"(s) | "dist"(m)
    value: float


def cum_arclength(xy: np.ndarray) -> np.ndarray:
    """累计里程 (K,)（首点 0）。"""
    seg = np.linalg.norm(np.diff(np.asarray(xy, dtype=np.float64), axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(seg)])


def _pair_indices(t: np.ndarray, s: np.ndarray, delta: RpeDelta) -> tuple[np.ndarray, np.ndarray]:
    """RPE 帧对 (i, j):目标时刻/里程 = t_i+Δ / s_i+Δ,**对齐最近帧**（survey §3/handoff
    口径,容差 = 时间 0.11s（10Hz 一拍）/ 路程 ±10%Δ;超容差 = 轨迹末端残段,丢弃）。"""
    i = np.arange(len(t), dtype=np.int64)
    if delta.kind == "time":
        grid, target, tol = t, t + delta.value, 0.11
    elif delta.kind == "dist":
        grid, target, tol = s, s + delta.value, 0.1 * delta.value
    else:
        raise ValueError(f"delta.kind ∈ ('time','dist'),收到 {delta.kind}")
    pos = np.searchsorted(grid, target)
    lo = np.clip(pos - 1, 0, len(grid) - 1)
    hi = np.clip(pos, 0, len(grid) - 1)
    j = np.where(np.abs(grid[lo] - target) <= np.abs(grid[hi] - target), lo, hi)
    ok = (np.abs(grid[j] - target) <= tol) & (j > i)
    return i[ok], j[ok]


def _rel_motion(P: np.ndarray, i: np.ndarray, j: np.ndarray):
    """批量 SE(2) 相对运动 T_i^{-1}·T_j 的闭式分解（平移 2D + 旋转标量,免矩阵循环）。"""
    dx = P[j, 0] - P[i, 0]
    dy = P[j, 1] - P[i, 1]
    c, s = np.cos(P[i, 2]), np.sin(P[i, 2])
    return c * dx + s * dy, -s * dx + c * dy, P[j, 2] - P[i, 2]


def rpe(est: np.ndarray, ref: np.ndarray, t: np.ndarray, deltas: list[RpeDelta],
        s_ref: np.ndarray | None = None) -> dict:
    """相对位姿误差（SE(2) 相对运动对全局刚体变换不变,直接原始轨迹算,无需对齐）。

    E = A^{-1}·B,A/B = 参考/估计的段内相对运动（闭式:平移 R(-θ_A)(t_B−t_A),旋转
    θ_B−θ_A）。返回 {delta_key: {n, trans: 统计(m), trans_pct: 统计(误差/段长×100),
    rot_deg: 统计, rot_deg_per_100m: 统计}}。
    """
    est = np.asarray(est, dtype=np.float64)
    ref = np.asarray(ref, dtype=np.float64)
    # 连续化 yaw：crab 载体整圈旋转,真值 CSV 的 yaw 在 ±π 截断;估计器（LIO 陀螺积分）
    # 可能保持连续角。直接相减会在「一方跨 ±π、另一方未跨」时产生 2π 假误差
    # （票 129 实测 LIO 1s yaw RPE 2229°）。unwrap 双方后相对转角 = 真实累加角。
    est = est.copy()
    ref = ref.copy()
    est[:, 2] = np.unwrap(est[:, 2])
    ref[:, 2] = np.unwrap(ref[:, 2])
    if s_ref is None:
        s_ref = cum_arclength(ref[:, :2])
    out: dict = {}
    for d in deltas:
        i, j = _pair_indices(t, s_ref, d)
        if len(i) == 0:
            out[f"{d.kind}:{d.value}"] = {"n": 0}
            continue
        ax, ay, ar = _rel_motion(ref, i, j)
        bx, by, br = _rel_motion(est, i, j)
        c, s = np.cos(ar), np.sin(ar)
        e_trans = np.hypot(c * (bx - ax) + s * (by - ay),
                           -s * (bx - ax) + c * (by - ay))
        e_rot = np.abs(br - ar)
        seg_len = s_ref[j] - s_ref[i]
        rot100 = np.rad2deg(e_rot) / np.maximum(seg_len, 1e-9) * 100.0
        out[f"{d.kind}:{d.value}"] = {
            "n": int(len(i)),
            "trans": err_stats(e_trans),
            "trans_pct": err_stats(e_trans / np.maximum(seg_len, 1e-9) * 100.0),
            "rot_deg": err_stats(np.rad2deg(e_rot)),
            "rot_deg_per_100m": err_stats(rot100),
        }
    return out


# ---- 漂移-距离 ----

def drift_curve(est: np.ndarray, ref: np.ndarray, align: str = "se2"
                ) -> tuple[np.ndarray, np.ndarray]:
    """(s 参考累计里程 (K,), 对齐后逐帧 ATE (K,))——漂移-距离曲线数据。"""
    errs, _ = ate(est, ref, align)
    return cum_arclength(ref[:, :2]), errs


def drift_bins(s: np.ndarray, errs: np.ndarray, bin_m: float = 100.0) -> dict:
    """每 bin_m 米分段 ATE 统计（bar 图数据;bin 边界 = [0,bin_m),…）。"""
    s = np.asarray(s, dtype=np.float64)
    errs = np.asarray(errs, dtype=np.float64)
    edges = np.arange(0.0, s.max() + bin_m, bin_m)
    idx = np.clip(np.searchsorted(edges, s, side="right") - 1, 0, len(edges) - 2)
    bins = []
    for b in range(len(edges) - 1):
        m = idx == b
        if not m.any():
            continue
        bins.append({"s0": round(float(edges[b]), 1), "s1": round(float(edges[b + 1]), 1),
                     "n": int(m.sum()), **err_stats(errs[m])})
    return {"bin_m": bin_m, "bins": bins}


# ---- 建图对比 ----

def map_score(ref: np.ndarray, est: np.ndarray) -> dict:
    """map score（Santos 2013）:两图 uint8（0=unknown 1=free 2=occupied,GridMap.snapshot
    同款）逐格比 occupied。比对域 = 两图均非 unknown（unknown 剔分母）。"""
    ref = np.asarray(ref)
    est = np.asarray(est)
    if ref.shape != est.shape:
        raise ValueError(f"栅格形状须一致,收到 {ref.shape} vs {est.shape}")
    domain = (ref != 0) & (est != 0)
    ref_occ = domain & (ref == 2)
    est_occ = domain & (est == 2)
    inter = int((ref_occ & est_occ).sum())
    n_ref, n_est = int(ref_occ.sum()), int(est_occ.sum())
    union = int((ref_occ | est_occ).sum())
    return {"domain_cells": int(domain.sum()), "ref_occ": n_ref, "est_occ": n_est,
            "precision": round(inter / max(n_est, 1), 4),
            "recall": round(inter / max(n_ref, 1), 4),
            "iou": round(inter / max(union, 1), 4)}


def wallline_offset(ref_occ_xy: np.ndarray, est_occ_xy: np.ndarray,
                    column: float = 2.0) -> dict:
    """墙线错位量（辅指标）:逐 x 柱（宽 column 米）内,参考占用格到估计占用格的
    最小 |Δy|（及反向）——同柱内墙体横向错位的直接度量。返回统计 + 逐柱明细。"""
    ref = np.asarray(ref_occ_xy, dtype=np.float64).reshape(-1, 2)
    est = np.asarray(est_occ_xy, dtype=np.float64).reshape(-1, 2)
    if len(ref) == 0 or len(est) == 0:
        return {"n_columns": 0, "n_pairs": 0, "median": None, "p95": None, "rms": None}
    x_min = min(ref[:, 0].min(), est[:, 0].min())
    rc = np.floor((ref[:, 0] - x_min) / column).astype(np.int64)
    ec = np.floor((est[:, 0] - x_min) / column).astype(np.int64)
    dists: list[float] = []
    for c in np.intersect1d(np.unique(rc), np.unique(ec)):
        ry = np.sort(ref[rc == c][:, 1])
        ey = np.sort(est[ec == c][:, 1])
        for src, dst_y in ((ry, ey), (ey, ry)):
            pos = np.searchsorted(dst_y, src)
            lo = np.clip(pos - 1, 0, len(dst_y) - 1)
            hi = np.clip(pos, 0, len(dst_y) - 1)
            d = np.minimum(np.abs(dst_y[lo] - src), np.abs(dst_y[hi] - src))
            dists.append(d)
    d = np.concatenate(dists) if dists else np.zeros(0)
    return {"n_columns": int(len(np.intersect1d(np.unique(rc), np.unique(ec)))),
            "n_pairs": int(len(d)),
            "median": round(float(np.median(d)), 4),
            "p95": round(float(np.percentile(d, 95)), 4),
            "rms": round(float(np.sqrt(np.mean(d ** 2))), 4)}
