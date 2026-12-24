# M4 平台自持训练包 · CSM 扫描匹配里程计（票 127 刀 2 主线方法）
# 方法 = survey 拍板主线:correlative scan matching 前端（Olson ICRA 2009,三层粗到细
# 穷举,免初值敏感）+ likelihood field 打分（Cartographer 式,占据核溅射平滑代价面）
# + cmd 运动先验窗（搜索窗以 cmd 增量预测为中心）+ 退化门控（Zhang ICRA 2016:
# 匹配 Hessian 3×3 特征值比,退化方向信任先验——走廊纵向/开阔地止损的唯一手段）。
# 全 numpy-only（评测 venv 无 scipy）。零真值输入:接口 = EstInput(slam_io 字段面)。
# 刀 1 发现的设计适配（票面「过程实锤」1/2）:
#   - kannonzaki 命中全部 <0.7m 近场草丛环（-0.25 层）或 2~7m 结构（+0.8 层）——
#     likelihood field 的核溅射把稀疏表面点平滑成代价面,相关性搜索利用全剖面形状,
#     比 NN-ICP 的逐点对应更抗采样噪声;
#   - cmd_wyaw≡0 与真实体旋转不符（crab 转向不走 wyaw 通道,16~30°/s）——先验窗的
#     θ 半径必须盖住真实旋转速率（默认 ±20°）,退化门控对 θ 通道按 Hessian 信息量
#     自动混权,不盲信先验;
#   - cmd 平移先验有 ~2× 超速偏差（策略欠跟踪 0.23 vs 0.5 m/s）,但逐帧重锚不累积,
#     窗半径覆盖;搜索窗半径按量程与指令域保守取值。
from dataclasses import dataclass, field
from collections import deque

import numpy as np

from slam_eval import rot_angle, se2_apply, se2_from_Rt, se2_inv, se2_mat, se2_mul
from slam_io import EstInput
from slam_pose import IcpReport, scan_points_body

_S90 = np.array([[0.0, -1.0], [1.0, 0.0]])


# ---- likelihood field（滑动窗核溅射） ----

class LikelihoodField:
    """占据点核溅射平滑代价面（Cartographer likelihood field 的滑动窗变体）。

    res 网格分辨率;kernel = 预计算高斯核（半径 kernel_r 格）;滑动窗保留近 window
    帧的溅射贡献（出窗即减,防早期漂移结构固化）。bbox 由 cmd 航位推算包络外推
    （先验超速 2× → 上界安全）。
    """

    def __init__(self, res: float = 0.15, kernel_r: int = 3, window: int = 100,
                 bbox: tuple = (0.0, 0.0, 0.0, 0.0)):
        self.res = float(res)
        self.kernel_r = int(kernel_r)
        self.window = int(window)
        xmin, ymin, xmax, ymax = bbox
        pad = 20.0
        self.x0 = xmin - pad
        self.y0 = ymin - pad
        self.nx = int(np.ceil((xmax - xmin + 2 * pad) / res)) + 1
        self.ny = int(np.ceil((ymax - ymin + 2 * pad) / res)) + 1
        self.grid = np.zeros((self.ny, self.nx), dtype=np.float32)
        # 预计算核:高斯 σ = kernel_r/2 格,边界归一
        ax = np.arange(-self.kernel_r, self.kernel_r + 1)
        xx, yy = np.meshgrid(ax, ax)
        g = np.exp(-(xx ** 2 + yy ** 2) / (2 * (self.kernel_r / 2.0) ** 2))
        self.kernel = (g / g.sum()).astype(np.float32)      # (2r+1, 2r+1)
        self.koff = np.stack([xx.ravel(), yy.ravel()], axis=1)  # (K,2) [dx,dy]
        self.kvals = self.kernel.ravel()
        self._active: deque = deque()                        # 每帧溅射的格基址 (M,2)

    def _cell(self, pts: np.ndarray) -> np.ndarray:
        return np.floor((pts - [self.x0, self.y0]) / self.res).astype(np.int64)

    def _splat_cells(self, cells: np.ndarray, sign: float) -> None:
        base = cells[:, None, :] + self.koff[None, :, :]      # (M,K,2)
        iy = base[:, :, 1].ravel()
        ix = base[:, :, 0].ravel()
        ok = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        np.add.at(self.grid, (iy[ok], ix[ok]), sign * np.tile(self.kvals, len(cells))[ok])

    def add_scan(self, pts_world: np.ndarray) -> None:
        """溅射一帧命中点;窗口满时撤出最老帧。"""
        cells = self._cell(pts_world)
        self._splat_cells(cells, +1.0)
        self._active.append(cells)
        if len(self._active) > self.window:
            self._splat_cells(self._active.popleft(), -1.0)

    def score(self, pts_world: np.ndarray) -> float:
        """点集代价 = 场值均值（双线性）。"""
        if len(pts_world) == 0:
            return 0.0
        c = (pts_world - [self.x0, self.y0]) / self.res
        ix = np.floor(c[:, 0]).astype(np.int64)
        iy = np.floor(c[:, 1]).astype(np.int64)
        fx = c[:, 0] - ix
        fy = c[:, 1] - iy
        ok = (ix >= 0) & (ix < self.nx - 1) & (iy >= 0) & (iy < self.ny - 1)
        if not ok.any():
            return 0.0
        ix, iy, fx, fy = ix[ok], iy[ok], fx[ok], fy[ok]
        v = (self.grid[iy, ix] * (1 - fx) * (1 - fy)
             + self.grid[iy, ix + 1] * fx * (1 - fy)
             + self.grid[iy + 1, ix] * (1 - fx) * fy
             + self.grid[iy + 1, ix + 1] * fx * fy)
        return float(v.mean())

    def score_grad(self, pts_world: np.ndarray) -> tuple[float, np.ndarray]:
        """代价 + 每点场梯度 (M,2)（双线性解析梯度,退化门控用）。"""
        c = (pts_world - [self.x0, self.y0]) / self.res
        ix = np.floor(c[:, 0]).astype(np.int64)
        iy = np.floor(c[:, 1]).astype(np.int64)
        fx = c[:, 0] - ix
        fy = c[:, 1] - iy
        ok = (ix >= 0) & (ix < self.nx - 1) & (iy >= 0) & (iy < self.ny - 1)
        grad = np.zeros((len(pts_world), 2), dtype=np.float64)
        if not ok.any():
            return 0.0, grad
        ix, iy, fx, fy = ix[ok], iy[ok], fx[ok], fy[ok]
        v00 = self.grid[iy, ix]
        v10 = self.grid[iy, ix + 1]
        v01 = self.grid[iy + 1, ix]
        v11 = self.grid[iy + 1, ix + 1]
        val = float((v00 * (1 - fx) * (1 - fy) + v10 * fx * (1 - fy)
                     + v01 * (1 - fx) * fy + v11 * fx * fy).mean())
        grad[ok, 0] = ((v10 - v00) * (1 - fy) + (v11 - v01) * fy) / self.res
        grad[ok, 1] = ((v01 - v00) * (1 - fx) + (v11 - v10) * fx) / self.res
        return val, grad


# ---- 配置与报告 ----

@dataclass
class CsmConfig:
    res: float = 0.15           # 场分辨率 m
    kernel_r: int = 3           # 核半径（格）
    field_window: int = 100     # 场滑动窗（帧,~10s）
    # 三层粗到细（survey:0.5m/10° → 0.05m/1°;层内 ±2 步）
    levels: tuple = ((0.5, np.deg2rad(10.0)), (0.1, np.deg2rad(2.0)),
                     (0.02, np.deg2rad(0.5)))
    steps: int = 2              # 每层每轴 ±步数 → (2s+1)^3 候选/层
    min_hits: int = 10          # 有效命中下限（不足=回退先验,诚实计数）
    degrade_ratio: float = 0.05  # 退化门控:λ_i/λ_max 低于此的方向信先验
    rot_scale: float = 6.0      # θ→平移同量纲缩放（≈量程/2,特征值可比）
    max_step_trans: float = 1.0  # 单帧匹配修正钳位 m（安全护栏）
    max_step_rot: float = 0.6   # 单帧匹配修正钳位 rad
    # 票 129 P1：激光-惯性（LIO）变体——陀螺给 yaw 预测,相关搜索只在陀螺窗内修 yaw;
    # 陀螺零偏用扫描 yaw 新息在线估计（互补滤波,仅在 yaw 可观时更新）。
    yaw_search_deg: float = 2.0   # 粗层 yaw 搜索步长（±2 步）
    trans_search_m: float = 0.3   # 粗层平移搜索步长（±2 步）
    bias_gain: float = 0.0        # yaw 零偏互补滤波增益（0=不估；票 129 首轮实测
                                  # 场景 yaw 不可观时反哺会污染 yaw,默认关闭）
    bias_clip_deg_s: float = 1.0  # 零偏估计钳位 deg/s
    yaw_obs_ratio: float = 0.1    # H_θθ / (H_xx+H_yy) 高于此值才认 yaw 可观
    max_innov_deg: float = 5.0    # 扫描 yaw 新息超此值不修正（防对称结构误匹配）
    lio_yaw_gain: float = 0.05    # LIO yaw 互补滤波增益（0=纯陀螺,1=全信扫描）
    lio_max_yaw_step: float = 0.35  # LIO 单帧总 yaw 增量钳位 rad（crab 实测 ~0.08/帧;
                                    # 不能复用 max_step_rot=3° 的扫描修正钳位,否则截断陀螺）


@dataclass
class CsmReport:
    n_fallback: int = 0            # 命中不足回退先验的帧数
    n_degraded: int = 0            # 触发退化混权的帧数
    degrade_w_hist: list = field(default_factory=list)  # 每帧平均先验权重
    bias_hist: list = field(default_factory=list)       # LIO 每帧 yaw 零偏估计 rad/s


# ---- 主估计器 ----

def _cmd_prediction(pose: np.ndarray, twist: np.ndarray, dt: float) -> np.ndarray:
    """cmd 先验预测位姿（区间中点法,与 dead_reckoning 同积分口径）。"""
    vx, vy, w = twist
    yaw_mid = pose[2] + 0.5 * w * dt
    x = pose[0] + (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
    y = pose[1] + (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
    return np.array([x, y, pose[2] + w * dt])


def _gyro_prediction(pose: np.ndarray, twist: np.ndarray, dt: float,
                     gyro_z: float, bias: float) -> np.ndarray:
    """LIO 先验：yaw 由陀螺积分（减在线零偏估计），平移仍用 cmd 体坐标积分。"""
    w = gyro_z - bias
    yaw_mid = pose[2] + 0.5 * w * dt
    vx, vy, _ = twist
    x = pose[0] + (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
    y = pose[1] + (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
    return np.array([x, y, pose[2] + w * dt])


def _lio_levels(cfg: CsmConfig) -> tuple:
    """LIO 三层搜索：yaw 窗由陀螺精度决定（±2 步），远离 ±20° 的盲搜区间。"""
    st = float(cfg.trans_search_m)
    sth = np.deg2rad(float(cfg.yaw_search_deg))
    return ((st, sth), (st / 6.0, sth / 8.0), (st / 30.0, sth / 40.0))


def _search(field: LikelihoodField, body_pts: np.ndarray, center: np.ndarray,
            step_xy: float, step_th: float, steps: int) -> tuple[np.ndarray, float]:
    """单层穷举搜索:中心 ±steps·step 的 (x,y,θ) 网格,返回最优位姿与得分。

    候选位姿 = 平移 center + R(center_yaw)·(dx,dy),朝向 center_yaw+dth;
    点云必须按**绝对朝向** center_yaw+dth 旋转（漏加 center_yaw 则评估位姿族与
    声称位姿不一致——L0 一旦选非零 dθ 即复合发散,kannonzaki 弧段实测踩坑）。
    """
    offs = np.arange(-steps, steps + 1)
    best_pose, best_s = center, -np.inf
    c, s = np.cos(center[2]), np.sin(center[2])
    for dth in offs * step_th:
        th_abs = center[2] + dth
        ct, st = np.cos(th_abs), np.sin(th_abs)
        pts_th = body_pts @ np.array([[ct, st], [-st, ct]]).T
        for dx in offs * step_xy:
            for dy in offs * step_xy:
                # 世界系平移按中心航向的机体系偏移（搜索增量在体坐标语义下更均匀）
                wx = center[0] + c * dx - s * dy
                wy = center[1] + s * dx + c * dy
                pts = pts_th + [wx, wy]
                sc = field.score(pts)
                if sc > best_s:
                    best_s = sc
                    best_pose = np.array([wx, wy, th_abs])
    return best_pose, best_s


def _gn_hessian(field: LikelihoodField, body_pts: np.ndarray, pose: np.ndarray,
                cfg: CsmConfig) -> tuple[np.ndarray, np.ndarray]:
    """位姿处场得分的三维梯度（已求和）与 GN 近似 Hessian（θ 按 rot_scale 缩放）。"""
    pts = se2_apply(se2_mat(*pose), body_pts)
    _val, grad = field.score_grad(pts)
    a, b = grad[:, 0], grad[:, 1]
    px, py = pts[:, 0], pts[:, 1]
    g3 = np.array([a.sum(), b.sum(), ((-a * py + b * px) * cfg.rot_scale).sum()])
    g_rows = np.stack([a, b, (-a * py + b * px) * cfg.rot_scale], axis=1)   # (M,3)
    H = g_rows.T @ g_rows
    return g3, H


def _polish(field: LikelihoodField, body_pts: np.ndarray, pose: np.ndarray,
            cfg: CsmConfig, iters: int = 2) -> np.ndarray:
    """粗搜后的连续精化（Cartographer 粗搜+Ceres 同构）:Newton 梯度上升 2 步,
    消除搜索格量化偏置。"""
    p = pose.copy()
    for _ in range(iters):
        g3, H = _gn_hessian(field, body_pts, p, cfg)
        if np.abs(H).max() < 1e-12:
            break
        Hs = H + np.diag(np.maximum(np.diag(H), 1e-9) * 1e-3
                         + 1e-9)  # 微阻尼防奇异
        try:
            delta = np.linalg.solve(Hs, g3)
        except np.linalg.LinAlgError:
            break
        if not np.isfinite(delta).all():
            break
        dth = float(np.clip(delta[2] / cfg.rot_scale, -cfg.max_step_rot,
                            cfg.max_step_rot))
        tn = np.hypot(delta[0], delta[1])
        if tn > cfg.max_step_trans:
            delta[0] *= cfg.max_step_trans / tn
            delta[1] *= cfg.max_step_trans / tn
        p = p + np.array([delta[0], delta[1], dth])
    return p


def _hessian_degrade(field: LikelihoodField, body_pts: np.ndarray, pose: np.ndarray,
                     cfg: CsmConfig) -> tuple[np.ndarray, np.ndarray]:
    """最优位姿处的 GN 近似 Hessian（3×3,θ 按 rot_scale 缩放）→ 特征分解。

    返回 (特征向量 (3,3) 列向量, 先验混权 w (3,)（λ_i/λ_max,低于 degrade_ratio
    的方向 w→0=信先验）)。场平/无点时返回全零 H（全先验）。
    """
    _g3, H = _gn_hessian(field, body_pts, pose, cfg)
    if not np.isfinite(H).all() or np.abs(H).max() < 1e-12:
        return np.eye(3), np.zeros(3)
    ev, evec = np.linalg.eigh(H)
    w = np.clip(ev / max(ev[-1], 1e-12) / cfg.degrade_ratio, 0.0, 1.0)
    return evec, w


def csm_odometry(inp: EstInput, cfg: CsmConfig = CsmConfig(),
                 report: CsmReport | None = None, use_gyro: bool = False) -> np.ndarray:
    """CSM 里程计:先验预测 → 三层粗到细相关搜索（likelihood field 打分）→
    退化门控混权（可观测方向信匹配,退化方向信先验）→ 滑动窗场更新。

    use_gyro=True（票 129 LIO）：yaw 先验改用陀螺积分（减在线零偏估计），搜索窗收窄；
    扫描 yaw 新息在可观时反哺零偏估计（互补滤波）。inp.gyro=None 时自动退回 cmd 先验。
    """
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    rep = report if report is not None else CsmReport()
    gyro = inp.gyro if use_gyro else None
    bias = 0.0
    levels = _lio_levels(cfg) if gyro is not None else cfg.levels
    body0 = scan_points_body(inp.dists[0], inp.angles)
    # 场 bbox = cmd 航位推算包络 ×1.5 + 量程（先验超速 → 上界安全）
    dr = np.zeros((len(inp.t), 2))
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        vx, vy, w = inp.cmd_twist[k]
        ym = yaw + 0.5 * w * dt
        x += (vx * np.cos(ym) - vy * np.sin(ym)) * dt
        y += (vx * np.sin(ym) + vy * np.cos(ym)) * dt
        yaw += w * dt
        dr[k] = (x, y)
    pad = inp.range_m + 5.0
    bbox = (min(dr[:, 0].min(), 0.0) - pad, min(dr[:, 1].min(), 0.0) - pad,
            max(dr[:, 0].max(), 0.0) + pad, max(dr[:, 1].max(), 0.0) + pad)
    fld = LikelihoodField(res=cfg.res, kernel_r=cfg.kernel_r, window=cfg.field_window,
                          bbox=bbox)
    fld.add_scan(body0)  # 首帧:体坐标=世界系（首帧位姿=原点）
    poses[0] = (0.0, 0.0, 0.0)
    if gyro is not None:
        rep.bias_hist.append(bias)
    for k in range(1, len(inp.t)):
        body_pts = scan_points_body(inp.dists[k], inp.angles)
        dt = float(inp.cmd_dt[k])
        if gyro is not None:
            prior = _gyro_prediction(poses[k - 1], inp.cmd_twist[k], dt,
                                     float(gyro[k, 2]), bias)
        else:
            prior = _cmd_prediction(poses[k - 1], inp.cmd_twist[k], dt)
        if len(body_pts) < cfg.min_hits:
            poses[k] = prior
            rep.n_fallback += 1
            rep.degrade_w_hist.append(0.0)
            if gyro is not None:
                rep.bias_hist.append(bias)
            continue
        # 三层粗到细,窗心 = 先验预测;末层后连续精化（消搜索格量化偏置）
        pose = prior
        for step_xy, step_th in levels:
            pose, _s = _search(fld, body_pts, pose, step_xy, step_th, cfg.steps)
        pose = _polish(fld, body_pts, pose, cfg)
        yaw_corr = 0.0
        # LIO 零偏观测：扫描 yaw 与陀螺先验的偏差,仅在 yaw 可观且新息小的时候反哺
        if gyro is not None:
            innov = float((pose[2] - prior[2] + np.pi) % (2 * np.pi) - np.pi)
            _g3, H = _gn_hessian(fld, body_pts, pose, cfg)
            h_trans = float(H[0, 0] + H[1, 1])
            yaw_obs = h_trans > 1e-12 and H[2, 2] / h_trans > cfg.yaw_obs_ratio
            if abs(innov) < np.deg2rad(cfg.max_innov_deg):
                if yaw_obs:
                    yaw_corr = float(np.clip(cfg.lio_yaw_gain * innov,
                                             -cfg.max_step_rot, cfg.max_step_rot))
                    bias = float(np.clip(bias - cfg.bias_gain * innov / max(dt, 1e-9),
                                         -np.deg2rad(cfg.bias_clip_deg_s),
                                         np.deg2rad(cfg.bias_clip_deg_s)))
            # 新息超阈（对称结构/误匹配）= 陀螺优先,yaw 修正归零
            pose[2] = prior[2] + yaw_corr
        # 修正量语义：CSM 既有口径 = pose-prior（残余修正）;LIO 用 pose-prev（匹配增量）
        # ——后者与 prior_inc 同量纲,门控 w=1 时最终位姿 = 匹配位姿（绝对语义正确）。
        if gyro is not None:
            d = pose - poses[k - 1]
        else:
            d = pose - prior
        d[2] = (d[2] + np.pi) % (2 * np.pi) - np.pi
        tn = np.hypot(d[0], d[1])
        scale = min(1.0, cfg.max_step_trans / max(tn, 1e-12))
        th_cl = float(np.clip(d[2], -cfg.max_step_rot, cfg.max_step_rot))
        d = np.array([d[0] * scale, d[1] * scale, th_cl])
        # 退化门控:匹配修正与先验增量在 Hessian 特征基下混权
        evec, w = _hessian_degrade(fld, body_pts, prior + d, cfg)
        prior_inc = np.array([prior[0] - poses[k - 1, 0], prior[1] - poses[k - 1, 1],
                              (prior[2] - poses[k - 1, 2] + np.pi) % (2 * np.pi) - np.pi])
        prior_inc[2] *= cfg.rot_scale
        d_sc = d.copy()
        d_sc[2] *= cfg.rot_scale
        diff = d_sc - prior_inc
        blended = prior_inc + evec @ (w * (evec.T @ diff))
        w_mean = float(np.mean(w))
        rep.degrade_w_hist.append(w_mean)
        if w_mean < 0.5:
            rep.n_degraded += 1
        if gyro is not None:
            # yaw = 陀螺增量 + 扫描修正（互补滤波;不做特征基混权——gyro 先验即 yaw 的
            # 可信来源,扫描只做慢修正;rot_scale 在 LioConfig 固定为 1 同量纲）
            blended[2] = prior_inc[2] + yaw_corr
        dx, dy, dth = blended
        dth /= cfg.rot_scale
        tn = np.hypot(dx, dy)
        if tn > cfg.max_step_trans:  # 混权后再钳位一次
            dx *= cfg.max_step_trans / tn
            dy *= cfg.max_step_trans / tn
        dth = float(np.clip(dth, -cfg.max_step_rot, cfg.max_step_rot))
        # LIO 的 dth = 陀螺增量 + 扫描慢修正;陀螺增量是物理测量,不能被扫描修正的
        # 3° 安全钳位截断（crab 44°/s → 4.4°/帧,实测截断会系统性少转）
        if gyro is not None:
            dth = float(np.clip(blended[2], -cfg.lio_max_yaw_step, cfg.lio_max_yaw_step))
        R = np.array([[np.cos(dth), -np.sin(dth)], [np.sin(dth), np.cos(dth)]])
        T = se2_mul(se2_from_Rt(R, poses[k - 1, :2] - R @ poses[k - 1, :2]
                                + np.array([dx, dy])),
                    se2_mat(*poses[k - 1]))
        T = _renorm3(T)
        poses[k] = (T[0, 2], T[1, 2], rot_angle(T[:2, :2]))
        fld.add_scan(se2_apply(se2_mat(*poses[k]), body_pts))
        if gyro is not None:
            rep.bias_hist.append(bias)
    return poses


@dataclass
class LioConfig(CsmConfig):
    """票 129 P1 激光-惯性配置：yaw 由陀螺约束,退化门控按同量纲（rot_scale=1）。"""
    rot_scale: float = 1.0
    min_hits: int = 6
    max_step_trans: float = 0.3   # 单帧平移修正钳位 m（陀螺 yaw 已约束,不需要 1m）
    max_step_rot: float = 0.052   # 单帧 yaw 修正钳位 ≈3°


def lio_odometry(inp: EstInput, cfg: LioConfig | None = None,
                 report: CsmReport | None = None) -> np.ndarray:
    """激光-惯性里程计：陀螺 yaw 先验 + 扫描平移/绝对 yaw 修正（需 inp.gyro）。"""
    return csm_odometry(inp, cfg or LioConfig(), report, use_gyro=True)


def _renorm3(T: np.ndarray) -> np.ndarray:
    R = T[:2, :2]
    U, _S, Vt = np.linalg.svd(R)
    Rp = U @ Vt
    if np.linalg.det(Rp) < 0:
        Rp = U @ np.diag([1.0, -1.0]) @ Vt
    out = np.eye(3)
    out[:2, :2] = Rp
    out[:2, 2] = T[:2, 2]
    return out
