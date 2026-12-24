# M4 平台自持训练包 · gyro-DR 标定件(票 159 · 票 136 A 档,棒十七)
# 三件:additive 单一来源,既有方法/默认路径零变化——
#   1) static_bias_estimate  陀螺零偏静止重标定(机制;完整环 0 静止窗=不可触发,
#      如实预注册,部署形态供真机/含静止窗数据集使用)
#   2) calibrate_cmd_scale   cmd 积分尺度离线标定工具(truth 只进标定端,产出
#      JSON 冻结;估计路径不读 truth——隔离面与 slam_io.EstInput 同规)
#   3) gyro_dead_reckoning_scaled 标定形 gyro-DR(区间中点积分器本体不动;
#      alpha=(1,1)/bias=0 时与 slam_pose.gyro_dead_reckoning 逐位一致=零变化契约,
#      pytest 钉扎)
# 票 160 增量(棒十九,additive):
#   4) body_to_world_yaw_rate       体轴→世界航向率 Euler 换算(通道语义审计件;
#      语义钉扎:CSV wz=世界航向率 ψ̇,gyro=体轴 ω,坡上横滚×俯仰率耦合项是
#      159 的 43~55°/环 锚定漂移根源)
#   5) gyro_dead_reckoning_worldrate 世界率 gyro-DR(消费 dump 新姿态通道;
#      无姿态/无 gyro 时逐级退回 scaled/cmd 口径,旧数据集零变化)
# 票 161 增量(棒二十,additive;136-C 足端 ZUPT/腿式里程计):
#   6) leg_odometry_dead_reckoning  stance 足正运动学腿式里程计 DR(主口径):
#      平移观测 = 两端点均触地足(≥2)的 R(yaw_est(k-1))r_i(k-1)−R(yaw_est(k))
#      r_i(k) 均值(足世界固定假设),无合格足拍回退 cmd 平移;yaw=gyro 不动
#   7) zupt_dead_reckoning          经典全足 ZUPT DR(对照口径):全 4 足两端点
#      触地拍平移增量置零(零速观测),其余拍 cmd 平移;yaw=gyro 不动
#      两口径缺足端通道时逐级退回 scaled(逐位=旧集零变化,pytest 钉扎)。
# 纯 numpy,评测 venv(无 scipy)直跑。
import numpy as np


def static_mask(inp, v_thresh: float = 0.05, w_thresh: float = 0.02,
                min_win: int = 3) -> np.ndarray:
    """静止区间掩码 (K,):cmd 速度 < v_thresh 且 gyro 三轴幅值全 < w_thresh,
    连续 ≥min_win 段才保留(单拍抖动不算静止)。"""
    speed = np.hypot(inp.cmd_twist[:, 0], inp.cmd_twist[:, 1])
    w_abs = np.abs(inp.gyro) if inp.gyro is not None else np.zeros((len(inp.t), 3))
    calm = (speed < v_thresh) & (w_abs.max(axis=1) < w_thresh)
    mask = np.zeros(len(inp.t), dtype=bool)
    k = 0
    while k < len(calm):
        if calm[k]:
            j = k
            while j < len(calm) and calm[j]:
                j += 1
            if (j - k) >= min_win:
                mask[k:j] = True
            k = j
        else:
            k += 1
    return mask


def static_bias_estimate(inp, v_thresh: float = 0.05, w_thresh: float = 0.02,
                         min_win: int = 3) -> dict | None:
    """静止窗零偏估计:静止区间 gyro 均值即零偏(真角速度≈0);无静止窗返回 None。

    返回 {bias (3,) rad/s, n_windows, n_intervals, total_s}。"""
    mask = static_mask(inp, v_thresh, w_thresh, min_win)
    if not mask.any():
        return None
    g = inp.gyro[mask]
    return {"bias": g.mean(axis=0), "n_windows": int(mask.sum()),
            "n_intervals": int(mask.sum()), "total_s": float(inp.cmd_dt[mask].sum())}


def calibrate_cmd_scale(rep) -> dict:
    """cmd 积分尺度离线标定(标定端工具,读 truth——只允许在标定产物生成时使用)。

    体坐标系逐_interval 最小二乘(过原点):真值位移经真值航向中点转体系 vs
    cmd 位移;α_axis = Σ(u_t·u_c)/Σ(u_c²)。α_global = 路程比。返回冻结 JSON
    载荷,估计路径只消费该产物。"""
    est, truth = rep.est, rep.truth
    p = truth.pose
    yaw = p[:, 2]
    ym = 0.5 * (yaw[:-1] + yaw[1:])
    dp = p[1:, :2] - p[:-1, :2]
    c, s = np.cos(ym), np.sin(ym)
    u_t = np.stack([c * dp[:, 0] + s * dp[:, 1], -s * dp[:, 0] + c * dp[:, 1]], axis=1)
    dt = est.cmd_dt[1:] if len(est.cmd_dt) == len(p) else est.cmd_dt[1:len(p)]
    vx = est.cmd_twist[1:len(p), 0] * dt
    vy = est.cmd_twist[1:len(p), 1] * dt
    big = (vx ** 2 + vy ** 2) > 1e-9
    ax = float((u_t[big, 0] * vx[big]).sum() / (vx[big] ** 2).sum())
    # αy 不可观守卫:unicycle 巡航 cmd_vy≡0(现役环实测恒零)→ Σvy²=0,
    # 如实返回 None 而非 NaN;估计器侧按 1.0(不缩放)消费。
    sy2 = float((vy ** 2).sum())
    ay = float((u_t[:, 1] * vy).sum() / sy2) if sy2 > 1e-9 else None
    n_cmd = float(np.hypot(vx, vy).sum())
    n_tru = float(np.hypot(u_t[:, 0], u_t[:, 1]).sum())
    return {"alpha_x": ax, "alpha_y": ay, "alpha_global": n_tru / max(n_cmd, 1e-9),
            "n_intervals": int(big.sum()), "path_cmd_m": n_cmd, "path_truth_m": n_tru}


def gyro_dead_reckoning_scaled(inp, alpha=(1.0, 1.0), bias=(0.0, 0.0, 0.0)) -> np.ndarray:
    """标定形 gyro-DR:与 slam_pose.gyro_dead_reckoning 同一区间中点积分器,
    gyro 先去零偏、cmd 平移乘冻结尺度。alpha=1/bias=0 时逐位一致(乘 1.0/减 0.0
    在 IEEE 下无操作,pytest 钉扎)。gyro 缺失时按同口径退回 cmd 积分。"""
    ax, ay = float(alpha[0]), float(alpha[1])
    bz = float(bias[2])
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    if inp.gyro is None:
        for k in range(1, len(inp.t)):
            dt = float(inp.cmd_dt[k])
            vx, vy, w = inp.cmd_twist[k]
            yaw_mid = yaw + 0.5 * w * dt
            x += (vx * ax * np.cos(yaw_mid) - vy * ay * np.sin(yaw_mid)) * dt
            y += (vx * ax * np.sin(yaw_mid) + vy * ay * np.cos(yaw_mid)) * dt
            yaw += w * dt
            poses[k] = (x, y, yaw)
        return poses
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2]) - bz
        vx = float(inp.cmd_twist[k, 0]) * ax
        vy = float(inp.cmd_twist[k, 1]) * ay
        yaw_mid = yaw + 0.5 * w * dt
        x += (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
        y += (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


def subsample_every_n(inp, n: int):
    """50Hz dump → 10Hz 口径对照(票 160 刀 2②):每 n 拍合并为一拍。

    cmd_twist/gyro = n 拍等权均值(50Hz 区间等长 ⇒ 合并均值 = 原 10Hz 落盘的
    区间均值口径,合成恒率下逐位对上=单测钉扎);cmd_dt = n 拍 cmd_dt 之和;
    row_index/t = 每 n 拍取样;dists/angles 取边界扫描行占位(DR 会计不读)。
    attitude = n 拍末行(区间末端瞬时值口径,与 worldrate 消费一致)。
    feet_contact = n 拍全称量词(整段均触地才算触地,票 161 stance 语义保守侧);
    feet_pos_body = n 拍末行(与 attitude 同口径)。
    首拍保留(时刻 0 基准);末尾不足 n 拍的残段并入最后一拍(如实记账)。"""
    K = len(inp.t)
    if n <= 1 or K <= 1:
        return inp
    idx = np.arange(0, K, n, dtype=np.int64)
    if idx[-1] != K - 1:
        idx = np.concatenate([idx, [K - 1]])  # 残段并入最后一拍
    starts = np.concatenate([[0], idx[:-1] + 1])
    counts = (idx - starts + 1).astype(np.float64)

    def _mean(arr: np.ndarray) -> np.ndarray:
        cum = np.concatenate([np.zeros((1,) + arr.shape[1:]), np.cumsum(arr, axis=0)])
        return (cum[idx + 1] - cum[starts]) / counts[:, None]

    cmd = _mean(np.asarray(inp.cmd_twist, dtype=np.float64))
    gyro = None if inp.gyro is None else _mean(np.asarray(inp.gyro, dtype=np.float64))
    att = None if getattr(inp, "attitude", None) is None else \
        np.asarray(inp.attitude, dtype=np.float64)[idx]
    fc = fxyz = None
    if getattr(inp, "feet_contact", None) is not None:
        fc_all = np.asarray(inp.feet_contact, dtype=np.float64)
        fc = np.stack([fc_all[s:e + 1].min(axis=0) for s, e in zip(starts, idx)])
        fxyz = np.asarray(inp.feet_pos_body, dtype=np.float64)[idx]
    dt = np.asarray(inp.cmd_dt, dtype=np.float64)
    dt_full = np.array([dt[s:e + 1].sum() for s, e in zip(starts, idx)])
    return type(inp)(t=np.asarray(inp.t)[idx], row_index=np.asarray(inp.row_index)[idx],
                     angles=inp.angles, dists=np.asarray(inp.dists)[idx],
                     range_m=inp.range_m, cmd_dt=dt_full, cmd_twist=cmd,
                     gyro=gyro, attitude=att, feet_contact=fc, feet_pos_body=fxyz)


# ---- 票 160 · 体轴→世界航向率换算 + 世界率 gyro-DR ------------------------------

def body_to_world_yaw_rate(gyro: np.ndarray, roll: np.ndarray,
                           pitch: np.ndarray) -> np.ndarray:
    """体轴角速度 (K,3) rad/s + 姿态 (roll φ, pitch θ)(K,2) rad → 世界航向率 ψ̇ (K,)。

    ZYX Euler 运动学:ω_y sinφ + ω_z cosφ = ψ̇ cosθ(ω_x 不进航向率),
    ⇒ ψ̇ = (gy·sinφ + gz·cosφ)/cosθ。平坦(|θ|→0)退化为 ψ̇=gz——通道语义钉扎点:
    CSV wz 列 = ψ̇(世界航向率),gyro = 体轴 ω(传感器系),坡上两者差
    gy·sinφ/cosθ 量级(159:横滚×俯仰率耦合,std 0.060 rad/s)。
    |θ| ≥ 89.5° 万向锁死区守卫:cosθ→0 除爆,如实退回 gz(不抛,落盘侧可审计)。"""
    gyro = np.asarray(gyro, dtype=np.float64)
    roll = np.asarray(roll, dtype=np.float64)
    pitch = np.asarray(pitch, dtype=np.float64)
    gz = gyro[..., 2]
    cos_t = np.cos(pitch)
    safe = np.abs(cos_t) > np.cos(np.radians(89.5))
    psi = (gyro[..., 1] * np.sin(roll) + gz * np.cos(roll)) / np.where(safe, cos_t, 1.0)
    return np.where(safe, psi, gz)


def gyro_dead_reckoning_worldrate(inp, alpha=(1.0, 1.0), bias=(0.0, 0.0, 0.0)) -> np.ndarray:
    """世界率 gyro-DR(票 160 刀 2③):yaw 通道走 body_to_world_yaw_rate(gyro+姿态),
    平移与 scaled 同一口径(区间中点积分,cmd×alpha)。姿态缺省(旧数据集)或 gyro
    缺省时逐级退回 gyro_dead_reckoning_scaled(alpha/bias 原样透传)——退回路径与
    现役口径逐位一致,旧集零变化。姿态取区间末端瞬时值(50Hz 下与区间均值差
    O(dt²),10Hz 口径如实标注)。"""
    if inp.gyro is None or getattr(inp, "attitude", None) is None:
        return gyro_dead_reckoning_scaled(inp, alpha=alpha, bias=bias)
    ax, ay = float(alpha[0]), float(alpha[1])
    bias3 = np.asarray(bias, dtype=np.float64)
    w_world = body_to_world_yaw_rate(np.asarray(inp.gyro) - bias3,
                                     inp.attitude[:, 0], inp.attitude[:, 1])
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        w = float(w_world[k])
        vx = float(inp.cmd_twist[k, 0]) * ax
        vy = float(inp.cmd_twist[k, 1]) * ay
        yaw_mid = yaw + 0.5 * w * dt
        x += (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
        y += (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


# ---- 票 161 · 136-C 足端 stance 通道估计器(主口径=腿式里程计/对照=全足 ZUPT) ----
# 预注册冻结(票 161 立票面,先于本节实现):主口径 stance 集 = 两端点均触地且
# ≥2 足(单足拍防滑移单点污染回退 cmd);对照口径 = 全 4 足两端点触地才零速;
# 平移观测替换 cmd(腿式里程计本体即平移观测源,cmd 仅无观测拍兜底);yaw=gyro
# 不动(159 A3:残差主体=cmd 平移形状误差,C 档只动平移观测源做单变量隔离)。

def _stance_mask(feet_contact: np.ndarray) -> np.ndarray:
    """足端接触 (K,4) float/bool → 逐足「区间两端点均触地」掩码 (K-1,4)。

    行 k 对应区间 [k, k+1](与 cmd_dt/增量口径一致);返回 (K-1,4) bool。"""
    c = np.asarray(feet_contact) > 0.5
    return c[:-1] & c[1:]


def leg_odometry_dead_reckoning(inp) -> np.ndarray:
    """stance 足正运动学腿式里程计 DR(票 161 主口径,136-C)。

    平移:对区间两端点均触地的足集(≥2 足)用「足世界固定」假设给出基座位移
    观测 d = mean_i[R(ŷ(k-1))r_i(k-1) − R(ŷ(k))r_i(k)](r_i=足端基座体系坐标
    xy,ŷ=估计航向=gyro 积分,yaw(k)=ŷ(k-1)+w·dt 与积分器自身航向序列一致),
    替换该拍 cmd 平移;足集 <2 拍回退 cmd 平移(与 gyro-DR 同一中点积分口径)。
    yaw 恒走 gyro(单变量隔离,136-C 只动平移观测源)。平面近似:旋转只取
    Rz(ŷ)(坡上横滚/俯仰经 r_z·sin(tilt) 进差分,恒定坡度下两端点相消、步态
    周期项零均值,残差 ≪ 拍位移;姿态面留对照口径后续票)。足端通道缺省(旧
    数据集)⇒ 逐位退回 gyro_dead_reckoning_scaled(旧集零变化);gyro 也缺省时
    同退。滑移如实进账:接触足打滑时观测被污染,无滑移检测(实现最小面)。"""
    fc = getattr(inp, "feet_contact", None)
    fxyz = getattr(inp, "feet_pos_body", None)
    if fc is None or fxyz is None or inp.gyro is None:
        return gyro_dead_reckoning_scaled(inp)
    K = len(inp.t)
    stance = _stance_mask(fc)                       # (K-1,4) 行 k-1 ↔ 区间 [k-1,k]
    r = np.asarray(fxyz, dtype=np.float64)[:, :, :2]  # (K,4,2) 足端体系 xy
    poses = np.zeros((K, 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, K):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        S = stance[k - 1]
        if int(S.sum()) >= 2:
            c1, s1 = np.cos(yaw), np.sin(yaw)             # ŷ(k-1)
            c2, s2 = np.cos(yaw + w * dt), np.sin(yaw + w * dt)  # ŷ(k)
            # 行式 R(y)r = r @ R(y)^T,R(y)^T = [[c,s],[-s,c]]
            d = ((r[k - 1][S] @ np.array([[c1, s1], [-s1, c1]])
                  - r[k][S] @ np.array([[c2, s2], [-s2, c2]])).mean(axis=0))
            dx, dy = d
        else:
            vx = float(inp.cmd_twist[k, 0])
            vy = float(inp.cmd_twist[k, 1])
            yaw_mid = yaw + 0.5 * w * dt
            dx = (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
            dy = (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        x += dx
        y += dy
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


def zupt_dead_reckoning(inp) -> np.ndarray:
    """经典全足 ZUPT DR(票 161 对照口径):全 4 足区间两端点均触地拍 ⇒ 零速观测,
    平移增量置零;其余拍 cmd 平移(与 gyro-DR 同一中点积分口径)。yaw 恒走 gyro。
    足端通道缺省(旧数据集)⇒ 逐位退回 gyro_dead_reckoning_scaled(旧集零变化)。"""
    fc = getattr(inp, "feet_contact", None)
    if fc is None or inp.gyro is None:
        return gyro_dead_reckoning_scaled(inp)
    K = len(inp.t)
    stance = _stance_mask(fc)
    poses = np.zeros((K, 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, K):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        yaw_mid = yaw + 0.5 * w * dt
        if stance[k - 1].all():
            dx = dy = 0.0                       # 零速观测:四足全 stance ⇒ 位移 0
        else:
            vx = float(inp.cmd_twist[k, 0])
            vy = float(inp.cmd_twist[k, 1])
            dx = (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
            dy = (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        x += dx
        y += dy
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


# ---- 票 165 · 滑移门控腿式里程计(163 候选②) ---------------------------------------
# 预注册冻结(票 165 立票面,先于实现/运行,2026-11-03 棒二十三):判据=与基座
# 位移一致性残差(足观测 d_i 对全 stance 集均值的偏离,单遍非鲁棒,迭代剔除留
# 复开面),门限 τ=0.01m(50Hz 拍基座位移 ~8mm 同量级,真固定足本底 mm 级以下);
# 剔除=单区间粒度无状态(无迟滞/记忆,区间级持续滑移建模留复开面);诊断门
# ρ≥1% 任一集 ⇒ 进估计器(t165a 实测 1.02/0.95/1.90% 过门);估计器门=相对
# 161 主口径三集均值降幅 ≥5%(gate_slipgate)。平面口径与 161 同面(z 向滑移经
# 姿态耦合属候选①辖域)。

def _slip_flags(inp, tau_m: float = 0.01) -> np.ndarray | None:
    """stance 足滑移标记 (K-1,4) bool(行 k-1 ↔ 区间 [k-1,k])。

    足观测 d_i = Rz(ŷ(k-1))r_i(k-1) − Rz(ŷ(k))r_i(k)(r_i=足端体系 xy,ŷ=gyro
    积分,递推与 leg_odometry_dead_reckoning 逐位同),残差 e_i = d_i − 全 stance
    集均值,‖e_i‖ > tau_m ⇒ 标记。yaw 递推与平移门控无关 ⇒ 标记可预计算(与
    估计器内联同一递推逐位一致);|S|<2 区间标记不消费(该拍本就回退 cmd),
    恒 False。缺足端/gyro 通道返回 None。"""
    fc = getattr(inp, "feet_contact", None)
    fxyz = getattr(inp, "feet_pos_body", None)
    if fc is None or fxyz is None or inp.gyro is None:
        return None
    stance = _stance_mask(fc)
    r = np.asarray(fxyz, dtype=np.float64)[:, :, :2]
    K = len(inp.t)
    flags = np.zeros((K - 1, 4), dtype=bool)
    y = 0.0
    for k in range(1, K):
        dt = float(inp.cmd_dt[k])
        y2 = y + float(inp.gyro[k, 2]) * dt           # ŷ(k),与主口径递推逐位同
        S = stance[k - 1]
        if int(S.sum()) >= 2:
            c1, s1 = np.cos(y), np.sin(y)
            c2, s2 = np.cos(y2), np.sin(y2)
            d = (r[k - 1][S] @ np.array([[c1, s1], [-s1, c1]])
                 - r[k][S] @ np.array([[c2, s2], [-s2, c2]]))
            bad = np.linalg.norm(d - d.mean(axis=0), axis=1) > tau_m
            if bad.any():
                flags[k - 1][np.where(S)[0][bad]] = True
        y = y2
    return flags


def leg_odometry_dead_reckoning_slipgate(inp, tau_m: float = 0.01) -> np.ndarray:
    """滑移门控腿式里程计 DR(票 165,163 候选②;161 主口径 + 滑移剔除)。

    同 161 主口径逐拍循环;每区间 stance 足先剔 _slip_flags 标记足,剩余 ≥2 足
    ⇒ 平移观测 = 剩余足 d_i 均值,否则(<2,含剔后不足)回退该拍 cmd 平移
    (与 scaled 中点口径同);yaw 恒走 gyro(单变量隔离,只动门控面)。无标记
    区间与 leg_odometry_dead_reckoning 逐位一致(同一 D 表达式+同一布尔选择)。
    足端/gyro 通道缺省(旧数据集)⇒ 逐位退回 gyro_dead_reckoning_scaled。"""
    flags = _slip_flags(inp, tau_m)
    if flags is None:
        return gyro_dead_reckoning_scaled(inp)
    stance = _stance_mask(inp.feet_contact)
    r = np.asarray(inp.feet_pos_body, dtype=np.float64)[:, :, :2]
    K = len(inp.t)
    poses = np.zeros((K, 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, K):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        S = stance[k - 1] & ~flags[k - 1]
        if int(S.sum()) >= 2:
            c1, s1 = np.cos(yaw), np.sin(yaw)             # ŷ(k-1)
            c2, s2 = np.cos(yaw + w * dt), np.sin(yaw + w * dt)  # ŷ(k)
            d = ((r[k - 1][S] @ np.array([[c1, s1], [-s1, c1]])
                  - r[k][S] @ np.array([[c2, s2], [-s2, c2]])).mean(axis=0))
            dx, dy = d
        else:
            vx = float(inp.cmd_twist[k, 0])
            vy = float(inp.cmd_twist[k, 1])
            yaw_mid = yaw + 0.5 * w * dt
            dx = (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
            dy = (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        x += dx
        y += dy
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


# ---- 票 166 · 全 3D 姿态面腿式里程计(163 候选①) -----------------------------------
# 预注册冻结(票 166 立票面,先于实现/运行,2026-11-03 棒二十四):唯一变化=
# 足端观测旋转面从平面 Rz(ŷ) 扩为全姿态 R=Rz(ŷ)·Ry(θ)·Rx(φ)(θ/φ=attitude
# 通道扫描时刻瞬时值,区间两端点各自;ZYX 欧拉=eval_coverage._roll_pitch 同一
# 分解约定,t160 worldrate 实证),r_i 取全 xyz;stance 集/均值/回退/yaw=gyro
# 全同 161 主口径(单变量隔离,yaw 面逐位不变)。退回级联:缺 attitude ⇒ 逐位
# 退回 161 主口径(旧集行为不变);缺足端/gyro ⇒ 逐位退回 scaled。门=vs 161
# 主口径三集均值降幅 ≥5%(gate_att3d);坡段专项=真值 |dz/ds|>0.08 描述性分账。

def _att_row(yaw: float, roll: float, pitch: float) -> np.ndarray:
    """R=Rz(yaw)Ry(pitch)Rx(roll) 的行向量转置 (3,3):p_world^T = r^T @ M。"""
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    return (Rz @ Ry @ Rx).T


def leg_odometry_dead_reckoning_att3d(inp) -> np.ndarray:
    """全 3D 姿态面腿式里程计 DR(票 166,163 候选①;161 主口径+全姿态旋转面)。

    同 161 主口径逐拍循环;观测 d_i = [R(k-1)r_i(k-1) − R(k)r_i(k)]_xy,R(k)=
    Rz(ŷ(k))Ry(θ(k))Rx(φ(k))(θ/φ=attitude 瞬时值),r_i=feet_pos_body 全 xyz
    ——消坡上 r_z·sin(tilt) 残差(平面近似只取 Rz 时该分量进差分)。stance 集
    /均值/回退 cmd/yaw=gyro 全同主口径(单变量隔离)。缺 attitude(旧数据集)
    ⇒ 逐位退回 leg_odometry_dead_reckoning;缺足端/gyro ⇒ 逐位退回 scaled。
    平姿态退化与主口径数值一致(BLAS 累加序不保证逐位,1e-12 带内)。"""
    fc = getattr(inp, "feet_contact", None)
    fxyz = getattr(inp, "feet_pos_body", None)
    if fc is None or fxyz is None or inp.gyro is None:
        return gyro_dead_reckoning_scaled(inp)
    att = getattr(inp, "attitude", None)
    if att is None:
        return leg_odometry_dead_reckoning(inp)
    stance = _stance_mask(fc)
    r = np.asarray(fxyz, dtype=np.float64)            # (K,4,3) 全 xyz
    K = len(inp.t)
    poses = np.zeros((K, 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, K):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        S = stance[k - 1]
        if int(S.sum()) >= 2:
            M1 = _att_row(yaw, float(att[k - 1, 0]), float(att[k - 1, 1]))
            M2 = _att_row(yaw + w * dt, float(att[k, 0]), float(att[k, 1]))
            d = (r[k - 1][S] @ M1 - r[k][S] @ M2).mean(axis=0)
            dx, dy = d[0], d[1]
        else:
            vx = float(inp.cmd_twist[k, 0])
            vy = float(inp.cmd_twist[k, 1])
            yaw_mid = yaw + 0.5 * w * dt
            dx = (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
            dy = (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        x += dx
        y += dy
        yaw += w * dt
        poses[k] = (x, y, yaw)
    return poses


# ---- 票 168 · 磁力计等效航向通道互补融合(yaw 面) -----------------------------------
# 预注册冻结(票 168 立票面+执行预注册,先于实现/运行,2026-11-04 棒二十六):
#   通道 mag_yaw(k)=wrap(true_yaw+b+n)(b~U(−2°,+2°) 每回合一次 seed0 固定,
#   n~N(0,1°) 逐扫描 iid;传感器等效面非真值泄漏——估计器只见合成读数);
#   融合=互补律单变量隔离(平移面=161 主口径原样,只动 yaw):先传播后校正
#   ŷ⁻(k)=ŷ(k−1)+w·dt,ŷ(k)=ŷ⁻(k)+K·wrap(mag_yaw(k)−ŷ⁻(k)),K=0.1 单值
#   预注册(禁 K 扫描调参,敏感性仅描述性);平移=161 主口径原样(stance≥2 足
#   观测旋转用校正后存储序列 ŷ;<2 足回退 cmd 保持 161 原式 yaw_mid=ŷ⁻ 中点
#   ——K=0 与主口径逐位的契约面);退回级联:缺 mag_yaw(旧集)⇒ 逐位退回
#   leg_odometry_dead_reckoning;缺足端/gyro ⇒ 逐位退回 scaled。

def _wrap_angle(a: float) -> float:
    """角度差归一 (−π,π](与 waypoint_nav._wrap 同式)。"""
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def leg_odometry_dead_reckoning_magyaw(inp, K: float = 0.1) -> np.ndarray:
    """磁力计等效航向互补融合腿式里程计 DR(票 168;161 主口径+yaw 互补校正)。

    每区间:先传播 ŷ⁻(k)=ŷ(k−1)+w·dt,再校正 ŷ(k)=ŷ⁻(k)+K·wrap(mag_yaw(k)−ŷ⁻(k))
    (mag_yaw=扫描时刻瞬时读数,区间末端对齐,attitude 同款);平移=161 主口径
    原样——stance≥2 足观测 d=mean_i[R(ŷ(k−1))r_i(k−1)−R(ŷ(k))r_i(k)] 旋转用
    校正后存储序列,<2 足回退 cmd 平移保持 161 原式 yaw_mid=ŷ⁻ 中点。缺
    mag_yaw(旧数据集)⇒ 逐位退回 leg_odometry_dead_reckoning;缺足端/gyro ⇒
    逐位退回 gyro_dead_reckoning_scaled;K=0 ⇒ 与 161 主口径逐位一致
    (0.0·wrap 无操作,pytest 钉扎)。"""
    my = getattr(inp, "mag_yaw", None)
    if my is None:
        return leg_odometry_dead_reckoning(inp)
    fc = getattr(inp, "feet_contact", None)
    fxyz = getattr(inp, "feet_pos_body", None)
    if fc is None or fxyz is None or inp.gyro is None:
        return gyro_dead_reckoning_scaled(inp)
    stance = _stance_mask(fc)
    r = np.asarray(fxyz, dtype=np.float64)[:, :, :2]
    Kmag = float(K)
    poses = np.zeros((len(inp.t), 3), dtype=np.float64)
    x = y = yaw = 0.0
    for k in range(1, len(inp.t)):
        dt = float(inp.cmd_dt[k])
        w = float(inp.gyro[k, 2])
        yaw_pred = yaw + w * dt
        yaw_new = yaw_pred + Kmag * _wrap_angle(float(my[k]) - yaw_pred)
        S = stance[k - 1]
        if int(S.sum()) >= 2:
            c1, s1 = np.cos(yaw), np.sin(yaw)                 # ŷ(k−1)(存储序列)
            c2, s2 = np.cos(yaw_new), np.sin(yaw_new)         # ŷ(k)(校正后)
            d = ((r[k - 1][S] @ np.array([[c1, s1], [-s1, c1]])
                  - r[k][S] @ np.array([[c2, s2], [-s2, c2]])).mean(axis=0))
            dx, dy = d
        else:
            vx = float(inp.cmd_twist[k, 0])
            vy = float(inp.cmd_twist[k, 1])
            yaw_mid = yaw + 0.5 * w * dt                      # 161 原式(K=0 逐位契约)
            dx = (vx * np.cos(yaw_mid) - vy * np.sin(yaw_mid)) * dt
            dy = (vx * np.sin(yaw_mid) + vy * np.cos(yaw_mid)) * dt
        x += dx
        y += dy
        yaw = yaw_new
        poses[k] = (x, y, yaw)
    return poses
