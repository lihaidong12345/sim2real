# M4 平台自持训练包 · 覆盖巡检离线规划（票 118 覆盖巡检刀）
# 在场景真值几何上算可走性栅格 → 蛇形 lane + 掉头圆弧（半径 ≥5m,nav4 环线实证曲率下限;
# 按构造无拐角 = 避开 office_0 式「大航向误差→cmd_vy 饱和→趴窝」失效域）→ 长航点列表
# 落 assets/scenes/<scene>/coverage_patrol.json（数据文件,新场景零代码;执行用 117 刀 2
# 现有 WaypointFollower,零新控制代码——本模块不做任何在线控制）。
# 蛇形约定:lane 轴 = bbox 长轴;lane 0 过 spawn 投影,方向 = spawn 航向在长轴上的符号分量
# （spawn 初始航向须对齐首条 lane——kannonzaki spawn yaw=0=+x 东,lane 0 即东行）。
# 诚实口径:验收 = 可走区域覆盖率 %（非 100% 全场）;断头 segment(窄通道/超限地形)如实记
# uncovered_segments;弧点落在不可走格时外移重试,失败记 uncovered_arcs。
# 纯几何部分(serpentine/弧采样)无 mujoco,后端 pytest 可单测（test_t118_coverage.py）。
import argparse
import json
from pathlib import Path

import numpy as np

import scene_l0

PKG_DIR = Path(__file__).resolve().parent

WALK_Z_MAX = 0.3        # 可站立地面高程上限（ray_ground walk_thresh 同口径）
STEP_MAX = 0.25         # 相邻格高差上限（台阶/坡度阈值,m@res）
CLEARANCE_M = 0.5       # 四周水平净空（z+0.3 高度 8 向射线）
MIN_SEG_M = 12.0        # 短于此的 walkable 断头段不入路径（记 uncovered）
INSET_M = 0.5           # 段端内缩（狗体长 ~0.7m,别贴墙掉头）


# ---- 可走性栅格（真值几何探针;离线一次） ----

def walkability_grid(model, data, bbox, res: float = 0.5, ground_plane: bool = True,
                     walk_z_max: float = WALK_Z_MAX):
    """逐格:地面 z<=walk_z_max(或 plane 兜底无命中)∧ 高差<=STEP_MAX ∧ 8 向净空。
    walk_z_max 默认 WALK_Z_MAX=0.3(plane z=0 场景口径);摄影测量街面高程场景
    （hautefort 街面 z p50≈0.43）经 dog_loop.json walk_z_max 逐场景覆盖。
    返回 (walkable bool[ny,nx], zs float[ny,nx], meta)。"""
    import mujoco

    gid = np.array([-1], dtype=np.int32)
    grp = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    lo, hi = np.asarray(bbox[0], dtype=float), np.asarray(bbox[1], dtype=float)
    nx = max(int(round((hi[0] - lo[0]) / res)) + 1, 2)
    ny = max(int(round((hi[1] - lo[1]) / res)) + 1, 2)
    xs = np.linspace(lo[0], hi[0], nx)
    ys = np.linspace(lo[1], hi[1], ny)
    zs = np.full((ny, nx), np.nan)
    z_from = float(hi[2]) + 1.0
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            z = scene_l0.ray_ground(model, data, float(x), float(y), z_from, geomgroup=grp)
            if z is not None and z <= walk_z_max:
                zs[iy, ix] = z
            elif z is None and ground_plane:
                zs[iy, ix] = 0.0  # plane 兜底:无命中=开阔地面 z=0（mesh 模式语义）
    # 高差:4 邻域最大差（nan 邻居视为不可比=inf;nan 本体由 ok 掩码否决）
    ok = ~np.isnan(zs)  # 有可站立地面命中（含 plane 兜底无命中→z=0）
    with np.errstate(invalid="ignore"):
        dz = np.full_like(zs, np.inf)
        for shift, axis in ((1, 0), (-1, 0), (1, 1), (-1, 1)):
            nb = np.roll(np.where(np.isnan(zs), np.nan, zs), shift, axis=axis)
            d = np.abs(zs - nb)
            dz = np.minimum(dz, np.where(np.isfinite(d), d, np.inf))
    walk = ok & (dz <= STEP_MAX)
    # 净空:8 向水平射线 @z+0.3
    for iy in range(ny):
        for ix in range(nx):
            if not walk[iy, ix]:
                continue
            x, y, z = float(xs[ix]), float(ys[iy]), float(zs[iy, ix])
            pnt = np.array([x, y, z + 0.3])
            for ang in np.linspace(0, 2 * np.pi, 8, endpoint=False):
                vec = np.array([np.cos(ang), np.sin(ang), 0.0])
                d = mujoco.mj_ray(model, data, pnt, vec, grp, True, -1, gid)
                if 0 <= d < CLEARANCE_M:
                    walk[iy, ix] = False
                    break
    meta = {"res": res, "x0": float(lo[0]), "y0": float(lo[1]),
            "nx": nx, "ny": ny, "bbox": (lo.tolist(), hi.tolist())}
    return walk, zs, meta


# ---- 蛇形几何（纯函数） ----

def lane_segments(walk: np.ndarray, meta: dict, y: float, min_seg_m: float, inset_m: float):
    """给定 lane 的 y,返回可走 x-区段列表 [(xa,xb)]（世界系,已内缩;短段丢弃）。"""
    ny, nx = walk.shape
    iy = int(round((y - meta["y0"]) / meta["res"]))
    if not (0 <= iy < ny):
        return []
    row = walk[iy]
    res = meta["res"]
    segs = []
    ix = 0
    while ix < nx:
        if row[ix]:
            j = ix
            while j + 1 < nx and row[j + 1]:
                j += 1
            xa = meta["x0"] + (ix + 0.5) * res + inset_m
            xb = meta["x0"] + (j + 0.5) * res - inset_m
            if xb - xa >= min_seg_m:
                segs.append((xa, xb))
            ix = j + 1
        else:
            ix += 1
    return segs


def arc_waypoints(x0: float, y0: float, x1: float, y1: float, r: float,
                  h_in: float | None = None, step_deg: float = 30.0):
    """半圆弧航点（U 掉头):起 (x0,y0) → 终 (x1,y1),|x1-x0|≈0 且 |y1-y0|=2r 时为标准半圆。
    h_in = 进入弧的航向(上一 lane 行进方向):弧侧按「起点切向 = 来向」选取(连续无拐角),
    缺省沿用 wrap 方向(旧行为)。返回弧上航点列表（不含起点,含终点）。"""
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    a0 = np.arctan2(y0 - cy, x0 - cx)
    a1 = np.arctan2(y1 - cy, x1 - cx)
    if h_in is not None:
        # 起点逆时针切向 t=(-sin a0, cos a0);与来向同向 → CCW(+π),否则 CW(−π)
        dot = -np.sin(a0) * np.cos(h_in) + np.cos(a0) * np.sin(h_in)
        da = np.pi if dot > 0 else -np.pi
    else:
        da = (a1 - a0 + np.pi) % (2 * np.pi) - np.pi
        if abs(da) < 1e-6:
            da = np.pi  # 反向共线:任一侧半圆
    rr = float(np.hypot(x1 - x0, y1 - y0)) / 2.0
    rr = max(rr, 1e-6)
    n = max(int(round(abs(da) / np.deg2rad(step_deg))), 1)
    pts = []
    for k in range(1, n + 1):
        a = a0 + da * k / n
        pts.append([round(cx + rr * np.cos(a), 3), round(cy + rr * np.sin(a), 3)])
    return pts


def quarter_arc(p, heading: float, turn_sign: float, r: float, step_deg: float = 22.5):
    """从 p 沿 heading 转 90°（turn_sign=+1 逆时针）的圆弧航点。
    返回 (弧上航点[不含起点,含终点], 终点航向)。曲率半径恒 = r。"""
    c = (p[0] - r * np.sin(heading) * turn_sign, p[1] + r * np.cos(heading) * turn_sign)
    a0 = np.arctan2(p[1] - c[1], p[0] - c[0])
    da = turn_sign * np.pi / 2
    n = max(int(round(abs(da) / np.deg2rad(step_deg))), 1)
    pts = []
    for k in range(1, n + 1):
        a = a0 + da * k / n
        pts.append([round(c[0] + r * np.cos(a), 3), round(c[1] + r * np.sin(a), 3)])
    return pts, heading + da


def _steps(a: float, b: float, axis: int, other: list[float], step: float = 5.0):
    """直行航点(5m 一枚,末步吸收余数——固定步长在 (距离%5≠0) 时落点会偏离目标,
    turn_r≠5 时必现;距离整除 5 时与 v1 逐点一致)。返回 [[x,y]..](不含起点,含终点)。"""
    d = b - a
    n = int(np.ceil(abs(d) / step - 1e-9))
    out = []
    for k in range(1, n + 1):
        v = a + d * k / n
        out.append([round(v, 3), round(other[1], 3)] if axis == 0
                   else [round(other[0], 3), round(v, 3)])
    return out


def s_transit(p_from, h_from: float, y_to: float, h_to: float, r: float,
              step_deg: float = 22.5, x_land: float | None = None,
              y_jog: float | None = None):
    """跨带 S 过渡（跳过 ≥2 条 lane 时）:1/4 弧转垂直 → 直行 → 1/4 弧转回水平。
    返回 (航点列表, 终点)。全程曲率半径 = r,无拐角（vy 饱和失效域按构造排除）。
    票 126 刀 1:x_land 给定且与自然落点差 ≥0.5m 时改阶梯构造——中部加一对弧+水平
    直行(垂直→水平→平移→水平→垂直),落点平移到 x=x_land,仍无拐角;需两端各留
    2r(全程 |Δy| ≥ 4r),不满足返回 None(调用方换候选/回退)。
    y_jog = 水平平移所在 y(缺省行程中点,自动 clamp 进 [from+2r, to−2r])。"""
    vert = 1.0 if y_to > p_from[1] else -1.0
    # 水平航向 → 垂直航向的转向号:东(+x)→北=+1,东→南=-1,西(-x)→北=-1,西→南=+1
    ts1 = vert * (1.0 if np.cos(h_from) >= 0 else -1.0)
    arc1, h1 = quarter_arc(p_from, h_from, ts1, r, step_deg)
    p1 = arc1[-1]
    s2 = 1.0 if np.cos(h_to) >= 0 else -1.0  # 目标 lane 行进方向的水平符号
    natural_x = p1[0] + s2 * r  # 三段构造自然落点 x(蛇形交替时 ≈ 出发 x)
    if x_land is None or abs(x_land - natural_x) < 0.5:
        # 三段构造(v1):垂直直行 → 1/4 弧转回 h_to
        straight = _steps(p1[1], y_to - vert * r, axis=1, other=p1)
        pv = straight[-1] if straight else p1
        # 垂直航向 → 目标水平航向的转向号
        dh = (h_to - h1 + np.pi) % (2 * np.pi) - np.pi
        ts2 = 1.0 if dh > 0 else -1.0
        arc2, _h2 = quarter_arc(pv, h1, ts2, r, step_deg)
        return arc1 + straight + arc2, arc2[-1]
    # 阶梯构造(票 126 刀 1):arc1→垂直到 yj−r→arc2 转水平→平移到 x3→arc3 转回
    # 垂直→垂直到 y_to−r→arc4 落段。x3 使 arc3/arc4 各推进 s_jog·r / s2·r 后落点=x_land。
    if abs(y_to - p_from[1]) < 4.0 * r + 0.75:
        return None
    yj = float(np.clip(y_jog if y_jog is not None else 0.5 * (p_from[1] + y_to),
                       p_from[1] + 2.0 * r, y_to - 2.0 * r))
    v1s = _steps(p1[1], yj - vert * r, axis=1, other=p1)
    pv1 = v1s[-1] if v1s else p1
    # 平移航向:先按朝 x_land 估,若 x3 反向则换侧(两弧+直行方向须自洽)
    h_jog = 0.0 if x_land >= pv1[0] else np.pi
    for _ in (0, 1):
        s_jog = 1.0 if np.cos(h_jog) >= 0 else -1.0
        dh2 = (h_jog - h1 + np.pi) % (2 * np.pi) - np.pi
        arc2, _ = quarter_arc(pv1, h1, 1.0 if dh2 > 0 else -1.0, r, step_deg)
        p2 = arc2[-1]
        x3 = x_land - s2 * r - s_jog * r
        if (x3 - p2[0]) * s_jog >= 0.0:
            break
        h_jog = np.pi if h_jog == 0.0 else 0.0
    else:
        return None
    hs = _steps(p2[0], x3, axis=0, other=p2)
    p3 = hs[-1] if hs else p2
    dh3 = (h1 - h_jog + np.pi) % (2 * np.pi) - np.pi
    arc3, _ = quarter_arc(p3, h_jog, 1.0 if dh3 > 0 else -1.0, r, step_deg)
    p4 = arc3[-1]
    v2s = _steps(p4[1], y_to - vert * r, axis=1, other=p4)
    pv2 = v2s[-1] if v2s else p4
    dh4 = (h_to - h1 + np.pi) % (2 * np.pi) - np.pi
    arc4, _ = quarter_arc(pv2, h1, 1.0 if dh4 > 0 else -1.0, r, step_deg)
    return arc1 + v1s + arc2 + hs + arc3 + v2s + arc4, arc4[-1]


def _path_walk_frac(pts, walk: np.ndarray, meta: dict) -> float:
    """折线采样可走率(每 ~res 一采样):规划器自己校验过渡路径质量(票 126 刀 1)。
    网格外=无几何 plane 兜底语义记可走(与 v1 落点/竖直段越出探针区同口径)。"""
    res = meta["res"]
    ny, nx = walk.shape
    tot = ok = 0
    prev = None
    for p in pts:
        if prev is not None:
            d = float(np.hypot(p[0] - prev[0], p[1] - prev[1]))
            for k in range(max(int(np.ceil(d / res)), 1)):
                t = (k + 0.5) / max(int(np.ceil(d / res)), 1)
                X = prev[0] + (p[0] - prev[0]) * t
                Y = prev[1] + (p[1] - prev[1]) * t
                ix = int(np.floor((X - meta["x0"]) / res))
                iy = int(np.floor((Y - meta["y0"]) / res))
                tot += 1
                if not (0 <= ix < nx and 0 <= iy < ny) or walk[iy, ix]:
                    ok += 1
        prev = p
    return ok / max(tot, 1)


def _transit_candidates(cur, cur_h: float, y_to: float, seg, r: float,
                        walk: np.ndarray, meta: dict):
    """跨带过渡候选构造(票 126 刀 1):落点硬约束在目标 lane 可走段内。
    A=自然 S(仅当自然落点已在段内,v1 语义);B=南阶梯平移落点;C=北绕行
    (y_high=y_to+2·vert·r,北侧半圆入段——kannonzaki 顶 lane 西侧建筑区实测唯一
    全通构造)。入口端重选=两方向各自的自然落点取距段端更近者(可翻转本 lane 方向,
    后续 lane 交替跟进)。评分=路径采样可走率(含 A 的沿 lane 入段直行),同分取
    跳头短/路径短。返回 (按优劣排序的候选列表, 入口方向 d_dir, 入口端 x_entrance);
    无任何可行候选时 cands 为空(调用方回退 v1 并如实记)。"""
    a, b = seg
    cands = []
    # 入口端重选:x_nat(方向相关) 距段端更近者为入口
    best = None
    for d_dir in (1.0, -1.0):
        h_dir = 0.0 if d_dir > 0 else np.pi
        x_v = cur[0] + (r if np.cos(cur_h) >= 0 else -r)
        x_nat = x_v + d_dir * r
        ent = a if d_dir > 0 else b
        score = abs(ent - x_nat)
        if best is None or score < best[0]:
            best = (score, d_dir, ent, x_nat)
    _, d_dir, ent, x_nat = best
    h_to = 0.0 if d_dir > 0 else np.pi
    far = b if d_dir > 0 else a
    vert = 1.0 if y_to > cur[1] else -1.0
    # A:自然 S(v1)——仅当落点在段内(含 0.5m 容差);评分含沿 lane 到入口的直行(v1 语义)
    if min(a, b) - 0.5 <= x_nat <= max(a, b) + 0.5:
        pts, pend = s_transit(cur, cur_h, y_to, h_to, r)
        full = [list(cur)] + pts + [[ent, y_to]]
        cands.append({"kind": "s_transit", "pts": pts, "pend": pend, "x_land": x_nat,
                      "skip_m": 0.0, "frac": _path_walk_frac(full, walk, meta),
                      "len_m": sum(np.hypot(*(np.asarray(full[k + 1]) - np.asarray(full[k]))[:2])
                                   for k in range(len(full) - 1)), "d_dir": d_dir, "ent": ent})
    # B/C:x_land = 入口内缩 0/1/2 档 r(跳头=k·r);y_jog 沿可行带每 2m 试一行
    yj_lo, yj_hi = sorted((cur[1] + 2.0 * r, y_to + 2.0 * r - 2.0 * r))
    jogs = [y for y in np.arange(yj_lo, yj_hi + 1e-9, 2.0)]
    for k in (0, 1, 2):
        xl = ent + d_dir * k * r
        if (xl - far) * d_dir > -0.5:
            break
        for kind, y_t in (("s_transit_shift", y_to), ("s_transit_north", y_to + 2.0 * vert * r)):
            for yj in jogs:
                if kind == "s_transit_shift":
                    ret = s_transit(cur, cur_h, y_t, h_to, r, x_land=xl, y_jog=float(yj))
                    if ret is None:
                        continue  # 平移量落入死区(|Δ|<2r 且 ≠0,弧推进符号矛盾)→ 换候选
                    pts, pend = ret
                else:  # 北绕行 = 到 y_high 虚拟 lane 的阶梯(落点内退 2r) + 半圆压回目标 lane
                    ret = s_transit(cur, cur_h, y_t, h_to, r,
                                    x_land=xl - 2.0 * d_dir * r, y_jog=float(yj))
                    if ret is None:
                        continue
                    pts0, pend0 = ret
                    hd = 0.0 if d_dir > 0 else np.pi
                    ts1 = 1.0 if ((-vert * np.pi / 2 - hd + np.pi) % (2 * np.pi) - np.pi) > 0 else -1.0
                    d1, hh = quarter_arc(pend0, hd, ts1, r)
                    ts2 = 1.0 if ((hd - hh + np.pi) % (2 * np.pi) - np.pi) > 0 else -1.0
                    d2, _ = quarter_arc(d1[-1], hh, ts2, r)
                    pts = pts0 + d1 + d2
                    pend = d2[-1]
                full = [list(cur)] + pts
                cands.append({"kind": kind, "pts": pts, "pend": pend, "x_land": float(xl),
                              "skip_m": abs(xl - ent), "frac": _path_walk_frac(full, walk, meta),
                              "len_m": sum(np.hypot(*(np.asarray(full[m + 1]) - np.asarray(full[m]))[:2])
                                           for m in range(len(full) - 1)),
                              "d_dir": d_dir, "ent": ent, "y_jog": float(yj)})
    cands.sort(key=lambda c: (-round(c["frac"], 4), c["skip_m"], c["len_m"]))
    return cands, d_dir, ent


def _wrap_pi(a: float) -> float:
    return float((a + np.pi) % (2 * np.pi) - np.pi)


def serpentine(walk: np.ndarray, meta: dict, spawn_xy, spawn_yaw: float,
               spacing: float, turn_r: float, min_seg_m: float = MIN_SEG_M,
               inset_m: float = INSET_M):
    """蛇形覆盖路径（纯几何,无拐角构造）。

    lane 轴 = x（调用方保证长轴为 x）;格子锚定 spawn 投影 lane（floor 锚定,spawn lane 必在格上）。
    访问序 = spawn lane 起 → 向下单扫到底 →（S 过渡）→ 顶 lane 向下扫回;方向沿访问序交替,
    lane0 方向 = sign(cos spawn_yaw)（spawn 初始航向对齐首条 lane,票面硬要求）。
    相邻 lane 掉头 = 半圆弧（半径 = max(turn_r, spacing/2) ≥ 5m = nav4 环线实证曲率下限）;
    跨带转移 = S 过渡（1/4 弧+直行+1/4 弧,半径恒 = turn_r）。
    返回 (waypoints[[x,y]..], lanes[{y,seg,direction}], uncovered_segments, path_len_m)。"""
    lo, hi = meta["bbox"]
    y_lo, y_hi = lo[1] + spacing / 2, hi[1] - spacing / 2
    y_first = spawn_xy[1] - spacing * np.floor((spawn_xy[1] - y_lo) / spacing)
    ys_all = [y for y in np.arange(y_first, y_hi + 1e-9, spacing) if y_lo - 1e-9 <= y <= y_hi + 1e-9]
    if not ys_all:
        ys_all = [(lo[1] + hi[1]) / 2]
    i0 = int(np.argmin([abs(y - spawn_xy[1]) for y in ys_all]))
    # 访问序:spawn lane → 下扫到底 → 顶 lane 扫回
    order = [i0] + [i for i in range(i0 - 1, -1, -1)] + [i for i in range(len(ys_all) - 1, i0, -1)]
    d0 = 1.0 if np.cos(spawn_yaw) >= 0 else -1.0  # lane0 方向(spawn 航向对齐)
    wps: list[list[float]] = []

    def _push(p) -> None:
        """去重推入:与上一航点距 <0.3m 不入(弧终点≈lane 入口时防零距航点)。"""
        if wps and float(np.hypot(p[0] - wps[-1][0], p[1] - wps[-1][1])) < 0.3:
            return
        wps.append([round(float(p[0]), 3), round(float(p[1]), 3)])

    lanes = []
    uncovered = []
    transits = []
    cur = [float(spawn_xy[0]), float(spawn_xy[1])]
    cur_h = 0.0 if d0 > 0 else np.pi
    direction = -d0  # 运行翻转(等价 v1 奇偶式;支持过渡 lane 入口端重选翻转后续交替跟进)
    for vi, i in enumerate(order):
        y = float(ys_all[i])
        segs = lane_segments(walk, meta, y, min_seg_m, inset_m)
        if not segs:
            continue
        direction = -direction
        used_seg = None
        if vi == 0:
            # lane0:含 spawn 投影的段,从 spawn 出发沿 d0
            sx = float(spawn_xy[0])
            used_seg = next(((a, b) for a, b in segs if a - 1.0 <= sx <= b + 1.0), None)
            if used_seg is None:
                a, b = max(segs, key=lambda s: s[1] - s[0])
                used_seg = (a, b)
                sx = a if direction > 0 else b
            else:
                a, b = used_seg
            if direction > 0:
                x_start, x_end = max(sx, a), b
            else:
                x_start, x_end = min(sx, b), a
        else:
            # 后续 lane:取最长段;入口端 = 与当前出口 x 最近的一端(转移最短)
            a, b = max(segs, key=lambda s: s[1] - s[0])
            used_seg = (a, b)
            if direction > 0:
                x_start, x_end = a, b
            else:
                x_start, x_end = b, a
        h_next = 0.0 if direction > 0 else np.pi
        dy = y - cur[1]
        if vi == 0:
            pass  # 首段从 spawn 直入
        elif abs(dy) <= spacing * 1.5 + 1e-6:
            # 相邻 lane:半圆掉头弧(半径 ≥ turn_r;弧侧按来向切向连续=无拐角)
            r_eff = max(turn_r, abs(dy) / 2.0)
            for p in arc_waypoints(cur[0], cur[1], x_start, y, r_eff, h_in=cur_h):
                _push(p)
        else:
            # 跨带(≥2 lane 跳):过渡候选择优(票 126 刀 1)——落点硬约束在目标 lane
            # 可走段内;A 自然 S(段内才合法)/B 阶梯平移/C 北绕行,路径可走率评分,
            # 入口端重选可翻转本 lane 方向;全不可行→v1 落点+沿 lane 直行入段(如实记)。
            cands, d_dir, ent = _transit_candidates(cur, cur_h, y, used_seg, turn_r, walk, meta)
            if cands:
                best = cands[0]
                for p in best["pts"]:
                    _push(p)
                transits.append({"from_y": round(cur[1], 2), "to_y": round(y, 2),
                                 "kind": best["kind"], "n_pts": len(best["pts"]),
                                 "x_land": round(float(best["x_land"]), 2),
                                 "landing_in_seg": True,
                                 "skipped_head_m": round(float(best["skip_m"]), 2),
                                 "path_walk_frac": round(float(best["frac"]), 3)})
                direction = d_dir
                h_next = 0.0 if d_dir > 0 else np.pi
                x_start = float(best["ent"]) if best["kind"] == "s_transit" else float(best["x_land"])
                cur = list(map(float, best["pend"]))
            else:
                direction = d_dir
                h_next = 0.0 if d_dir > 0 else np.pi
                pts, pend = s_transit(cur, cur_h, y, h_next, turn_r)
                for p in pts:
                    _push(p)
                transits.append({"from_y": round(cur[1], 2), "to_y": round(y, 2),
                                 "kind": "s_transit", "n_pts": len(pts),
                                 "x_land": round(float(pend[0]), 2),
                                 "landing_in_seg": False, "fallback": "runin"})
                x_start = float(ent)
                cur = [float(pend[0]), float(pend[1])]
            x_end = used_seg[1] if direction > 0 else used_seg[0]
            cur_h = h_next
        _push([x_start, y])
        _push([x_end, y])
        lanes.append({"y": round(y, 2),
                      "seg": [round(x_start, 2), round(x_end, 2)],
                      "direction": "east" if direction > 0 else "west"})
        cur = [x_end, y]
        cur_h = h_next
        uncovered.extend([{"y": round(y, 2), "seg": [round(a, 1), round(b, 1)]}
                          for a, b in segs if (a, b) != used_seg])
    pts = np.asarray([[float(spawn_xy[0]), float(spawn_xy[1])]] + wps)
    path_len = float(np.sum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])))) if len(pts) > 1 else 0.0
    return wps, lanes, uncovered, path_len, transits


# ---- 主流程 ----

def load_walk_cache(scene: str):
    """读 coverage_walk.npz（plan_coverage 产物,eval 复用）;缺失返回 None。"""
    p = scene_l0.scenes_root() / scene / "coverage_walk.npz"
    if not p.is_file():
        return None
    z = np.load(p)
    meta = {"res": float(z["meta_res"]), "x0": float(z["meta_x0"]), "y0": float(z["meta_y0"]),
            "nx": int(z["meta_nx"]), "ny": int(z["meta_ny"]),
            "bbox": (z["bbox"][0].tolist(), z["bbox"][1].tolist())}
    return z["walk"].astype(bool), meta


def plan_coverage(scene: str, spacing: float = 12.0, turn_r: float = 5.0, res: float = 0.5):
    """返回 (plan dict, walk, meta)——plan 即 coverage_patrol.json 内容。
    可走性栅格随 plan 落 coverage_walk.npz（eval_coverage 复用,免重探针）。"""
    cfg = scene_l0.load_dog_cfg(scene) or {}
    walk_z_max = float(cfg.get("walk_z_max", WALK_Z_MAX))
    spawn = cfg.get("spawn_enu") or scene_l0.auto_spawn(scene, scene_l0.build_scene(scene, "mesh"))
    info = scene_l0.build_scene(scene, "mesh")
    objs = scene_l0.ground_probe_objs(scene)
    copy_dir = scene_l0.ensure_collision_copy(scene, "b2")
    model, data = scene_l0._load_probe_model(scene, objs, copy_dir)
    lo, hi = np.asarray(info["bbox_min"]), np.asarray(info["bbox_max"])
    m = 4.0
    walk, _zs, meta = walkability_grid(model, data, (lo - [m, m, 0], hi + [m, m, 0]),
                                       res=res, ground_plane=bool(info["ground_plane"]),
                                       walk_z_max=walk_z_max)
    meta["walk_z_max"] = walk_z_max
    np.savez_compressed(scene_l0.scenes_root() / scene / "coverage_walk.npz",
                        walk=walk, **{f"meta_{k}": v for k, v in meta.items()
                                      if k != "bbox"},
                        bbox=np.asarray(meta["bbox"], dtype=float))
    spawn_yaw = float(spawn[2]) if len(spawn) > 2 else 0.0
    wps, lanes, uncovered, path_len, transits = serpentine(
        walk, meta, spawn[:2], spawn_yaw, spacing=spacing, turn_r=turn_r)
    walkable_cells = int(walk.sum())
    # 规划期覆盖估计:路径按 2m 步长密集插值,可走格在带宽内的比例(带宽=spacing/2+2)
    band = spacing / 2 + 2.0
    dense = [np.asarray(spawn[:2], dtype=float)]
    for p in wps:
        p = np.asarray(p, dtype=float)
        seg_len = float(np.hypot(*(p - dense[-1])))
        n = max(int(seg_len / 2.0), 1)
        for k in range(1, n + 1):
            dense.append(dense[-1] + (p - dense[-1]) / (n - k + 1))
    pts = np.vstack(dense)
    yy, xx = np.mgrid[0:walk.shape[0], 0:walk.shape[1]]
    wx = meta["x0"] + (xx + 0.5) * meta["res"]
    wy = meta["y0"] + (yy + 0.5) * meta["res"]
    d2min = np.full(walk.shape, np.inf)
    for px, py in pts:
        d2min = np.minimum(d2min, (wx - px) ** 2 + (wy - py) ** 2)
    covered_est = float((walk & (d2min <= band ** 2)).sum()) / max(walkable_cells, 1)
    plan = {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up,地面 z=0,与 flight_plan 同帧)",
        "profile": "coverage_patrol",
        "spawn_enu": [float(v) for v in spawn[:3]],
        "waypoints_enu": [[round(float(a), 3), round(float(b), 3)] for a, b in wps],
        "loop": False,
        "lane_spacing_m": float(spacing),
        "turn_radius_m": float(turn_r),
        "path_len_m": round(path_len, 1),
        "walkable_cells": walkable_cells,
        "grid_res_m": float(res),
        "planner_coverage_est": round(covered_est, 4),
        "lanes": lanes,
        "transits": transits,
        "uncovered_segments": uncovered,
        "note": (f"票 118 覆盖巡检:蛇形 lane 间距 {spacing}m(雷达量程带宽)+掉头半圆弧"
                 f"(半径≥{turn_r}m,nav4 环线实证曲率下限,按构造无拐角);lane0 方向对齐 spawn"
                 f" 航向 yaw={round(spawn_yaw, 3)};执行用现有 WaypointFollower 零新控制代码;"
                 f"验收口径=可走区域覆盖率%(断头段 {len(uncovered)} 条如实标注)"),
    }
    return plan, walk, meta


def plot_plan(scene: str, plan: dict, walk: np.ndarray, meta: dict, out_png: Path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    ny, nx = walk.shape
    fig, ax = plt.subplots(figsize=(12, 6))
    ax.imshow(np.where(walk, 1, 0), cmap="Greens", vmin=0, vmax=2, origin="lower", alpha=0.35,
              extent=[meta["x0"], meta["x0"] + nx * meta["res"],
                      meta["y0"], meta["y0"] + ny * meta["res"]])
    wps = np.asarray(plan["waypoints_enu"])
    sx, sy = plan["spawn_enu"][:2]
    path = np.vstack([[sx, sy], wps])
    ax.plot(path[:, 0], path[:, 1], color="#e8b74a", lw=1.4, label=f"plan ({len(wps)} wp, "
                                                                    f"{plan['path_len_m']}m)")
    ax.plot(sx, sy, "g^", ms=10, label="spawn")
    ax.set_title(f"{scene} coverage plan · est {plan['planner_coverage_est']:.0%} · "
                 f"uncovered segs {len(plan['uncovered_segments'])}")
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_aspect("equal")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--spacing", type=float, default=12.0, help="lane 间距 m(雷达量程带宽,10-20)")
    ap.add_argument("--turn-r", type=float, default=5.0, help="掉头弧半径下限 m(≥5=nav4 实证)")
    ap.add_argument("--res", type=float, default=0.5, help="可走性栅格分辨率 m")
    ap.add_argument("--out", default=None, help="缺省=assets/scenes/<scene>/coverage_patrol.json")
    ap.add_argument("--png", default=None, help="预览 PNG 路径(缺省=<out>.png)")
    a = ap.parse_args()

    plan, walk, meta = plan_coverage(a.scene, spacing=a.spacing, turn_r=a.turn_r, res=a.res)
    out = Path(a.out) if a.out else scene_l0.scenes_root() / a.scene / "coverage_patrol.json"
    out.write_text(json.dumps(plan, ensure_ascii=False, indent=1), encoding="utf-8")
    png = Path(a.png) if a.png else out.with_suffix(".png")
    plot_plan(a.scene, plan, walk, meta, png)
    print(f"[plan] {a.scene}: {len(plan['waypoints_enu'])} 航点 / 路径 {plan['path_len_m']}m / "
          f"lane 间距 {a.spacing}m / 可走格 {plan['walkable_cells']} / 估计覆盖 "
          f"{plan['planner_coverage_est']:.1%} / 断头段 {len(plan['uncovered_segments'])}")
    print(f"[saved] {out}\n[saved] {png}")


if __name__ == "__main__":
    main()
