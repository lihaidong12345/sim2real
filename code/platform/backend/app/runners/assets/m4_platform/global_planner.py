# M4 平台自持训练包 · 全局代价感知路径规划器（票 218 · M3 核心，票 217 定案 2/5）
# 职责：在 2.5D 可通行性代价图（TraversabilityMap）上执行 16 邻域代价感知加权 A* 搜索
# + 安全走廊内 Line-of-Sight 剪枝 + 碰撞校验下局部圆角/重采样；支持单程与闭环多目标点，
# 并在起点/目标不连通（如北广场→正面广场不连通高程台地）或落入未知/障碍区时诚实拒绝
# 并返回结构化原因与推荐出生点。
#
# 同时支持叠加局部动态占据掩码（extra_lethal_mask / extra_cost_add），供局部避障模块
# local_avoidance.py 在「先验代价图 ⊕ 局部实时障碍」上毫秒级重规划复用，单源零分叉。
# 纯 stdlib+numpy，零 mujoco/torch 依赖。
from __future__ import annotations

import heapq
import math
import time
from dataclasses import dataclass

import numpy as np

from traversability import (
    STATE_FREE,
    STATE_LETHAL,
    STATE_UNKNOWN,
    TraversabilityMap,
)

# 16 邻域偏移：(dx, dy, dist_cells, intermediate_checks)
# 斜向与马步均带中间格净空校验，禁止切角穿越 lethal/unknown 尖角。
_SQRT2 = math.sqrt(2.0)
_SQRT5 = math.sqrt(5.0)
_NEIGHBORS_16: tuple[tuple[int, int, float, tuple[tuple[int, int], ...]], ...] = (
    (1, 0, 1.0, ()),
    (-1, 0, 1.0, ()),
    (0, 1, 1.0, ()),
    (0, -1, 1.0, ()),
    (1, 1, _SQRT2, ((1, 0), (0, 1))),
    (1, -1, _SQRT2, ((1, 0), (0, -1))),
    (-1, 1, _SQRT2, ((-1, 0), (0, 1))),
    (-1, -1, _SQRT2, ((-1, 0), (0, -1))),
    (2, 1, _SQRT5, ((1, 0), (1, 1))),
    (2, -1, _SQRT5, ((1, 0), (1, -1))),
    (-2, 1, _SQRT5, ((-1, 0), (-1, 1))),
    (-2, -1, _SQRT5, ((-1, 0), (-1, -1))),
    (1, 2, _SQRT5, ((0, 1), (1, 1))),
    (-1, 2, _SQRT5, ((0, 1), (-1, 1))),
    (1, -2, _SQRT5, ((0, -1), (1, -1))),
    (-1, -2, _SQRT5, ((0, -1), (-1, -1))),
)


@dataclass
class PlannerConfig:
    """全局加权 A* 与后处理平滑参数（票 217 定案 2）。"""

    heuristic_weight: float = 1.15     # 轻度加权启发（≤15% 次优上界，3~5× 加速，毫秒级出路）
    los_cost_slack: float = 0.60       # LOS 剪枝允许的软代价上浮容差（保护走廊居中语义，不贴墙切角）
    fillet_angle_deg: float = 22.0     # 拐角超此夹角触发圆角柔化
    fillet_cut_m: float = 0.65         # 圆角切角进深上限 m（≤邻边 35%）
    waypoint_spacing_m: float = 2.0    # 供 M1 pure_pursuit 消费的航点目标间距 m
    dense_spacing_m: float = 0.40      # 供可视化与局部前瞻碰撞检测的密化路径间距 m
    start_snap_m: float = 0.45         # 起点微吸附半径 m（仅吸向 strictly STATE_FREE，绝不跨崖）
    plateau_dz_m: float = 0.80         # 判定「不连通高程台地」的高差阈值 m
    max_expansions: int = 200_000      # 搜索节点安全帽


def _find_nearest_free(
    free_mask: np.ndarray,
    ix0: int,
    iy0: int,
    max_radius_cells: int,
) -> tuple[int, int] | None:
    """在 max_radius_cells 欧氏半径内寻最近的可走格（用于起点边缘微吸附）。"""
    ny, nx = free_mask.shape
    if 0 <= ix0 < nx and 0 <= iy0 < ny and free_mask[iy0, ix0]:
        return ix0, iy0
    best: tuple[float, int, int] | None = None
    r_lim = int(max(0, max_radius_cells))
    r2_lim = r_lim * r_lim
    y_lo = max(0, iy0 - r_lim)
    y_hi = min(ny, iy0 + r_lim + 1)
    x_lo = max(0, ix0 - r_lim)
    x_hi = min(nx, ix0 + r_lim + 1)
    sub = free_mask[y_lo:y_hi, x_lo:x_hi]
    if not np.any(sub):
        return None
    ys, xs = np.where(sub)
    for ry, rx in zip(ys.tolist(), xs.tolist()):
        gx = x_lo + rx
        gy = y_lo + ry
        d2 = (gx - ix0) ** 2 + (gy - iy0) ** 2
        if d2 <= r2_lim and (best is None or d2 < best[0]):
            best = (float(d2), gx, gy)
    return None if best is None else (best[1], best[2])


def segment_is_safe(
    p0: tuple[float, float],
    p1: tuple[float, float],
    tmap: TraversabilityMap,
    free_mask: np.ndarray,
    cost_grid: np.ndarray,
    max_allowed_cost: float | None = None,
) -> bool:
    """连续线段碰撞与软代价走廊校验（步长 = 0.45 * res，确保不漏格）。"""
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    dist = math.hypot(x1 - x0, y1 - y0)
    step = tmap.res * 0.45
    n = max(2, int(math.ceil(dist / step)) + 1)
    ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
    inv_r = 1.0 / tmap.res
    ny, nx = free_mask.shape
    for k in range(n):
        t = k / (n - 1)
        x = x0 + (x1 - x0) * t
        y = y0 + (y1 - y0) * t
        ix = int(math.floor((x - ox) * inv_r))
        iy = int(math.floor((y - oy) * inv_r))
        if not (0 <= ix < nx and 0 <= iy < ny) or not free_mask[iy, ix]:
            return False
        if max_allowed_cost is not None and float(cost_grid[iy, ix]) > max_allowed_cost:
            return False
    return True


def _astar_grid(
    start_rc: tuple[int, int],
    goal_rc: tuple[int, int],
    free_mask: np.ndarray,
    cost_grid: np.ndarray,
    res: float,
    w_h: float,
    max_expansions: int,
) -> list[tuple[int, int]] | None:
    """16 邻域代价感知加权 A*（输入/输出均为 (ix, iy) 格点）。"""
    sx, sy = start_rc
    gx, gy = goal_rc
    if (sx, sy) == (gx, gy):
        return [(sx, sy)]
    ny, nx = free_mask.shape
    total = nx * ny
    s_id = sy * nx + sx
    g_id = gy * nx + gx

    g_score = np.full(total, np.inf, dtype=np.float64)
    parent = np.full(total, -1, dtype=np.int32)
    closed = np.zeros(total, dtype=bool)
    g_score[s_id] = 0.0

    # 局部引用加速内环
    f_arr = free_mask
    c_arr = cost_grid
    nbrs = _NEIGHBORS_16
    h_scale = w_h * res

    heap: list[tuple[float, int]] = [(math.hypot(gx - sx, gy - sy) * h_scale, s_id)]
    expansions = 0

    while heap:
        _, u = heapq.heappop(heap)
        if closed[u]:
            continue
        if u == g_id:
            path: list[tuple[int, int]] = []
            cur = g_id
            while cur >= 0:
                cy, cx = divmod(int(cur), nx)
                path.append((cx, cy))
                cur = int(parent[cur])
            path.reverse()
            return path
        closed[u] = True
        expansions += 1
        if expansions > max_expansions:
            return None

        uy, ux = divmod(u, nx)
        gu = g_score[u]
        cu = float(c_arr[uy, ux])

        for dx, dy, step_cells, mids in nbrs:
            vx = ux + dx
            vy = uy + dy
            if not (0 <= vx < nx and 0 <= vy < ny) or not f_arr[vy, vx]:
                continue
            v = vy * nx + vx
            if closed[v]:
                continue
            if mids:
                ok = True
                for mdx, mdy in mids:
                    if not f_arr[uy + mdy, ux + mdx]:
                        ok = False
                        break
                if not ok:
                    continue
            cv = float(c_arr[vy, vx])
            ng = gu + step_cells * res * 0.5 * (cu + cv)
            if ng < g_score[v]:
                g_score[v] = ng
                parent[v] = u
                h = math.hypot(gx - vx, gy - vy) * h_scale
                heapq.heappush(heap, (ng + h, v))

    return None


def _prune_los(
    pts: list[tuple[float, float]],
    tmap: TraversabilityMap,
    free_mask: np.ndarray,
    cost_grid: np.ndarray,
    cost_slack: float,
) -> list[tuple[float, float]]:
    """安全走廊内贪心 Line-of-Sight 剪枝（不切穿障碍、不压进高代价贴墙区）。"""
    if len(pts) <= 2:
        return list(pts)
    # 预先采样各原始格点代价，用作子段软代价走廊参考上限
    ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
    inv_r = 1.0 / tmap.res
    ny, nx = free_mask.shape
    pt_costs = []
    for px, py in pts:
        ix = int(np.clip(math.floor((px - ox) * inv_r), 0, nx - 1))
        iy = int(np.clip(math.floor((py - oy) * inv_r), 0, ny - 1))
        pt_costs.append(float(cost_grid[iy, ix]))

    out = [pts[0]]
    i = 0
    n = len(pts)
    while i < n - 1:
        # 从远往近试探直连，找到最远满足碰撞 + 软代价走廊约束的点
        j = n - 1
        while j > i + 1:
            sub_max = max(pt_costs[i:j + 1])
            cap = sub_max + cost_slack
            if segment_is_safe(pts[i], pts[j], tmap, free_mask, cost_grid, max_allowed_cost=cap):
                break
            j -= 1
        out.append(pts[j])
        i = j
    return out


def _fillet_corners(
    pts: list[tuple[float, float]],
    tmap: TraversabilityMap,
    free_mask: np.ndarray,
    cost_grid: np.ndarray,
    angle_deg: float,
    cut_m: float,
) -> list[tuple[float, float]]:
    """碰撞校验下局部圆角柔化（二次 Bezier 3 点展开，仅安全时替换顶点）。"""
    if len(pts) <= 2:
        return list(pts)
    cos_thresh = math.cos(math.radians(angle_deg))
    out: list[tuple[float, float]] = [pts[0]]
    for i in range(1, len(pts) - 1):
        a = out[-1]
        b = pts[i]
        c = pts[i + 1]
        v1x, v1y = a[0] - b[0], a[1] - b[1]
        v2x, v2y = c[0] - b[0], c[1] - b[1]
        l1 = math.hypot(v1x, v1y)
        l2 = math.hypot(v2x, v2y)
        if l1 < 0.30 or l2 < 0.30:
            out.append(b)
            continue
        # 前进方向夹角：cos(turn) = dot(-v1, v2) / (l1*l2)
        cos_turn = (-v1x * v2x - v1y * v2y) / (l1 * l2)
        if cos_turn >= cos_thresh:
            out.append(b)
            continue
        d = min(cut_m, 0.35 * l1, 0.35 * l2)
        p_in = (b[0] + v1x / l1 * d, b[1] + v1y / l1 * d)
        p_out = (b[0] + v2x / l2 * d, b[1] + v2y / l2 * d)
        # 二次 Bezier 中点（t=0.5）：0.25*p_in + 0.5*b + 0.25*p_out
        p_mid = (
            0.25 * p_in[0] + 0.5 * b[0] + 0.25 * p_out[0],
            0.25 * p_in[1] + 0.5 * b[1] + 0.25 * p_out[1],
        )
        if (segment_is_safe(a, p_in, tmap, free_mask, cost_grid)
                and segment_is_safe(p_in, p_mid, tmap, free_mask, cost_grid)
                and segment_is_safe(p_mid, p_out, tmap, free_mask, cost_grid)
                and segment_is_safe(p_out, c, tmap, free_mask, cost_grid)):
            out.extend([p_in, p_mid, p_out])
        else:
            out.append(b)
    out.append(pts[-1])
    return out


def _resample_polyline(
    pts: list[tuple[float, float]],
    spacing_m: float,
    keep_vertices: bool = False,
) -> list[list[float]]:
    """沿折线等距重采样（恒保首末精确坐标；keep_vertices=True 时保拐点并加密长边）。"""
    if not pts:
        return []
    if len(pts) == 1:
        return [[round(pts[0][0], 3), round(pts[0][1], 3)]]
    out: list[list[float]] = [[round(pts[0][0], 3), round(pts[0][1], 3)]]
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        d = math.hypot(x1 - x0, y1 - y0)
        if d < 1e-6:
            continue
        if keep_vertices:
            n_sub = max(1, int(math.ceil(d / spacing_m)))
            for k in range(1, n_sub + 1):
                t = k / n_sub
                px = round(x0 + (x1 - x0) * t, 3)
                py = round(y0 + (y1 - y0) * t, 3)
                if math.hypot(px - out[-1][0], py - out[-1][1]) >= 0.05 or (
                    i == len(pts) - 2 and k == n_sub
                ):
                    out.append([px, py])
        else:
            n_sub = max(1, int(math.ceil(d / spacing_m)))
            for k in range(1, n_sub + 1):
                t = k / n_sub
                out.append([round(x0 + (x1 - x0) * t, 3), round(y0 + (y1 - y0) * t, 3)])
    # 末点精确落目标（覆盖最后一项或追加）
    end = [round(pts[-1][0], 3), round(pts[-1][1], 3)]
    if math.hypot(out[-1][0] - end[0], out[-1][1] - end[1]) > 1e-3:
        out.append(end)
    else:
        out[-1] = end
    return out


def _polyline_length(pts: list[list[float]] | list[tuple[float, float]]) -> float:
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    return total


def _build_effective_grids(
    tmap: TraversabilityMap,
    extra_lethal_mask: np.ndarray | None = None,
    extra_cost_add: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    free_mask = tmap.state == STATE_FREE
    cost_grid = tmap.cost
    if extra_lethal_mask is not None:
        free_mask = free_mask & (~extra_lethal_mask)
        if extra_cost_add is None:
            cost_grid = np.where(free_mask, cost_grid, np.float32(np.inf))
    if extra_cost_add is not None:
        cost_grid = np.where(free_mask, cost_grid + extra_cost_add, np.float32(np.inf))
    return free_mask, cost_grid


def plan_segment(
    tmap: TraversabilityMap,
    start_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    cfg: PlannerConfig | None = None,
    extra_lethal_mask: np.ndarray | None = None,
    extra_cost_add: np.ndarray | None = None,
    start_snap_m: float | None = None,
    goal_snap_m: float = 0.0,
) -> dict:
    """单段规划 start_xy → goal_xy：返回 {ok, waypoints_enu, path_enu, length_m, ...} 或诚实拒判。"""
    c = cfg or PlannerConfig()
    t0 = time.perf_counter()
    free_mask, cost_grid = _build_effective_grids(tmap, extra_lethal_mask, extra_cost_add)

    sx, sy = float(start_xy[0]), float(start_xy[1])
    gx, gy = float(goal_xy[0]), float(goal_xy[1])
    six0, siy0 = tmap.world_to_grid(sx, sy)
    gix0, giy0 = tmap.world_to_grid(gx, gy)

    # 先验核验目标点（严禁跨墙/未知区吸附；仅调用方显式传 goal_snap_m>0 时允许微吸附）
    if not tmap.in_bounds(gix0, giy0):
        return {
            "ok": False,
            "reason_code": "goal_in_unknown",
            "reason": f"目标点 ({gx:.2f}, {gy:.2f}) 超出先验地图范围（未知区不可通行）",
            "suggested_spawn": None,
        }
    g_state = int(tmap.state[giy0, gix0])
    if not free_mask[giy0, gix0]:
        if goal_snap_m > 0.0:
            g_snapped = _find_nearest_free(free_mask, gix0, giy0, int(math.ceil(goal_snap_m / tmap.res)))
        else:
            g_snapped = None
        if g_snapped is None:
            if g_state == int(STATE_UNKNOWN):
                return {
                    "ok": False,
                    "reason_code": "goal_in_unknown",
                    "reason": f"目标点 ({gx:.2f}, {gy:.2f}) 落在未建图/凌空未知区，不可通行",
                    "suggested_spawn": None,
                }
            return {
                "ok": False,
                "reason_code": "goal_in_obstacle",
                "reason": f"目标点 ({gx:.2f}, {gy:.2f}) 落在障碍物/陡坡/安全膨胀禁区内，不可通行",
                "suggested_spawn": None,
            }
        gix, giy = g_snapped
    else:
        gix, giy = gix0, giy0

    goal_comp = int(tmap.components[giy, gix]) if tmap.components.size else 0
    goal_safe_spawn = (
        tmap.safest_point_in_component(goal_comp) if goal_comp > 0 else tmap.recommended_spawn
    )

    # 校验起点（允许小范围向 strictly STATE_FREE 微吸附；若起点在地图外/未知区而目标在有效连通域，
    # 明确判定为跨不连通台地/先验图域外，并推荐切换至目标所在连通域内安全出生点）
    snap_r = c.start_snap_m if start_snap_m is None else float(start_snap_m)
    s_snapped = _find_nearest_free(
        free_mask, six0, siy0, int(math.ceil(snap_r / tmap.res)) if snap_r > 0 else 0
    )
    if s_snapped is None:
        if not tmap.in_bounds(six0, siy0) or int(tmap.state[siy0, six0]) == int(STATE_UNKNOWN):
            return {
                "ok": False,
                "reason_code": "disconnected_plateau",
                "reason": (
                    f"当前出生点 ({sx:.2f}, {sy:.2f}) 不在所选先验地图的可走连通域内"
                    f"（可能位于不连通台地或未建图区），请一键切换出生点至该先验图可走区"
                ),
                "suggested_spawn": goal_safe_spawn,
            }
        return {
            "ok": False,
            "reason_code": "start_in_obstacle",
            "reason": (
                f"当前出生点 ({sx:.2f}, {sy:.2f}) 落在障碍物/陡坡/安全膨胀禁区内，"
                f"请调整出生点至可走区域"
            ),
            "suggested_spawn": goal_safe_spawn,
        }
    six, siy = s_snapped

    # 快速静态连通域预判（无额外动态障碍覆盖时 O(1) 判出跨台地）
    if extra_lethal_mask is None and tmap.components.size:
        s_comp = int(tmap.components[siy, six])
        if s_comp != goal_comp:
            zs = float(tmap.z_ground[siy, six])
            zg = float(tmap.z_ground[giy, gix])
            dz = abs(zg - zs) if (math.isfinite(zs) and math.isfinite(zg)) else 0.0
            if dz >= c.plateau_dz_m:
                return {
                    "ok": False,
                    "reason_code": "disconnected_plateau",
                    "reason": (
                        f"起点（z≈{zs:.2f} m）与目标（z≈{zg:.2f} m）位于不连通的高程台地"
                        f"（高差 {dz:.2f} m），禁止步行跨崖/爬 20° 假坡，请切换出生点至目标所在台地"
                    ),
                    "suggested_spawn": goal_safe_spawn,
                }
            return {
                "ok": False,
                "reason_code": "unreachable",
                "reason": "起点与目标点位于不连通的可走区域（被墙体/障碍/不可走带隔断）",
                "suggested_spawn": goal_safe_spawn,
            }

    grid_path = _astar_grid(
        (six, siy), (gix, giy), free_mask, cost_grid, tmap.res, c.heuristic_weight, c.max_expansions
    )
    if grid_path is None:
        zs = float(tmap.z_ground[siy, six])
        zg = float(tmap.z_ground[giy, gix])
        dz = abs(zg - zs) if (math.isfinite(zs) and math.isfinite(zg)) else 0.0
        if extra_lethal_mask is None and dz >= c.plateau_dz_m:
            return {
                "ok": False,
                "reason_code": "disconnected_plateau",
                "reason": (
                    f"起点与目标位于不连通的高程台地（高差 {dz:.2f} m），无法步行跨崖，"
                    f"请切换出生点至目标所在台地"
                ),
                "suggested_spawn": goal_safe_spawn,
            }
        return {
            "ok": False,
            "reason_code": "unreachable",
            "reason": "起点与目标点之间无可行通路（通道已被障碍完全封死）",
            "suggested_spawn": goal_safe_spawn if extra_lethal_mask is None else None,
        }

    world_raw = [tmap.grid_to_world(ix, iy) for ix, iy in grid_path]
    # 若精确起点/目标在对应格内且连线安全，首末用精确坐标
    if len(world_raw) >= 2:
        if segment_is_safe((sx, sy), world_raw[1], tmap, free_mask, cost_grid):
            world_raw[0] = (sx, sy)
        if segment_is_safe(world_raw[-2], (gx, gy), tmap, free_mask, cost_grid):
            world_raw[-1] = (gx, gy)
    else:
        world_raw = [(sx, sy), (gx, gy)]

    pruned = _prune_los(world_raw, tmap, free_mask, cost_grid, c.los_cost_slack)
    smoothed = _fillet_corners(pruned, tmap, free_mask, cost_grid, c.fillet_angle_deg, c.fillet_cut_m)
    waypoints_enu = _resample_polyline(smoothed, c.waypoint_spacing_m, keep_vertices=True)
    path_enu = _resample_polyline(smoothed, c.dense_spacing_m, keep_vertices=False)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "ok": True,
        "waypoints_enu": waypoints_enu,
        "path_enu": path_enu,
        "length_m": round(_polyline_length(path_enu), 3),
        "raw_cells": len(grid_path),
        "pruned_vertices": len(pruned),
        "elapsed_ms": round(elapsed_ms, 2),
    }


def plan_route(
    tmap: TraversabilityMap,
    start_xy: tuple[float, float],
    goals_xy: list[tuple[float, float]],
    loop: bool = False,
    cfg: PlannerConfig | None = None,
    extra_lethal_mask: np.ndarray | None = None,
    extra_cost_add: np.ndarray | None = None,
) -> dict:
    """多目标顺序规划（支持单程与闭环）：start → g0 → g1 → ... (→ start if loop)。"""
    if not goals_xy:
        return {
            "ok": False,
            "reason_code": "invalid_goals",
            "reason": "请至少指定 1 个目标点",
            "suggested_spawn": tmap.recommended_spawn,
            "goal_index": None,
        }
    c = cfg or PlannerConfig()
    t0 = time.perf_counter()

    legs: list[tuple[tuple[float, float], tuple[float, float], int]] = []
    cur = (float(start_xy[0]), float(start_xy[1]))
    for idx, g in enumerate(goals_xy):
        nxt = (float(g[0]), float(g[1]))
        legs.append((cur, nxt, idx))
        cur = nxt
    if loop and len(goals_xy) >= 1:
        legs.append((cur, (float(start_xy[0]), float(start_xy[1])), -1))

    all_wps: list[list[float]] = []
    all_path: list[list[float]] = []
    leg_summaries: list[dict] = []

    for leg_i, (a, b, g_idx) in enumerate(legs):
        r = plan_segment(
            tmap, a, b, cfg=c,
            extra_lethal_mask=extra_lethal_mask,
            extra_cost_add=extra_cost_add,
        )
        if not r["ok"]:
            return {
                "ok": False,
                "reason_code": r["reason_code"],
                "reason": r["reason"],
                "suggested_spawn": r.get("suggested_spawn"),
                "goal_index": g_idx if g_idx >= 0 else None,
            }
        wps = r["waypoints_enu"]
        pth = r["path_enu"]
        # 航点列跳过起点本体（dog 出生即在 start，首个跟随目标是前行点；后续段去重衔接点）
        seg_wps = wps[1:] if len(wps) > 1 else wps
        for p in seg_wps:
            if not all_wps or math.hypot(p[0] - all_wps[-1][0], p[1] - all_wps[-1][1]) >= 0.05:
                all_wps.append(p)
        if not all_path:
            all_path.extend(pth)
        else:
            all_path.extend(pth[1:])
        leg_summaries.append({
            "leg": leg_i,
            "goal_index": g_idx,
            "from": [round(a[0], 3), round(a[1], 3)],
            "to": [round(b[0], 3), round(b[1], 3)],
            "length_m": r["length_m"],
            "n_waypoints": len(seg_wps),
        })

    total_ms = (time.perf_counter() - t0) * 1000.0
    total_len = round(_polyline_length(all_path), 3)
    return {
        "ok": True,
        "start_enu": [round(float(start_xy[0]), 3), round(float(start_xy[1]), 3)],
        "goals_enu": [[round(float(g[0]), 3), round(float(g[1]), 3)] for g in goals_xy],
        "loop": bool(loop),
        "waypoints_enu": all_wps,
        "path_enu": all_path,
        "n_waypoints": len(all_wps),
        "length_m": total_len,
        "legs": leg_summaries,
        "elapsed_ms": round(total_ms, 2),
        "recommended_spawn": tmap.recommended_spawn,
    }
