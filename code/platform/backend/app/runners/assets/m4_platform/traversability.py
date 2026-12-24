# M4 平台自持训练包 · 2.5D 地面带可通行性代价图（票 218 · M3 核心，票 217 定案 1）
# 职责：消费 M2 先验 3D 点云（voxels.npz）与建图真值轨迹（meta.json），自动提取
# 2.5D 地面高程 z_ground、局部坡度、台阶落差与机身带障碍，构建连续可通行性代价图
# （类 PCT 轻量化，取代脆弱的 2D walk_z_max 掩码），并支持 traversability.npz 边车缓存。
#
# 票 217 工程红线（不可破）：
#   ① max_slope_deg 必须严格 < 18°（缺省 15°——hautefort 正面广场外围 hfield 兜底
#      apron 为 20° 人工假坡，严控 <18° 天然 100% 隔离假坡，无需硬编码 walk_z_max）；
#   ② 未知即不可通行（unknown 代价 INF，与硬障碍 lethal 同级做 r_lethal=0.50m 安全膨胀，
#      从根源拦截未建图建筑内部与凌空截断边）；
#   ③ 机身带 [z_ground + 0.18, z_ground + 1.10] m 判立体障碍，高于 +1.10 m 的屋檐/
#      门廊顶/高树冠自动剔除；
#   ④ 纯 stdlib+numpy，零 mujoco/torch 依赖——网关（code/.venv）与平台后端（backend/.venv）
#      单源复用、双 venv 直接单测。
#   ⑤ 边车缓存 traversability.npz 预留 layers=1 契约，供 M4 对齐路线 B 真 PCT 多层语义。
from __future__ import annotations

import collections
import hashlib
import io
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

STATE_UNKNOWN = np.uint8(0)
STATE_FREE = np.uint8(1)
STATE_LETHAL = np.uint8(2)

# 票 217 红线①硬上限（结构性锁死，不允许调参突破 18° 放行 20° 凌空假坡）
MAX_SLOPE_HARD_CAP_DEG = 18.0
TRAVERSABILITY_SCHEMA = "traversability_v1"
SIDECAR_FILENAME = "traversability.npz"


@dataclass
class TraversabilityParams:
    """2.5D 地面带可通行性代价图参数（基准值来自票 217 定案 1）。"""

    res: float = 0.20                  # 栅格分辨率 m
    body_z_min: float = 0.18           # 机身障碍带下界（相对 z_ground，m）
    body_z_max: float = 1.10           # 机身障碍带上界（高于此为屋檐/树冠悬空，剔除）
    max_slope_deg: float = 15.0        # 硬坡度上限（红线①：必须严格 < 18°）
    soft_slope_deg: float = 8.0        # 坡度软代价起升点（度）
    max_step_dz: float = 0.20          # 相邻格台阶落差上限 m
    r_lethal: float = 0.50             # 硬安全膨胀半径 m（lethal 与 unknown 同级膨胀）
    r_soft: float = 1.00               # 软代价缓冲外扩半径 m（引导路径居中远离墙/崖）
    slope_window_m: float = 0.40       # 局部平面拟合半窗 m（±0.4m = 5×5 = 1.0m 足印，抑体素量化噪）
    grow_dz_m: float = 0.28            # 地面 BFS 连通生长单步高差容差 m（容 0.15m 体素量化 + 0.20m 缓坡）
    default_base_height_m: float = 0.55  # 建图轨迹 base_z → 地面高程缺省差（B2 rl_sar ~0.55m）
    soft_clear_weight: float = 4.0     # 近障/近崖软代价权重（二次斥力）
    soft_slope_weight: float = 3.0     # 坡度软代价权重（8°→15° 线性起升）
    interior_gap_passes: int = 2       # 严格内部 1 格激光漏点补洞轮次（绝不外扩至真实未知/悬崖边）
    pad_m: float = 1.2                 # 外框留白 m（保证边缘外圈显式为 unknown 并触发安全膨胀）

    def __post_init__(self) -> None:
        self.res = float(self.res)
        self.body_z_min = float(self.body_z_min)
        self.body_z_max = float(self.body_z_max)
        self.max_slope_deg = float(self.max_slope_deg)
        self.soft_slope_deg = float(self.soft_slope_deg)
        self.max_step_dz = float(self.max_step_dz)
        self.r_lethal = float(self.r_lethal)
        self.r_soft = float(self.r_soft)
        self.slope_window_m = float(self.slope_window_m)
        self.grow_dz_m = float(self.grow_dz_m)
        self.default_base_height_m = float(self.default_base_height_m)
        self.soft_clear_weight = float(self.soft_clear_weight)
        self.soft_slope_weight = float(self.soft_slope_weight)
        self.interior_gap_passes = int(self.interior_gap_passes)
        self.pad_m = float(self.pad_m)

        if not (0.05 <= self.res <= 1.0):
            raise ValueError(f"res 须在 [0.05, 1.0]，收到 {self.res}")
        if not (0.05 <= self.body_z_min < self.body_z_max <= 3.0):
            raise ValueError(
                f"body_z 带须满足 0.05 <= body_z_min < body_z_max <= 3.0，"
                f"收到 [{self.body_z_min}, {self.body_z_max}]"
            )
        # 票 217 红线①：max_slope_deg 必须严格 < 18°
        if not (0.0 < self.max_slope_deg < MAX_SLOPE_HARD_CAP_DEG):
            raise ValueError(
                f"红线①违规：max_slope_deg 必须严格小于 {MAX_SLOPE_HARD_CAP_DEG}°"
                f"（隔离 20° apron 假坡），收到 {self.max_slope_deg}"
            )
        if not (0.0 <= self.soft_slope_deg < self.max_slope_deg):
            raise ValueError(
                f"soft_slope_deg 须在 [0, max_slope_deg)，收到 {self.soft_slope_deg}"
            )
        if not (0.05 <= self.max_step_dz <= 0.60):
            raise ValueError(f"max_step_dz 须在 [0.05, 0.60]，收到 {self.max_step_dz}")
        if not (0.10 <= self.r_lethal <= self.r_soft <= 3.0):
            raise ValueError(
                f"膨胀半径须满足 0.10 <= r_lethal <= r_soft <= 3.0，"
                f"收到 r_lethal={self.r_lethal}, r_soft={self.r_soft}"
            )

    def canonical_json(self) -> str:
        return json.dumps(asdict(self), sort_keys=True, separators=(",", ":"))

    def compute_hash(self, source_md5: str = "") -> str:
        h = hashlib.sha256()
        h.update(TRAVERSABILITY_SCHEMA.encode("utf-8"))
        h.update(b"|")
        h.update(self.canonical_json().encode("utf-8"))
        h.update(b"|")
        h.update(str(source_md5 or "").encode("utf-8"))
        return h.hexdigest()[:16]


@dataclass
class TraversabilityMap:
    """2.5D 可通行性代价图（行=y 增, 列=x 增；格 (iy, ix) 中心 = origin + (ix+0.5, iy+0.5)*res）。"""

    z_ground: np.ndarray        # (ny, nx) float32，unknown 格为 NaN
    cost: np.ndarray            # (ny, nx) float32，free >= 1.0，unknown/lethal 为 +inf
    state: np.ndarray           # (ny, nx) uint8：0=unknown, 1=free, 2=lethal（含膨胀）
    raw_state: np.ndarray       # (ny, nx) uint8：膨胀前原始三态（便于诊断与边界可视化）
    slope_deg: np.ndarray       # (ny, nx) float32：局部拟合坡度（度）
    components: np.ndarray      # (ny, nx) int32：free 格连通域编号（0=非自由，1..K 按面积降序）
    origin: np.ndarray          # (2,) float64：[x0, y0]
    res: float                  # 栅格分辨率 m
    params_hash: str            # 参数 + 源点云摘要，用于边车自失效
    params: TraversabilityParams
    layers: int = 1             # M4 预留维度（路线 A = 1 层 2.5D 地面带）
    recommended_spawn: list[float] | None = None  # 最大连通域最安全内点 [x, y, z_ground]

    @property
    def ny(self) -> int:
        return int(self.state.shape[0])

    @property
    def nx(self) -> int:
        return int(self.state.shape[1])

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """世界 ENU (x, y) → 栅格索引 (ix, iy)（不裁剪，调用方用 in_bounds 判界）。"""
        ix = int(math.floor((float(x) - float(self.origin[0])) / self.res))
        iy = int(math.floor((float(y) - float(self.origin[1])) / self.res))
        return ix, iy

    def grid_to_world(self, ix: int, iy: int) -> tuple[float, float]:
        """栅格索引 (ix, iy) → 格中心世界 ENU (x, y)。"""
        x = float(self.origin[0]) + (int(ix) + 0.5) * self.res
        y = float(self.origin[1]) + (int(iy) + 0.5) * self.res
        return x, y

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.nx and 0 <= iy < self.ny

    def is_free_xy(self, x: float, y: float) -> bool:
        ix, iy = self.world_to_grid(x, y)
        return self.in_bounds(ix, iy) and int(self.state[iy, ix]) == int(STATE_FREE)

    def component_info(self) -> list[dict]:
        """各可走连通域摘要（面积降序：id / cells / area_m2 / z_median / safe_point）。"""
        max_id = int(self.components.max()) if self.components.size else 0
        out = []
        for cid in range(1, max_id + 1):
            mask = self.components == cid
            n = int(mask.sum())
            if n == 0:
                continue
            zs = self.z_ground[mask]
            z_med = float(np.nanmedian(zs)) if np.any(np.isfinite(zs)) else 0.0
            sp = self.safest_point_in_component(cid)
            out.append({
                "id": cid,
                "cells": n,
                "area_m2": round(n * self.res * self.res, 2),
                "z_median": round(z_med, 3),
                "safe_point": sp,
            })
        return out

    def safest_point_in_component(self, comp_id: int) -> list[float] | None:
        """选定连通域内代价最低且最居中（离障碍最远）的内点 [x, y, z_ground]。"""
        mask = self.components == int(comp_id)
        if not np.any(mask):
            return None
        ys, xs = np.where(mask)
        costs = self.cost[ys, xs]
        min_c = float(costs.min())
        # 在接近最小代价的候选集中取最靠质心者（避开细长角）
        good = costs <= min_c + 0.15
        gxs = xs[good]
        gys = ys[good]
        cx = float(gxs.mean())
        cy = float(gys.mean())
        idx = int(np.argmin((gxs - cx) ** 2 + (gys - cy) ** 2))
        ix, iy = int(gxs[idx]), int(gys[idx])
        wx, wy = self.grid_to_world(ix, iy)
        wz = float(self.z_ground[iy, ix]) if np.isfinite(self.z_ground[iy, ix]) else 0.0
        return [round(wx, 3), round(wy, 3), round(wz, 3)]

    def stats(self) -> dict:
        n_unk = int((self.state == STATE_UNKNOWN).sum())
        n_free = int((self.state == STATE_FREE).sum())
        n_leth = int((self.state == STATE_LETHAL).sum())
        free_z = self.z_ground[self.state == STATE_FREE]
        z_min = round(float(np.nanmin(free_z)), 3) if free_z.size else None
        z_max = round(float(np.nanmax(free_z)), 3) if free_z.size else None
        z_med = round(float(np.nanmedian(free_z)), 3) if free_z.size else None
        return {
            "nx": self.nx,
            "ny": self.ny,
            "res": self.res,
            "origin": [round(float(self.origin[0]), 4), round(float(self.origin[1]), 4)],
            "layers": int(self.layers),
            "unknown_cells": n_unk,
            "free_cells": n_free,
            "lethal_cells": n_leth,
            "free_area_m2": round(n_free * self.res * self.res, 2),
            "z_min": z_min,
            "z_max": z_max,
            "z_median": z_med,
            "n_components": int(self.components.max()) if self.components.size else 0,
            "recommended_spawn": self.recommended_spawn,
            "params_hash": self.params_hash,
        }


# ---- 内部核心算子（纯 numpy，零外部依赖） ----

def _parse_trajectory(trajectory) -> np.ndarray:
    """兼容 [t, x, y, base_z]（gateway meta.json）与 [x, y, base_z] 两种行宽。"""
    if trajectory is None:
        return np.zeros((0, 3), dtype=np.float64)
    arr = np.asarray(trajectory, dtype=np.float64)
    if arr.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    arr = arr.reshape(-1, arr.shape[-1])
    if arr.shape[1] >= 4:
        return arr[:, 1:4]
    if arr.shape[1] == 3:
        return arr[:, 0:3]
    raise ValueError(f"trajectory 行宽须为 3([x,y,z]) 或 4([t,x,y,z])，收到 {arr.shape}")


def _estimate_base_height(traj_xyz: np.ndarray, cell_slices: dict[int, tuple[int, int]],
                          z_s: np.ndarray, x0: float, y0: float, res: float,
                          nx: int, ny: int, fallback: float) -> float:
    """从建图轨迹下方实际地面点云估计机身离地高度（兼容 B2 ~0.55m / Go2 ~0.35m）。"""
    if traj_xyz.shape[0] == 0:
        return float(fallback)
    step = max(1, traj_xyz.shape[0] // 120)
    diffs: list[float] = []
    for tx, ty, bz in traj_xyz[::step]:
        cx = int(math.floor((tx - x0) / res))
        cy = int(math.floor((ty - y0) / res))
        for dy in (-1, 0, 1):
            ry = cy + dy
            if not (0 <= ry < ny):
                continue
            for dx in (-1, 0, 1):
                rx = cx + dx
                if not (0 <= rx < nx):
                    continue
                sl = cell_slices.get(ry * nx + rx)
                if not sl:
                    continue
                zs = z_s[sl[0]:sl[1]]
                cand = zs[(zs < bz - 0.18) & (zs > bz - 0.95)]
                if cand.size:
                    diffs.append(float(bz - cand.min()))
    if len(diffs) >= 5:
        return float(np.clip(np.median(diffs), 0.25, 0.85))
    return float(fallback)


def _extract_ground_bfs(cell_slices: dict[int, tuple[int, int]], z_s: np.ndarray,
                        traj_xyz: np.ndarray, x0: float, y0: float,
                        nx: int, ny: int, params: TraversabilityParams,
                        seed_points: np.ndarray | None = None) -> np.ndarray:
    """由轨迹/种子出发 8 邻域 BFS 提取连续地面带 z_ground（隔离屋顶与不连通高程层）。"""
    res = params.res
    dz_grow = params.grow_dz_m
    z_gnd = np.full((ny, nx), np.nan, dtype=np.float32)
    q: collections.deque[tuple[int, int]] = collections.deque()

    base_h = _estimate_base_height(
        traj_xyz, cell_slices, z_s, x0, y0, res, nx, ny, params.default_base_height_m
    )

    # 1) 轨迹种子（每条轨迹位姿下方 ±1 格作为已验证地面种子）
    if traj_xyz.shape[0] > 0:
        for tx, ty, bz in traj_xyz:
            gz_est = float(bz - base_h)
            cx = int(math.floor((tx - x0) / res))
            cy = int(math.floor((ty - y0) / res))
            for dy in (-1, 0, 1):
                ry = cy + dy
                if not (0 <= ry < ny):
                    continue
                for dx in (-1, 0, 1):
                    rx = cx + dx
                    if not (0 <= rx < nx) or np.isfinite(z_gnd[ry, rx]):
                        continue
                    sl = cell_slices.get(ry * nx + rx)
                    if sl is not None:
                        zs = z_s[sl[0]:sl[1]]
                        near = zs[np.abs(zs - gz_est) <= dz_grow + 0.05]
                        if near.size:
                            z0 = float(near.min())
                            z_gnd[ry, rx] = float(near[near <= z0 + 0.16].mean())
                            q.append((ry, rx))
                        elif dx == 0 and dy == 0:
                            z_gnd[ry, rx] = gz_est
                            q.append((ry, rx))
                    elif dx == 0 and dy == 0:
                        # 机器人真实走过但盲区漏扫的脚下中心格
                        z_gnd[ry, rx] = gz_est
                        q.append((ry, rx))

    # 2) 显式地面种子（可选，[x, y, z_ground]；单测或多台地合并图用）
    if seed_points is not None:
        sp = np.asarray(seed_points, dtype=np.float64).reshape(-1, 3)
        for sx, sy, sz in sp:
            cx = int(math.floor((sx - x0) / res))
            cy = int(math.floor((sy - y0) / res))
            if 0 <= cx < nx and 0 <= cy < ny and not np.isfinite(z_gnd[cy, cx]):
                sl = cell_slices.get(cy * nx + cx)
                if sl is not None:
                    zs = z_s[sl[0]:sl[1]]
                    near = zs[np.abs(zs - sz) <= dz_grow + 0.05]
                    if near.size:
                        z0 = float(near.min())
                        z_gnd[cy, cx] = float(near[near <= z0 + 0.16].mean())
                    else:
                        z_gnd[cy, cx] = float(sz)
                else:
                    z_gnd[cy, cx] = float(sz)
                q.append((cy, cx))

    # 3) 无轨迹/无显式种子时的纯点云回退（合成单测）：取各非空格最低点作初始地面
    if not q and cell_slices:
        for cid_i, (s0, s1) in cell_slices.items():
            r, c = divmod(cid_i, nx)
            zs = z_s[s0:s1]
            z0 = float(zs[0])  # z_s 已按 (cid, z) 升序排
            z_gnd[r, c] = float(zs[zs <= z0 + 0.16].mean())
        return z_gnd

    # 4) 8 邻域连续地面带 BFS 扩展
    nbrs8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
    while q:
        r, c = q.popleft()
        zr = float(z_gnd[r, c])
        for dr, dc in nbrs8:
            nr = r + dr
            nc = c + dc
            if not (0 <= nr < ny and 0 <= nc < nx) or np.isfinite(z_gnd[nr, nc]):
                continue
            sl = cell_slices.get(nr * nx + nc)
            if sl is None:
                continue
            zs = z_s[sl[0]:sl[1]]
            near = zs[(zs >= zr - dz_grow) & (zs <= zr + dz_grow)]
            if near.size:
                z0 = float(near.min())
                z_gnd[nr, nc] = float(near[near <= z0 + 0.16].mean())
                q.append((nr, nc))

    return z_gnd


def _fill_interior_scan_gaps(z_gnd: np.ndarray, max_step_dz: float, passes: int) -> np.ndarray:
    """严格内部 1 格激光漏点补洞（向量化）：仅填被两侧平坦已观测地面夹住的孤立小孔，
    绝不向建筑内部或凌空悬崖外缘外扩（外缘格永不同时有对向已观测地面邻格）。"""
    out = z_gnd.copy()
    ny, nx = out.shape
    if ny < 3 or nx < 3 or passes <= 0:
        return out
    z_tol = max(max_step_dz + 0.05, 0.22)
    for p in range(passes):
        valid = np.isfinite(out)
        if not np.any(valid):
            break
        # 中心区域 (ny-2, nx-2)
        c_inv = ~valid[1:-1, 1:-1]
        has_ns = valid[0:-2, 1:-1] & valid[2:, 1:-1]
        has_ew = valid[1:-1, 0:-2] & valid[1:-1, 2:]
        # 收集 8 邻域统计
        nbr_vals = np.stack([
            out[0:-2, 0:-2], out[0:-2, 1:-1], out[0:-2, 2:],
            out[1:-1, 0:-2],                  out[1:-1, 2:],
            out[2:, 0:-2],   out[2:, 1:-1],   out[2:, 2:],
        ], axis=0)
        nbr_ok = np.isfinite(nbr_vals)
        cnt = nbr_ok.sum(axis=0)
        # 第一轮要求对向邻格 + ≥5 个有效邻格；第二轮更严格（对向且 ≥6 或四正邻全有效）
        if p == 0:
            geom_ok = (has_ns | has_ew) & (cnt >= 5)
        else:
            geom_ok = ((has_ns & has_ew) | ((has_ns | has_ew) & (cnt >= 6)))
        cand = c_inv & geom_ok
        if not np.any(cand):
            break
        v_max = np.where(nbr_ok, nbr_vals, -np.inf).max(axis=0)
        v_min = np.where(nbr_ok, nbr_vals, np.inf).min(axis=0)
        flat_ok = (v_max - v_min) <= z_tol
        fill_mask = cand & flat_ok
        if not np.any(fill_mask):
            break
        v_sum = np.where(nbr_ok, nbr_vals, 0.0).sum(axis=0)
        v_mean = v_sum / np.maximum(cnt, 1)
        out[1:-1, 1:-1] = np.where(fill_mask, v_mean.astype(np.float32), out[1:-1, 1:-1])
    return out


def _compute_local_slope_deg(z_gnd: np.ndarray, res: float, window_m: float) -> np.ndarray:
    """向量化局部最小二乘平面拟合坡度（度）——抗 0.15m 体素台阶量化噪，准确测出 20° apron。"""
    ny, nx = z_gnd.shape
    k = max(1, int(round(window_m / res)))
    valid = np.isfinite(z_gnd)
    z0 = np.where(valid, z_gnd.astype(np.float64), 0.0)
    m0 = valid.astype(np.float64)

    s1 = np.zeros((ny, nx), dtype=np.float64)
    sx = np.zeros((ny, nx), dtype=np.float64)
    sy = np.zeros((ny, nx), dtype=np.float64)
    sxx = np.zeros((ny, nx), dtype=np.float64)
    sxy = np.zeros((ny, nx), dtype=np.float64)
    syy = np.zeros((ny, nx), dtype=np.float64)
    sz = np.zeros((ny, nx), dtype=np.float64)
    sxz = np.zeros((ny, nx), dtype=np.float64)
    syz = np.zeros((ny, nx), dtype=np.float64)

    for dr in range(-k, k + 1):
        dy = dr * res
        r0_dst = max(0, -dr)
        r1_dst = min(ny, ny - dr)
        r0_src = r0_dst + dr
        r1_src = r1_dst + dr
        for dc in range(-k, k + 1):
            dx = dc * res
            c0_dst = max(0, -dc)
            c1_dst = min(nx, nx - dc)
            c0_src = c0_dst + dc
            c1_src = c1_dst + dc
            mv = m0[r0_src:r1_src, c0_src:c1_src]
            zv = z0[r0_src:r1_src, c0_src:c1_src]
            sl = (slice(r0_dst, r1_dst), slice(c0_dst, c1_dst))
            s1[sl] += mv
            sx[sl] += mv * dx
            sy[sl] += mv * dy
            sxx[sl] += mv * (dx * dx)
            sxy[sl] += mv * (dx * dy)
            syy[sl] += mv * (dy * dy)
            sz[sl] += zv
            sxz[sl] += zv * dx
            syz[sl] += zv * dy

    inv_n = np.where(s1 >= 4.0, 1.0 / np.maximum(s1, 1.0), 0.0)
    xm = sx * inv_n
    ym = sy * inv_n
    zm = sz * inv_n
    cxx = sxx - s1 * xm * xm
    cxy = sxy - s1 * xm * ym
    cyy = syy - s1 * ym * ym
    cxz = sxz - s1 * xm * zm
    cyz = syz - s1 * ym * zm
    det = cxx * cyy - cxy * cxy
    ok = valid & (s1 >= 4.0) & (det > 1e-6)
    safe_det = np.where(ok, det, 1.0)
    a = np.where(ok, (cyy * cxz - cxy * cyz) / safe_det, 0.0)
    b = np.where(ok, (-cxy * cxz + cxx * cyz) / safe_det, 0.0)
    slope = np.degrees(np.arctan(np.hypot(a, b))).astype(np.float32)
    return np.where(valid, slope, np.float32(0.0))


def _compute_step_bad(z_gnd: np.ndarray, max_step_dz: float) -> np.ndarray:
    """4 邻域相邻格台阶落差检查（|dz| > max_step_dz 判为不可通行）。"""
    ny, nx = z_gnd.shape
    bad = np.zeros((ny, nx), dtype=bool)
    for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
        r0 = max(0, -dr)
        r1 = min(ny, ny - dr)
        c0 = max(0, -dc)
        c1 = min(nx, nx - dc)
        a = z_gnd[r0:r1, c0:c1]
        b = z_gnd[r0 + dr:r1 + dr, c0 + dc:c1 + dc]
        both = np.isfinite(a) & np.isfinite(b)
        bad[r0:r1, c0:c1] |= both & (np.abs(a - b) > max_step_dz)
    return bad


def euclidean_distance_capped(hazard_mask: np.ndarray, res: float, r_max: float) -> np.ndarray:
    """纯 numpy 精确欧氏距离（截止 r_max）：计算每格到最近 True 危险格的欧氏距离（米）。

    按偏移距离从大到小覆写，危险格本身为 0.0，超 r_max 为 +inf；r_max=1.0m@0.20m 仅 81 个偏移，
    ~3 ms 级完成，无 scipy 依赖。
    """
    ny, nx = hazard_mask.shape
    dist = np.full((ny, nx), np.inf, dtype=np.float32)
    if not np.any(hazard_mask):
        return dist
    k = int(math.ceil(r_max / res))
    offsets: list[tuple[float, int, int]] = []
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            d = math.hypot(dr, dc) * res
            if d <= r_max + 1e-6:
                offsets.append((d, dr, dc))
    offsets.sort(key=lambda t: t[0], reverse=True)
    for d, dr, dc in offsets:
        r0_dst = max(0, -dr)
        r1_dst = min(ny, ny - dr)
        c0_dst = max(0, -dc)
        c1_dst = min(nx, nx - dc)
        sub_h = hazard_mask[r0_dst + dr:r1_dst + dr, c0_dst + dc:c1_dst + dc]
        if np.any(sub_h):
            dst_view = dist[r0_dst:r1_dst, c0_dst:c1_dst]
            dst_view[sub_h] = np.float32(d)
    return dist


def _label_connected_components(free_mask: np.ndarray) -> np.ndarray:
    """8 邻域连通域标注（按面积降序编为 1..K，非自由格 = 0）。"""
    ny, nx = free_mask.shape
    comp = np.zeros((ny, nx), dtype=np.int32)
    ys, xs = np.where(free_mask)
    if ys.size == 0:
        return comp
    raw_id = 0
    sizes: list[tuple[int, int]] = []
    nbrs8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
    for r0, c0 in zip(ys.tolist(), xs.tolist()):
        if comp[r0, c0] != 0:
            continue
        raw_id += 1
        q = collections.deque([(r0, c0)])
        comp[r0, c0] = raw_id
        cnt = 0
        while q:
            r, c = q.popleft()
            cnt += 1
            for dr, dc in nbrs8:
                nr, nc = r + dr, c + dc
                if 0 <= nr < ny and 0 <= nc < nx and free_mask[nr, nc] and comp[nr, nc] == 0:
                    comp[nr, nc] = raw_id
                    q.append((nr, nc))
        sizes.append((cnt, raw_id))
    sizes.sort(key=lambda t: t[0], reverse=True)
    remap = np.zeros(raw_id + 1, dtype=np.int32)
    for new_id, (_, old_id) in enumerate(sizes, start=1):
        remap[old_id] = new_id
    return remap[comp]


# ---- 主构建与边车缓存接口 ----

def build_traversability(
    points: np.ndarray,
    trajectory=None,
    params: TraversabilityParams | None = None,
    source_md5: str = "",
    seed_points: np.ndarray | None = None,
) -> TraversabilityMap:
    """由 3D 先验点云（及可选建图轨迹）构建 2.5D 地面带可通行性代价图。"""
    p = params or TraversabilityParams()
    pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if pts.shape[0] == 0:
        raise ValueError("空点云无法构建可通行性地图")
    traj_xyz = _parse_trajectory(trajectory)

    res = p.res
    pad = p.pad_m
    xs_all = pts[:, 0]
    ys_all = pts[:, 1]
    if traj_xyz.shape[0] > 0:
        xs_all = np.concatenate([xs_all, traj_xyz[:, 0]])
        ys_all = np.concatenate([ys_all, traj_xyz[:, 1]])
    x0 = math.floor((float(xs_all.min()) - pad) / res) * res
    y0 = math.floor((float(ys_all.min()) - pad) / res) * res
    x1 = math.ceil((float(xs_all.max()) + pad) / res) * res
    y1 = math.ceil((float(ys_all.max()) + pad) / res) * res
    nx = max(3, int(round((x1 - x0) / res)))
    ny = max(3, int(round((y1 - y0) / res)))

    # 向量化按 (cell_id, z) 排序建立列切片索引
    ix = np.floor((pts[:, 0] - x0) / res).astype(np.int32)
    iy = np.floor((pts[:, 1] - y0) / res).astype(np.int32)
    in_b = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    ix = ix[in_b]
    iy = iy[in_b]
    z_in = pts[in_b, 2]
    cid = iy.astype(np.int64) * nx + ix.astype(np.int64)
    order = np.lexsort((z_in, cid))
    cid_s = cid[order]
    z_s = z_in[order]
    uniq, start, counts = np.unique(cid_s, return_index=True, return_counts=True)
    cell_slices: dict[int, tuple[int, int]] = dict(
        zip(uniq.tolist(), zip(start.tolist(), (start + counts).tolist()))
    )

    # 1) 轨迹种子 BFS 提取地面带 + 严格内部 1 格漏点补洞
    z_gnd = _extract_ground_bfs(cell_slices, z_s, traj_xyz, x0, y0, nx, ny, p, seed_points=seed_points)
    z_gnd = _fill_interior_scan_gaps(z_gnd, p.max_step_dz, p.interior_gap_passes)
    valid = np.isfinite(z_gnd)

    # 2) 机身障碍带 [z_ground + body_z_min, z_ground + body_z_max]（高于 body_z_max 的悬空自动剔除）
    body_obs = np.zeros((ny, nx), dtype=bool)
    for cid_i, (s0, s1) in cell_slices.items():
        r, c = divmod(cid_i, nx)
        zg = z_gnd[r, c]
        if not np.isfinite(zg):
            continue
        zs = z_s[s0:s1]
        if np.any((zs >= zg + p.body_z_min) & (zs <= zg + p.body_z_max)):
            body_obs[r, c] = True

    # 3) 局部平面拟合坡度 & 相邻格台阶落差
    slope_deg = _compute_local_slope_deg(z_gnd, res, p.slope_window_m)
    step_bad = _compute_step_bad(z_gnd, p.max_step_dz)

    raw_lethal = valid & (body_obs | (slope_deg > p.max_slope_deg) | step_bad)
    raw_state = np.full((ny, nx), STATE_UNKNOWN, dtype=np.uint8)
    raw_state[valid & (~raw_lethal)] = STATE_FREE
    raw_state[raw_lethal] = STATE_LETHAL

    # 4) 红线①/②：unknown 与 raw_lethal 同级作为危险源做双层安全膨胀（r_lethal=0.50 / r_soft=1.00）
    hazard = (~valid) | raw_lethal
    dist_hz = euclidean_distance_capped(hazard, res, p.r_soft)

    state = raw_state.copy()
    inflated_lethal = (raw_state == STATE_FREE) & (dist_hz <= p.r_lethal + 1e-6)
    state[inflated_lethal] = STATE_LETHAL

    # 5) 连续代价场：free >= 1.0（含近障二次软代价 + 坡度线性软代价），unknown/lethal = +inf
    cost = np.full((ny, nx), np.inf, dtype=np.float32)
    free_mask = state == STATE_FREE
    if np.any(free_mask):
        c_base = np.ones((ny, nx), dtype=np.float32)
        if p.r_soft > p.r_lethal + 1e-6:
            soft_band = free_mask & np.isfinite(dist_hz) & (dist_hz < p.r_soft)
            frac = np.clip((p.r_soft - dist_hz) / (p.r_soft - p.r_lethal), 0.0, 1.0)
            c_base = np.where(soft_band, c_base + p.soft_clear_weight * (frac * frac), c_base)
        slope_span = max(p.max_slope_deg - p.soft_slope_deg, 1e-3)
        slope_frac = np.clip((slope_deg - p.soft_slope_deg) / slope_span, 0.0, 1.0)
        c_base = c_base + (p.soft_slope_weight * slope_frac).astype(np.float32)
        cost[free_mask] = c_base[free_mask]

    # 6) 连通域标注与最大连通域最安全内点推荐
    components = _label_connected_components(free_mask)
    tmap = TraversabilityMap(
        z_ground=z_gnd.astype(np.float32),
        cost=cost,
        state=state,
        raw_state=raw_state,
        slope_deg=slope_deg,
        components=components,
        origin=np.array([x0, y0], dtype=np.float64),
        res=res,
        params_hash=p.compute_hash(source_md5),
        params=p,
        layers=1,
    )
    if int(components.max()) >= 1:
        tmap.recommended_spawn = tmap.safest_point_in_component(1)
    return tmap


def save_traversability(tmap: TraversabilityMap, path: Path) -> Path:
    """持久化 traversability.npz 边车缓存（票 217 定案 1 契约）。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    rec = (np.asarray(tmap.recommended_spawn, dtype=np.float64)
           if tmap.recommended_spawn is not None
           else np.zeros((0,), dtype=np.float64))
    buf = io.BytesIO()
    np.savez_compressed(
        buf,
        schema=np.array(TRAVERSABILITY_SCHEMA),
        z_ground=tmap.z_ground.astype(np.float32),
        cost=tmap.cost.astype(np.float32),
        state=tmap.state.astype(np.uint8),
        raw_state=tmap.raw_state.astype(np.uint8),
        slope_deg=tmap.slope_deg.astype(np.float32),
        components=tmap.components.astype(np.int32),
        origin=tmap.origin.astype(np.float64),
        res=np.float64(tmap.res),
        layers=np.int32(tmap.layers),
        params_hash=np.array(tmap.params_hash),
        params_json=np.array(tmap.params.canonical_json()),
        recommended_spawn=rec,
    )
    path.write_bytes(buf.getvalue())
    return path


def load_traversability(path: Path) -> TraversabilityMap:
    """读取 traversability.npz 边车缓存。"""
    z = np.load(Path(path), allow_pickle=False)
    p_dict = json.loads(str(z["params_json"].item()))
    params = TraversabilityParams(**p_dict)
    rec_arr = z["recommended_spawn"] if "recommended_spawn" in z else np.zeros((0,), dtype=np.float64)
    rec = [float(v) for v in rec_arr.tolist()] if rec_arr.size == 3 else None
    return TraversabilityMap(
        z_ground=z["z_ground"].astype(np.float32),
        cost=z["cost"].astype(np.float32),
        state=z["state"].astype(np.uint8),
        raw_state=z["raw_state"].astype(np.uint8),
        slope_deg=z["slope_deg"].astype(np.float32),
        components=z["components"].astype(np.int32),
        origin=z["origin"].astype(np.float64),
        res=float(z["res"]),
        params_hash=str(z["params_hash"].item()),
        params=params,
        layers=int(z["layers"]),
        recommended_spawn=rec,
    )


def load_or_build_traversability(
    map_dir: Path,
    params: TraversabilityParams | None = None,
    force_rebuild: bool = False,
) -> tuple[TraversabilityMap, bool]:
    """按需加载或构建先验地图目录的 traversability.npz 边车（params_hash 不符自动重算）。

    返回 (TraversabilityMap, cache_hit: bool)。直接读盘消费 voxels.npz + meta.json，
    零 mujoco 依赖，网关与平台后端共用。
    """
    map_dir = Path(map_dir)
    npz_path = map_dir / "voxels.npz"
    if not npz_path.is_file():
        raise FileNotFoundError(f"先验地图缺 voxels.npz: {map_dir}")
    meta_path = map_dir / "meta.json"
    meta: dict = {}
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            meta = {}
    source_md5 = str(meta.get("voxels_md5") or "")
    if not source_md5:
        source_md5 = hashlib.sha256(npz_path.read_bytes()).hexdigest()

    p = params or TraversabilityParams()
    want_hash = p.compute_hash(source_md5)
    sidecar = map_dir / SIDECAR_FILENAME
    if not force_rebuild and sidecar.is_file():
        try:
            cached = load_traversability(sidecar)
            if cached.params_hash == want_hash:
                return cached, True
        except Exception:
            pass  # 损坏或旧 schema 边车 → 自动重算

    vz = np.load(npz_path, allow_pickle=False)
    idx = vz["idx"].astype(np.float64)
    origin = vz["origin"].astype(np.float64)
    voxel = float(vz["voxel"])
    pts = origin[None, :] + (idx + 0.5) * voxel
    tmap = build_traversability(
        pts, trajectory=meta.get("trajectory"), params=p, source_md5=source_md5
    )
    save_traversability(tmap, sidecar)
    return tmap, False
