"""票 218 · 平台侧 2.5D 可通行性地图与全局导航规划服务（纯 numpy，零 mujoco 依赖）。

复用 m4_platform 单源纯 numpy 模块（traversability / global_planner / scene_l0.normalize_obstacles），
遵循 patrol_plan._load_coverage_plan 与票 217 红线⑤：backend 进程绝不 import mujoco。
"""
from __future__ import annotations

import base64
import sys
from pathlib import Path

import numpy as np

from app.services.mapping import maps_root


def _ensure_m4_path() -> None:
    d = Path(__file__).resolve().parents[1] / "runners" / "assets" / "m4_platform"
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))


def load_traversability_mod():
    _ensure_m4_path()
    import traversability

    return traversability


def load_planner_mod():
    _ensure_m4_path()
    import global_planner

    return global_planner


def normalize_obstacles_safe(obstacles: list[dict] | None) -> list[dict]:
    """统一校验静态路障列表（纯 stdlib+numpy，复用 scene_l0 单源）。"""
    _ensure_m4_path()
    from scene_l0 import normalize_obstacles

    return normalize_obstacles(obstacles)


# proxy overlay 膨胀半径：0.50 → 0.65（2026-12-02 会话 20261202_224536 实证对齐）。
# 执行层前瞻拦停带 r_local_replan_inflate=0.65 / DWA 硬净空 0.56——旧 0.50 口径下
# plan_nav 在 front_plaza 南向走廊给出距 proxy OBB 面 0.63m 的「合法」路线（0.50<0.63
# 规划可过、0.63<0.65 执行即拦），起巡 3s 终局 blocked。膨胀对齐前瞻带后规划所见即执行
# 所见；TraversabilityParams.r_lethal（真实扫描障碍口径，无 OBB 包络差）维持 0.50 不动。
PROXY_INFLATE_M = 0.65
SPAWN_EXEMPT_R = 0.30   # 预置出生点豁免半径 m（dog 站立占位+余量；障碍侧仍保持致死）


def _spawn_exempt_xy(scene: str) -> list[tuple[float, float]]:
    """票 218 场景预置出生点（场景真值可行走地面——overlay 与之冲突时场景真值胜出）。

    背景（用户第二轮实测）：front_plaza spawn (-3.803,-5.871) 距真实低障碍（花坛沿）
    仅 ~0.51m，恰在 r_lethal=0.50 膨胀带内被 overlay 标致死——狗实际能站立的位置
    （票 218 逐点校验过）规划层必须可用。豁免 = 出生点 ±0.30m 盘内清 overlay，
    朝障碍方向不放大豁免（仍 lethal），dog 出发即有可行走邻格。
    """
    try:
        from app.services.patrol import SCENE_SPAWN_PRESETS
    except Exception:
        return []
    out: list[tuple[float, float]] = []
    for preset in SCENE_SPAWN_PRESETS.get(scene) or []:
        sp = preset.get("spawn_enu") or []
        if len(sp) >= 2:
            out.append((float(sp[0]), float(sp[1])))
    return out


def _clear_spawn_disks(mask: np.ndarray, x0: float, y0: float, res: float,
                       spawns: list[tuple[float, float]]) -> np.ndarray:
    """出生点 ±SPAWN_EXEMPT_R 盘内清 overlay（就地修改返回同一数组）。"""
    import math

    ny, nx = mask.shape
    k = int(math.ceil(SPAWN_EXEMPT_R / res))
    for sx_, sy_ in spawns:
        c0 = int(math.floor((sx_ - x0) / res))
        r0 = int(math.floor((sy_ - y0) / res))
        if not (0 <= c0 < nx and 0 <= r0 < ny):
            continue
        for dr in range(-k, k + 1):
            rr = r0 + dr
            if not (0 <= rr < ny):
                continue
            for dc in range(-k, k + 1):
                if math.hypot(dr, dc) * res <= SPAWN_EXEMPT_R + 1e-6:
                    cc = c0 + dc
                    if 0 <= cc < nx:
                        mask[rr, cc] = False
    return mask


def proxy_overlay_mask_for_grid(scene: str, nx: int, ny: int,
                                x0: float, y0: float, res: float,
                                inflate_m: float = PROXY_INFLATE_M) -> np.ndarray | None:
    """场景低障碍 proxy → 任意规划栅格的致死 overlay（旧先验图盲区兜底）。

    背景（用户实测 2026-12-02）：cull_ground_hulls 把广场低障碍剔出扫描世界 →
    建图会话采集的先验图在这些位置天然盲（部分格 FREE）。proxy 是场景真值资产，
    overlay 与先验图新旧无关恒叠加（新图上 proxy 本就被扫到，叠加为冗余无害）。
    dog cfg "obstacle_proxies" 未启用或无资产 = None（零变化）。

    口径（用户第二轮实测回归修复）：
      - v2 资产走 footprint（地形差分真实障碍单元，孔洞已填 + r_lethal 同口径膨胀）
        ——OBB 包络对环形/拐角分量过度覆盖吞路面（红线航点被误标致死）；v1 资产或
        缺 footprint 退回 OBB 包络兜底口径；
      - 票 218 预置出生点 ±0.30m 豁免（场景真值可行走地面，见 _spawn_exempt_xy）。
    """
    _ensure_m4_path()
    from scene_l0 import load_dog_cfg, load_dog_proxy_doc

    cfg = load_dog_cfg(scene)
    if not (cfg or {}).get("obstacle_proxies"):
        return None
    doc = load_dog_proxy_doc(scene)
    if not doc:
        return None
    from obstacle_proxies import proxy_footprint_lethal_mask, proxy_lethal_mask

    obstacles = doc.get("obstacles") or []
    grid = doc.get("grid")
    footprints = [ob.get("footprint") for ob in obstacles if isinstance(ob, dict)]
    if grid and obstacles and all(fp is not None for fp in footprints):
        mask = proxy_footprint_lethal_mask(
            footprints, grid, int(nx), int(ny), float(x0), float(y0),
            float(res), inflate_m=float(inflate_m))
    else:
        # v1 兜底：OBB 包络口径
        from scene_l0 import load_dog_obstacle_proxies

        proxies = load_dog_obstacle_proxies(scene)
        if not proxies:
            return None
        mask = proxy_lethal_mask(proxies, int(nx), int(ny), float(x0), float(y0),
                                 float(res), inflate_m=float(inflate_m))
    spawns = _spawn_exempt_xy(scene)
    if spawns:
        mask = _clear_spawn_disks(mask, float(x0), float(y0), float(res), spawns)
    return mask


def _proxy_overlay_for_tmap(scene: str, tmap) -> np.ndarray | None:
    """TraversabilityMap 网格口径的 proxy overlay（plan_nav_route 用）。"""
    return proxy_overlay_mask_for_grid(scene, tmap.nx, tmap.ny,
                                       float(tmap.origin[0]), float(tmap.origin[1]),
                                       float(tmap.res))


def map_dir_for(scene: str, map_id: str) -> Path:
    return maps_root() / scene / map_id


def load_or_build_map_traversability(scene: str, map_id: str, force_rebuild: bool = False):
    """读取或按需生成 assets/maps/<scene>/<map_id>/traversability.npz 边车。"""
    tr = load_traversability_mod()
    mdir = map_dir_for(scene, map_id)
    if not (mdir / "voxels.npz").is_file():
        raise FileNotFoundError(f"先验地图不存在: {scene}/{map_id}")
    return tr.load_or_build_traversability(mdir, force_rebuild=force_rebuild)


def get_traversability_payload(scene: str, map_id: str, force_rebuild: bool = False) -> dict:
    """编码 2.5D 可通行性代价图为轻量 JSON/b64 载荷（供 GET /api/maps/{scene}/{map_id}/traversability）。

    编码口径：
      - state_b64: uint8 (ny*nx), 0=unknown, 1=free, 2=lethal
      - cost_u8_b64: uint8 (ny*nx), 0=unknown, 255=lethal, 1..254=free 连续代价 [1.0..8.0] 线性映射
      - z_ground_cm_b64: int16 (ny*nx), -32768=unknown/NaN, 其余为 round(z_ground * 100) cm
    """
    tr = load_traversability_mod()
    tmap, cache_hit = load_or_build_map_traversability(scene, map_id, force_rebuild=force_rebuild)

    # 场景低障碍 proxy overlay：先验图载荷与规划同口径（旧图盲区格如实标 lethal，
    # UI 可通行性层与 A* 行为一致；新图上冗余无害）
    extra = _proxy_overlay_for_tmap(scene, tmap)

    state_u8 = np.ascontiguousarray(tmap.state, dtype=np.uint8)
    cost_u8 = np.zeros(tmap.state.shape, dtype=np.uint8)
    free_m = tmap.state == tr.STATE_FREE
    leth_m = tmap.state == tr.STATE_LETHAL
    if extra is not None:
        state_u8 = np.where(extra, tr.STATE_LETHAL, state_u8).astype(np.uint8)
        free_m = free_m & (~extra)
        leth_m = leth_m | extra
    cost_u8[leth_m] = 255
    if np.any(free_m):
        c_norm = np.clip((tmap.cost[free_m] - 1.0) / 7.0, 0.0, 1.0)
        cost_u8[free_m] = (1 + np.round(c_norm * 253.0)).astype(np.uint8)

    z_cm = np.full(tmap.state.shape, -32768, dtype=np.int16)
    z_ok = np.isfinite(tmap.z_ground)
    if np.any(z_ok):
        z_cm[z_ok] = np.clip(np.round(tmap.z_ground[z_ok].astype(np.float64) * 100.0),
                             -32767, 32767).astype(np.int16)

    st = tmap.stats()
    if extra is not None:
        st["proxy_overlay_cells"] = int(extra.sum())
    return {
        "scene": scene,
        "map_id": map_id,
        "cache_hit": bool(cache_hit),
        "proxy_overlay": extra is not None,
        **st,
        "components": tmap.component_info(),
        "layout": "row=y asc, col=x asc; state: 0=unknown 1=free 2=lethal; z_cm: -32768=NaN",
        "state_b64": base64.b64encode(state_u8.tobytes(order="C")).decode("ascii"),
        "cost_u8_b64": base64.b64encode(cost_u8.tobytes(order="C")).decode("ascii"),
        "z_ground_cm_b64": base64.b64encode(z_cm.tobytes(order="C")).decode("ascii"),
    }


def plan_nav_route(
    scene: str,
    map_id: str,
    start_enu: list[float] | None,
    goals_enu: list[list[float]],
    loop: bool = False,
) -> dict:
    """基于先验地图 2.5D 可通行性代价图的多目标全局规划（POST /api/patrol/plan_nav 核心）。"""
    gp = load_planner_mod()
    tmap, _ = load_or_build_map_traversability(scene, map_id)

    if start_enu is None or len(start_enu) < 2:
        if tmap.recommended_spawn is None:
            return {
                "ok": False,
                "scene": scene,
                "map_id": map_id,
                "reason_code": "empty_walkable_map",
                "reason": "所选先验地图无可通行自由区域，请重新采集先验地图",
                "suggested_spawn": None,
                "goal_index": None,
            }
        start_xy = (float(tmap.recommended_spawn[0]), float(tmap.recommended_spawn[1]))
    else:
        start_xy = (float(start_enu[0]), float(start_enu[1]))

    goals = [(float(g[0]), float(g[1])) for g in goals_enu]
    extra_lethal = _proxy_overlay_for_tmap(scene, tmap)
    res = gp.plan_route(tmap, start_xy, goals, loop=bool(loop), extra_lethal_mask=extra_lethal)
    return {
        "scene": scene,
        "map_id": map_id,
        "params_hash": tmap.params_hash,
        "proxy_overlay": extra_lethal is not None,
        **res,
    }
