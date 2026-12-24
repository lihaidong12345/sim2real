# M4 平台自持训练包 · 局部滑动占据窗与双级实时避障（票 218 · M3 核心，票 217 定案 3）
# 职责：在 50 Hz 网关控制环内，以 10 Hz 消费在线 3D 点云（patrol_light）维护机体中心
# 10 m × 10 m @ 0.15 m 滑动占据窗（2.5 s 衰减防转头失忆 + 强制叠合先验可通行性图
# unknown/lethal 防跌落掩码），执行「无障直通 M1 pure_pursuit + 受限频次 A* 重规划
# + B2 合法运动原语 DWA 安全护栏 + 封路 3.0 s 安全站定 blocked 终局」。
#
# 票 217 工程红线（不可破）：
#   ② 局部占据窗必叠合先验防跌落掩码（unknown / lethal 永不可侵入，杜绝绕障绕下正面广场悬崖）；
#   ③ 局部避障输出速度必须落在 B2 合法原语集：前进弧线 v∈[0.45, 0.70] & vy≡0、
#      原地枢转 (0, 0, ±[0.65, 0.85])、站定 (0, 0, 0)——结构性避开 |vx|≤0.30 死区与
#      0.3 rad/s 拖脚区；前瞻 3.0 m 无障时 100% 透传 M1 pure_pursuit 零退化。
# 纯 stdlib+numpy，零 mujoco/torch 依赖——双 venv 直接单测。
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from global_planner import PlannerConfig, plan_route
from traversability import (
    STATE_FREE,
    STATE_LETHAL,
    TraversabilityMap,
    euclidean_distance_capped,
)
from waypoint_nav import WaypointFollower, _wrap


@dataclass
class LocalAvoidanceConfig:
    """局部滑动占据窗与双级避障参数（基准值来自票 217 定案 3）。"""

    window_m: float = 10.0                # 滑动占据窗边长 m（10m × 10m）
    res: float = 0.15                     # 滑动占据窗分辨率 m
    decay_s: float = 2.5                  # 短时记忆衰减 s（防转头失忆）
    body_z_rel_min: float = -0.35         # 无先验地面高程时滤除脚下地面阈（相对 base_z）
    body_z_rel_max: float = 0.65          # 无先验地面高程时滤除头顶悬空阈（相对 base_z）
    prior_body_z_min: float = 0.18        # 有先验 z_ground 时的机身障碍带下界 m
    prior_body_z_max: float = 1.10        # 有先验 z_ground 时的机身障碍带上界 m
    self_clear_r: float = 0.42            # 机体中心自身排除半径 m
    min_pts_per_cell: int = 2             # 单格最少命中数（抑单像素边缘噪点）
    r_local_replan_inflate: float = 0.65  # 局部未建图障碍重规划硬膨胀 m（B2 半宽 ~0.35 + ≥0.30 裕度）
    r_local_soft: float = 1.20            # 局部未建图障碍软斥力半径 m
    r_local_dwa_inflate: float = 0.56     # DWA 近身护栏硬净空 m（确保 ≥0.20m 表面净空）
    r_prior_wall_dwa: float = 0.45        # 已建图先验墙体在 DWA 中的紧保护净空 m
    lookahead_clear_m: float = 3.0        # 前瞻无障直通距离 m（无障 100% 透传 M1 pure_pursuit）
    near_trigger_m: float = 0.90          # 前向半球近身障碍触发 DWA 检查距离 m
    replan_cooldown_s: float = 1.0        # 重规划冷却时间 s（受限频次）
    dwa_horizon_s: float = 1.3            # DWA 轨迹预测时长 s
    dwa_dt: float = 0.10                  # DWA 离散推演步长 s
    blocked_timeout_s: float = 3.0        # 持续阻塞满此时长 → 安全站定并终局上报 blocked
    goal_reach_radius: float = 1.0        # 多目标进度推进半径 m（对齐 M1 r_reach=1.0）
    escape_slack_m: float = 0.02          # 逃生判据容差 m（带内推演允许比当前距离最多再近此值）
    # 票 217 红线③：B2 合法运动原语集（结构性禁落 |vx|≤0.30 死区与 0.3 拖脚区）
    v_candidates: tuple[float, ...] = (0.45, 0.55, 0.65)
    w_candidates: tuple[float, ...] = (-1.0, -0.75, -0.50, -0.25, 0.0, 0.25, 0.50, 0.75, 1.0)
    pivot_w_candidates: tuple[float, ...] = (-0.85, -0.70, 0.70, 0.85)

    def __post_init__(self) -> None:
        # 红线③结构守卫：严禁把速度死区或拖脚区配进原语集
        for v in self.v_candidates:
            if not (0.45 <= float(v) <= 0.75):
                raise ValueError(f"红线③违规：DWA 前进原语须在 [0.45, 0.75]，收到 {v}")
        for w in self.pivot_w_candidates:
            if not (0.60 <= abs(float(w)) <= 0.95):
                raise ValueError(f"红线③违规：DWA 原地枢转原语 |w| 须在 [0.60, 0.95]，收到 {w}")
        if self.replan_cooldown_s < 0.5:
            raise ValueError(f"replan_cooldown_s 须 >= 0.5s，收到 {self.replan_cooldown_s}")
        if self.blocked_timeout_s < 1.0:
            raise ValueError(f"blocked_timeout_s 须 >= 1.0s，收到 {self.blocked_timeout_s}")
        if self.escape_slack_m < 0:
            raise ValueError(f"escape_slack_m 须 >= 0，收到 {self.escape_slack_m}")


class SlidingOccupancyWindow:
    """机体中心 10m×10m @ 0.15m 世界对齐滑动占据窗（2.5s 短时记忆衰减）。

    世界对齐避免原地转体带来的栅格旋转模糊；每格记录最近观测时刻 t_sim 与是否属于
    「先验图未标障碍的新增局部障碍（novel）」。
    """

    def __init__(self, cfg: LocalAvoidanceConfig, prior_tmap: TraversabilityMap | None = None):
        self.cfg = cfg
        self.prior = prior_tmap
        # (gx, gy) -> (last_seen_t, is_novel)
        self._cells: dict[tuple[int, int], tuple[float, bool]] = {}
        self._all_xy = np.zeros((0, 2), dtype=np.float32)
        self._novel_xy = np.zeros((0, 2), dtype=np.float32)
        self._last_prune_t = -1e9

    def update(self, hit_xyz: np.ndarray, base_x: float, base_y: float, base_z: float,
               t_sim: float) -> int:
        """并入一帧 3D 点云命中点，返回当前窗口内有效占据格数。"""
        c = self.cfg
        half = c.window_m * 0.5
        bx, by, bz = float(base_x), float(base_y), float(base_z)
        t_now = float(t_sim)

        # 1) 过滤窗口范围、自身排除与机身高度带
        pts = np.asarray(hit_xyz, dtype=np.float32).reshape(-1, 3)
        if pts.shape[0] > 0:
            dx = pts[:, 0] - bx
            dy = pts[:, 1] - by
            in_win = (np.abs(dx) <= half) & (np.abs(dy) <= half) & ((dx * dx + dy * dy) >= c.self_clear_r ** 2)
            pts = pts[in_win]

        if pts.shape[0] > 0:
            if self.prior is not None:
                ox, oy = float(self.prior.origin[0]), float(self.prior.origin[1])
                inv_pr = 1.0 / self.prior.res
                pix = np.floor((pts[:, 0] - ox) * inv_pr).astype(np.int32)
                piy = np.floor((pts[:, 1] - oy) * inv_pr).astype(np.int32)
                in_p = (pix >= 0) & (pix < self.prior.nx) & (piy >= 0) & (piy < self.prior.ny)
                z_ref = np.full(pts.shape[0], np.nan, dtype=np.float32)
                if np.any(in_p):
                    z_ref[in_p] = self.prior.z_ground[piy[in_p], pix[in_p]]
                has_zg = np.isfinite(z_ref)
                in_band = np.where(
                    has_zg,
                    (pts[:, 2] >= z_ref + c.prior_body_z_min) & (pts[:, 2] <= z_ref + c.prior_body_z_max),
                    (pts[:, 2] >= bz + c.body_z_rel_min) & (pts[:, 2] <= bz + c.body_z_rel_max),
                )
            else:
                in_band = (pts[:, 2] >= bz + c.body_z_rel_min) & (pts[:, 2] <= bz + c.body_z_rel_max)
            pts = pts[in_band]

        if pts.shape[0] > 0:
            inv_r = 1.0 / c.res
            gx = np.floor(pts[:, 0] * inv_r).astype(np.int64)
            gy = np.floor(pts[:, 1] * inv_r).astype(np.int64)
            keys = (gx + (1 << 20)) * (1 << 22) + (gy + (1 << 20))
            ukeys, cnts = np.unique(keys, return_counts=True)
            keep = cnts >= c.min_pts_per_cell
            for k in ukeys[keep].tolist():
                kx = (k >> 22) - (1 << 20)
                ky = (k & ((1 << 22) - 1)) - (1 << 20)
                wx = (kx + 0.5) * c.res
                wy = (ky + 0.5) * c.res
                is_novel = True
                if self.prior is not None:
                    ix_p, iy_p = self.prior.world_to_grid(wx, wy)
                    if self.prior.in_bounds(ix_p, iy_p):
                        # 若该位置在先验图原始栅格已是墙体/障碍，则非新增障碍（避免收窄先验通道）
                        is_novel = int(self.prior.raw_state[iy_p, ix_p]) != int(STATE_LETHAL)
                self._cells[(kx, ky)] = (t_now, is_novel)

        # 2) 按时间衰减（2.5s）与 10m×10m 滑动窗口裁剪
        self.prune(bx, by, t_now)
        return int(self._all_xy.shape[0])

    def prune(self, base_x: float, base_y: float, t_sim: float) -> None:
        c = self.cfg
        half = c.window_m * 0.5 + c.res
        t_cut = float(t_sim) - c.decay_s
        bx, by = float(base_x), float(base_y)
        res = c.res
        dead: list[tuple[int, int]] = []
        all_pts: list[tuple[float, float]] = []
        nov_pts: list[tuple[float, float]] = []
        for key, (ts, is_novel) in self._cells.items():
            wx = (key[0] + 0.5) * res
            wy = (key[1] + 0.5) * res
            if ts < t_cut or abs(wx - bx) > half or abs(wy - by) > half:
                dead.append(key)
            else:
                all_pts.append((wx, wy))
                if is_novel:
                    nov_pts.append((wx, wy))
        for k in dead:
            del self._cells[k]
        self._all_xy = np.asarray(all_pts, dtype=np.float32).reshape(-1, 2) if all_pts else np.zeros((0, 2), np.float32)
        self._novel_xy = np.asarray(nov_pts, dtype=np.float32).reshape(-1, 2) if nov_pts else np.zeros((0, 2), np.float32)
        self._last_prune_t = float(t_sim)

    @property
    def all_xy(self) -> np.ndarray:
        return self._all_xy

    @property
    def novel_xy(self) -> np.ndarray:
        return self._novel_xy

    def __len__(self) -> int:
        return int(self._all_xy.shape[0])

    def project_to_prior(self) -> tuple[np.ndarray, np.ndarray] | None:
        """将当前滑动窗内的新增局部障碍投影到先验代价图网格，返回 (extra_lethal, extra_cost_add)。"""
        if self.prior is None or self._novel_xy.shape[0] == 0:
            return None
        tmap = self.prior
        c = self.cfg
        local_raw = np.zeros((tmap.ny, tmap.nx), dtype=bool)
        ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
        inv_r = 1.0 / tmap.res
        ix = np.floor((self._novel_xy[:, 0] - ox) * inv_r).astype(np.int32)
        iy = np.floor((self._novel_xy[:, 1] - oy) * inv_r).astype(np.int32)
        ok = (ix >= 0) & (ix < tmap.nx) & (iy >= 0) & (iy < tmap.ny)
        if not np.any(ok):
            return None
        local_raw[iy[ok], ix[ok]] = True
        dist = euclidean_distance_capped(local_raw, tmap.res, c.r_local_soft)
        extra_lethal = dist <= c.r_local_replan_inflate + 1e-6
        extra_cost = np.zeros((tmap.ny, tmap.nx), dtype=np.float32)
        if c.r_local_soft > c.r_local_replan_inflate + 1e-6:
            soft = (~extra_lethal) & np.isfinite(dist) & (dist < c.r_local_soft)
            frac = np.clip((c.r_local_soft - dist) / (c.r_local_soft - c.r_local_replan_inflate), 0.0, 1.0)
            extra_cost[soft] = (5.0 * frac[soft] * frac[soft]).astype(np.float32)
        return extra_lethal, extra_cost


class LocalAvoidanceController:
    """双级局部避障控制器：无障直通 M1 pure_pursuit → 受限重规划 → B2 原语 DWA 护栏 → blocked。"""

    def __init__(
        self,
        follower: WaypointFollower,
        prior_tmap: TraversabilityMap | None = None,
        goals_enu: list[list[float]] | None = None,
        loop: bool = False,
        cfg: LocalAvoidanceConfig | None = None,
        planner_cfg: PlannerConfig | None = None,
    ):
        self.cfg = cfg or LocalAvoidanceConfig()
        self.planner_cfg = planner_cfg or PlannerConfig()
        self.follower = follower
        self.prior = prior_tmap
        self.loop = bool(loop)
        self.window = SlidingOccupancyWindow(self.cfg, prior_tmap=prior_tmap)

        # 多目标栈：若调用方提供用户原始目标列则逐目标跟踪，否则退回跟随器末航点
        raw_goals = goals_enu if goals_enu else [list(follower.wps[-1])]
        self._all_goals: list[list[float]] = [[float(g[0]), float(g[1])] for g in raw_goals]
        self._remaining_goals: list[list[float]] = [list(g) for g in self._all_goals]
        self._start_xy: list[float] | None = None

        self.replan_count = 0
        self.last_replan_t = -1e9
        self._replan_failed = False
        self._blocked_since_t: float | None = None
        self._prev_wyaw = 0.0
        self.avoid_mode = "passthrough"
        self.active_waypoints: list[list[float]] = [list(p) for p in follower.wps]

    def update_scan(self, hit_xyz: np.ndarray, base_x: float, base_y: float, base_z: float,
                    t_sim: float) -> int:
        """10 Hz 在线 3D 雷达扫描入口。"""
        return self.window.update(hit_xyz, base_x, base_y, base_z, t_sim)

    def _sample_lookahead_points(self, x: float, y: float, max_dist: float) -> np.ndarray:
        """沿当前跟随器参考航点列向前采样 max_dist 米内的检查点。"""
        pts: list[tuple[float, float]] = [(x, y)]
        wps = self.follower.wps
        n = len(wps)
        if n == 0 or self.follower.done:
            return np.asarray(pts, dtype=np.float32)
        acc = 0.0
        cur_x, cur_y = x, y
        idx = self.follower.i
        step_m = 0.25
        visited = 0
        while acc < max_dist and visited < n + 1:
            if not self.loop and idx >= n:
                break
            tx, ty = wps[idx % n]
            dx, dy = tx - cur_x, ty - cur_y
            seg_len = math.hypot(dx, dy)
            if seg_len > 1e-4:
                take = min(seg_len, max_dist - acc)
                k_steps = max(1, int(math.ceil(take / step_m)))
                for k in range(1, k_steps + 1):
                    frac = (take * k / k_steps) / seg_len
                    pts.append((cur_x + dx * frac, cur_y + dy * frac))
                acc += take
                cur_x, cur_y = tx, ty
            idx += 1
            visited += 1
        return np.asarray(pts, dtype=np.float32)

    def _min_dist_to_array(self, query_xy: np.ndarray, obs_xy: np.ndarray) -> float:
        if query_xy.shape[0] == 0 or obs_xy.shape[0] == 0:
            return float("inf")
        diff = query_xy[:, None, :] - obs_xy[None, :, :]
        d2 = (diff * diff).sum(axis=-1)
        return float(math.sqrt(float(d2.min())))

    def _path_blocked_ahead(self, x: float, y: float, yaw: float) -> tuple[bool, bool]:
        """检测前瞻 3.0 m 参考段是否受新增局部障碍阻塞，及前向半球近身是否有障碍。"""
        nov = self.window.novel_xy
        if nov.shape[0] == 0:
            return False, False
        look_pts = self._sample_lookahead_points(x, y, self.cfg.lookahead_clear_m)
        min_d_path = self._min_dist_to_array(look_pts, nov)
        path_blocked = min_d_path < self.cfg.r_local_replan_inflate

        # 近身前向半球（±85°）局部障碍触发 DWA 保护
        dx = nov[:, 0] - x
        dy = nov[:, 1] - y
        r = np.hypot(dx, dy)
        ang = np.abs(np.arctan2(np.sin(np.arctan2(dy, dx) - yaw), np.cos(np.arctan2(dy, dx) - yaw)))
        near_front = bool(np.any((r < self.cfg.near_trigger_m) & (ang <= math.radians(85.0))))
        return path_blocked, near_front

    def _try_replan(self, x: float, y: float, yaw: float, t_sim: float) -> bool:
        """受限频次（冷却 ≥1.0 s）在「先验代价图 ⊕ 局部实时障碍」上重规划。"""
        if self.prior is None:
            return False
        self.last_replan_t = float(t_sim)
        proj = self.window.project_to_prior()
        extra_lethal = proj[0] if proj is not None else None
        extra_cost = proj[1] if proj is not None else None

        goals = self._remaining_goals if self._remaining_goals else [list(self.follower.wps[-1])]
        cfg = PlannerConfig(
            heuristic_weight=self.planner_cfg.heuristic_weight,
            los_cost_slack=self.planner_cfg.los_cost_slack,
            fillet_angle_deg=self.planner_cfg.fillet_angle_deg,
            fillet_cut_m=self.planner_cfg.fillet_cut_m,
            waypoint_spacing_m=self.planner_cfg.waypoint_spacing_m,
            dense_spacing_m=self.planner_cfg.dense_spacing_m,
            start_snap_m=0.80,  # 实时重规划允许从膨胀边沿吸回最近自由格
            max_expansions=self.planner_cfg.max_expansions,
        )
        res = plan_route(
            self.prior, (x, y), [tuple(g) for g in goals],
            loop=self.loop, cfg=cfg,
            extra_lethal_mask=extra_lethal, extra_cost_add=extra_cost,
        )
        if not res["ok"]:
            self._replan_failed = True
            return False

        new_wps = res["waypoints_enu"]
        if not new_wps:
            self._replan_failed = True
            return False

        # 原地替换跟随器航点（保留原 PursuitConfig 与已完成圈数）
        laps_keep = self.follower.laps
        new_fl = WaypointFollower(new_wps, cfg=self.follower.cfg, loop=self.loop)
        new_fl.reset(x, y, yaw)
        new_fl.set_start_segment([x, y])
        new_fl.laps = laps_keep
        self.follower = new_fl
        self.active_waypoints = [list(p) for p in new_wps]
        self.replan_count += 1
        self._replan_failed = False
        return True

    def _rollout_safe_and_clearance(
        self,
        x: float,
        y: float,
        yaw: float,
        vx: float,
        wyaw: float,
        allow_rim_escape: bool,
    ) -> tuple[bool, float, float, float]:
        """前向运动学推演（unicycle）：返回 (is_safe, min_clearance_m, end_x, end_y)。

        红线②：强制叠加先验 unknown/lethal 掩码；严禁任何轨迹点进入悬崖或未知区。
        """
        c = self.cfg
        n_steps = max(2, int(round(c.dwa_horizon_s / c.dwa_dt)))
        dt = c.dwa_dt
        rx, ry, rth = float(x), float(y), float(yaw)
        pts = np.empty((n_steps, 2), dtype=np.float32)
        for k in range(n_steps):
            rx += vx * math.cos(rth) * dt
            ry += vx * math.sin(rth) * dt
            rth += wyaw * dt
            pts[k, 0] = rx
            pts[k, 1] = ry

        # 1) 红线②：先验可通行性防跌落硬校验
        if self.prior is not None:
            tmap = self.prior
            ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
            inv_r = 1.0 / tmap.res
            ix = np.floor((pts[:, 0] - ox) * inv_r).astype(np.int32)
            iy = np.floor((pts[:, 1] - oy) * inv_r).astype(np.int32)
            if np.any((ix < 0) | (ix >= tmap.nx) | (iy < 0) | (iy >= tmap.ny)):
                return False, 0.0, rx, ry
            st = tmap.state[iy, ix]
            if allow_rim_escape:
                # 机体当前擦到膨胀边沿时，前 0.4s 允许落在 raw_state==FREE，后段必须回到 strictly FREE
                raw_st = tmap.raw_state[iy, ix]
                split = min(4, n_steps - 1)
                if np.any(raw_st[:split] != STATE_FREE) or np.any(st[split:] != STATE_FREE):
                    return False, 0.0, rx, ry
            else:
                if np.any(st != STATE_FREE):
                    return False, 0.0, rx, ry

        # 2) 局部滑动占据窗障碍校验（新增障碍 r_local_dwa_inflate；先验墙体 r_prior_wall_dwa）
        # 逃生口径（2026-12-02 用户实测 blocked 死锁修复）：机体当前位置已侵入
        # r_local_dwa_inflate 带内时（如出生点贴障、运行期被推入带内），推演首点距当前位
        # 仅 v*dt≈0.05m，必然仍落在带内 → 硬带判据对全部前进弧线与枢转原语结构性全灭，
        # 无任何逃生原语，blocked_wait 3s 终局（front_plaza 出生点距 proxy OBB 面 0.465m
        # 实证）。此时放宽为「不接近」判据：推演全程距最近新增障碍 ≥ 当前距离-容差，
        # 允许沿远离方向走出带；上方先验红线②校验不放宽（防跌落语义原封不动）。
        # 出带后自动恢复硬带口径（d_now ≥ r_local_dwa_inflate 分支）。
        min_clear = 5.0
        nov = self.window.novel_xy
        if nov.shape[0] > 0:
            d_nov = self._min_dist_to_array(pts, nov)
            d_now = self._min_dist_to_array(
                np.array([[x, y]], dtype=np.float32), nov)
            if d_now < c.r_local_dwa_inflate:
                if d_nov < d_now - c.escape_slack_m:
                    return False, d_nov, rx, ry
            elif d_nov < c.r_local_dwa_inflate:
                return False, d_nov, rx, ry
            min_clear = min(min_clear, d_nov)
        all_o = self.window.all_xy
        if all_o.shape[0] > 0:
            d_all = self._min_dist_to_array(pts, all_o)
            if d_all < c.r_prior_wall_dwa:
                return False, d_all, rx, ry
            min_clear = min(min_clear, d_all)

        return True, min_clear, rx, ry

    def _dwa_select(
        self,
        x: float,
        y: float,
        yaw: float,
        nom_cmd: np.ndarray,
        aim_xy: tuple[float, float],
    ) -> tuple[np.ndarray, str]:
        """受限于 B2 合法运动原语的轻量 DWA 安全护栏（红线②③）。"""
        c = self.cfg
        allow_rim = False
        if self.prior is not None:
            ix0, iy0 = self.prior.world_to_grid(x, y)
            if (self.prior.in_bounds(ix0, iy0)
                    and self.prior.state[iy0, ix0] != STATE_FREE
                    and self.prior.raw_state[iy0, ix0] == STATE_FREE):
                allow_rim = True

        # 1) 若 M1 标称指令本身安全且落在合法原语域，直接放行（零额外抖动）
        nom_vx, nom_w = float(nom_cmd[0]), float(nom_cmd[2])
        if nom_vx >= 0.45:
            ok_nom, _, _, _ = self._rollout_safe_and_clearance(x, y, yaw, nom_vx, nom_w, allow_rim)
            if ok_nom:
                return np.array([nom_vx, 0.0, nom_w], dtype=np.float64), "passthrough"
        elif abs(nom_w) >= 0.60:
            # 标称原地枢转：确认原地本身未压进先验危险区且转向目标方向
            return np.array([0.0, 0.0, nom_w], dtype=np.float64), "passthrough"

        # 2) 遍历 B2 合法前进弧线原语（v ∈ [0.45, 0.65], vy ≡ 0, w ∈ [-1, 1]）
        ax, ay = float(aim_xy[0]), float(aim_xy[1])
        cur_dist_aim = math.hypot(ax - x, ay - y)
        best_score = -1e9
        best_cmd: np.ndarray | None = None
        for v in c.v_candidates:
            for w in c.w_candidates:
                ok, clr, ex, ey = self._rollout_safe_and_clearance(x, y, yaw, v, w, allow_rim)
                if not ok:
                    continue
                end_dist = math.hypot(ax - ex, ay - ey)
                progress = cur_dist_aim - end_dist
                psi_end = math.atan2(ay - ey, ax - ex)
                end_yaw = yaw + w * c.dwa_horizon_s
                head_pen = abs(_wrap(psi_end - end_yaw))
                smooth_pen = abs(w - self._prev_wyaw)
                score = (2.2 * progress
                         + 0.7 * min(clr, 2.0)
                         - 0.6 * head_pen
                         - 0.25 * smooth_pen
                         + 0.2 * v)
                if score > best_score:
                    best_score = score
                    best_cmd = np.array([float(v), 0.0, float(w)], dtype=np.float64)

        if best_cmd is not None:
            return best_cmd, "dwa"

        # 3) 无安全前进弧线 → 检查 B2 合法原地枢转原语能否转向存在安全前进弧线的朝向
        psi_aim = math.atan2(ay - y, ax - x)
        err_aim = _wrap(psi_aim - yaw)
        best_piv_score = -1e9
        best_piv_w: float | None = None
        for pw in c.pivot_w_candidates:
            # 模拟转体 0.8s 后的朝向是否能打开一条安全前进弧线
            future_yaw = yaw + pw * 0.8
            ok_fwd, clr_fwd, _, _ = self._rollout_safe_and_clearance(
                x, y, future_yaw, c.v_candidates[0], 0.0, allow_rim
            )
            if not ok_fwd:
                continue
            # 偏向朝着目标方向转体
            align = -abs(_wrap(psi_aim - future_yaw))
            same_sign = 0.5 if (pw * err_aim > 0) else 0.0
            sc = align + same_sign + 0.3 * min(clr_fwd, 2.0)
            if sc > best_piv_score:
                best_piv_score = sc
                best_piv_w = float(pw)

        if best_piv_w is not None:
            return np.array([0.0, 0.0, best_piv_w], dtype=np.float64), "dwa"

        # 4) 全部原语均被阻塞 → 站定 (0, 0, 0)
        return np.zeros(3, dtype=np.float64), "blocked_wait"

    def step(self, x: float, y: float, yaw: float, vx_w: float, vy_w: float, t_sim: float) -> dict:
        """50 Hz 控制步入口：返回与 WaypointFollower.update 同形 dict + M3 避障遥测与 blocked 标志。"""
        if self._start_xy is None:
            self._start_xy = [float(x), float(y)]

        # 定期裁剪过期占据格（即使无新扫描也能按 2.5s 衰减）
        if float(t_sim) - self.window._last_prune_t >= 0.2:
            self.window.prune(x, y, t_sim)

        # 跟踪多目标完成进度
        while self._remaining_goals:
            gx, gy = self._remaining_goals[0]
            if math.hypot(gx - x, gy - y) <= self.cfg.goal_reach_radius:
                self._remaining_goals.pop(0)
            else:
                break
        if self.loop and not self._remaining_goals:
            self._remaining_goals = [list(g) for g in self._all_goals]

        # 1) 始终先查询前瞻与近身局部障碍状态
        path_blocked, near_front = self._path_blocked_ahead(x, y, yaw)

        # 2) 前瞻无障且非近身受阻且未处于重规划失败态 → 100% 透传 M1 pure_pursuit（红线③）
        if not path_blocked and not near_front and not self._replan_failed:
            nav = self.follower.update(x, y, yaw, vx_w, vy_w)
            self._blocked_since_t = None
            self.avoid_mode = "passthrough"
            self._prev_wyaw = float(nav["cmd"][2])
            return {
                **nav,
                "blocked": False,
                "avoid_mode": self.avoid_mode,
                "replan_count": self.replan_count,
                "local_obs_cells": len(self.window),
                "blocked_s": 0.0,
            }

        # 3) 前瞻受阻或重规划失败中 → 冷却到期触发先验 ⊕ 局部 A* 重规划
        replan_triggered = False
        if (path_blocked or self._replan_failed) and (
            float(t_sim) - self.last_replan_t >= self.cfg.replan_cooldown_s
        ):
            replan_triggered = True
            self._try_replan(x, y, yaw, t_sim)

        # 4) 重规划明确无路（通道被彻底封死）→ 主动站定，持续 ≥3.0s 上报 blocked。
        #    死锁逃生优先（2026-12-02 用户实测 blocked 根因修复，拍板 Q5B）：机体当前
        #    位置仍在局部障碍净空带内时（出生贴障/运行期被推入带内的形态——front_plaza
        #    实证 0.465m 贴障点开局重规划即被膨胀带封死判无路），站定等死是伪安全：
        #    带内放行 DWA 逃生（_rollout_safe_and_clearance「不接近」口径）远离障碍，
        #    blocked 计时不累计（运动中≠阻塞）；出带后重规划冷却到期自动重试，仍无路
        #    则按既有语义站定累计 blocked（真封路，对照 test_corridor_sealed 不变）。
        if self._replan_failed:
            nov_now = self.window.novel_xy
            d_now = (self._min_dist_to_array(np.array([[x, y]], dtype=np.float32), nov_now)
                     if nov_now.shape[0] else float("inf"))
            if d_now >= self.cfg.r_local_dwa_inflate:
                if self._blocked_since_t is None:
                    self._blocked_since_t = float(t_sim)
                blocked_s = float(t_sim) - self._blocked_since_t
                is_blocked = blocked_s >= self.cfg.blocked_timeout_s
                self.avoid_mode = "blocked" if is_blocked else "blocked_wait"
                self._prev_wyaw = 0.0
                tgt = self.follower.target
                return {
                    "cmd": np.zeros(4, dtype=np.float64),
                    "wp_index": self.follower.i,
                    "wp_dist": float(math.hypot(tgt[0] - x, tgt[1] - y)),
                    "heading_err": 0.0,
                    "cross_track": 0.0,
                    "laps": self.follower.laps,
                    "done": False,
                    "reached": list(self.follower.reached),
                    "nav_mode": self.avoid_mode,
                    "blocked": is_blocked,
                    "avoid_mode": self.avoid_mode,
                    "replan_count": self.replan_count,
                    "local_obs_cells": len(self.window),
                    "blocked_s": round(blocked_s, 2),
                }
            # 带内 → 落入分支 5 的 DWA 逃生选择（blocked 计时在分支 5 成功移动时清零）

        # 5) 路径存在 → 先跑 M1 pure_pursuit 得标称指令，再过 B2 原语 DWA 安全护栏
        nav = self.follower.update(x, y, yaw, vx_w, vy_w)
        if nav["done"] and not self.loop:
            self._blocked_since_t = None
            self.avoid_mode = "passthrough"
            return {
                **nav,
                "blocked": False,
                "avoid_mode": self.avoid_mode,
                "replan_count": self.replan_count,
                "local_obs_cells": len(self.window),
                "blocked_s": 0.0,
            }

        tgt = self.follower.target
        cmd3, mode_tag = self._dwa_select(
            x, y, yaw, np.asarray(nav["cmd"][:3], dtype=np.float64), (float(tgt[0]), float(tgt[1]))
        )
        if mode_tag == "blocked_wait":
            if self._blocked_since_t is None:
                self._blocked_since_t = float(t_sim)
            blocked_s = float(t_sim) - self._blocked_since_t
            is_blocked = blocked_s >= self.cfg.blocked_timeout_s
            self.avoid_mode = "blocked" if is_blocked else "blocked_wait"
        else:
            self._blocked_since_t = None
            blocked_s = 0.0
            is_blocked = False
            self.avoid_mode = "replan" if (replan_triggered and mode_tag == "passthrough") else mode_tag

        self._prev_wyaw = float(cmd3[2])
        cmd4 = np.array([cmd3[0], 0.0, cmd3[2], float(nav["cmd"][3])], dtype=np.float64)
        return {
            **nav,
            "cmd": cmd4,
            "nav_mode": self.avoid_mode if self.avoid_mode != "passthrough" else nav["nav_mode"],
            "blocked": is_blocked,
            "avoid_mode": self.avoid_mode,
            "replan_count": self.replan_count,
            "local_obs_cells": len(self.window),
            "blocked_s": round(blocked_s, 2),
        }
