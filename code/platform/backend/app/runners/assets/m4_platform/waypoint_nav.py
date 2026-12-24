# M4 平台自持训练包 · 航点跟随（票 117 刀 2 · L3→L1 桥）
# 把无人机 L3 输出（航点列）桥接到狗 L1 输入（vx/vy/wyaw 速度指令）。
# 两种转向律（kannonzaki 实测定案，票面留痕）：
#   unicycle —— 经典 pure pursuit：航向差 → wyaw、vx=cos 压速。前提"速度矢量≈体朝向"。
#   crab     —— 侧移转向：现任策略行走时体朝向与运动方向解耦（蟹行，实测 47-57°）且行走中
#               wyaw 响应不可靠（符号不稳定），唯一符号一致的转向通道是 cmd_vy（±0.3 → 运动
#               航向 ±13-16°，单调正确）——对「速度矢量」做纯追踪：err=ψ_desired-ψ_velocity
#               → cmd_vy=clamp(k·err)，cmd_wyaw=0（不激发噪声通道）。
#   票 181   —— 定距前瞻 carrot（首段地平线机理,lookahead_m）+启动 psi_v 护盾
#               （startup_shield_steps,时间窗）+枢转真停摆检测助挂（pivot_stall_steps）。
#               缺省全 0=既有口径逐位不变,网关/走查脚本显式开。
#   票 205 刀 14（棒九十二 · 2026-11-17 用户拍板采纳）—— cmd 契约 4 通道扩展：
#               update() 返回 cmd=[vx,vy,wyaw,psi_d]，第 4 通道=psi_d 腿向参考（当前
#               瞄准方位）。crab/pivot/pivot_arc 分支=carrot 后 aim 方位（dist→0 退化
#               =psi_v 既有语义逐字）；unicycle 分支=tgt 方位（dist→0 退化=yaw）；
#               done=zeros(4)。cmd[0..2] 构造行数值逐位不变（RL 3 通道域零变更：消费
#               端 gateway_velocity/eval_scene_loop/eval_coverage 三处 [0..2] 切片，
#               obs[6:9]/47 维 obs 契约/cmds.py 采样域/t117nav4 全不动）。gait 侧消费
#               （M-H3 腿向参考保持，H1_HOLD 参考源 stale _yaw_ref→psi_d）=票 205 克
#               隆件域（pw_ease_v10/trot_gait_v10，H3_MODE 缺省 0=部署形态零变更）。
#               依据=刀 12 D1 机理（H1_HOLD stale 参考≠腿向→vy 满舵压不住）+刀 13 P3
#               漂移面 6× 改善实锚（hold06 最长 walk 段漂移 8.2°=0.17× base）；存活支
#               判负读数与拍板支撑链=票 205 刀 13/14 在册。golden 锚=t220/golden_nav_
#               pre.json（变更前全场景捕获）+verify_nav_contract.py 程序化证明。
#               契约语义注记：psi_d 与 pw_ease_v10 原型同构面=分支瞄准方位通道；
#               dist→0 退化沿用产品既有语义（与原型 _psi_d_prev 沿用不同构=最小变更
#               纪律如实注，无新增状态）。
# 只做航点级跟随，不做 B2 导航栈（2.5D 代价图+A*+局部规划器，双品类方案 §10.8，范围外）。
# 纯 stdlib+numpy，无 mujoco——后端 pytest 可直接单测（test_t117_waypoint_nav.py）。
from dataclasses import dataclass, field

import numpy as np

from cmds import CMD_HIGH, CMD_LOW


@dataclass
class PursuitConfig:
    v_cmd: float = 0.5        # 前进指令 m/s（策略欠跟踪为既有水平，实速由评测如实记录）
    tolerance: float = 0.6    # 航点抵达半径 m（狗体长 ~0.7m，取宽松）
    slow_radius: float = 1.2  # 近距减速半径 m
    yaw_gain: float = 1.8     # unicycle：航向差 → wyaw 比例
    v_gain: float = 1.2       # crab：速度航向差 → cmd_vy 比例
    steer: str = "crab"       # crab（默认，实测定案）/ unicycle（对照保留）/ pure_pursuit（票 214）
    # 票 214（M1 决策④）：标准 unicycle/Pure Pursuit 跟随律（B2 rl_sar 档配套，淘汰 crab）。
    #   vy≡0；巡航 v_cmd 缺省 0.6 m/s（带 [0.55,0.75]，网关按档案映射钳幅）；接近航点减速
    #   地板 v_min=0.45 m/s（严格避策略 ≤0.30 站立死区）；tolerance=r_reach 抵达即切
    #   [0,0,0] 稳态站定（done 分支既有语义）；大航向差原地枢转下发 |wyaw|∈
    #   [pivot_wyaw_lo, pivot_wyaw_hi]（避 0.3 rad/s 拖脚区，滞回防抖）；前视 Ld=lookahead_m
    #   固定（段线上 carrot，剩余段长 ≤Ld 退回航点本体=票 181 同式）；wyaw 行走弧线
    #   =clamp(yaw_gain·wrap(ψd−ψ), ±wyaw_cap) 闭环消除策略开环偏航。带内参数缺省值=
    #   票 213 定案④，档案 JSON follower 节同源下发。旧 crab/unicycle 分支零触碰。
    v_min: float = 0.0            # 接近减速地板 m/s（pure_pursuit 必配 >0；0=既有口径零变化）
    pivot_enter_deg: float = 0.0  # 原地枢转入口航向差阈（>0 启用；pure_pursuit 必配）
    pivot_exit_deg: float = 0.0   # 原地枢转滞回退出阈（<入口）
    pivot_wyaw_lo: float = 0.0    # 枢转 |wyaw| 带下限 rad/s（如 0.60）
    pivot_wyaw_hi: float = 0.0    # 枢转 |wyaw| 带上限 rad/s（如 0.90）
    # 票 130 crab v2（缺陷 E 修复后 wyaw 通道可学才可用）：|航向差| > turn_deg 时目标在
    # 体后——strafe 域（vx≥0.3 地板 × vy≤0.4）速度矢量最大偏角 ~70°，永远够不着，crab 死锁
    # （route A 实测：三策略原地打转 36s/摔 2.8~3.1m，全部没上坡）。此时切 wyaw 转体对齐
    # （<resume_deg 滞回退出防抖）。None = 关（既有 crab 语义零变化，配旧 wyaw-盲策略用）。
    crab_turn_deg: float | None = 100.0
    crab_resume_deg: float = 60.0
    # 票 130：转体期前向弧线地板 m/s（|航向差|>90° 时 vx 不低于此值——原地转是未训技能，
    # B3 实测转体在 ~75° 停摆；行走弧线转走得通。0 = 既有口径零变化）。
    turn_vx_floor: float = 0.0
    # 票 132 F3（跟随器杠杆，预注册 .scratch/sim2real-v3/132/prereg_throat_f3.md）：unicycle
    # 分支 wyaw 上限（0 = 既有口径 clip 到 cmd_high[2]=0.6，零变化；>0 = 温和转体指令，
    # 对症 5/5 转体态 roll 侧翻的 wyaw 钉 0.60 形态）。仅 unicycle 分支生效，crab 不动。
    wyaw_cap: float = 0.0
    # 票 181 刀 1（三杠杆,预注册三版见票面执行记录;0 值=各项既有口径逐位不变）：
    startup_shield_steps: int = 0  # 启动 psi_v 护盾（步 10..N 用体朝向,N 后回既有速度门）:
                               # 启动期速度航向 ±90° 噪摆(179 fix#4 带,W1 实证 t=0~6s body
                               # 自旋 148° 触发链)不入误差环;纯时间窗（速度分布横跨噪声带,
                               # 速度门 0.35 会把稳态大半步 err 错切到体朝向=矩阵全档回归
                               # 实证,已废弃）。0 = 既有口径逐位不变。
    # 刀 1e：定距前瞻 carrot（预注册三版,机理=首段地平线）——err=atan(横偏/目标距) 对远
    # 航点几乎无感:plan_A spawn→wp0 首段 24m（基线环航点 1.4m 一颗=7 圈 vs W1 旋回,
    # 同地形同策略）→ 横偏 1-2m 仅 err 2-5°=vy 0.1 无纠偏,横偏养大到饱和带→停走/旋回
    # （179「6m 加密无效」同因:6m 仍远）。carrot=当前段线上投影前方 lookahead_m 点,
    # 剩余段长 ≤lookahead_m 退回航点本体=短段/转角既有行为逐位保留。dist/容差推进仍用
    # 真航点（推进语义零变化,只改瞄准方向）。0 = 关（逐位不变）。
    lookahead_m: float = 0.0
    arc_vx: float = 0.3        # 刀 2 枢转停摆弧线助挂的前向地板（见 pivot_stall_steps）。
    # 刀 2（枢转停摆弧线助挂）：crab_turning 中 speed<PIVOT_STALL_SPEED 持续
    # pivot_stall_steps 步且滚动窗净 yaw 进展 < PIVOT_STALL_YAW_RAD（工作枢转 ~0.05rad/s
    # ×3s=0.15rad=3× 余量）→ 判真停摆，切 pivot_arc 弧线助挂（行走中 wyaw 通道死=N1
    # 实勘,弧线不转体但保位移=几何改变 best-effort）。back-off 倒退不可用（CMD_LOW[0]=0
    # 未训倒退）。0 = 关（既有纯枢转语义零变化）。
    pivot_stall_steps: int = 0
    cmd_low: np.ndarray = field(default_factory=lambda: CMD_LOW.copy())
    cmd_high: np.ndarray = field(default_factory=lambda: CMD_HIGH.copy())

    def __post_init__(self):
        self.v_cmd = float(np.clip(self.v_cmd, self.cmd_low[0], self.cmd_high[0]))
        if self.steer not in ("crab", "unicycle", "pure_pursuit"):
            raise ValueError(f"steer 须为 crab/unicycle/pure_pursuit，收到 {self.steer!r}")
        if self.steer == "pure_pursuit":
            # 票 214：跟随律必配项 fail-fast（缺配置宁可拒绝构造，不静默退化 crab）
            if not 0.0 < self.v_min <= self.v_cmd:
                raise ValueError(f"pure_pursuit 须 0 < v_min <= v_cmd，收到 v_min={self.v_min!r}")
            if self.lookahead_m <= 0.0:
                raise ValueError("pure_pursuit 须 lookahead_m > 0（Pure Pursuit 前视 Ld）")
            if not 0.0 < self.pivot_exit_deg < self.pivot_enter_deg <= 180.0:
                raise ValueError(
                    f"pure_pursuit 须 0 < pivot_exit_deg < pivot_enter_deg <= 180，"
                    f"收到 enter={self.pivot_enter_deg!r} exit={self.pivot_exit_deg!r}")
            if not 0.0 < self.pivot_wyaw_lo <= self.pivot_wyaw_hi:
                raise ValueError(
                    f"pure_pursuit 须 0 < pivot_wyaw_lo <= pivot_wyaw_hi，"
                    f"收到 [{self.pivot_wyaw_lo!r}, {self.pivot_wyaw_hi!r}]")
        if self.crab_turn_deg is not None and not 0.0 < self.crab_turn_deg <= 180.0:
            raise ValueError(f"crab_turn_deg 须为 (0,180] 或 None，收到 {self.crab_turn_deg!r}")
        if not 0.0 <= self.wyaw_cap <= float(self.cmd_high[2]):
            raise ValueError(f"wyaw_cap 须为 [0, {float(self.cmd_high[2])}]，收到 {self.wyaw_cap!r}")
        if not 0 <= int(self.pivot_stall_steps):
            raise ValueError(f"pivot_stall_steps 须为 >=0，收到 {self.pivot_stall_steps!r}")
        if not 0 <= int(self.startup_shield_steps):
            raise ValueError(f"startup_shield_steps 须为 >=0，收到 {self.startup_shield_steps!r}")
        if not 0.0 <= self.lookahead_m <= 50.0:
            raise ValueError(f"lookahead_m 须为 [0,50]，收到 {self.lookahead_m!r}")
        if not 0.0 <= self.arc_vx <= float(self.cmd_high[0]):
            raise ValueError(f"arc_vx 须为 [0, {float(self.cmd_high[0])}]，收到 {self.arc_vx!r}")


def _wrap(a: float) -> float:
    """角度差归一到 (-pi, pi]。"""
    return float((a + np.pi) % (2 * np.pi) - np.pi)


# 票 181 域常数（预注册见票面执行记录;窗口按 50Hz 控制步标定——gateway/eval 同 dt=0.02s 口径）
PIVOT_STALL_SPEED = 0.05      # 停摆速度阈（低于枢转入口门 0.1;悬停抖动带 0.03~0.31 的下段）
PIVOT_STALL_YAW_RAD = 0.05    # 停摆窗口内净转体进展阈（工作枢转 ~0.05rad/s×3s=0.15rad=3× 余量）


def quat_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    """ZYX 欧拉 yaw 提取(den=y²+z² 标准 ZYX 口径,与 eval_scene_loop/eval_coverage/
    env_velocity 三处既有正例同式)。票 179 刀 3:网关旧内联式 den=x²+y² 把 |yaw|>90°
    的体朝向折回锐角(蟹行体漂下跟随器盲区——W1 E2E 实证:体朝 -163.6° 被读成
    -15.8°,err 恒入不了转体阈,指令平稳原地打滑 300s),收敛为单一函数共用。"""
    return float(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))


class WaypointFollower:
    """航点跟随器：update(x, y, yaw) → 速度指令 + 遥测（纯函数式，可网关/评测两用）。

    票 205 刀 14：cmd 契约 4 通道 [vx,vy,wyaw,psi_d]——第 4 通道=psi_d 腿向参考
    （当前瞄准方位，步态侧腿向保持用；RL 消费面只读 [0..2]，零行为变更）。
    """

    def __init__(self, waypoints: list[list[float]], cfg: PursuitConfig | None = None,
                 loop: bool = False):
        assert len(waypoints) >= 1, "至少 1 个航点"
        self.wps = [[float(p[0]), float(p[1])] for p in waypoints]
        self.cfg = cfg or PursuitConfig()
        self.loop = loop and len(self.wps) >= 2
        self.reset(0.0, 0.0, 0.0)

    def reset(self, x: float, y: float, yaw: float) -> None:
        self.i = 0                       # 当前目标航点下标（=len 即全部抵达）
        self.reached: list[int] = []     # 已抵达航点序号
        self.laps = 0
        self._steps = 0                  # warmup 计数：落地冲击的速度毛刺不可信（实测首步 1.5m/s）
        self._tick = 0                   # 全局步计数（50Hz 标定,票 181 停摆窗口用）
        self._crab_turning = False       # crab v2 转体态（滞回状态，episode 间复位）
        self._arc_assist = False         # 票 181 刀 2：枢转停摆弧线助挂子态（转体态内切换）
        self._stall_hist: list[tuple[int, float]] = []  # 票 181 刀 2：停摆滚动窗 (tick, yaw) 样本
        self._pp_pivoting = False        # 票 214：pure_pursuit 原地枢转滞回态（episode 间复位）
        self._start_seg = (np.asarray(self.wps[0], dtype=float),
                           np.asarray(self.wps[0], dtype=float))
        self.last_seg = self._start_seg

    def _seg_of(self, i: int) -> tuple[np.ndarray, np.ndarray]:
        """cross-track 参照段（上一航点→当前航点）；i=0 未计圈=spawn→wp0，计圈后=末点→wp0。"""
        n = len(self.wps)
        ii = i % n
        if ii == 0 and self.laps == 0:
            return self._start_seg
        jj = (ii - 1) % n
        return np.asarray(self.wps[jj], dtype=float), np.asarray(self.wps[ii], dtype=float)

    def set_start_segment(self, start_xy: list[float]) -> None:
        """cross-track 首段以 spawn 为起点（评测在 reset 后调用）。"""
        self._start_seg = (np.asarray(start_xy, dtype=float),
                           np.asarray(self.wps[0], dtype=float))
        if self.i == 0:
            self.last_seg = self._start_seg

    @property
    def target(self) -> np.ndarray:
        return np.asarray(self.wps[self.i % len(self.wps)], dtype=float)

    @property
    def done(self) -> bool:
        return self.i >= len(self.wps) and not self.loop

    def _cross_track(self, x: float, y: float) -> float:
        a, b = self.last_seg
        ab = b - a
        L2 = float(ab @ ab)
        if L2 < 1e-9:
            return float(np.hypot(x - a[0], y - a[1]))
        t = float(np.clip(((np.array([x, y]) - a) @ ab) / L2, 0.0, 1.0))
        proj = a + t * ab
        return float(np.hypot(x - proj[0], y - proj[1]))

    def update(self, x: float, y: float, yaw: float, vx_w: float = 0.0, vy_w: float = 0.0) -> dict:
        """x/y/yaw = 场景系位姿；vx_w/vy_w = 世界系实际速度（crab 律的速度航向反馈）。"""
        cfg = self.cfg
        tgt = self.target
        dist = float(np.hypot(tgt[0] - x, tgt[1] - y))

        # 抵达判定 → 推进航点（环线回到 wp0 计圈）
        if dist < cfg.tolerance and not self.done:
            self.reached.append(self.i)
            self.i += 1
            if self.loop and self.i >= len(self.wps):
                self.laps += 1
                self.i = 0
            self.last_seg = self._seg_of(self.i)
            tgt = self.target
            dist = float(np.hypot(tgt[0] - x, tgt[1] - y))

        if self.done:
            # 票 205 刀 14：4 通道契约（done=全零，psi_d 通道无瞄准面=0）
            return {"cmd": np.zeros(4), "wp_index": len(self.wps) - 1, "wp_dist": dist,
                    "heading_err": 0.0, "cross_track": self._cross_track(x, y),
                    "laps": self.laps, "done": True, "reached": list(self.reached),
                    "nav_mode": "done"}

        if cfg.steer == "pure_pursuit":
            # 票 214：标准 unicycle/Pure Pursuit（M1 决策④）——航向差对体朝向 ψ（非速度
            # 航向），vy≡0；前视 carrot（lookahead_m=Ld 固定，短段退回航点本体）；接近
            # 减速带 v_min 地板（避 ≤0.30 站立死区）；大航向差滞回入原地枢转（|wyaw| 带）。
            self._steps += 1
            self._tick += 1
            aim = tgt
            a_seg, b_seg = self.last_seg
            seg = b_seg - a_seg
            L2 = float(seg @ seg)
            if L2 > 1e-9:
                t_p = float(np.clip(((np.array([x, y]) - a_seg) @ seg) / L2, 0.0, 1.0))
                proj = a_seg + t_p * seg
                remain = float(np.hypot(b_seg[0] - proj[0], b_seg[1] - proj[1]))
                if remain > cfg.lookahead_m:
                    aim = proj + (seg / np.sqrt(L2)) * cfg.lookahead_m
            psi_d = float(np.arctan2(aim[1] - y, aim[0] - x)) if dist > 1e-6 else float(yaw)
            err = _wrap(psi_d - yaw)
            if cfg.pivot_enter_deg > 0.0:
                if self._pp_pivoting:
                    if abs(err) < np.radians(cfg.pivot_exit_deg):
                        self._pp_pivoting = False
                elif abs(err) > np.radians(cfg.pivot_enter_deg):
                    self._pp_pivoting = True
                if self._pp_pivoting:
                    w_mag = float(np.clip(cfg.yaw_gain * abs(err),
                                          cfg.pivot_wyaw_lo, cfg.pivot_wyaw_hi))
                    wyaw = w_mag if err >= 0.0 else -w_mag
                    cmd = np.array([0.0, 0.0, wyaw, psi_d])
                    return {"cmd": cmd, "wp_index": self.i,
                            "wp_dist": dist, "heading_err": err,
                            "cross_track": self._cross_track(x, y),
                            "laps": self.laps, "done": False,
                            "reached": list(self.reached), "nav_mode": "pivot"}
            vx_raw = cfg.v_cmd * min(1.0, dist / cfg.slow_radius)
            vx = float(np.clip(max(vx_raw, cfg.v_min), cfg.cmd_low[0], cfg.cmd_high[0]))
            wyaw_hi = cfg.wyaw_cap if cfg.wyaw_cap > 0.0 else cfg.cmd_high[2]
            wyaw = float(np.clip(cfg.yaw_gain * err, cfg.cmd_low[2], wyaw_hi))
            cmd = np.array([vx, 0.0, wyaw, psi_d])
            mode = "pure_pursuit"
            return {"cmd": cmd, "wp_index": self.i,
                    "wp_dist": dist, "heading_err": err,
                    "cross_track": self._cross_track(x, y),
                    "laps": self.laps, "done": False,
                    "reached": list(self.reached), "nav_mode": mode}
        if cfg.steer == "crab":
            # 速度矢量纯追踪：低速/前 10 步（落地冲击毛刺）时速度方向未定义 → 退回体朝向。
            speed = float(np.hypot(vx_w, vy_w))
            # 票 181 刀 1：启动 psi_v 护盾（纯时间窗,0=既有口径）——W1 实证启动链:t=0~6s
            # 狗自静止起步,漂移速度航向 ±90° 噪摆(179 fix#4 带 0.1~0.35)破 0.1 门即入误差
            # 环 → vy 饱和 → 体自旋 148° → 旋回死局;健康环线启动期 vy≈0 无触发。步 10..N
            # 用体朝向（spawn yaw 口径）,N 后回既有速度门;速度门 0.35 方案已废弃（速度分布
            # 横跨噪声带,稳态大半步 err 被错切到体朝向=矩阵全档回归实证）。
            if speed > 0.1 and self._steps >= 10 and (
                    cfg.startup_shield_steps <= 0 or self._steps > cfg.startup_shield_steps):
                psi_v = float(np.arctan2(vy_w, vx_w))
            else:
                psi_v = float(yaw)
            self._steps += 1
            self._tick += 1
            # 票 181 刀 1e：定距前瞻 carrot——长段（剩余 >lookahead_m）瞄准段线上前方点
            # （err=atan(横偏/3m) 放大,横偏即时受纠）,短段退回航点本体=既有转角行为。
            # dist/容差推进仍用真航点（推进语义零变化,只改瞄准方向）。
            aim = tgt
            if cfg.lookahead_m > 0.0:
                a_seg, b_seg = self.last_seg
                seg = b_seg - a_seg
                L2 = float(seg @ seg)
                if L2 > 1e-9:
                    t_p = float(np.clip(((np.array([x, y]) - a_seg) @ seg) / L2, 0.0, 1.0))
                    proj = a_seg + t_p * seg
                    remain = float(np.hypot(b_seg[0] - proj[0], b_seg[1] - proj[1]))
                    if remain > cfg.lookahead_m:
                        aim = proj + (seg / np.sqrt(L2)) * cfg.lookahead_m
            psi_d = float(np.arctan2(aim[1] - y, aim[0] - x)) if dist > 1e-6 else psi_v
            err = _wrap(psi_d - psi_v)
            # crab v2：目标在体后时 strafe 域够不着 → wyaw 转体对齐（滞回退出），
            # 转体期速度 ≈0 → psi_v 退回体朝向，航向差即转体误差（缺陷 E 修复后可学）。
            # 票 179 刀 3：入口加速度门（speed<0.1=psi_v 已退回体朝向的死锁态才允许
            # 进入）——步态抖动的瞬时速度航向噪声（0.1~0.35m/s 间 ±90° 摆动）会把
            # |err| 瞬态推过 100° 误触发枢转，滞回退出前纯转体停步：kannonzaki 基线
            # 环 6 圈级实证（117）被降为 0/8 徘徊（E2E oracle 复跑实证），恢复「行走中
            # 纯 strafe、死锁才转体」的 117 可走域语义；脱困用途保留（真停步+体后目标）。
            # 票 181 门 B（占空比停转对准）已删：N1 三轮实勘=该策略在 hautefort 上
            # (0,0,±0.6) 枢转渗漏不停（0.15-0.25m/s 北漂,60s 仅转 6°）→ psi_v 恒速度
            # 航向、err 钉 180° 不退出,枢转收敛前提（真停步）不成立。
            if cfg.crab_turn_deg is not None:
                if self._crab_turning:
                    if abs(err) < np.radians(cfg.crab_resume_deg):
                        self._crab_turning = False
                        self._arc_assist = False
                        self._stall_hist.clear()
                elif speed < 0.1 and abs(err) > np.radians(cfg.crab_turn_deg):
                    # 门 A（票 179 fix#4 语义不变）：真死锁态（停步+体后）即时入枢转。
                    self._crab_turning = True
                    self._stall_hist.clear()
                if self._crab_turning and cfg.pivot_stall_steps > 0 and not self._arc_assist:
                    # 票 181 刀 2：真停摆检测——低速持续且滚动窗（pivot_stall_steps 步）内净
                    # 转体无进展（工作枢转 ~0.05rad/s,3s 窗应有 0.15rad）→ 转体技能停摆
                    # （未训域,E 环 15/27 实录签名）→ 切弧线助挂（行走中 wyaw 通道死=N1
                    # 实勘,弧线不转体但保位移=几何改变 best-effort,网关 stuck 窗外网兜底,
                    # 严格优于钉死 ±0.6 到预算耗尽）。
                    if speed < PIVOT_STALL_SPEED:
                        self._stall_hist.append((self._tick, float(yaw)))
                        while self._stall_hist and \
                                (self._tick - self._stall_hist[0][0]) > cfg.pivot_stall_steps:
                            self._stall_hist.pop(0)
                        if len(self._stall_hist) > 1 and \
                                (self._tick - self._stall_hist[0][0]) >= cfg.pivot_stall_steps and \
                                abs(_wrap(float(yaw) - self._stall_hist[0][1])) < PIVOT_STALL_YAW_RAD:
                            self._stall_hist.clear()
                            self._arc_assist = True
                    else:
                        self._stall_hist.clear()
                if self._crab_turning:
                    if self._arc_assist:
                        cmd = np.array([float(np.clip(cfg.arc_vx, cfg.cmd_low[0], cfg.cmd_high[0])),
                                        0.0,
                                        float(np.clip(cfg.yaw_gain * err, cfg.cmd_low[2], cfg.cmd_high[2])),
                                        psi_d])   # 票 205 刀 14：第 4 通道=psi_d（aim 方位；[0..2] 逐位）
                        mode = "pivot_arc"
                    else:
                        cmd = np.array([0.0, 0.0, float(np.clip(cfg.yaw_gain * err,
                                                                cfg.cmd_low[2], cfg.cmd_high[2])),
                                        psi_d])   # 票 205 刀 14：第 4 通道=psi_d（[0..2] 逐位）
                        mode = "pivot"
                    return {"cmd": cmd, "wp_index": self.i,
                            "wp_dist": dist, "heading_err": err,
                            "cross_track": self._cross_track(x, y),
                            "laps": self.laps, "done": False,
                            "reached": list(self.reached), "nav_mode": mode}
            vy = float(np.clip(cfg.v_gain * err, cfg.cmd_low[1], cfg.cmd_high[1]))
            vx = float(np.clip(cfg.v_cmd * min(1.0, dist / cfg.slow_radius) * max(np.cos(err), 0.3),
                               cfg.cmd_low[0], cfg.cmd_high[0]))
            cmd = np.array([vx, vy, 0.0, psi_d])   # 票 205 刀 14：第 4 通道=psi_d（[0..2] 逐位）
            mode = "crab"
        else:
            heading_err = _wrap(np.arctan2(tgt[1] - y, tgt[0] - x) - yaw) if dist > 1e-6 else 0.0
            # 票 205 刀 14：psi_d=tgt 方位（dist→0 退化=yaw，与 heading_err 退化条件同式）
            psi_d_u = float(np.arctan2(tgt[1] - y, tgt[0] - x)) if dist > 1e-6 else float(yaw)
            wyaw_hi = cfg.wyaw_cap if cfg.wyaw_cap > 0.0 else cfg.cmd_high[2]
            wyaw = float(np.clip(cfg.yaw_gain * heading_err,
                                 cfg.cmd_low[2], wyaw_hi))
            vx_raw = cfg.v_cmd * max(np.cos(heading_err), 0.0) * min(1.0, dist / cfg.slow_radius)
            if cfg.turn_vx_floor > 0.0 and abs(heading_err) > np.pi / 2:
                vx_raw = max(vx_raw, cfg.turn_vx_floor)  # 弧线转：大航向差不给原地转留死角
            vx = float(np.clip(vx_raw, cfg.cmd_low[0], cfg.cmd_high[0]))
            cmd = np.array([vx, 0.0, wyaw, psi_d_u])   # 票 205 刀 14：第 4 通道=psi_d（[0..2] 逐位）
            err = heading_err
            mode = "unicycle"
        return {"cmd": cmd, "wp_index": self.i,
                "wp_dist": dist, "heading_err": err,
                "cross_track": self._cross_track(x, y),
                "laps": self.laps, "done": False,
                "reached": list(self.reached), "nav_mode": mode}
