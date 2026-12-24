# M4 平台自持训练包 · 奖励与终局判定（纯 numpy，可脱离 MuJoCo 测试）
# 速度跟踪口径 = 票据 04 三方一致（legged_gym / unitree_rl_gym / IsaacLab）：
#   r_lin = 1.0·exp(-‖v_xy − cmd_xy‖²/σ²)   r_ang = 0.5·exp(-(ω_z − cmd_z)²/σ²)   σ² = 0.25
# 打滑恢复 = 足端接触期水平滑动惩罚（feet_slip 类，票据 04：社区 −0.1~−1.0 量级，取 −0.05·均速温和起档）。
import numpy as np

TRACKING_SIGMA2 = 0.25
W_TRACK_LIN = 1.0
W_TRACK_ANG = 0.5
W_UPRIGHT = 0.3
W_SLIP = 0.05
W_TORQUE = 0.002
R_SUCCESS = 8.0
R_FALL = -5.0
# 票 117 刀 3：线性跟踪参考系。legged_gym 三方口径的 v_xy 是 base frame——世界系实现下
# 狗响应 wyaw 转体即令世界系速度偏离 cmd，转向在奖励上自我惩罚（策略学成忽略 wyaw + 蟹行，
# 117 三轮再训练不转向的根因）。lin_frame=body 把跟踪误差旋到体系，转向与前进解耦。
LIN_FRAMES = ("world", "body")
# 成功口径：撑满 10s 且跟踪 RMS < 0.25 m/s（= tracking σ），狭窄空间另加不出梁
TRACK_RMS_PASS = 0.25
MAX_EP_STEPS = 500  # CTRL_DT 0.02 × 500 = 10s 一条


class RewardWeights:
    """票 111：可配权重束（字段名与 train_cfg.REWARD_DEFAULTS 键一致）。
    默认 = 模块常量——不传 cfg 的调用方（gateway/eval/既有测试）行为零变化。"""

    def __init__(self, w_track_lin: float = W_TRACK_LIN, w_track_ang: float = W_TRACK_ANG,
                 w_upright: float = W_UPRIGHT, w_slip: float = W_SLIP,
                 w_torque: float = W_TORQUE, tracking_sigma2: float = TRACKING_SIGMA2,
                 max_ep_steps: float = MAX_EP_STEPS, lin_frame: str = "world",
                 cmd_wyaw_zero_p: float = 0.0, gait_phase: bool = False,
                 cmd_resample_s: float = 0.0, cmd_nonzero_probs: list | None = None,
                 w_stand_still: float = 0.0, foot_reward_gate: bool = False,
                 terrain_curriculum: bool = False, terrain_levels: int = 10,
                 terrain_kind_curriculum: bool = False, terrain_lateral_p: float = 0.0,
                 terrain_kind_grid: bool = False, height_scan: bool = False,
                 descent_turn_p: float = 0.0, turn_gentle_p: float = 0.0,
                 w_air_time: float = 0.0, w_clearance: float = 0.0,
                 w_action_rate: float = 0.0, w_pose: float = 0.0,
                 w_progress: float = 0.0, w_overspeed: float = 0.0,
                 cmd_start_struct_p: float = 0.0, skill_npz: str = "",
                 spawn_jitter_m: float = 0.0, spawn_yaw_jitter_rad: float = 0.0,
                 cmd_pivot_seg_p: float = 0.0, cmd_pivot_seg_rad: float = 1.0,
                 cmd_straight_seg_p: float = 0.0, cmd_arc_seg_p: float = 0.0,
                 w_straight_endure: float = 0.0, w_straight_drift: float = 0.0,
                 w_straight_track: float = 0.0,
                 w_yaw_sign: float = 0.0, w_act_l2: float = 0.0,
                 success_rms_pass: float = TRACK_RMS_PASS, success_rms_pass_start: float = 0.0,
                 success_rms_pass_anneal: float = 0.0):
        self.w_track_lin = w_track_lin
        self.w_track_ang = w_track_ang
        self.w_upright = w_upright
        self.w_slip = w_slip
        self.w_torque = w_torque
        self.tracking_sigma2 = tracking_sigma2
        # 票 117：episode 步长可配（训练侧持续转向任务需要长 episode；默认=常量零变化）
        self.max_ep_steps = int(max_ep_steps)
        # 票 117 刀 3：线性跟踪参考系（默认 world = 既有世界系口径零变化）
        if lin_frame not in LIN_FRAMES:
            raise ValueError(f"lin_frame 须为 {'/'.join(LIN_FRAMES)}，收到 {lin_frame!r}")
        self.lin_frame = lin_frame
        # 票 112.0 nav5：cmd_wyaw 采样零质量概率（env reset 采样用；默认 0 = 既有均匀采样）
        self.cmd_wyaw_zero_p = float(cmd_wyaw_zero_p)
        # 票 124 刀 1：步态相位观测开关（任务旋钮，沿 max_ep_steps/lin_frame 先例；
        # 默认 False = obs 45 维，训练/评测路径零变化）
        self.gait_phase = bool(gait_phase)
        # 票 130 刀 1 · 指令鲁棒化三件套（mujoco_playground joystick 同款；默认全关零变化）
        self.cmd_resample_s = float(cmd_resample_s)
        # 复盘 A3：**非零概率** [p_vx,p_vy,p_wyaw]（参考 b=[0.9,0.25,0.5] 是逐轴非零概率；
        # 旧键 cmd_zero_probs 语义相反，已废弃）
        self.cmd_nonzero_probs = (None if cmd_nonzero_probs is None
                                  else [float(v) for v in cmd_nonzero_probs])
        self.w_stand_still = float(w_stand_still)
        self.foot_reward_gate = bool(foot_reward_gate)
        # 票 130 刀 2 · 程序化地形课程（legged_gym terrain 同款；默认关 = box 槽位世界零变化）
        self.terrain_curriculum = bool(terrain_curriculum)
        self.terrain_levels = int(terrain_levels)
        # 复盘 A2：分 kind 课程（按难度级逐阶段放开 flat→ramp→stairs→rough/mixed）
        self.terrain_kind_curriculum = bool(terrain_kind_curriculum)
        # 票 130 斜坡专项：ramp 世界 y 向横坡概率（默认 0 = 既有纵坡口径）
        self.terrain_lateral_p = float(terrain_lateral_p)
        # 票 130 Phase E：per-kind 难度格（全 kind 参与且各记各的难度级；与
        # terrain_kind_curriculum 互斥——校验在 train_cfg.parse_reward，此处只透传）
        self.terrain_kind_grid = bool(terrain_kind_grid)
        # 票 130 刀 3：高度扫描观测开关（obs 契约 v3；env 消费，reward 侧只透传）
        self.height_scan = bool(height_scan)
        # 票 132 主刀 T1：descent kind 弧线转故障指令耦合概率（env reset 采样用；
        # 默认 0 = 既有采样逐位零变化）
        self.descent_turn_p = float(descent_turn_p)
        # 票 132 T3：温和转体耦合概率（env reset 采样用；descent 分支除外；
        # 默认 0 = 既有采样逐位零变化）
        self.turn_gentle_p = float(turn_gentle_p)
        # 复盘 A4：参考机制的足奖励四项（默认 0 = 既有路径零变化；全部按 moving 门控）
        self.w_air_time = float(w_air_time)
        self.w_clearance = float(w_clearance)
        self.w_action_rate = float(w_action_rate)
        self.w_pose = float(w_pose)
        # 票 189 刀 2（候选②）：前进进度奖励权重（默认 0 = 既有路径零变化）
        self.w_progress = float(w_progress)
        # 票 189 刀 5（候选⑥子刀）：超指令速度惩罚权重（默认 0 = 既有路径零变化）
        self.w_overspeed = float(w_overspeed)
        # 票 189 刀 6（候选⑦）：起步段结构指令族注入概率（env 重采样事件消费；默认 0 =
        # 既有均匀采样零变化，不抽额外随机数）
        self.cmd_start_struct_p = float(cmd_start_struct_p)
        # 票 189 刀 7（候选⑤）：域内技能先验 obs 段——教师冻结 npz 路径（env 消费，
        # reward 侧只透传，gait_phase/height_scan 同纪律；教师=零 fall+wyaw 活的域内
        # 技能 ckpt，环境内并行闭环，其动作作为 obs 尾段喂入学生）。默认 "" = 关
        # （obs 45/47/234 维零变化，不建教师、不耗 RNG）
        self.skill_npz = str(skill_npz)
        # 票 189 刀 9（候选②）：场景 spawn 随机化——盘内均匀偏移半径（m）与朝向扰动
        # 半幅（rad，env_scene.reset 消费；默认 0 = 既有固定 spawn 零变化，不抽随机数）
        self.spawn_jitter_m = float(spawn_jitter_m)
        self.spawn_yaw_jitter_rad = float(spawn_yaw_jitter_rad)
        # 票 189 刀 10（枢转专项段结构）：pivot 段注入概率与 signed yaw 进展目标（env
        # 重采样事件 + 段内逐控制步消费；默认 0 = 既有路径零变化、不抽额外随机数）
        self.cmd_pivot_seg_p = float(cmd_pivot_seg_p)
        self.cmd_pivot_seg_rad = float(cmd_pivot_seg_rad)
        # 票 189 刀 26（长直线专项·指令结构注入）：重采样事件以该概率开启长直行段
        # （cmd=[U(vx 带),0,0] 保持 U(20,30)s 连续——env_velocity._start_straight_seg
        # 消费；带常量 STRAIGHT_SEG_S/STRAIGHT_SEG_VX 本模块）。默认 0 = 不抽额外
        # 随机数、既有路径逐位零变化（cmd_pivot_seg_p 同纪律）。
        self.cmd_straight_seg_p = float(cmd_straight_seg_p)
        # 票 189 刀 30（G7/G8 运动面·回线/环线专项）：弧线段注入概率（结构轴，奖励
        # 面零改动；带常量 ARC_SEG_S/VX/WYAW 本模块全复用系谱带）。默认 0 = 不抽
        # 额外随机数、既有路径逐位零变化（cmd_straight_seg_p 同纪律）。
        self.cmd_arc_seg_p = float(cmd_arc_seg_p)
        # 票 189 刀 27（长直线成立面·奖励面加项单变量双臂）：直行段内奖励面两键
        # （v213 候选 1 奖励面分支仅剩的两键；刀 26 成立分支触发后按「成立面往上
        # 封顶 24m」加项）。两键都只在长直行段活动期生效（env _straight_until 非
        # None）——段外零代价零梯度（与 w_progress/w_overspeed 的全域面刻意不同：
        # 本刀对症面 = 段内耐力/航向保持，不改段外既有奖励面拓扑）。
        # 缺省 0 = 既有路径零变化（仅乘法短路，零 RNG 零额外状态读取）。
        self.w_straight_endure = float(w_straight_endure)
        self.w_straight_drift = float(w_straight_drift)
        # 票 189 刀 32（奖励面收入轴延伸·走廊跟踪奖励）：直行段末跟踪质量分档奖权重
        # （段解除时按段内累计 lin_err 均值分档一次性计奖；env _straight_state 账本
        # 自持）。缺省 0 = 既有路径零变化（仅乘法短路，零 RNG 零额外状态读取）。
        self.w_straight_track = float(w_straight_track)
        # 票 189 刀 11（枢转符号专项）：显式 yaw 符号奖励权重（env 逐控制步消费；
        # 默认 0 = 既有路径零变化，仅乘法短路不读状态）
        self.w_yaw_sign = float(w_yaw_sign)
        # 票 189 刀 13（候选①动作工作点/饱和修复）：动作盒超额平方惩罚权重（env 逐控制步
        # 消费；默认 0 = 既有路径零变化，仅乘法短路不读状态）
        self.w_act_l2 = float(w_act_l2)
        # 票 189 刀 19（时域轴连动 success 判据课程化）：success 的 RMS 阈三层——
        #   success_rms_pass = 设定点/下限（默认 TRACK_RMS_PASS=0.25 = 既有口径零变化）
        #   success_rms_pass_start = 课程起点（>0 开启；默认 0 = 关，阈值恒=pass、不读状态）
        #   success_rms_pass_anneal = 每回合调整步长（success 收紧→pass，fall/off_beam 放宽
        #   →start；默认 0 = 不动作）。曲线状态在 env（逐 worker），确定性零 RNG。
        self.success_rms_pass = float(success_rms_pass)
        self.success_rms_pass_start = float(success_rms_pass_start)
        self.success_rms_pass_anneal = float(success_rms_pass_anneal)


_DEFAULT_W = RewardWeights()


def lin_frame_vel(v_xy, yaw: float, frame: str = "world") -> np.ndarray:
    """世界系水平速度 → 与 cmd 同参考系的线速度（票 117 刀 3）。
    frame=world 原样返回（既有口径）；frame=body 旋转到机体坐标系——yaw=0 时两者重合，
    yaw=π/2（体朝 +y）时世界 (1,0) → 体系 (0,-1)（体系 x=体前向）。"""
    if frame not in LIN_FRAMES:
        raise ValueError(f"frame 须为 {'/'.join(LIN_FRAMES)}，收到 {frame!r}")
    v = np.asarray(v_xy, dtype=np.float64)
    if frame == "world":
        return v
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])


def lin_tracking(v_xy: np.ndarray, cmd_xy: np.ndarray, cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    err = np.asarray(v_xy, dtype=np.float64) - np.asarray(cmd_xy, dtype=np.float64)
    return float(w.w_track_lin * np.exp(-float(err @ err) / w.tracking_sigma2))


def ang_tracking(wz: float, cmd_wyaw: float, cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    d = float(wz) - float(cmd_wyaw)
    return float(w.w_track_ang * np.exp(-(d * d) / w.tracking_sigma2))


def slip_penalty(foot_slide_speeds: np.ndarray, cfg: RewardWeights | None = None,
                 moving: bool = True) -> float:
    """足端接触期水平滑动速度均值 → 负奖励（无接触足不计）。
    moving=False 且 foot_reward_gate 开（票 130 刀 1）→ 0：站立指令下足底微滑不罚
    （与 stand_still 姿态代价分工——slip 只在行走语义下生效），门控关 = 既有口径零变化。"""
    w = cfg or _DEFAULT_W
    if not moving and getattr(w, "foot_reward_gate", False):
        return 0.0
    arr = np.asarray(foot_slide_speeds, dtype=np.float64)
    if arr.size == 0:
        return 0.0
    return -float(w.w_slip * arr.mean())


def torque_penalty(tau: np.ndarray, dq: np.ndarray, cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    return -float(w.w_torque * float(np.abs(np.asarray(tau) * np.asarray(dq)).sum()) / 12.0)


def upright_reward(tilt_deg: float, cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    return float(w.w_upright * max(0.0, 1.0 - float(tilt_deg) / 45.0))


# 票 130 刀 1：移动/站立判据阈（mujoco_playground 同款 cmd 模长门）
MOVE_GATE_NORM = 0.01
# 复盘 A3：参考实现的逐轴保持概率——本步是否更新该轴
CMD_UPDATE_P = 0.5


def update_command(cmd: np.ndarray, y: np.ndarray, nonzero_probs,
                   rng: np.random.Generator) -> np.ndarray:
    """playground sample_command 更新式（纯函数，可单测）：

        z_k ~ Bernoulli(nonzero_probs)   # 新目标该轴是否非零
        w_k ~ Bernoulli(0.5)             # 该轴本步是否更新
        x ← x − w·(x − y·z)

    y 为新采样目标（均匀指令域），x 为旧指令。返回新指令（不改入参）。
    nonzero_probs=None → 全轴直接取 y（= 既有重采样语义，默认路径零变化）。"""
    cmd = np.asarray(cmd, dtype=np.float64)
    y = np.asarray(y, dtype=np.float64)
    if nonzero_probs is None:
        return y.copy()
    z = (rng.random(3) < np.asarray(nonzero_probs, dtype=np.float64)).astype(np.float64)
    w = (rng.random(3) < CMD_UPDATE_P).astype(np.float64)
    return cmd - w * (cmd - y * z)


def stand_still_cost(q: np.ndarray, stance_q: np.ndarray,
                     cfg: RewardWeights | None = None) -> float:
    """站立姿态代价（票 130 刀 1，playground _cost_stand_still 的本栈映射）：
    cmd 全零（‖cmd‖≤MOVE_GATE_NORM）时惩罚关节偏离 STANCE_Q——治 128c「平坦处极限环」
    的站姿抖动。负奖励；权重 0 = 关。门控（cmd 强度）由 env 侧判（moving 参数语义相反）。"""
    w = cfg or _DEFAULT_W
    if w.w_stand_still <= 0.0:
        return 0.0
    d = (np.asarray(q, dtype=np.float64) - np.asarray(stance_q, dtype=np.float64)) / 0.5
    return -float(w.w_stand_still * np.mean(d * d))


# ---- 复盘 A4：参考机制的足奖励四项（mujoco_playground/legged_gym 同款，全部 moving 门控）----
FEET_AIR_TIME_MIN = 0.10      # 计奖的最小腾空时长 s（参考 feet_air_time 阈值）
FEET_CLEARANCE_TARGET = 0.08  # 摆动足目标离地高度 m
FEET_CLEARANCE_TOL = 0.05     # 容差带（带内不罚）


def feet_air_time_reward(air_times: np.ndarray, first_contact: np.ndarray,
                         moving: bool, cfg: RewardWeights | None = None) -> float:
    """触地瞬间奖励「迈步腾空时长」——抗站立塌陷的核心正激励（参考 feet_air_time）。
    只在移动指令下计；站立（moving=False）或权重 0 → 0。"""
    w = cfg or _DEFAULT_W
    if not moving or w.w_air_time <= 0.0:
        return 0.0
    a = np.asarray(air_times, dtype=np.float64)
    m = np.asarray(first_contact, dtype=bool)
    if a.size == 0:
        return 0.0
    return float(w.w_air_time * float(np.maximum(a - FEET_AIR_TIME_MIN, 0.0)[m].sum()))


def feet_clearance_penalty(swing_clearances: np.ndarray, moving: bool,
                           cfg: RewardWeights | None = None) -> float:
    """摆动足离地高度偏离目标（0.08m±0.05）的负奖励；站立/权重 0 → 0。"""
    w = cfg or _DEFAULT_W
    if not moving or w.w_clearance <= 0.0:
        return 0.0
    c = np.abs(np.asarray(swing_clearances, dtype=np.float64) - FEET_CLEARANCE_TARGET)
    if c.size == 0:
        return 0.0
    return -float(w.w_clearance * float(np.maximum(c - FEET_CLEARANCE_TOL, 0.0).mean()))


def action_rate_penalty(a: np.ndarray, a_prev: np.ndarray, moving: bool,
                        cfg: RewardWeights | None = None) -> float:
    """动作变化率负奖励（−w·mean((a−a_prev)²)）；站立/权重 0 → 0。"""
    w = cfg or _DEFAULT_W
    if not moving or w.w_action_rate <= 0.0:
        return 0.0
    d = np.asarray(a, dtype=np.float64) - np.asarray(a_prev, dtype=np.float64)
    return -float(w.w_action_rate * float(np.mean(d * d)))


def pose_penalty(q: np.ndarray, stance_q: np.ndarray, moving: bool,
                 cfg: RewardWeights | None = None) -> float:
    """行走姿态偏离标称站姿的负奖励（−w·mean(((q−stance)/0.5)²)）；站立/权重 0 → 0。
    站立段由 stand_still_cost 承担，两机制不重叠。"""
    w = cfg or _DEFAULT_W
    if not moving or w.w_pose <= 0.0:
        return 0.0
    d = (np.asarray(q, dtype=np.float64) - np.asarray(stance_q, dtype=np.float64)) / 0.5
    return -float(w.w_pose * float(np.mean(d * d)))


# 票 189 刀 2（候选②）：前进进度奖励——沿指令方向的实际速度投影（钳到指令幅值），
# 「持续前进」本身计正激励，对症刀 1 域训练「不动=不摔」冻走强化（严苛地形上指数
# 跟踪在站/挪两态间梯度消失，upright 无风险收入使冻结成保守最优）。默认权重 0 =
# 零变化；moving 门控与足奖励四项同族；指令平移分量 ≤门（原地枢转）不计——枢转
# 语义由 ang_tracking 承担，进度项不与枢转门判冲突。v_lin 与 cmd 须同参考系
# （lin_frame=body 时同为体系，与跟踪口径一致）。
def progress_reward(v_lin: np.ndarray, cmd: np.ndarray, moving: bool,
                    cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    if not moving or w.w_progress <= 0.0:
        return 0.0
    c = np.asarray(cmd[:2], dtype=np.float64)
    speed = float(np.hypot(c[0], c[1]))
    if speed <= MOVE_GATE_NORM:
        return 0.0
    v = np.asarray(v_lin, dtype=np.float64)
    proj = float(v @ (c / speed))
    return float(w.w_progress * float(np.clip(proj, 0.0, speed)))


# 票 189 刀 5（候选⑥子刀）：超指令速度惩罚——A4 实锤直行 speed_mean 0.59~0.71 超
# 指令 0.5 =「敢动」学到而「稳动」未解耦（前进承诺过冲→满速摔）。惩罚实际平移速度
# 幅值超出指令平移幅值的部分（线性，指令内零惩罚——欠速不受罚由跟踪项承担）；
# cmd 平移分量≤门（原地枢转/站立）时任何平移速度全计 = 枢转漂移/站立蠕移同面受罚
# （G2 漂移域对症），故不设 moving 门控（与足奖励四项/进度项的 moving 门控刻意不同）。
# v_lin 与 cmd 须同参考系（lin_frame=body 时同为体系，与跟踪口径一致）；幅值口径
# 对参考系旋转不变。默认权重 0 = 零变化。
def overspeed_penalty(v_lin: np.ndarray, cmd: np.ndarray,
                      cfg: RewardWeights | None = None) -> float:
    w = cfg or _DEFAULT_W
    if w.w_overspeed <= 0.0:
        return 0.0
    v = np.asarray(v_lin, dtype=np.float64)
    c = np.asarray(cmd[:2], dtype=np.float64)
    excess = max(0.0, float(np.hypot(v[0], v[1])) - float(np.hypot(c[0], c[1])))
    return -float(w.w_overspeed) * excess


# 票 189 刀 6（候选⑦）：起步段结构指令族——跟随器走廊口径起步段三态实录
# （A5 K50 N1 trace，0/41 stuck 241.9s）：pivot（枢转对准 cmd=(0,0,±0.6)）/
# pivot_arc（弧线转 cmd=(0.3,0,±0.6)=行走+转体组合）/crab（枢转退出态
# cmd=(0.25~0.5,±0.4 饱和,0)）。实录极限环：crab vy 饱和 → 体朝向持续旋转
# （wz −0.5~−0.85rad/s，ang_tracking 违背）→ 速度航向旋转 → err 爆 → pivot
# 重入 → |err|<60° 退出 → crab vy 再饱和。「起步+realign+持续前进」组合能力
# 缺口 = 该指令族的**持续执行**与 **abrupt 互转**在均匀域覆盖不足（uniform 下
# |vy|≥0.25 且 wyaw≈0 的持续段占比低）。采样 = 三态均匀 1/3 + 侧向 ±1 对称；
# 直接置令（跟随器切换为单步 abrupt，不经 z/w 更新式——z Bernoulli 会把结构
# 目标逐轴零化稀释）；保持时长沿用 cmd_resample_s 指数机制。注入概率默认 0 =
# 既有采样零变化（不抽额外随机数，descent_turn_p/turn_gentle_p 同纪律）。
START_STRUCT_PIVOT_WYAW = (0.4, 0.6)  # 枢转角速度带（跟随器 yaw_gain×err 饱和带同域）
START_STRUCT_ARC_VX = (0.2, 0.4)      # 弧线转前进带（pivot_arc arc_vx=0.3 为中心）
START_STRUCT_CRAB_VX = (0.25, 0.5)    # 蟹行退出态前进带（v_cmd 全速~退出 vx 0.25）
START_STRUCT_CRAB_VY = (0.25, 0.4)    # 蟹行侧移带（vy 饱和触发带，域边 0.4 含）

# 票 189 刀 10（枢转专项段结构）：段内闭环 pivot→前进——网关 pivot 段的最小同构：
# 发 cmd=[0,0,±wyaw]，**以策略自身 signed yaw 进展 ≥ cmd_pivot_seg_rad 判完成**
# （非固定保持时长），完成/超时即接前进段 cmd=[U(vx 带),0,0]（网关 |err|<60° 退出→
# 前进）。错误方向不产生进展 → 段内 ang_tracking 逐控制步双倍受罚（err=2×wyaw），
# 方向符号被直接约束；刀 6 固定时长结构段做不到这一点（方向错了也照样到时结束）。
PIVOT_SEG_WYAW = (0.4, 0.6)       # 枢转段 wyaw 幅值带（=START_STRUCT_PIVOT_WYAW 同带）
PIVOT_SEG_ADV_VX = (0.4, 0.6)     # 枢转完成后的前进段 vx 带（网关 v_cmd 0.5 同带）
PIVOT_SEG_TIMEOUT_FACTOR = 3.0    # 超时 = rad/min(wyaw)×3（1.0rad→7.5s=真停摆判停）

# 票 189 刀 26（长直线专项·指令结构注入）：长直行段参数带——重采样事件以
# cmd_straight_seg_p 概率发 cmd=[U(0.4,0.6),0,0] 并保持 U(20,30)s 连续（abrupt 置令、
# 段活动期屏蔽普通重采样，与 pivot 段同构）。vx 带 = 网关 v_cmd 0.5 同带
# （=PIVOT_SEG_ADV_VX 同值，与直行探针/W0 (0.5,0,0) 工况覆盖）；时长带 = handoff v215
# 推荐形态逐字（「保持 20-30s 的连续直行段」——resample 8s 从不要求 >8s 直行的缺口面）。
# 训练分布缺口 = 指令结构（非场景资产）：proc 世界无边界无墙，scan 坪界 10.7m 封顶
# 只约束评测场（刀 25 标定），训练面注入长直线指令结构段即对症。
STRAIGHT_SEG_S = (20.0, 30.0)     # 段保持时长带（s，逐段均匀抽取）
STRAIGHT_SEG_VX = (0.4, 0.6)      # 段 vx 带（网关 v_cmd 0.5 同带）

# 票 189 刀 30（G7/G8 运动面·回线/环线专项）弧线段带常量：结构注入轴（奖励面零改动）。
# 对症缺口 = t189g78 分解实锤的环线始发力学：wp0→wp1 90° 转弯欠转（12s 净转
# 0.69~1.52rad）+ 前冲超速（vx 0.27~0.31 > cmd 0.15）=「边走边转」的持续弯道指令
# 从不被要求（普通重采样指数保持 8s + 轴独立 Bernoulli 零化稀释组合指令）。带全复用
# 系谱：vx = START_STRUCT_ARC_VX（刀 6 起步弧线带）、|wyaw| = PIVOT_SEG_WYAW
# （刀 10 枢转带/网关同域）、时长带类比直行段（刀 26）取 (15,25)s——弧线 90° 弯仅需
# ~3s，更长保持=把「边走边转」练成持续技能而非瞬态。
ARC_SEG_S = (15.0, 25.0)          # 弧线段保持时长带（s，逐段均匀抽取）
ARC_SEG_VX = (0.2, 0.4)           # 弧线段前进带（=START_STRUCT_ARC_VX 同带）
ARC_SEG_WYAW = (0.4, 0.6)         # 弧线段|wyaw|带（=PIVOT_SEG_WYAW 同带；符号逐段均匀）

# 票 189 刀 27（奖励面加项单变量双臂）两键带常量：
STRAIGHT_ENDURE_M = 5.0           # 耐力里程碑间隔（m）：段内净位移每跨一档计一次奖


def straight_endure_reward(dist_m: float, paid: int,
                           cfg: RewardWeights | None = None) -> tuple[float, int]:
    """直行段耐力里程碑奖励（刀 27 臂 A 实验轴）：段起点以来净位移 dist_m 每跨
    STRAIGHT_ENDURE_M 一档计 +w·1（一次性里程碑，不逐帧重复计——「耐力」语义 =
    持续前进到达里程碑，非瞬时速度，瞬时面已由 w_progress/跟踪项承担）。
    v213 候选 1 原案「耐力奖励里程碑」在 scan 坪界（>10.66m 不可走）不可训练不可测
    （刀 25 标定证伪前提）；刀 26 指令结构注入成立后 proc 训练面段内净位移无界，
    里程碑可训练（prereg 冻结依据）。返回（奖励, 新已计数）——里程碑账本由 env
    逐段自持（_straight_state，确定性零 RNG）；权重 0 → (0.0, paid) 零变化。"""
    w = cfg or _DEFAULT_W
    if w.w_straight_endure <= 0.0:
        return 0.0, int(paid)
    m = int(float(dist_m) / STRAIGHT_ENDURE_M)
    if m <= int(paid):
        return 0.0, int(paid)
    return float(w.w_straight_endure * (m - int(paid))), m


def straight_drift_penalty(dyaw: float, cfg: RewardWeights | None = None) -> float:
    """直行段航向漂移罚（刀 27 臂 B 实验轴）：−w·|wrap(yaw−yaw_seg0)| 逐控制步线性
    （yaw_sign/overspeed 同族线性口径）。ang_tracking 只约束瞬时 wz≈0，对「恒定
    航向偏角」零梯度（d26 实锤：段末漂移 −114°~−121° 仍全程 wz≈0 通过跟踪项）——
    漂移是积累量，须段级参考航向（env 传段起点 yaw）。权重 0 → 0 零变化。"""
    w = cfg or _DEFAULT_W
    if w.w_straight_drift <= 0.0:
        return 0.0
    return -float(w.w_straight_drift) * abs(float(dyaw))


# 票 189 刀 32（奖励面收入轴延伸·走廊跟踪奖励）带常量：段内 lin_err 均值分档阈
# （m/s，与跟踪项同参考系同口径）。拍板依据 = calib_d32 P0 段内 lin_err 均值分布
# （band1=中位带「好走廊行走可达」/band2=p75+ 带「未塌但平庸」）；权重拍板 w=1.0
# = 段顶档收入 1.0 与耐力里程碑（+1.0/5m，段内 2~3 里程碑）同量纲——质量通道与
# 距离通道同数量级、不淹没（逐步线性漂移罚判负先例 → 本刀取稀疏一次性正向档）。
STRAIGHT_TRACK_BANDS = (0.15, 0.30)  # 段均值 lin_err 分档阈（m/s）


def straight_track_reward(err_sum: float, err_n: int,
                          cfg: RewardWeights | None = None) -> float:
    """直行段末跟踪质量分档奖（刀 32 实验轴）：段内累计线跟踪误差均值
    err_sum/err_n 分档——≤band1 顶档 +w·1.0、≤band2 中档 +w·0.5、否则 0（正向稀疏
    档，零罚项：误差大不罚——误差域已有跟踪指数项承担，纯负向无可达动作解判负
    先例[刀 27B]不回带）。对症面 = 刀 30/31 双判读合流「跟随能力随奖励面收入走」：
    endure 只奖净位移（段内漂移 −76.9° 照样封顶），本键把「走廊跟踪质量」变成
    收入——段内 lin_err（体系参考系，与跟踪/success 口径同源）均值是「沿指令线走」
    的直接质量读数（横向分量≈0 + 速度贴合），realign 回线能力同向对症。
    账本（err_sum/err_n）由 env _straight_state 逐段自持（确定性零 RNG）；段未自然
    到期（中途 fall/truncate）不计档——「走完且走得好」才计。权重 0 → 0 零变化。"""
    w = cfg or _DEFAULT_W
    if w.w_straight_track <= 0.0 or int(err_n) <= 0:
        return 0.0
    e = float(err_sum) / int(err_n)
    b1, b2 = STRAIGHT_TRACK_BANDS
    if e <= b1:
        tier = 1.0
    elif e <= b2:
        tier = 0.5
    else:
        tier = 0.0
    return float(w.w_straight_track * tier)

# 票 189 刀 11（枢转符号专项）：显式 yaw 符号奖励——指令 wyaw 非零时按「实际 yaw
# 角速度与指令符号一致程度」给线性奖励（钳到 ±|cmd_wyaw|）。刀 10 实锤枢转方向
# 4/5 ckpt 反号而角跟踪指数项对反号只余 ~e^-14≈0（无正收入、也无负代价）；本项让
# **错误符号直接得负**、正确符号得正且不随指数饱和，符号通道从「无奖励」升级为
# 「有方向梯度」。钳幅=指令幅值：超过指令的旋转不再加奖（防过冲换收益）。默认权重 0 =
# 零变化；|cmd_wyaw|<门（温和转体/直行抖动）不计，避免把直行小角度噪声当符号任务。
YAW_SIGN_GATE = 0.15  # rad/s；低于=非转体指令不计符号奖惩


def yaw_sign_reward(wz: float, cmd_wyaw: float, cfg: RewardWeights | None = None) -> float:
    """signed yaw 符号奖励：w_yaw_sign·clip(sign(cmd)·wz, ±|cmd|)。
    符号对=正、符号反=负、指令近零=0；权重 0 或缺省 → 0（既有路径零变化）。"""
    w = cfg or _DEFAULT_W
    c = float(cmd_wyaw)
    if w.w_yaw_sign <= 0.0 or abs(c) < YAW_SIGN_GATE:
        return 0.0
    r = (1.0 if c > 0.0 else -1.0) * float(wz)
    lim = abs(c)
    return float(w.w_yaw_sign * float(np.clip(r, -lim, lim)))


# 票 189 刀 13（候选①动作工作点/饱和修复）：动作盒超额平方惩罚——raw 策略动作超出部署
# 裁剪幅的逐维超额归一化平方均值。刀 12 S1 实锤：d 代 raw |a| 11.6~14.9、饱和率 79~87%，
# 部署 clip 后走态命令响应被压缩/入死区（nav4 走态恰 0.000）= 权限丢失主因面。本项**只罚
# 盒外超额**（盒内零代价：不折损盒内行为、不加剧刀 1「不动=不摔」冻走），把 pre-clip 幅值
# 拉回动作盒；二次型对深饱和维给最大梯度、近盒自动收敛。无 moving 门控（动作盒是部署不
# 变量，与任务态无关）。raw=env.step 入参（clip 前）——clip 后的 a/last_act 反馈面看不到
# 饱和幅值，挂 raw 是本刀语义核心。默认权重 0 = 零变化。
def act_l2_penalty(a_raw, cfg: RewardWeights | None = None,
                   action_clip: float = 1.0) -> float:
    """动作盒超额平方惩罚：−w·mean(max(|a_raw|/clip−1, 0)²)；权重 0/缺省 → 0。
    action_clip 权威值 = policy_runtime.ACTION_CLIP（生产调用点显式传参；
    缺省 1.0 与其同值，reward 侧保持纯 numpy 不反向依赖）。"""
    w = cfg or _DEFAULT_W
    if w.w_act_l2 <= 0.0:
        return 0.0
    a = np.asarray(a_raw, dtype=np.float64).ravel()
    if a.size == 0:
        return 0.0
    excess = np.maximum(np.abs(a) / float(action_clip) - 1.0, 0.0)
    return -float(w.w_act_l2 * float(np.mean(excess * excess)))


def sample_start_struct(rng: np.random.Generator) -> np.ndarray:
    """起步段结构指令族采样（纯函数，可单测）：三态均匀 1/3、侧向 ±1 对称。
    抽取顺序 = 形态(1) → 侧向(1) → 幅值(1~2)，供同 seed 复现与测试锚定。"""
    form = int(rng.integers(0, 3))
    s = 1.0 if rng.random() < 0.5 else -1.0
    if form == 0:    # pivot：原地枢转对准
        return np.array([0.0, 0.0, s * rng.uniform(*START_STRUCT_PIVOT_WYAW)])
    if form == 1:    # arc：行走+转体组合（realign/pivot_arc 形态）
        return np.array([rng.uniform(*START_STRUCT_ARC_VX), 0.0,
                         s * rng.uniform(*START_STRUCT_PIVOT_WYAW)])
    # crab：重侧移行走（wyaw=0，体朝向保持——极限环第一边的对症面）
    return np.array([rng.uniform(*START_STRUCT_CRAB_VX),
                     s * rng.uniform(*START_STRUCT_CRAB_VY), 0.0])


def tracking_rms(errors_xy: list | np.ndarray) -> float:
    """全程 ‖v_xy − cmd_xy‖ 的 RMS（逐控制步）。"""
    arr = np.asarray(errors_xy, dtype=np.float64)
    if arr.size == 0:
        return float("inf")
    return float(np.sqrt((arr**2).sum(axis=-1).mean()))


def classify_terminal(fell: bool, off_beam: bool, steps: int, rms: float,
                      max_steps: int = MAX_EP_STEPS,
                      pass_rms: float = TRACK_RMS_PASS) -> str:
    """终局分类：fall / off_beam / success / drift（撑满但跟踪未达标）。
    max_steps 可配（票 117，默认=常量零变化）；pass_rms 可配（票 189 刀 19：
    success 阈值课程；默认 TRACK_RMS_PASS=0.25 = 既有口径逐位零变化）。"""
    if fell:
        return "fall"
    if off_beam:
        return "off_beam"
    if steps >= max_steps:
        return "success" if rms < pass_rms else "drift"
    return "running"


def next_success_pass(cur: float, result: str, floor: float, start: float,
                      anneal: float) -> float:
    """票 189 刀 19：success 阈值课程（逐 env 回合级，纯函数可单测）。
    成功 = 阈值收紧（−anneal，不越过 floor=设定点）；跌倒/出梁 = 放宽（+anneal，
    不越过 start=课程起点）；drift/running 不动作。anneal≤0 → 恒返回 cur（零变化）。
    确定性、零 RNG——课程状态只由 outcome 驱动。"""
    if anneal <= 0.0:
        return float(cur)
    if result == "success":
        return max(float(floor), float(cur) - float(anneal))
    if result in ("fall", "off_beam"):
        return min(float(start), float(cur) + float(anneal))
    return float(cur)


def tracking_quality(rms: float) -> float:
    """progress 口径（progress.csv 的 mean_progress 列）：RMS 0→1、≥0.5→0。"""
    if not np.isfinite(rms):
        return 0.0
    return float(max(0.0, 1.0 - float(rms) / 0.5))
