# M4 平台自持训练包 · 训练配置解析与越界校验（票 111 双品类阶段一）
# 单一权威来源：reward 权重 / 地形分布 / 域随机化 / 学习率的默认值、合法区间与解析校验都在本模块。
# 纯 stdlib（不 import numpy/mujoco）：后端 runner（miniconda 环境）经 importlib 加载本模块做
# 任务参数前置校验（fail-fast），训练侧 train_velocity/env_velocity 复用同一解析——两侧口径一致。
# 兼容层口径（票 111 硬约束 1）：raw=None → 解析结果 = 既有硬编码默认值，default/velocity 行为零变化。
import math

# ---- 地形分布（terrain_hf.KINDS 的 10 类；此处独立声明避免拉入训练链。descent/threshold
# 为票 132 主刀 T1 新增、stairclimb 为 T2 新增：仅 hfield 课程世界支持，env 对 box 世界
# fail-fast；slope_rough 为票 158 刀 1 新增（坡×纹理叠加，同 fail-fast 族）。默认分布
# 不含新增键——既有配方与默认路径零变化）----
FEATURES = ("flat", "ramp", "stairs", "rough", "mixed", "narrow", "descent", "threshold",
            "stairclimb", "slope_rough")
DEFAULT_FEATURE_PROBS = {"flat": 1.2, "ramp": 1.0, "stairs": 1.2, "rough": 1.2, "mixed": 0.6, "narrow": 0.8}

# ---- 线性跟踪参考系枚举（票 117 刀 3；与 reward.LIN_FRAMES 同值，独立声明保纯 stdlib）----
LIN_FRAMES = ("world", "body")

# ---- reward 权重（键名与 reward.RewardWeights 字段一致；区间防误用：负权重/全零跟踪/σ²≤0 拒绝）----
REWARD_DEFAULTS = {
    "w_track_lin": 1.0,
    "w_track_ang": 0.5,
    "w_upright": 0.3,
    "w_slip": 0.05,
    "w_torque": 0.002,
    "tracking_sigma2": 0.25,
    "max_ep_steps": 500,  # 票 117：episode 步长可配（训练任务升级用；默认=既有 10s 零变化）
    "lin_frame": "world",  # 票 117 刀 3：线性跟踪参考系（默认世界系 = 既有口径零变化）
    "cmd_wyaw_zero_p": 0.0,  # 票 112.0 nav5：cmd_wyaw 零质量采样概率（默认关 = 既有均匀采样）
    "gait_phase": False,  # 票 124 刀 1：步态相位观测开关（默认关 = obs 45 维零变化）
    # 票 130 刀 3：187 点高度扫描观测（obs 契约 v3 = v2 前缀 + 187 扫描段，47→234；
    # 默认关 = 既有口径零变化。契约定义为 v2 布局尾追加，须 gait_phase 开——fail-fast
    # 防止出现第四种 232 维契约面）
    "height_scan": False,
    # 票 130 刀 1 · 指令鲁棒化三件套（mujoco_playground joystick 同款；默认全关 = 既有路径零变化）
    "cmd_resample_s": 0.0,   # >0 = episode 内指令指数重采样均值（s，5≈playground）；0 = 关
    "cmd_nonzero_probs": None,  # 重采样逐轴**非零**概率 [p_vx,p_vy,p_wyaw]（playground b=[0.9,0.25,0.5]）
    "w_stand_still": 0.0,    # 站立姿态代价权重（cmd 全零时惩罚偏离 STANCE_Q，0 = 关）
    "foot_reward_gate": False,  # 足奖励（slip/air/clearance/pose）按 cmd 模长>阈值 门控
    # 票 130 刀 2 · 程序化地形课程（legged_gym terrain 同款：难度×类型网格 + 走出半块地升级）
    "terrain_curriculum": False,  # True = 训练世界换纯 hfield 程序化地形条带（terrain_hf）
    "terrain_levels": 10,         # 难度级数（level/(levels-1) → 0..1 难度分数）
    "terrain_kind_curriculum": False,  # 复盘 A2：按难度级逐阶段放开 flat→ramp→stairs→全量
    # 票 130 Phase E：per-kind 难度格——每 kind 独立难度级记账（rough 无 KIND_STAGES
    # 低难度暴露通道的对症修复）。与 terrain_kind_curriculum **正交可组合**：
    #   grid 单开 = feature_probs 抽 kind + per-kind d（B6 口径，回归证伪留档）；
    #   grid+kind_curriculum = 阶段门管暴露时机 + per-kind d（B7 混合口径）。
    # 须 terrain_curriculum 开。
    "terrain_kind_grid": False,
    "terrain_lateral_p": 0.0,  # 票 130 斜坡专项：ramp 世界生成 y 向横坡的概率（0 = 既有纵坡口径）
    # 票 132 主刀 T1：descent kind 的「弧线转故障指令」耦合概率——该概率的回合直接采
    # cmd=[U(0.2,0.4), U(±0.1), ±U(0.4,0.6)]（票 132 (c+) 回放实锤的 cmd_v 地板 0.25+
    # wyaw 0.6 形态，下坡×转体=侧翻根因）。0 = 既有采样逐位零变化（RNG 不抽额外数）。
    "descent_turn_p": 0.0,
    # 票 132 T3（候选 6）：温和转体耦合概率——非 narrow 非 descent 回合以该概率采
    # cmd=[U(0.1,0.3), U(±0.1), ±U(0.1,0.3)]（温和转体域×低 vx；F3 消融实锤温和域在
    # 策略胜任域外=停摆，棒四温和运动侧翻实锤转体态步态裕度缺口）。descent 回合走既有
    # descent_turn_p 严苛分支不动。0 = 既有采样逐位零变化（RNG 不抽额外数）。
    "turn_gentle_p": 0.0,
    # 复盘 A4 · 参考机制足奖励四项（默认 0 = 既有路径零变化；全部 moving 门控）
    "w_air_time": 0.0,      # 触地瞬间腾空时长正奖励（feet_air_time）
    "w_clearance": 0.0,     # 摆动足离地高度偏离目标（0.08m）负奖励
    "w_action_rate": 0.0,   # 动作变化率负奖励
    "w_pose": 0.0,          # 行走姿态偏离标称站姿负奖励
    # 票 189 刀 2（候选②）：前进进度奖励——沿指令方向的实际速度投影钳到指令幅值，
    # 对症刀 1「不动=不摔」冻走强化（严苛地形指数跟踪梯度消失+upright 无风险收入）。
    # 默认 0 = 既有路径零变化；moving 门控与足奖励四项同族。
    "w_progress": 0.0,
    # 票 189 刀 5（候选⑥子刀）：超指令速度惩罚——实际平移速度幅值超出指令幅值部分
    # 线性负奖励（指令内零惩罚，欠速由跟踪项承担；枢转/站立段任何平移全计=漂移域
    # 同面受罚，无 moving 门控）。默认 0 = 既有路径零变化。
    "w_overspeed": 0.0,
    # 票 189 刀 6（候选⑦）：起步段结构指令族注入概率——重采样事件以该概率直接置令为
    # 跟随器起步段三态（pivot/弧线转/蟹行重侧移，reward.sample_start_struct 单源），
    # 对症 G4 N1 六代恒败的「起步+realign+持续前进」组合缺口（crab vy 饱和→体旋
    # 极限环实录）。默认 0 = 既有均匀采样零变化（不抽额外随机数）。
    "cmd_start_struct_p": 0.0,
    # 票 189 刀 7（候选⑤）：域内技能先验 obs 段——教师冻结 npz 路径（零 fall+wyaw 活的
    # 域内技能 ckpt；env 内并行闭环，其 12 维动作作为 obs 尾段喂入学生，47→59=v4 契约）。
    # 默认 "" = 关（obs 零变化、不建教师、不耗 RNG）。字符串路径键无数值区间
    # （LIMITS 不设）；非字符串拒绝，文件存在性由 env 装载时 fail-fast。
    "skill_npz": "",
    # 票 189 刀 9（候选②）：场景 spawn 随机化（world 轴）——spawn 在默认点周围盘内
    # 均匀偏移半径 spawn_jitter_m、朝向 ±spawn_yaw_jitter_rad 均匀扰动（env_scene.reset
    # 消费，仅无显式 spawn 的回合生效=训练路径；默认 0 = 固定 spawn 零变化、零抽取）。
    "spawn_jitter_m": 0.0,
    "spawn_yaw_jitter_rad": 0.0,
    # 票 189 刀 10（枢转专项段结构）：段内闭环 pivot→前进——重采样事件以 cmd_pivot_seg_p
    # 概率开启 pivot 段（cmd=[0,0,±U(0.4,0.6)]），段内以策略自身 signed yaw 进展
    # ≥ cmd_pivot_seg_rad 判完成（超时=rad/0.4×3），完成即接前进段（网关同构）。
    # 默认 p=0 = 不抽额外随机数、既有路径逐位零变化；rad 默认 1.0（只在 p>0 时消费）。
    "cmd_pivot_seg_p": 0.0,
    "cmd_pivot_seg_rad": 1.0,
    # 票 189 刀 26（长直线专项·指令结构注入）：重采样事件以该概率开启长直行段
    # （cmd=[U(0.4,0.6),0,0] 保持 U(20,30)s 连续，reward.STRAIGHT_SEG_S/VX 带；
    # env_velocity._start_straight_seg 段内闭环，pivot 段同构）。对症缺口 = 指令分布：
    # cmd_resample_s 指数保持从不要求 >8s 连续直行（刀 25 标定：训练面缺指令结构
    # 非场景资产）。默认 0 = 不抽额外随机数、既有路径逐位零变化。
    "cmd_straight_seg_p": 0.0,
    # 票 189 刀 30（G7/G8 运动面·回线/环线专项·指令结构注入）：重采样事件以该概率
    # 开启弧线段（cmd=[U(0.2,0.4),0,±U(0.4,0.6)] 保持 U(15,25)s，reward.ARC_SEG_*
    # 带，env_velocity._start_arc_seg 段内闭环，pivot/straight 段同构；链序
    # pivot→straight→arc→start_struct，straight 优先=保刀 27 耐力收入面不动）。
    # 对症缺口 = t189g78 分解实锤的环线始发力学（90° 欠转+前冲：「边走边转」持续
    # 弯道指令从不被要求）。默认 0 = 不抽额外随机数、既有路径逐位零变化。
    "cmd_arc_seg_p": 0.0,
    # 票 189 刀 27（长直线成立面·奖励面加项单变量双臂）：直行段内奖励面两键——
    #   w_straight_endure = 耐力里程碑奖励权重（段内净位移每跨 STRAIGHT_ENDURE_M=5m
    #     计 +w·1 一次性；v213 候选 1 原案里程碑形态，scan 坪界不可训已被刀 26 指令
    #     结构注入解锁为可训）；
    #   w_straight_drift  = 航向漂移罚权重（−w·|wrap(yaw−yaw_seg0)| 逐控制步线性，
    #     ang_tracking 对恒定航向偏角零梯度 [d26 段末漂移 −114°~−121° 实锤] 的段级
    #     参考补件）。
    # 两键都只在长直行段活动期生效（env _straight_until 非 None；段外零代价零梯度
    # = 不改段外既有奖励面拓扑）。默认 0 = 既有路径零变化（仅乘法短路零 RNG）。
    "w_straight_endure": 0.0,
    "w_straight_drift": 0.0,
    # 票 189 刀 32（奖励面收入轴延伸·走廊跟踪奖励）：直行段末跟踪质量分档奖权重——
    # 段自然到期时按段内累计 lin_err 均值分档一次性计奖（≤band1 顶档 +w·1.0 /
    # ≤band2 中档 +w·0.5 / 否则 0；正向稀疏档零罚项，reward.STRAIGHT_TRACK_BANDS
    # 拍板依据 = calib_d32 P0 段内均值分布）。对症面 = 刀 30/31 双判读合流「跟随
    # 能力随奖励面收入走」：endure 只奖净位移，本键把「沿指令线走」的质量变成
    # 收入（realign/走廊跟随同向对症）。默认 0 = 既有路径零变化（仅乘法短路零 RNG）。
    "w_straight_track": 0.0,
    # 票 189 刀 11（枢转符号专项）：显式 yaw 符号奖励权重——指令 wyaw 非零时按
    # sign(cmd_wyaw)·wz 给线性奖惩（钳到 ±|cmd_wyaw|），刀 10 枢转方向 4/5 反号的
    # 对策（指数角跟踪对反号只余~0，无负代价）。默认 0 = 既有路径零变化（仅乘法短
    # 路）；|cmd_wyaw|<0.15rad/s 不计（直行小角度噪声不升级为符号任务）。
    "w_yaw_sign": 0.0,
    # 票 189 刀 13（候选①动作工作点/饱和修复）：动作盒超额平方惩罚——raw 策略动作
    # 超出部署裁剪幅（±1=policy_runtime.ACTION_CLIP）的逐维超额归一化平方均值，只罚
    # 盒外（盒内零代价，不加剧冻走），对症刀 12 实锤「深饱和→clip 死区→权限丢失」
    # （d 代 raw |a| 11.6~14.9、饱和率 79~87%）。默认 0 = 既有路径零变化（仅乘法短路）。
    "w_act_l2": 0.0,
    # 票 189 刀 19（时域轴连动 success 判据课程化）：success 的 RMS 阈三层——
    #   success_rms_pass 设定点/下限（默认 0.25 = 既有 TRACK_RMS_PASS 口径零变化）；
    #   success_rms_pass_start 课程起点（>0 开启逐回合课程；默认 0 = 关=阈值恒为 pass）；
    #   success_rms_pass_anneal 每回合调整步长（success→收紧到 pass，fall/off_beam→放宽
    #   到 start；默认 0 = 不动作）。曲线状态在 env 逐 worker，零 RNG。
    # 机理（刀 16 教训 + 刀 19 标定）：0.25 是 10s 时程口径；30s + 指令重采样 + DR 下
    # 累计 RMS 中位 0.28~0.35 → success 只剩 5~14%，终端奖励通路/课程晋升门均塌。
    "success_rms_pass": 0.25,
    "success_rms_pass_start": 0.0,
    "success_rms_pass_anneal": 0.0,
}
REWARD_LIMITS = {
    "w_track_lin": (0.0, 5.0),
    "w_track_ang": (0.0, 5.0),
    "w_upright": (0.0, 5.0),
    "w_slip": (0.0, 1.0),
    "w_torque": (0.0, 0.1),
    "tracking_sigma2": (0.01, 4.0),  # 严格为正：σ²≤0 奖励无意义
    "max_ep_steps": (100, 5000),     # 票 117：episode 步长区间（0.02s×5000=100s 上限）
    "cmd_wyaw_zero_p": (0.0, 1.0),   # 票 112.0 nav5：概率域
    "w_stand_still": (0.0, 5.0),     # 票 130 刀 1：姿态代价权重
    "cmd_resample_s": (0.0, 120.0),  # 票 130 刀 1：重采样均值上限 2 分钟
    "terrain_levels": (2, 20),       # 票 130 刀 2：难度级数
    "terrain_lateral_p": (0.0, 1.0),  # 票 130 斜坡专项：横坡概率域
    "descent_turn_p": (0.0, 1.0),    # 票 132 主刀 T1：弧线转耦合概率域
    "turn_gentle_p": (0.0, 1.0),     # 票 132 T3：温和转体耦合概率域
    "w_air_time": (0.0, 5.0),        # 复盘 A4：足奖励四项权重域
    "w_clearance": (0.0, 5.0),
    "w_action_rate": (0.0, 0.2),
    "w_pose": (0.0, 2.0),
    "w_progress": (0.0, 2.0),        # 票 189 刀 2：前进进度奖励权重域
    "w_overspeed": (0.0, 5.0),       # 票 189 刀 5：超指令速度惩罚权重域
    "cmd_start_struct_p": (0.0, 1.0),  # 票 189 刀 6：起步段结构注入概率域
    "spawn_jitter_m": (0.0, 10.0),    # 票 189 刀 9：spawn 盘内偏移半径域（场景活动域尺度内）
    "spawn_yaw_jitter_rad": (0.0, 3.141592653589793),  # 票 189 刀 9：朝向扰动半幅域（≤π）
    "cmd_pivot_seg_p": (0.0, 1.0),    # 票 189 刀 10：pivot 段注入概率域
    "cmd_pivot_seg_rad": (0.2, 3.0),  # 票 189 刀 10：signed yaw 进展目标域（避开 ±π wrap 边）
    "cmd_straight_seg_p": (0.0, 1.0),  # 票 189 刀 26：长直行段注入概率域
    "cmd_arc_seg_p": (0.0, 1.0),       # 票 189 刀 30：弧线段注入概率域
    "w_straight_endure": (0.0, 5.0),   # 票 189 刀 27：段内耐力里程碑奖励权重域
    "w_straight_drift": (0.0, 5.0),    # 票 189 刀 27：段内航向漂移罚权重域
    "w_straight_track": (0.0, 5.0),    # 票 189 刀 32：段末跟踪质量分档奖权重域
    "w_yaw_sign": (0.0, 5.0),         # 票 189 刀 11：显式 yaw 符号奖励权重域
    "w_act_l2": (0.0, 1.0),           # 票 189 刀 13：动作盒超额平方惩罚权重域
    "success_rms_pass": (0.05, 1.0),       # 票 189 刀 19：success RMS 设定点/下限
    "success_rms_pass_start": (0.0, 1.0),  # 票 189 刀 19：课程起点（0=关）
    "success_rms_pass_anneal": (0.0, 0.5),  # 票 189 刀 19：逐回合调整步长（0=不动作）
}

# ---- 域随机化七组（值 = None 关 / [lo, hi] 开；lo>hi 拒绝）----
# 前四组 = 既有动力学轴：friction 摩擦系数倍域 / mass 质量扰动 / pd PD 增益扰动 /
#   torque 力矩强度（只削弱，hi 上限 1.0）。
# 后三组 = 票 197（棒六十）F1 补件（外部参照与配置对位 v0.2 §3/§5：上游 playground
#   randomize.py 已有 COM/armature/frictionloss，本栈原先零建模）。缺省 None = 关
#   （既有配方 parse_dr({}) / None 逐位零变化、零额外 RNG 抽取），须显式开才生效：
#   com         = 躯干 body_ipos 逐轴**偏移**域（m，带符号；上游 +U(±0.05)）；
#   armature    = 12 关节 dof_armature 的**乘性**扰动域（×U(lo,hi)；上游 ×U(1.0,1.05)）；
#   frictionloss= 12 关节 dof_frictionloss 的**绝对增量**域（N·m，×U+基线；B2 基线 0
#                 使上游乘性口径在此恒为零=无效，故改为加法——见 ticket 197 采坑记）。
DR_DEFAULTS = {
    "friction": (0.5, 1.25),
    "mass": (0.95, 1.05),
    "pd": (0.9, 1.1),
    "torque": (0.85, 1.0),
    "com": None,
    "armature": None,
    "frictionloss": None,
}
DR_LIMITS = {
    "friction": (0.05, 2.5),
    # 票 195：mass/pd 上限放宽至 ±50%——OOD 域压力扫（评估面）需要越出训练域带；
    # 仅放宽校验守卫（区间只用于拒绝非法值），既有配方/训练路径行为零变化。
    "mass": (0.5, 1.5),
    "pd": (0.5, 1.5),
    "torque": (0.5, 1.0),
    # 票 197：F1 补件三轴域——com 单轴偏移 ±20cm 上限（躯干尺度内）；armature 0.5~2×
    # 基线；frictionloss 增量 0~2 N·m（逐关节量级，B2 关节力矩 ~45 N·m）。
    "com": (-0.2, 0.2),
    "armature": (0.5, 2.0),
    "frictionloss": (0.0, 2.0),
}
DR_KEYS = ("friction", "mass", "pd", "torque", "com", "armature", "frictionloss")

# ---- 票 189 刀 21：F1 三轴逐回合概率开关（dr.f1_p）----
# 与七组轴正交的**开关**（不是扰动域）：F1 三轴逐 reset 的叠加是否发生，按本概率抽一次。
# 缺省 1.0 = 恒开 = 刀 20 组合协议逐位口径（**不耗 RNG**，缺省零变化）；
# 0<p<1 = 每回合抽一次 u 定开关（两协议混训：nominal = 四轴默认分布）；
# 0.0 = 恒关（只回基线，= 三轴 None 消融）。
DR_F1_AXES = ("com", "armature", "frictionloss")
DR_F1_P_DEFAULT = 1.0
DR_F1_P_LIMIT = (0.0, 1.0)

# ---- 票 189 刀 37：逐回合镜像增广概率（dr.mirror_p）----
# 与七组轴/f1_p 正交的**开关**：每 reset 按本概率抽一次，定本回合是否镜像增广
# （施加动作镜像 + 返回 obs 镜像 + 指令存储帧翻边——映射正源 = t189d12 asym_probe，
# 语义见 env_velocity 镜像段与 prereg_retrain_d37）。
# 缺省 0.0 = 恒关**不抽**（既有路径逐位零变化）；0<p<1 每 reset 恰抽 1 次；
# 1.0 = 恒镜像（标定恒等式臂）。
DR_MIRROR_P_DEFAULT = 0.0
DR_MIRROR_P_LIMIT = (0.0, 1.0)

# ---- 票 189 刀 47：镜像课程退火 schedule（dr.mirror_sched，恰 1 新键复合 dict）----
# 承载 4 参数 {"p0","p1","hold_steps","ramp_steps"}：全局训练步数钟（train_velocity
# 回调按 model.num_timesteps 经 env_method 推送 env，粒度 1000 步）——
#   p(t) = p0（t ≤ hold_steps）；hold_steps < t < hold_steps+ramp_steps 线性 p0→p1；
#   t ≥ hold_steps+ramp_steps 恒 p1。
# 与显式 mirror_p 互斥 fail-fast（schedule 拥有 p 的整个时间轴；恒概率臂用 mirror_p）；
# 缺席 None = 零变化（零回调零推送零抽取漂移）。曲线求值单一来源 = mirror_sched_p()
# （训练回调与标定面共用；恰 1 新键纪律维持=用户本会话 AskUserQuestion 拍板，
# 复合键先例=feature_probs/cmd_nonzero_probs/net 同族）。
DR_MIRROR_SCHED_KEYS = ("p0", "p1", "hold_steps", "ramp_steps")
DR_MIRROR_SCHED_DEFAULT = None


def parse_mirror_sched(raw) -> dict | None:
    """dr.mirror_sched 权威解析（票 189 刀 47）。None/缺席 → None（既有路径零变化）。
    须为恰 4 键 dict：p0/p1 ∈ [0,1] 数值；hold_steps 非负整数；ramp_steps 正整数；
    p0==p1 退化拒绝（无退火语义，恒概率臂请用 dr.mirror_p）。"""
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError(f"dr.mirror_sched 须为对象，收到 {type(raw).__name__}")
    for k in raw:
        if k not in DR_MIRROR_SCHED_KEYS:
            raise ValueError(f"dr.mirror_sched 未知键 {k!r}"
                             f"（合法：{', '.join(DR_MIRROR_SCHED_KEYS)}）")
    missing = [k for k in DR_MIRROR_SCHED_KEYS if k not in raw]
    if missing:
        raise ValueError(f"dr.mirror_sched 缺键 {missing}"
                         f"（合法：{', '.join(DR_MIRROR_SCHED_KEYS)}）")
    p0, p1 = _num(raw["p0"], "dr.mirror_sched.p0"), _num(raw["p1"], "dr.mirror_sched.p1")
    if not 0.0 <= p0 <= 1.0 or not 0.0 <= p1 <= 1.0:
        raise ValueError(f"dr.mirror_sched p0={p0}/p1={p1} 越界（合法区间 [0, 1]）")
    if p0 == p1:
        raise ValueError(f"dr.mirror_sched p0==p1={p0} 退化（无退火语义；恒概率臂用 dr.mirror_p）")
    hold = raw["hold_steps"]
    if isinstance(hold, bool) or not isinstance(hold, int) or hold < 0:
        raise ValueError(f"dr.mirror_sched.hold_steps 须为非负整数，收到 {hold!r}")
    ramp = raw["ramp_steps"]
    if isinstance(ramp, bool) or not isinstance(ramp, int) or ramp <= 0:
        raise ValueError(f"dr.mirror_sched.ramp_steps 须为正整数，收到 {ramp!r}")
    return {"p0": p0, "p1": p1, "hold_steps": int(hold), "ramp_steps": int(ramp)}


def mirror_sched_p(sched: dict, t: int) -> float:
    """schedule 曲线求值单一来源（票 189 刀 47；训练回调与标定面共用）。
    p(t) = p0（t ≤ hold）；线性（hold < t < hold+ramp）；p1（t ≥ hold+ramp）。"""
    hold, ramp = int(sched["hold_steps"]), int(sched["ramp_steps"])
    if t <= hold:
        return float(sched["p0"])
    if t >= hold + ramp:
        return float(sched["p1"])
    frac = (t - hold) / ramp
    return float(sched["p0"]) + (float(sched["p1"]) - float(sched["p0"])) * frac

# ---- 票 195：部署现实轴两组（评估敏感性面 additive；缺省零变化）----
# act_delay_steps = 执行器延迟（控制用动作滞后步数，1 步 = CTRL_DT = 20ms；0 = 不建缓冲
#   不耗 RNG）——部署现实：网关下发→执行的链路/执行延迟；策略 obs 的 last_act 反馈面
#   仍回当前发出动作（npz 前向协议不变），act_l2 罚面仍看 raw 入参（轴间正交）。
# imu_gyro_sigma = IMU 陀螺仪加噪 σ（rad/s，挂 sensor gyro 读数，obs /2 归一前）；
#   σ>0 时每控制步 obs 抽 rng.normal（缺省 0 = 零抽取，随机流零变化）。
DRX_DEFAULTS = {"act_delay_steps": 0, "imu_gyro_sigma": 0.0}
DRX_LIMITS = {"act_delay_steps": (0, 10), "imu_gyro_sigma": (0.0, 2.0)}
DRX_KEYS = ("act_delay_steps", "imu_gyro_sigma")

# ---- SB3 超参（票 111 §1.5，可选）----
LEARNING_RATE_DEFAULT = 3e-4
LEARNING_RATE_LIMIT = (1e-5, 1e-2)

# ---- 策略网络宽度（票 130 候选③：宽度开放，深度仍固定 2 隐层）----
# 票 111 原「网络结构不开放」约束据此收窄：npz 键面（W0/W1/W2）与网关/评测 numpy 前向
# 按 2 隐层写死，深度不动；宽度不触碰 obs 契约（obs_version 仍由 obs_dim 决定，票 124）。
NET_DEFAULT = [64, 64]
NET_LIMIT = (16, 512)  # 逐层宽度


def parse_net(raw) -> list[int]:
    """raw=None → [64, 64]（既有口径零变化）；须恰为 2 个整数宽度（深度固定 2 隐层）。"""
    if raw is None:
        return list(NET_DEFAULT)
    if (not isinstance(raw, (list, tuple)) or len(raw) != 2
            or any(isinstance(v, bool) or not isinstance(v, int) for v in raw)):
        raise ValueError(f"net 须为恰 2 个整数隐层宽度 [h0, h1]，收到 {raw!r}")
    out = [int(v) for v in raw]
    lo, hi = NET_LIMIT
    if any(not lo <= w <= hi for w in out):
        raise ValueError(f"net 宽度越界（逐层合法区间 [{lo}, {hi}]）：{out}")
    return out


def arch_label(hidden: list[int]) -> str:
    """manifest.arch 描述串（宽度即标签；[64, 64] → 'mlp_64_64_tanh' 与既有逐位一致）。"""
    return "mlp_" + "_".join(str(int(w)) for w in hidden) + "_tanh"


def _num(raw, what: str) -> float:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"{what} 须为数值，收到 {raw!r}")
    v = float(raw)
    if not math.isfinite(v):
        raise ValueError(f"{what} 须为有限数值，收到 {raw!r}")
    return v


def parse_reward(raw: dict | None) -> dict:
    """raw=None → 默认权重；逐项区间校验；两项跟踪权重不得同时为 0（否则奖励无目标必发散）。
    lin_frame 为字符串枚举、gait_phase/foot_reward_gate/terrain_curriculum/
    terrain_kind_curriculum/terrain_kind_grid/height_scan 为布尔开关（票 124/130、
    复盘 A2/Phase E），cmd_nonzero_probs 为 3 元概率表
    （票 130 复盘 A3：**非零**概率），均不走数值区间校验（另有专项校验）。"""
    cfg = dict(REWARD_DEFAULTS)
    if raw is not None:
        if not isinstance(raw, dict):
            raise ValueError(f"reward 配置须为对象，收到 {type(raw).__name__}")
        for k in raw:
            if k not in REWARD_DEFAULTS:
                raise ValueError(f"reward 未知项 {k!r}（合法项：{', '.join(REWARD_DEFAULTS)}）")
        for k in REWARD_DEFAULTS:
            if k not in raw:
                continue
            if k in ("lin_frame", "gait_phase", "foot_reward_gate", "terrain_curriculum",
                     "terrain_kind_curriculum", "terrain_kind_grid", "height_scan",
                     "skill_npz"):  # 票 189 刀 7：路径字符串（另有专项校验）
                cfg[k] = raw[k]  # 非数值项：透传，下方统一校验
            elif k == "cmd_nonzero_probs":
                cfg[k] = raw[k]  # 3 元表：专项校验在下方
            else:
                cfg[k] = _num(raw[k], f"reward.{k}")
    if cfg["lin_frame"] not in LIN_FRAMES:
        raise ValueError(f"reward.lin_frame={cfg['lin_frame']!r} 非法（合法：{'/'.join(LIN_FRAMES)}）")
    for bkey in ("gait_phase", "foot_reward_gate", "terrain_curriculum",
                 "terrain_kind_curriculum", "terrain_kind_grid", "height_scan"):
        if not isinstance(cfg[bkey], bool):
            raise ValueError(f"reward.{bkey} 须为布尔，收到 {cfg[bkey]!r}")
    if cfg["terrain_kind_grid"]:
        # 票 130 Phase E：网格语义依赖 hfield 课程世界（fail-fast 防静默无效）。
        # 与 terrain_kind_curriculum 正交可组合（grid 单开 = feature_probs 抽签 + per-kind
        # d；组合 = 阶段门管暴露时机 + per-kind d——B6 全 kind 常开证伪后的对症收窄）。
        if not cfg["terrain_curriculum"]:
            raise ValueError("reward.terrain_kind_grid=true 须同时开启 reward.terrain_curriculum")
    if cfg["height_scan"]:
        # 票 130 刀 3：v3 契约 = v2 布局（含相位段）尾追加扫描段；不开相位会造出
        # 第四种 232 维契约面（fail-fast 防契约碎裂）。
        if not cfg["gait_phase"]:
            raise ValueError("reward.height_scan=true 须同时开启 reward.gait_phase（v3 契约 = 47+187）")
    if not isinstance(cfg["skill_npz"], str):
        # 票 189 刀 7：路径键须为字符串（""=关；文件存在性由 env 装载时 fail-fast）
        raise ValueError(f"reward.skill_npz 须为字符串路径（教师 npz），收到 {cfg['skill_npz']!r}")
    zp = cfg["cmd_nonzero_probs"]
    if zp is not None:
        if (not isinstance(zp, (list, tuple)) or len(zp) != 3
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in zp)):
            raise ValueError(f"reward.cmd_nonzero_probs 须为 [p_vx, p_vy, p_wyaw] 三元概率表，收到 {zp!r}")
        if any(not 0.0 <= float(v) <= 1.0 for v in zp):
            raise ValueError(f"reward.cmd_nonzero_probs={zp} 越界（逐轴概率须在 [0, 1]）")
        cfg["cmd_nonzero_probs"] = [float(v) for v in zp]
    if float(cfg["terrain_levels"]) != int(cfg["terrain_levels"]):
        raise ValueError(f"reward.terrain_levels 须为整数级数，收到 {cfg['terrain_levels']}")
    cfg["terrain_levels"] = int(cfg["terrain_levels"])
    for k, (lo, hi) in REWARD_LIMITS.items():
        if not lo <= cfg[k] <= hi:
            raise ValueError(f"reward.{k}={cfg[k]} 越界（合法区间 [{lo}, {hi}]）")
    if cfg["w_track_lin"] == 0.0 and cfg["w_track_ang"] == 0.0:
        raise ValueError("reward.w_track_lin 与 reward.w_track_ang 不得同时为 0（奖励无跟踪目标，训练必发散）")
    # 票 189 刀 19：success 阈值课程语义校验（fail-fast 防静默无效/反向课程）
    if cfg["success_rms_pass_start"] > 0.0:
        if cfg["success_rms_pass_start"] < cfg["success_rms_pass"]:
            raise ValueError(
                f"reward.success_rms_pass_start={cfg['success_rms_pass_start']} 小于设定点 "
                f"success_rms_pass={cfg['success_rms_pass']}（课程只能由宽到严，起点须≥下限）")
    elif cfg["success_rms_pass_anneal"] > 0.0:
        raise ValueError(
            "reward.success_rms_pass_anneal>0 须同时开启 success_rms_pass_start（无课程起点时无意义）")
    return cfg


def parse_feature_probs(raw: dict | None) -> dict:
    """raw=None/{} → 默认分布；允许子集（纯平地基线 = {'flat': 1.0}），未知键/非正值拒绝。"""
    if raw is None or raw == {}:
        return dict(DEFAULT_FEATURE_PROBS)
    if not isinstance(raw, dict):
        raise ValueError(f"feature_probs 须为对象，收到 {type(raw).__name__}")
    for k, v in raw.items():
        if k not in FEATURES:
            raise ValueError(f"feature_probs 未知地形 {k!r}（合法：{', '.join(FEATURES)}）")
        p = _num(v, f"feature_probs.{k}")
        if not 0.0 < p <= 10.0:
            raise ValueError(f"feature_probs.{k}={p} 越界（须 (0, 10]，0 等效于删去该类）")
    return {k: float(raw[k]) for k in raw}


def parse_dr(raw: dict | None, friction_range: tuple[float, float] = (0.5, 1.25)) -> dict:
    """raw=None → 前四组全开默认（friction 用 friction_range 入参，兼容 eval_command_sweep 低摩擦档）
    + 票 197 三补件缺省 None（关）+ 票 189 刀 21 f1_p 缺省 1.0（恒开=既有路径零变化）
    + 票 189 刀 37 mirror_p 缺省 0.0（恒关不抽=既有路径零变化）。
    raw 显式给 'friction'（含 null=关）时覆盖 friction_range；缺键沿用默认。
    f1_p = F1 三轴逐回合开启概率：1.0 恒开且不耗 RNG；0<p<1 每回合抽一次；0 恒关。
    显式给 f1_p 而三轴全关 → fail-fast（防静默无效）。
    mirror_p = 逐回合镜像增广概率（刀 37）：0 恒关不抽；0<p≤1 每 reset 恰抽 1 次。
    mirror_sched = 镜像课程退火 schedule（刀 47，复合单键）：缺席 None 零变化；
    与显式 mirror_p 互斥 fail-fast（解析面单一来源；曲线语义见 mirror_sched_p）。"""
    cfg: dict = {
        k: (None if DR_DEFAULTS[k] is None else tuple(DR_DEFAULTS[k]))  # type: ignore[arg-type]
        for k in DR_KEYS}
    cfg["friction"] = (float(friction_range[0]), float(friction_range[1]))
    cfg["f1_p"] = float(DR_F1_P_DEFAULT)
    cfg["mirror_p"] = float(DR_MIRROR_P_DEFAULT)
    cfg["mirror_sched"] = DR_MIRROR_SCHED_DEFAULT
    if raw is not None:
        if not isinstance(raw, dict):
            raise ValueError(f"dr 配置须为对象，收到 {type(raw).__name__}")
        for k in raw:
            if k not in DR_KEYS and k not in ("f1_p", "mirror_p", "mirror_sched"):
                raise ValueError(f"dr 未知组 {k!r}（合法：{', '.join(DR_KEYS + ('f1_p', 'mirror_p', 'mirror_sched'))}）")
        for k in DR_KEYS:
            if k not in raw:
                continue
            v = raw[k]
            if v is None:
                cfg[k] = None
                continue
            if not isinstance(v, (list, tuple)) or len(v) != 2:
                raise ValueError(f"dr.{k} 须为 null（关）或 [lo, hi]，收到 {v!r}")
            lo, hi = _num(v[0], f"dr.{k}.lo"), _num(v[1], f"dr.{k}.hi")
            if lo > hi:
                raise ValueError(f"dr.{k} 区间倒置：lo={lo} > hi={hi}")
            glo, ghi = DR_LIMITS[k]
            if not glo <= lo <= ghi or not glo <= hi <= ghi:
                raise ValueError(f"dr.{k}=[{lo}, {hi}] 越界（合法区间 [{glo}, {ghi}]）")
            cfg[k] = (lo, hi)
        if "f1_p" in raw:
            v = _num(raw["f1_p"], "dr.f1_p")
            lo, hi = DR_F1_P_LIMIT
            if not lo <= v <= hi:
                raise ValueError(f"dr.f1_p={v} 越界（合法区间 [{lo}, {hi}]）")
            cfg["f1_p"] = v
            if not any(cfg[k] is not None for k in DR_F1_AXES):
                raise ValueError("dr.f1_p 须至少开启一个 F1 轴（com/armature/frictionloss）")
        if "mirror_p" in raw:
            v = _num(raw["mirror_p"], "dr.mirror_p")
            lo, hi = DR_MIRROR_P_LIMIT
            if not lo <= v <= hi:
                raise ValueError(f"dr.mirror_p={v} 越界（合法区间 [{lo}, {hi}]）")
            cfg["mirror_p"] = v
        if "mirror_sched" in raw:
            # 票 189 刀 47：互斥 fail-fast（schedule 拥有 p 的整个时间轴）
            if "mirror_p" in raw:
                raise ValueError("dr.mirror_sched 与 dr.mirror_p 互斥"
                                 "（schedule 拥有 p 的整个时间轴；恒概率臂用 dr.mirror_p）")
            cfg["mirror_sched"] = parse_mirror_sched(raw["mirror_sched"])
    return cfg


def parse_drx(raw: dict | None) -> dict:
    """票 195：部署现实轴（执行器延迟 / IMU 陀螺仪噪声）权威解析。
    raw=None → 双缺省（act_delay_steps=0 / imu_gyro_sigma=0.0，既有路径零变化）。
    延迟须非负整数步；σ 须 [0, 2] rad/s。"""
    cfg: dict[str, float | int] = dict(DRX_DEFAULTS)
    if raw is None:
        return cfg
    if not isinstance(raw, dict):
        raise ValueError(f"drx 配置须为对象，收到 {type(raw).__name__}")
    for k in raw:
        if k not in DRX_KEYS:
            raise ValueError(f"drx 未知键 {k!r}（合法：{', '.join(DRX_KEYS)}）")
    for k in DRX_KEYS:
        if k not in raw:
            continue
        v = _num(raw[k], f"drx.{k}")
        lo, hi = DRX_LIMITS[k]
        if not lo <= v <= hi:
            raise ValueError(f"drx.{k}={v} 越界（合法区间 [{lo}, {hi}]）")
        if k == "act_delay_steps":
            if int(v) != v:
                raise ValueError(f"drx.act_delay_steps 须为整数步，收到 {v}")
            cfg[k] = int(v)
        else:
            cfg[k] = v
    return cfg


def parse_learning_rate(raw) -> float:
    lr = LEARNING_RATE_DEFAULT if raw is None else _num(raw, "learning_rate")
    lo, hi = LEARNING_RATE_LIMIT
    if not lo <= lr <= hi:
        raise ValueError(f"learning_rate={lr} 越界（合法区间 [{lo}, {hi}]）")
    return lr


def parse_cfg(raw: dict | None) -> dict:
    """整包解析：{feature_probs, reward, dr, drx, learning_rate, net} 全部解析为已定值（默认填满）。
    未知顶层键拒绝——防 UI 拼错键后静默走默认。"""
    resolved: dict = {
        "feature_probs": parse_feature_probs(None),
        "reward": parse_reward(None),
        "dr": parse_dr(None),
        # 票 189 刀 42：训练侧 drx 接线（缺省零变化）——缺席=DRX_DEFAULTS 全零，
        # 经 parse_drx 权威解析（未知键/越界拒绝带不变）
        "drx": parse_drx(None),
        "learning_rate": LEARNING_RATE_DEFAULT,
        "net": parse_net(None),
    }
    if raw is None:
        return resolved
    if not isinstance(raw, dict):
        raise ValueError(f"训练配置须为对象，收到 {type(raw).__name__}")
    for k in raw:
        if k not in resolved:
            raise ValueError(f"训练配置未知项 {k!r}（合法：feature_probs/reward/dr/learning_rate/net/drx）")
    if "feature_probs" in raw:
        resolved["feature_probs"] = parse_feature_probs(raw["feature_probs"])
    if "reward" in raw:
        resolved["reward"] = parse_reward(raw["reward"])
    if "dr" in raw:
        resolved["dr"] = parse_dr(raw["dr"])
    # 票 189 刀 42：训练侧 drx 接线（缺省零变化）——drx 在才覆盖，解析口径=parse_drx 原样
    if "drx" in raw:
        resolved["drx"] = parse_drx(raw["drx"])
    if "learning_rate" in raw:
        resolved["learning_rate"] = parse_learning_rate(raw["learning_rate"])
    if "net" in raw:
        resolved["net"] = parse_net(raw["net"])
    return resolved
