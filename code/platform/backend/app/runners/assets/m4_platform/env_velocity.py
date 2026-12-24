# M4 平台自持训练包 · 速度跟踪指令化环境（B2/Go2，MuJoCo + PD 位置内环）
# 票 195：部署现实轴 additive（drx_cfg：act_delay_steps 执行器延迟 / imu_gyro_sigma
# IMU 陀螺仪加噪）——缺省零变化（不建缓冲、不耗 RNG），仅评估敏感性面使用。
# 票 197：DR 补件三轴（dr_cfg：com 躯干 body_ipos 偏移 / armature 关节惯量乘性 /
# frictionloss 关节摩擦绝对增量）——缺省 None 关 = 只恢复基线不耗 RNG，既有配方零变化。
# obs 布局与 v1 env_b2 完全一致（45 维：重力投影3 + gyro/2:3 + cmd:3 + (q-stance)/0.5:12 + dq/5:12 + last_act:12），
# 保证 npz 策略包/网关前向协议不变；差异 = 指令三维随机采样 + exp 跟踪奖励 + feet_slip 打滑惩罚 + narrow 特征。
# 终局口径：fall / off_beam（出窄梁）/ success（撑满 10s 且跟踪 RMS<0.25）/ drift（撑满未达标）。
# 注意：qpos 关节序 (FL,FR,RL,RR) ≠ 执行器序 (FR,FL,RR,RL)，状态读写一律按名解析。
import sys
from collections import deque
from pathlib import Path

import gymnasium as gym
import numpy as np

PKG_DIR = Path(__file__).resolve().parent
for p in (PKG_DIR, next(q for q in PKG_DIR.parents if (q / "m4" / "terrain.py").exists()) / "m4"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import mujoco  # noqa: E402

import gait_phase as gp  # noqa: E402
import height_scan as hs  # noqa: E402
import reward as rw  # noqa: E402
import skill_prior  # noqa: E402  (票 189 刀 7：域内技能先验段)
import terrain_hf  # noqa: E402
from cmds import sample_cmd  # noqa: E402
# 票 119：CTRL_DT/FALL_TILT_DEG 权威定义移至 policy_runtime（轻模块，随包下发单一来源）
# 票 189 刀 13：ACTION_CLIP 同源引用（act_l2_penalty 调用点传权威值）
from policy_runtime import ACTION_CLIP, CTRL_DT, FALL_TILT_DEG  # noqa: E402
from robots import ACT_NAMES, JOINT_NAMES, STANCE_Q, get_robot, write_scene  # noqa: E402
from terrain_ext import (  # noqa: E402
    NARROW_MARGIN,
    N_SLOTS,
    build_any,
)
from train_cfg import (  # noqa: E402  (票 111：配置权威解析；票 195 部署现实轴)
    parse_dr,
    parse_drx,
    parse_feature_probs,
    parse_reward,
)

# 票 189 刀 14 修正：raw 动作空间上限（仅 w_act_l2>0 时启用）。SB3 的 predict/
# collect_rollouts 在 env.step 前按 action_space 预裁动作；若空间仍为 ±1，刀 13 的
# act_l2 罚项在**训练路径**上恒为零（实测 d14a 与 d13c 逐位同策略=无效臂）。
# 放宽后 raw 动作直达 env，env 内部仍 clip 到 ±1 用于控制（部署 npz 前向不变）。
# 默认 w_act_l2=0 → ±1，既有配方逐位零变化。
ACTION_RAW_LIMIT = 100.0

FRAME_SKIP = 10

# ---- 票 189 刀 37：镜像增广映射（正源 = t189d12 asym_probe SWAP/SIGN；S1 审计
# 「b2.xml hip 轴左右同号+STANCE_Q 髋位全 0」+正源独立推导对账一致；d14
# asym_probe.py 同源引用）。语义（prereg_retrain_d37 §2 冻结）：镜像回合改交互
# 接口三件——①施加动作镜像 ②返回 obs 镜像（恒等式 o(M(s))=M_o(o(s))）③指令存储
# 帧翻边（_cmd 存真实帧有效指令 M_c(c)，奖励/rms/段账本真实帧消费，策略经 M_o
# 反看绘制指令）。不改 spawn/地形/DR 抽取序；地形几何/高度扫描不镜像（边界条款，
# 构造器 fail-fast 见 __init__）。----
# 动作/关节序 = (FR,FL,RR,RL)×(hip,thigh,calf)；左右镜像=换边 + 髋反号（大腿/小腿同号）
MIRROR_SWAP = np.array([3, 4, 5, 0, 1, 2, 9, 10, 11, 6, 7, 8])
MIRROR_SIGN = np.array([-1, 1, 1] * 4, dtype=np.float64)


def mirror_joint_vec(v12) -> np.ndarray:
    """12 维关节量（动作/q/dq）镜像：out[i] = SIGN[i]·v[SWAP[i]]（FL↔FR、RL↔RR、髋反号）。"""
    return MIRROR_SIGN * np.asarray(v12, dtype=np.float64)[MIRROR_SWAP]


def mirror_cmd(cmd3) -> np.ndarray:
    """体坐标指令镜像（M_c 对合）：vy/wyaw 反号，vx 不变。"""
    c = np.asarray(cmd3, dtype=np.float64).copy()
    c[1], c[2] = -c[1], -c[2]
    return c


def mirror_obs_vec(o) -> np.ndarray:
    """obs 出口镜像（45/47 维契约）：重力 y、gyro x/z、cmd vy/wyaw 反号，关节三段
    （q/dq/last_act）镜像；相位对 [sinφ,cosφ] 不镜像（边界条款，S1 audit
    shift_pi=False 口径）。height_scan/skill 段不支持（构造器 fail-fast）。"""
    m = np.asarray(o, dtype=np.float64).copy()
    m[1] = -o[1]
    m[3] = -o[3]
    m[5] = -o[5]
    m[7] = -o[7]
    m[8] = -o[8]
    m[9:21] = mirror_joint_vec(o[9:21])
    m[21:33] = mirror_joint_vec(o[21:33])
    m[33:45] = mirror_joint_vec(o[33:45])
    return m


class VelocityTrackingEnv(gym.Env):
    """速度跟踪越障：随机特征条带 + 三维速度指令，成功=撑满 10s 且跟踪 RMS 达标（narrow 另需不出梁）。"""

    metadata = {"render_modes": []}

    def __init__(self, robot: str = "b2", seed: int = 0, feature_probs: dict | None = None,
                 friction_range: tuple[float, float] = (0.5, 1.25),
                 reward_cfg: dict | None = None, dr_cfg: dict | None = None,
                 drx_cfg: dict | None = None,
                 extra_worldbody: str | None = None, xml_name: str | None = None,
                 statistic_center: str = "0 0 0.3", statistic_extent: float = 3.0,
                 floor: bool = True, asset_extra: str = ""):
        """票 117：新增 extra_worldbody/xml_name/statistic_*/floor/asset_extra（默认值=既有行为，
        训练路径零变化）。extra_worldbody 非 None 时替换槽位地形段（场景模式由 env_scene 子类传入），
        asset_extra 为顶层 <asset> 追加段（场景 mesh/hfield 声明）。"""
        super().__init__()
        self.robot = get_robot(robot)
        self.rng = np.random.default_rng(seed)
        # 票 111：reward 权重/DR 四组走 train_cfg 权威解析（None = 既有默认值，行为零变化）
        self._rw = rw.RewardWeights(**parse_reward(reward_cfg))
        # 票 189 刀 7（候选⑤）：域内技能先验段——教师冻结 npz 环境内并行闭环，其 12 维
        # 动作作为 obs 尾段喂入学生（教师上下文 = 教师自身上一动作，输出保持在其训练
        # 分布内）。默认 "" = 关（零变化：不建教师、不加维度、不耗 RNG）。obs_dim 与
        # 环境基础段（45/47/234）不符即 fail-fast，防静默错位。
        self._skill = skill_prior.load(self._rw.skill_npz) if self._rw.skill_npz else None
        if self._skill is not None:
            _base = (45 + (gp.OBS_DIM if self._rw.gait_phase else 0)
                     + (hs.SCAN_DIM if self._rw.height_scan else 0))
            if self._skill.obs_dim != _base:
                raise ValueError(f"skill npz obs_dim={self._skill.obs_dim} 与环境基础 obs "
                                 f"{_base} 不一致（教师须与学生同基础契约）")
        self._skill_act = np.zeros(skill_prior.SKILL_DIM)       # 追加到当前 obs 的教师动作
        self._skill_act_prev = np.zeros(skill_prior.SKILL_DIM)  # 教师自身闭环上下文
        self._dr = parse_dr(dr_cfg, friction_range=friction_range)
        # 票 189 刀 21：F1 三轴逐回合概率开关（dr.f1_p；缺省 1.0 = 恒开 = 刀 20 逐位口径、
        # 不耗额外 RNG）。0<p<1 每 reset 抽一次 u 决定本回合是否叠加 F1 轴；0 = 恒关不抽。
        self._f1_p = float(self._dr["f1_p"])
        self._f1_axes_on = any(self._dr[k] is not None for k in ("com", "armature", "frictionloss"))
        # 票 189 刀 37：逐回合镜像增广概率（dr.mirror_p；缺省 0=恒关不抽零变化）。
        # 票 189 刀 47：镜像课程退火 schedule（dr.mirror_sched，缺省 None 零变化）——
        # 在场时构造期 p=p0（hold 相起点），训练侧回调按全局步数钟经 set_mirror_p
        # 推送后续值（互斥 fail-fast 在 parse_dr 解析面单一来源）。
        # 边界条款：obs 出口镜像只定义于 45/47 维契约——height_scan（地形段不镜像）
        # /skill（教师上下文段不镜像）开启时拒绝 mirror_p>0（fail-fast 防静默半镜像）；
        # 刀 47：schedule 端点任一 >0 同拒（p0=0/p1>0 的曲线中段仍会镜像）。
        self._mirror_p = float(self._dr["mirror_p"])
        self._mirror_sched = self._dr["mirror_sched"]
        if self._mirror_sched is not None:
            self._mirror_p = float(self._mirror_sched["p0"])
        _p_any = self._mirror_p > 0.0 or (
            self._mirror_sched is not None
            and max(float(self._mirror_sched["p0"]), float(self._mirror_sched["p1"])) > 0.0)
        if _p_any and (bool(self._rw.height_scan) or self._skill is not None):
            raise ValueError("dr.mirror_p>0 不支持 height_scan/skill obs 段"
                             "（镜像映射仅定义于 45/47 维契约；地形几何不镜像=边界条款）")
        self._mirror = False
        # 票 195：部署现实轴（缺省双 0 = 零变化：不建延迟缓冲、obs 零噪声零 RNG 抽取）
        self._drx = parse_drx(drx_cfg)
        self._imu_sigma = float(self._drx["imu_gyro_sigma"])
        self._act_delay = int(self._drx["act_delay_steps"])
        self._act_buf: deque | None = None
        probs = parse_feature_probs(feature_probs)
        s = sum(probs.values())
        self._kinds = list(probs)
        self._kind_p = [probs[k] / s for k in self._kinds]

        # 票 130 刀 2：课程开关 = 训练路径显式配置（场景模式 extra_worldbody 非 None 时
        # 恒关——世界几何由 scene_l0 决定，不受训练配置影响）
        self._curriculum = bool(self._rw.terrain_curriculum) and extra_worldbody is None
        if self._curriculum:
            # 复盘 A2：课程世界必须是纯 hfield（plane+hfield 混合会让后腿踩 plane →
            # 出生即接触不连续；旧训练 world 正是 floor=True + 条带从 x=0 起）
            floor = False
        name = xml_name or f"m4p_env_{self.robot.key}_{seed}"
        hf_asset, hf_world = ("", "")
        if self._curriculum:
            hf_asset, hf_world = terrain_hf.world_xml()
        extra = extra_worldbody if extra_worldbody is not None else \
            (hf_world if self._curriculum else self._slot_xml())
        scene = write_scene(self.robot, name, extra,
                            statistic_center=statistic_center, statistic_extent=statistic_extent,
                            floor=floor, asset_extra=asset_extra or hf_asset)
        self.model = mujoco.MjModel.from_xml_path(str(scene))
        self.data = mujoco.MjData(self.model)
        self.scene_path = str(scene)

        self.qa, self.qv, self.aa = self._joint_indices()
        self.foot_gids = self._foot_geom_ids()
        self.imu_sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "imu")
        self.gyro_adr = int(self.model.sensor_adr[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")])
        self._home_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "home")
        self._jnt_ids = np.array([mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
                                  for n in JOINT_NAMES])
        self._jnt_lo = self.model.jnt_range[self._jnt_ids][:, 0] + 0.03
        self._jnt_hi = self.model.jnt_range[self._jnt_ids][:, 1] - 0.03
        self._mass0 = self.model.body_mass.copy()
        self._fric0 = self.model.geom_friction.copy()
        self._kp0, self._kd0 = self.robot.pd_kp.copy(), self.robot.pd_kd.copy()
        # 票 197：F1 补件三轴基线（躯干 body_ipos / 12 关节 dof_armature / dof_frictionloss）。
        # 逐 reset 先恢复基线再按开轴扰动（同 mass/friction 口径）；三轴缺省关 = 零抽取。
        self._base_bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        if self._base_bid < 0:
            raise ValueError("模型缺少躯干 body 'base_link'（COM 随机化锚点）")
        self._jdof = np.array([int(self.model.jnt_dofadr[j]) for j in self._jnt_ids])
        self._ipos0 = self.model.body_ipos.copy()
        self._arm0 = self.model.dof_armature.copy()
        self._fl0 = self.model.dof_frictionloss.copy()

        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf,
            shape=(45 + (gp.OBS_DIM if self._rw.gait_phase else 0)
                   + (hs.SCAN_DIM if self._rw.height_scan else 0)
                   + (skill_prior.SKILL_DIM if self._skill else 0),), dtype=np.float32)
        # 票 189 刀 14 修正：w_act_l2>0 → 放宽 raw 动作空间，避免 SB3 在 env.step 前
        # 预裁到 ±1 使罚项对训练恒为零；控制仍由 step 内 ±ACTION_CLIP 裁剪兜底。
        _act_lim = ACTION_RAW_LIMIT if self._rw.w_act_l2 > 0.0 else 1.0
        self.action_space = gym.spaces.Box(-_act_lim, _act_lim, shape=(12,), dtype=np.float32)
        # 票 124 刀 1：步态相位状态（确定性时钟，零 RNG——不耗训练随机流）。
        # _phase_cmd=None → 相位输入跟 self._cmd（训练路径）；网关逐控制步下发 eff 指令
        # （set_phase_cmd，相位跟实际生效指令——e_stop/看门狗回零即冻结，与刀 2 同机制）。
        self._gait_phase = bool(self._rw.gait_phase)
        # 票 130 刀 3：高度扫描状态（默认关 = 既有路径零变化；扫描段由地形网格确定性
        # 给出，零 RNG——不耗训练随机流）
        self._height_scan = bool(self._rw.height_scan)
        self._terrain_z: np.ndarray | None = None
        self._phase = 0.0
        self._phase_cmd: np.ndarray | None = None
        self._last_act = np.zeros(12)
        self._cmd = np.array([0.7, 0.0, 0.0])
        self._x_prev = self._y_prev = 0.0
        self._yaw_prev = 0.0
        self._foot_prev_xy: np.ndarray | None = None
        # 复盘 A4：足奖励状态（腾空计时/触地沿、摆动离地基准）
        self._foot_air_time = np.zeros(len(self.foot_gids))
        self._foot_prev_contact = np.zeros(len(self.foot_gids), dtype=bool)
        self._foot_rel_z0: float | None = None
        self._err_acc: list[float] = []
        self._kp = self._kp0.copy()
        self._kd = self._kd0.copy()
        # 票 214：策略档案 PD 内环覆盖（policy_runner.ProfileControl；None=既有 robots.py
        # 本地口径逐位不变）。契约红线③：PD 随档案走（外部策略禁用本地 [150,300,400]），
        # 覆盖面含动作裁剪幅（红线① ±100）/q_target 基准与逐关节缩放（红线②）/力矩上限；
        # 由网关装载档案后经 set_profile_control 注入，任务间切换。
        self._ctl = None
        self._strength = 1.0
        self._kind = "flat"
        self._half_w = float("inf")
        # 票 130 刀 2：课程难度级（逐 env 跨 episode 记账，legged_gym 同构；0 起）
        self._level = 0
        self._level_freeze = False
        # 票 130 Phase E：per-kind 难度格账本（terrain_kind_grid 开时启用）——每 kind 自己
        # 的难度级、episode 终局记到当回合 kind；关时恒空（既有全局 _level 口径零变化）
        self._kind_levels: dict[str, int] = {}
        self._x_finish = float("inf")
        # 票 130 刀 1：指令重采样（episode 内指数保持时间；_cmd_next = 触发的步序号）
        self._resample_on = self._rw.cmd_resample_s > 0.0
        self._cmd_next = 0
        # 票 189 刀 10：pivot 段状态（yaw0/side/target_rad/deadline_step；None = 无段）
        self._pivot_seg: tuple | None = None
        # 票 189 刀 26：长直行段状态（截止步号；None = 无段——cmd_straight_seg_p>0
        # 的重采样事件置段，段活动期屏蔽普通重采样）
        self._straight_until: int | None = None
        # 票 189 刀 27：直行段奖励面状态（段起点 pose + 里程碑账本；None = 无段。
        # 刀 27 两键 w_straight_endure/w_straight_drift 缺省 0 时照常维护本状态但
        # 奖励短路零变化——账本维护零 RNG，为保持段生命周期单一来源不设开关）
        # 票 189 刀 32：账本扩展两槽（err_sum/err_n 段内 lin_err 累计）+ 段末质量档
        # 待付额 _seg_track_pay（到期分支置付、奖励组装入账后清零；缺省 0 零变化）。
        self._straight_state: tuple | None = None
        self._seg_track_pay = 0.0
        # 票 189 刀 30：弧线段状态（截止步号；None = 无段——cmd_arc_seg_p>0 的重采样
        # 事件置段，段活动期屏蔽普通重采样；纯指令结构轴，无段级奖励面）
        self._arc_until: int | None = None
        # 票 189 刀 19：success RMS 阈值课程状态（逐 worker 跨 episode 自持；默认关 =
        # 阈值恒为 success_rms_pass=0.25 = 既有口径零变化、零额外读取）
        self._succ_floor = float(self._rw.success_rms_pass)
        self._succ_start = float(self._rw.success_rms_pass_start) or self._succ_floor
        self._succ_anneal = float(self._rw.success_rms_pass_anneal)
        self._succ_on = self._rw.success_rms_pass_start > 0.0
        self._succ_pass = self._succ_start if self._succ_on else self._succ_floor

    # ---- 票 189 刀 10：枢转专项段结构（段内闭环 pivot→前进） ----
    def _start_pivot_seg(self) -> None:
        """重采样事件开启 pivot 段：cmd=[0,0,±U(wyaw 带)]，段以策略自身 signed yaw
        进展 ≥ cmd_pivot_seg_rad 判完成（超时=rad/0.4×3），完成即接前进段。
        票 189 刀 37：指令经 _store_cmd 翻边存储，段账本侧别取存储指令符号（施加帧）
        ——完成判据 prog·side 与 ang_tracking 驱动方向恒一致（两模式不变量
        sign(side)=sign(_cmd[2])；镜像回合存储指令已翻边=账本随帧翻边）。"""
        side = 1.0 if self.rng.random() < 0.5 else -1.0
        wmag = float(self.rng.uniform(*rw.PIVOT_SEG_WYAW))
        self._cmd = self._store_cmd(np.array([0.0, 0.0, side * wmag]))
        side_frame = float(np.sign(self._cmd[2])) or side
        timeout = int(round(float(self._rw.cmd_pivot_seg_rad) / rw.PIVOT_SEG_WYAW[0]
                            * rw.PIVOT_SEG_TIMEOUT_FACTOR / CTRL_DT))
        self._pivot_seg = (float(self._yaw()), side_frame, float(self._rw.cmd_pivot_seg_rad),
                           int(self._steps + max(timeout, 1)))
        self._cmd_next = self._pivot_seg[3]  # 段活动期屏蔽普通重采样（步进口径）

    def _maybe_end_pivot_seg(self) -> None:
        """段完成（signed yaw 进展 ≥ 目标）或超时 → 立即接前进段（网关 pivot→前进同构）。
        错误方向/停摆不发生进展→走超时；该方向误差在段内 ang_tracking 逐控制步受罚。"""
        yaw0, side, target, deadline = self._pivot_seg
        prog = (float(self._yaw()) - yaw0 + np.pi) % (2 * np.pi) - np.pi
        if prog * side < target and self._steps < deadline:
            return
        self._pivot_seg = None
        self._cmd = self._store_cmd(np.array([float(self.rng.uniform(*rw.PIVOT_SEG_ADV_VX)),
                                              0.0, 0.0]))
        self._cmd_next = self._steps + self._draw_cmd_hold()

    def _start_straight_seg(self) -> None:
        """票 189 刀 26（长直线专项·指令结构注入）：重采样事件开启长直行段——
        cmd=[U(vx 带),0,0] abrupt 置令，保持 U(20,30)s（STRAIGHT_SEG_S/STRAIGHT_SEG_VX
        带），段活动期屏蔽普通重采样（cmd_next=截止步，与 pivot 段同构）；到期由
        step 入口解除并接普通重采样节奏（draw_cmd_hold）。对症缺口 = 指令分布：
        cmd_resample_s=8s 指数保持从不要求 >8s 连续直行（刀 25 标定：scan 坪界
        10.7m 封顶只约束评测场，训练面 proc 无边界，缺的是指令结构非场景资产）。"""
        vx = float(self.rng.uniform(*rw.STRAIGHT_SEG_VX))
        dur = float(self.rng.uniform(*rw.STRAIGHT_SEG_S))
        self._cmd = self._store_cmd(np.array([vx, 0.0, 0.0]))  # 自镜像对称（刀 37 恒等）
        self._straight_until = self._steps + max(int(round(dur / CTRL_DT)), 1)
        self._cmd_next = self._straight_until
        # 票 189 刀 27：段起点 pose + 里程碑账本（耐力/漂移两键的段级参考系；
        # 确定性零 RNG——段生命周期单一来源，权重 0 时账本照记但奖励短路）
        # 票 189 刀 32：账本扩展 err_sum/err_n（段内 lin_err 累计，质量档用）
        self._straight_state = (float(self.data.qpos[0]), float(self.data.qpos[1]),
                                self._yaw(), 0, 0.0, 0)

    def _start_arc_seg(self) -> None:
        """票 189 刀 30（G7/G8 运动面·回线/环线专项·指令结构注入）：重采样事件开启
        弧线段——cmd=[U(vx 带),0,±U(|wyaw| 带)] abrupt 置令，保持 U(15,25)s
        （ARC_SEG_S/VX/WYAW 带，全复用系谱带），段活动期屏蔽普通重采样（与 pivot/
        straight 段同构）；到期由 step 入口解除并接普通重采样节奏。对症缺口 =
        t189g78 分解实锤：环线始发力学 = 90° 转弯欠转+前冲（「边走边转」持续弯道
        指令从不被要求——普通重采样轴独立 Bernoulli 零化稀释组合指令，8s 保持
        太短）。纯结构轴：无段级奖励面（奖励面归刀 29 符号轴单变量），段外拓扑零改。
        符号抽取同 pivot 段惯例（side 伯努利 + 幅值均匀）；默认 p=0 = 短路零抽取，RNG 流不变。"""
        side = 1.0 if self.rng.random() < 0.5 else -1.0
        vx = float(self.rng.uniform(*rw.ARC_SEG_VX))
        wmag = float(self.rng.uniform(*rw.ARC_SEG_WYAW))
        dur = float(self.rng.uniform(*rw.ARC_SEG_S))
        # 刀 37：弧线 cmd 经 _store_cmd 翻边（vy=0 自镜像、wyaw 镜像回合反号）；纯
        # 时间账本（_arc_until）无帧敏感字段，段账本零特判。
        self._cmd = self._store_cmd(np.array([vx, 0.0, side * wmag]))
        self._arc_until = self._steps + max(int(round(dur / CTRL_DT)), 1)
        self._cmd_next = self._arc_until

    # ---- 模型自省 ----
    def _slot_xml(self) -> str:
        return "\n".join(
            f'    <geom name="terrain_{i:02d}" type="box" size="0.001 0.001 0.001" pos="0 -5 0" rgba="0.5 0.5 0.5 1"/>'
            for i in range(N_SLOTS))

    def _joint_indices(self):
        """按 LEG_ORDER 取关节 qpos/qvel 地址与执行器 id（ctrlrange 从模型读取，不硬编码）。"""
        qpos_adr, qvel_adr, act_adr = [], [], []
        for i, name in enumerate(JOINT_NAMES):
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            assert jid >= 0, f"关节 {name} 不存在"
            qpos_adr.append(self.model.jnt_qposadr[jid])
            qvel_adr.append(self.model.jnt_dofadr[jid])
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, ACT_NAMES[i])
            assert aid >= 0, f"执行器 {ACT_NAMES[i]} 不存在"
            act_adr.append(aid)
        return np.array(qpos_adr), np.array(qvel_adr), np.array(act_adr)

    def _foot_geom_ids(self) -> np.ndarray:
        """Go2：名为 FL/FR/RL/RR 的足端 geom；B2：{leg}_calf body 上最后一个 sphere。"""
        ids = []
        for leg in ("FL", "FR", "RL", "RR"):
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, leg)
            if gid >= 0:
                ids.append(gid)
                continue
            bid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_calf")
            assert bid >= 0, f"{leg} 足端 geom 与 calf body 均不存在"
            gids = [self.model.body_geomadr[bid] + k for k in range(self.model.body_geomnum[bid])]
            spheres = [g for g in gids if self.model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE]
            assert spheres, f"{leg} calf 上应有足端 sphere geom"
            ids.append(spheres[-1])
        return np.array(ids)

    # ---- 观测/随机化 ----
    def set_gait_phase(self, on: bool) -> None:
        """票 124 契约双兼容：按策略 obs_dim 切换相位观测（47=开/45=关，维度即判据）。
        仅任务间调用（网关 deploy 时切换并复位相位）；运行中切换会破坏 obs 连续性，调用方自律。"""
        self._gait_phase = bool(on)
        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf,
            shape=(45 + (gp.OBS_DIM if on else 0)
                   + (hs.SCAN_DIM if self._height_scan else 0)
                   + (skill_prior.SKILL_DIM if self._skill else 0),), dtype=np.float32)
        self._phase = 0.0

    def set_height_scan(self, on: bool) -> None:
        """票 130 刀 3 契约双兼容：按策略 obs_dim 切换高度扫描观测（234=开/47=关，
        维度即判据）。仅任务间调用（与 set_gait_phase 同纪律）；扫描段由地形网格
        确定性给出，零 RNG，无状态复位需要。"""
        self._height_scan = bool(on)
        self.observation_space = gym.spaces.Box(
            -np.inf, np.inf,
            shape=(45 + (gp.OBS_DIM if self._gait_phase else 0)
                   + (hs.SCAN_DIM if on else 0)
                   + (skill_prior.SKILL_DIM if self._skill else 0),), dtype=np.float32)

    def set_phase_cmd(self, cmd) -> None:
        """票 124：相位发生器输入（网关 eff 指令；None = 跟 self._cmd）。
        不碰 self._cmd——reward/rms 口径不受影响（off 路径零变化）。"""
        self._phase_cmd = None if cmd is None else np.asarray(cmd, dtype=np.float64).copy()

    def set_profile_control(self, ctl) -> None:
        """票 214：策略档案 PD 内环覆盖注入（policy_runner.ProfileControl；None=清除，
        回既有本地 PD 口径逐位不变）。仅任务间调用（网关装载/切换档案时；运行中切换
        会破坏 PD 连续性，调用方自律——同 set_gait_phase 纪律）。"""
        self._ctl = ctl

    def set_terrain_level(self, level: int, freeze: bool = False) -> None:
        """票 130 刀 2：外部钉难度级（评测基准用——固定难度下统计通过率）。
        freeze=True 时 episode 终局不再自动升降级。terrain_kind_grid 开时钉全部 kind
        （Phase E：per-kind 账本的等价语义——外部视角仍是单一难度级）。"""
        self._level = int(level)
        self._level_freeze = bool(freeze)
        if self._rw.terrain_kind_grid:
            for k in self._kinds:
                self._kind_levels[k] = int(level)

    def _store_cmd(self, cmd) -> np.ndarray:
        """票 189 刀 37：指令存储单点——镜像回合存真实帧有效指令 M_c(c)（奖励/rms/
        段账本真实帧消费，obs 经 M_o 反看绘制指令）；缺省恒等（逐位零变化）。"""
        return mirror_cmd(cmd) if self._mirror else np.asarray(cmd, dtype=np.float64)

    def _draw_mirror_flag(self) -> None:
        """票 189 刀 37：逐回合镜像旗标抽取（dr.mirror_p）。缺省 0=短路零抽取
        （既有路径 RNG 流零漂移）；0<p≤1 每 reset 恰抽 1 次。旗标只改交互接口
        （施加动作/返回 obs/指令存储帧），不改 spawn/地形/DR 抽取序。
        票 189 刀 47：p 的时间轴由 dr.mirror_sched 课程退火拥有时，本点读
        set_mirror_p 推送后的当前值（抽取机制单点不变=刀 37 语义逐字）。"""
        self._mirror = bool(self._mirror_p > 0.0 and self.rng.random() < self._mirror_p)

    def set_mirror_p(self, p) -> None:
        """票 189 刀 47：镜像概率外部推送点（训练侧课程退火回调经 env_method 调用；
        标定面同点驱动=占比判据走真实路径）。区间校验与 parse_dr 同款；下一 reset
        起按新 p 抽取（进行中回合的旗标不改——抽取单点语义不变；schedule 缺席时
        本点不被调用=零变化）。"""
        v = float(p)
        if not 0.0 <= v <= 1.0:
            raise ValueError(f"set_mirror_p={v} 越界（合法区间 [0, 1]）")
        self._mirror_p = v

    def _apply_cmd_update(self, cmd: np.ndarray) -> np.ndarray:
        """复盘 A3：playground 同款更新式（旧命令 → 新采样目标，逐轴 Bernoulli 保持）。
        旧实现把 b 当置零概率（r1 实际 90% vx=0，训成站立任务）——语义已纠正。
        票 189 刀 37：逐轴混算必须在同一帧——镜像回合旧令先反翻回绘制帧（存储帧 =
        真实帧有效指令），结果由调用方经 _store_cmd 翻边存储；缺省路径零变化。"""
        old = mirror_cmd(self._cmd) if self._mirror else self._cmd
        return rw.update_command(old, cmd, self._rw.cmd_nonzero_probs, self.rng)

    def _draw_cmd_hold(self) -> int:
        """重采样保持步数 = Exp(mean_s)/CTRL_DT（至少 1 步）。"""
        return max(int(round(self.rng.exponential(self._rw.cmd_resample_s) / CTRL_DT)), 1)

    def _reset_act_buf(self) -> None:
        """票 195：执行器延迟缓冲复位（delay=0 恒 None = 零开销零变化；delay>0 →
        开局以零动作填满缓冲 = 上电执行链排队语义，前 delay 步执行 stance 保持）。
        缓冲长 delay+1：step 内 append 后读 [0] = 恰 delay 步前发出的动作。"""
        if self._act_delay > 0:
            self._act_buf = deque((np.zeros(12) for _ in range(self._act_delay + 1)),
                                  maxlen=self._act_delay + 1)
        else:
            self._act_buf = None

    def _tilt_deg(self) -> float:
        w, x, y, z = self.data.qpos[3:7]
        roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
        return float(np.degrees(max(abs(roll), abs(pitch))))

    def _yaw(self) -> float:
        w, x, y, z = self.data.qpos[3:7]
        return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))

    def _scan_grid(self):
        """扫描段高程网格（(heights, x0, y0, res_x, res_y, z_max)；行0=-y/列0=-x 口径）。
        None = 无网格（box/条带世界）→ 扫描段恒零 = 平地假设。场景子类覆盖（hfield 块）。"""
        if self._curriculum and self._terrain_z is not None:
            return (self._terrain_z, terrain_hf.HF_X0, -terrain_hf.HF_HALF_W,
                    terrain_hf.HF_RES, terrain_hf.HF_RES, 1.0)
        return None

    def _scan_obs(self) -> np.ndarray:
        """票 130 刀 3：187 点高度扫描段（体前向格，参考 = 机体正下方地面）。"""
        grid = self._scan_grid()
        if grid is None:
            return np.zeros(hs.SCAN_DIM, dtype=np.float32)
        heights, x0, y0, res_x, res_y, z_max = grid
        return hs.scan_obs(heights, x0, y0, res_x, res_y, z_max,
                           float(self.data.qpos[0]), float(self.data.qpos[1]), self._yaw())

    def _obs_parts(self, last_act: np.ndarray) -> list:
        """obs 基础段拼装（刀 7 拆分：教师上下文复用同一拼装、last_act 槽可替换为教师
        自身上一动作；既有调用传 self._last_act = 逐位同原实现）。"""
        q = (self.data.qpos[self.qa] - STANCE_Q) / 0.5
        dq = self.data.qvel[self.qv] / 5.0
        gyro = self.data.sensordata[self.gyro_adr: self.gyro_adr + 3]
        if self._imu_sigma > 0.0:  # 票 195：IMU 陀螺仪加噪（缺省 0 = 零抽取随机流零变化）
            gyro = gyro + self.rng.normal(0.0, self._imu_sigma, 3)
        gyro = gyro / 2.0
        R = self.data.site_xmat[self.imu_sid].reshape(3, 3)
        proj_g = R.T @ np.array([0.0, 0.0, -1.0])
        parts = [proj_g, gyro, self._cmd, q, dq, last_act]
        if self._gait_phase:  # 票 124 刀 1：尾部追加 [sin φ, cos φ]（45→47）
            parts.append(np.asarray(gp.obs_pair(self._phase)))
        if self._height_scan:  # 票 130 刀 3：尾部追加 187 点扫描段（47→234，v2 布局为前缀）
            parts.append(self._scan_obs())
        return parts

    def _skill_forward(self) -> np.ndarray:
        """教师前向（刀 7）：基础段拼装 + last_act 槽=教师自身上一动作（技能自身闭环
        上下文）；确定性零 RNG；clip 口径与策略动作面同（ACTION_CLIP）。"""
        parts = self._obs_parts(self._skill_act_prev)
        o = np.concatenate(parts).astype(np.float32)
        return np.clip(self._skill.forward(o), -1.0, 1.0)

    def _obs(self) -> np.ndarray:
        parts = self._obs_parts(self._last_act)
        if self._skill is not None:  # 票 189 刀 7：技能先验尾段（教师上一控制步动作；reset=零）
            parts.append(self._skill_act)
        o = np.concatenate(parts).astype(np.float32)
        if self._mirror:
            # 票 189 刀 37：镜像回合 obs 出口镜像——恒等式 o(M(s))=M_o(o(s))：策略
            # 看到的是「镜像狗的正常 obs」（45/47 维契约；45 维无相位段同式闭合）。
            # 教师路径 _skill_forward 不经此处（mirror 与 skill 互斥 fail-fast）。
            o = mirror_obs_vec(o).astype(np.float32)
        return o

    def _randomize(self):
        """DR 七组（票 111 四组 + 票 197 F1 补件三组）：组值为 None = 关（回名义值，做消融）。
        全开时的 RNG 抽取顺序与票 22 原实现一致（friction→mass→kp→kd→strength），
        票 197 三轴追加在其后（com→armature→frictionloss，各开才抽）——旧配方/旧臂
        逐位零变化。"""
        fr = self._dr["friction"]
        self.model.geom_friction[:] = self._fric0
        if fr is not None:
            mu = float(self.rng.uniform(fr[0], fr[1]))
            for g in range(self.model.ngeom):
                if self.model.geom_contype[g] != 0:
                    self.model.geom_friction[g, 0] = mu
        mass = self._dr["mass"]
        self.model.body_mass[:] = self._mass0
        if mass is not None:
            self.model.body_mass[:] = self._mass0 * float(self.rng.uniform(mass[0], mass[1]))
        pd = self._dr["pd"]
        self._kp, self._kd = self._kp0.copy(), self._kd0.copy()
        if pd is not None:
            self._kp = self._kp0 * self.rng.uniform(pd[0], pd[1], size=12)
            self._kd = self._kd0 * self.rng.uniform(pd[0], pd[1], size=12)
        tq = self._dr["torque"]
        self._strength = 1.0
        if tq is not None:
            self._strength = float(self.rng.uniform(tq[0], tq[1]))
        # 票 197：F1 补件三轴（缺省 None = 只恢复基线、零抽取）
        # 票 189 刀 21：逐回合概率门（dr.f1_p）——本回合是否叠加 F1 轴。1.0 不抽（既有
        # 刀 20 逐位零变化）；0<p<1 在 F1 段前抽一次；0 恒关。关时三轴只回基线 → 本回合
        # 动力学 = 四轴训练默认分布（nominal 协议）。
        f1_on = bool(self._f1_axes_on)
        if f1_on and self._f1_p < 1.0:
            f1_on = bool(self._f1_p > 0.0 and self.rng.random() < self._f1_p)
        com = self._dr["com"] if f1_on else None
        self.model.body_ipos[:] = self._ipos0
        if com is not None:
            off = self.rng.uniform(com[0], com[1], 3)
            self.model.body_ipos[self._base_bid] = self._ipos0[self._base_bid] + off
        arm = self._dr["armature"] if f1_on else None
        self.model.dof_armature[:] = self._arm0
        if arm is not None:
            self.model.dof_armature[self._jdof] = \
                self._arm0[self._jdof] * self.rng.uniform(arm[0], arm[1], size=12)
        fl = self._dr["frictionloss"] if f1_on else None
        self.model.dof_frictionloss[:] = self._fl0
        if fl is not None:
            # B2 基线 = 0（官方 XML 无 frictionloss）→ 上游乘性口径无效，本轴定义为绝对增量
            self.model.dof_frictionloss[self._jdof] = \
                self._fl0[self._jdof] + self.rng.uniform(fl[0], fl[1], size=12)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)  # 评估可复现：地形/动力学/指令全部随 seed 走
        opts = options or {}
        feat = opts.get("feature")
        # SB3 自动 reset 与首轮 reset 均为裸调用（无 options），必须走随机特征分支
        if feat is not None:
            self._kind = str(feat)
        elif self._curriculum and self._rw.terrain_kind_curriculum:
            # 复盘 A2：分 kind 课程——按当前难度级放开类型（flat→ramp→stairs→全量），
            # 配置里出现的类型才参与（B1 只配 flat 时恒 flat）。grid 组合时也走本分支
            # （B7 对症：B6 全 kind 常开证伪 → 暴露时机仍由阶段门管，grid 只接管 d 来源）
            avail = [k for k in terrain_hf.kinds_for_level(self._level, self._rw.terrain_levels)
                     if k in self._kinds]
            p = np.asarray([self._kind_p[self._kinds.index(k)] for k in avail], dtype=np.float64)
            self._kind = str(self.rng.choice(avail, p=p / p.sum()))
        elif self._curriculum and self._rw.terrain_kind_grid:
            # 票 130 Phase E：grid 单开（B6 口径）——全 kind 按 feature_probs 从第一回合
            # 参与，各 kind 从自身 level=0 起步（d=0 时 stairs 0.02m/rough 0.02m/坡 6°
            # 均为起步档）。RNG 抽取 1 次 choice，与相邻分支抽取数一致。
            self._kind = str(self.rng.choice(self._kinds, p=self._kind_p))
        else:
            self._kind = str(self.rng.choice(self._kinds, p=self._kind_p))
        if self._curriculum:
            # 票 130 刀 2：hfield 课程地形——难度 = 当前级/(级数-1)，数据原地重生成零重编译；
            # RNG 抽取（地形场）发生在既有抽取之后，关课程路径零变化。
            # lateral_p（斜坡专项）：ramp 世界按概率换 y 向横坡（=0 时 terrain_hf 短路，
            # RNG 流与既有逐位一致）
            lvl = (self._kind_levels.get(self._kind, 0) if self._rw.terrain_kind_grid
                   else self._level)
            d = lvl / max(self._rw.terrain_levels - 1, 1)
            z, tinfo = terrain_hf.build(self._kind, d, self.rng,
                                        lateral_p=self._rw.terrain_lateral_p)
            self._terrain_z = z  # 票 130 刀 3：扫描段网格源（米制高程，行0=-y/列0=-x）
            hid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_HFIELD, "m4p_hf_curriculum")
            self.model.hfield_data[:] = terrain_hf.to_hfield_data(z)
            self._half_w = float(tinfo.get("half_w", float("inf")))
            self._x_finish = float(tinfo["x_finish"])
            mujoco.mj_forward(self.model, self.data)
        else:
            # 票 132 主刀 T1：hfield 课程专用 kind 在 box 槽位世界 fail-fast（无对应地形，
            # build_any 会以含混的未知类型报错——提前给出可读信息）
            if self._kind in terrain_hf.HFIELD_ONLY_KINDS:
                raise ValueError(f"kind {self._kind!r} 仅支持 hfield 课程世界"
                                 "（reward.terrain_curriculum=true）；box 槽位世界无对应地形")
            boxes, tinfo = build_any(self._kind, self.rng)
            self._half_w = float(tinfo.get("half_w", float("inf")))
            self._apply_feature(boxes)
        self._randomize()
        mujoco.mj_resetDataKeyframe(self.model, self.data, self._home_id)
        self.data.qpos[7:] = STANCE_Q + self.rng.normal(0, 0.05, 12)
        self.data.qpos[2] = self.robot.spawn_z
        self.data.qpos[0] = self.data.qpos[1] = 0.0
        self.data.qvel[:] = 0
        if "cmd" in opts:
            self._cmd = np.asarray(opts["cmd"], dtype=np.float64)
        elif self._kind == "narrow":
            # 窄梁任务约束为近前向指令（横向指令与出梁约束自相矛盾，训练/采样同口径）
            self._cmd = np.array([self.rng.uniform(0.3, 0.8), self.rng.uniform(-0.1, 0.1),
                                  self.rng.uniform(-0.3, 0.3)])
        elif self._kind == "descent" and self._rw.descent_turn_p > 0.0:
            # 票 132 主刀 T1：下坡×弧线转指令耦合（机制证据=票132 (c+) 动力学回放：跟随器
            # cmd_v 地板 0.25 + wyaw 恒 0.6 弧线转遇持续下坡 → 速度失控 6~9× → roll −50°
            # 侧翻）。以 descent_turn_p 概率直接采该故障指令形态，跟踪奖励（body 系）给
            # 下坡限速梯度；descent_turn_p=0 时不进本分支，既有采样逐位零变化。
            if self.rng.random() < self._rw.descent_turn_p:
                side = 1.0 if self.rng.random() < 0.5 else -1.0
                self._cmd = np.array([self.rng.uniform(0.2, 0.4), self.rng.uniform(-0.1, 0.1),
                                      side * self.rng.uniform(0.4, 0.6)])
            else:
                self._cmd = sample_cmd(self.rng, wyaw_zero_p=self._rw.cmd_wyaw_zero_p)
        elif self._rw.turn_gentle_p > 0.0:
            # 票 132 T3（候选 6）：温和转体耦合档——非 narrow 非 descent 回合以
            # turn_gentle_p 概率采温和转体指令形态 [U(0.1,0.3), U(±0.1), ±U(0.1,0.3)]
            # （机制证据：F3 消融实锤温和域 = 策略胜任域外——cap0.3 转体停摆 stuck 族；
            # 棒四回放 4M4 yaw0 温和运动 0.13~0.55+0.35 m/s 也翻——转体态步态裕度缺口）。
            # 跟踪/足奖励给「温和转体下继续走」梯度；descent 回合走上一分支严苛耦合不动
            # （严苛耦合维持）；turn_gentle_p=0 时不进本分支，既有采样逐位零变化。
            if self.rng.random() < self._rw.turn_gentle_p:
                side = 1.0 if self.rng.random() < 0.5 else -1.0
                self._cmd = np.array([self.rng.uniform(0.1, 0.3), self.rng.uniform(-0.1, 0.1),
                                      side * self.rng.uniform(0.1, 0.3)])
            else:
                self._cmd = sample_cmd(self.rng, wyaw_zero_p=self._rw.cmd_wyaw_zero_p)
        else:
            # 票 112.0 nav5：wyaw 零质量采样偏置经 reward.cmd_wyaw_zero_p（默认 0 =
            # 既有均匀采样，零变化）；narrow 分支保持近前向约束不参与偏置
            self._cmd = sample_cmd(self.rng, wyaw_zero_p=self._rw.cmd_wyaw_zero_p)
        # 票 189 刀 37：逐回合镜像旗标（缺省 0=短路零抽取，RNG 流零漂移；p>0 每
        # reset 恰抽 1 次）+ 镜像回合初始指令翻边（存储帧=真实帧有效指令）。抽取位
        # 在全部状态性抽取之后=既有抽取序零改动。
        self._draw_mirror_flag()
        if self._mirror:
            self._cmd = mirror_cmd(self._cmd)
        if self._resample_on and self._kind != "narrow":
            # 票 130 刀 1：重采样域内 episode——零化只发生在重采样事件（票面语义：零化概率
            # 属于 commands 重采样；reset 初始指令保持既有采样——行走主导 episode，停靠段由
            # 重采样引入，两向过渡都训练。r1 教训：初始零化让站立段占比过高→策略塌缩成
            # 站立吸引子，plane 环线 0 圈）；narrow 排除（近前向约束与零化自相矛盾）
            self._cmd_next = self._draw_cmd_hold()
        self._last_act[:] = 0
        self._reset_act_buf()  # 票 195：延迟缓冲复位（delay=0 = no-op 零变化）
        self._skill_act[:] = 0       # 票 189 刀 7：教师闭环上下文复位（零=技能静止态）
        self._skill_act_prev[:] = 0
        self._steps = 0
        self._pivot_seg = None  # 票 189 刀 10：pivot 段不跨回合
        self._straight_until = None  # 票 189 刀 26：直行段不跨回合
        self._straight_state = None  # 票 189 刀 27：段级参考系/里程碑账本不跨回合
        self._seg_track_pay = 0.0  # 票 189 刀 32：段末质量档待付额不跨回合
        self._arc_until = None  # 票 189 刀 30：弧线段不跨回合
        self._x_prev = float(self.data.qpos[0])
        self._y_prev = float(self.data.qpos[1])
        self._yaw_prev = self._yaw()
        self._err_acc = []
        self._foot_prev_xy = None
        self._phase = 0.0  # 票 124：相位每 episode 复位（确定性，RNG 抽取顺序不动）
        self._phase_cmd = None
        mujoco.mj_forward(self.model, self.data)
        # 复盘 A2：spawn 四脚必须全在 hfield 条带内（旧世界后腿跨条带边踩 plane）
        if self._curriculum:
            x_lo, x_hi, y_lo, y_hi = terrain_hf.strip_bounds()
            feet_xy = self.data.geom_xpos[self.foot_gids][:, :2]
            assert bool(np.all((feet_xy[:, 0] > x_lo) & (feet_xy[:, 0] < x_hi)
                               & (feet_xy[:, 1] > y_lo) & (feet_xy[:, 1] < y_hi))), \
                f"spawn 四脚越出课程条带: {feet_xy.tolist()} vs {(x_lo, x_hi, y_lo, y_hi)}"
        # 复盘 A4：足奖励状态复位（触地沿从当前接触态起算，不把出生当一次落地）
        contact = self._feet_contact_flags()
        self._foot_prev_contact = contact.copy()
        self._foot_air_time = np.zeros(len(self.foot_gids))
        rel = self.data.geom_xpos[self.foot_gids][:, 2] - float(self.data.qpos[2])
        self._foot_rel_z0 = float(np.mean(rel)) if rel.size else 0.0
        info = {"feature": self._kind, "cmd": self._cmd.tolist(),
                "half_w": self._half_w, "robot": self.robot.key}
        if self._curriculum:
            info["terrain_level"] = (self._kind_levels.get(self._kind, 0)
                                     if self._rw.terrain_kind_grid else self._level)
        return self._obs(), info

    def _apply_feature(self, boxes: list[dict]):
        assert len(boxes) <= N_SLOTS, f"{self._kind} 需 {len(boxes)} 槽位 > {N_SLOTS}"
        for i in range(N_SLOTS):
            gid = self.model.geom(f"terrain_{i:02d}").id
            if i < len(boxes):
                b = boxes[i]
                self.model.geom_pos[gid] = b["pos"]
                self.model.geom_quat[gid] = b["quat"]
                self.model.geom_size[gid] = b["size"]
                self.model.geom_rgba[gid] = b["rgba"]
            else:
                self.model.geom_size[gid] = (0.001, 0.001, 0.001)
                self.model.geom_pos[gid] = (0, -5, 0)

    # ---- 步进 ----
    def step(self, action):
        # 票 189 刀 10：pivot 段活动期先判完成（用上一步末位姿，cmd 在步边界切换=与
        # 重采样同语义）；完成后本步直接按新前进段执行（elif 不重入重采样）
        # 票 189 刀 26：直行段到期（步进口径判截止，与 pivot 超时同构）→ 解除保持、
        # 接普通重采样节奏；未到期时不入任何分支（cmd_next=截止步屏蔽普通重采样）。
        if self._pivot_seg is not None:
            self._maybe_end_pivot_seg()
        elif (self._straight_until is not None and self._steps >= self._straight_until):
            self._straight_until = None
            # 票 189 刀 32：段末跟踪质量档——段自然到期（非 fall/truncate）时按段内
            # 累计 lin_err 均值分档一次性计奖（账本=本步前的 _straight_state 完整账；
            # 待付额在下方奖励组装入账后清零。权重 0 = 短路 0.0 零变化）。
            if self._straight_state is not None:
                _sx, _sy, _syaw, _paid, err_sum, err_n = self._straight_state
                self._seg_track_pay = rw.straight_track_reward(err_sum, err_n, self._rw)
            self._straight_state = None  # 票 189 刀 27：段级参考系随段解除
            self._cmd_next = self._steps + self._draw_cmd_hold()
        elif (self._arc_until is not None and self._steps >= self._arc_until):
            # 票 189 刀 30：弧线段到期（步进口径判截止，与直行段同构）→ 解除保持、
            # 接普通重采样节奏；未到期时不入任何分支（cmd_next=截止步屏蔽）。
            self._arc_until = None
            self._cmd_next = self._steps + self._draw_cmd_hold()
        elif self._resample_on and self._steps >= self._cmd_next and self._kind != "narrow":
            # 票 130 刀 1 / 复盘 A3：指令指数重采样 + playground 更新式（逐轴 bernoulli
            # 决定是否更新、新目标每轴以非零概率置零；不再整帧硬重采样）
            # 票 189 刀 6：以 cmd_start_struct_p 概率改采「起步段结构」指令族并**直接置令**
            # （跟随器起步段三态 abrupt 切换语义；z Bernoulli 会把结构目标逐轴零化稀释，
            # 故不经 _apply_cmd_update）。默认 0 = 不抽额外随机数，既有更新式逐位零变化。
            # 票 189 刀 10：pivot 段优先（cmd_pivot_seg_p；0 = 短路零抽取，RNG 流不变）。
            # 票 189 刀 26：pivot 后直行段（cmd_straight_seg_p；0 = 短路零抽取同纪律）。
            # 票 189 刀 30：直行后弧线段（cmd_arc_seg_p；0 = 短路零抽取同纪律；straight
            # 优先 = 保刀 27 耐力收入面不动，arc 在其后加曝光）。
            if (self._rw.cmd_pivot_seg_p > 0.0
                    and self.rng.random() < self._rw.cmd_pivot_seg_p):
                self._start_pivot_seg()
            elif (self._rw.cmd_straight_seg_p > 0.0
                  and self.rng.random() < self._rw.cmd_straight_seg_p):
                self._start_straight_seg()
            elif (self._rw.cmd_arc_seg_p > 0.0
                  and self.rng.random() < self._rw.cmd_arc_seg_p):
                self._start_arc_seg()
            elif (self._rw.cmd_start_struct_p > 0.0
                  and self.rng.random() < self._rw.cmd_start_struct_p):
                self._cmd = self._store_cmd(rw.sample_start_struct(self.rng))
            else:
                # 刀 37：更新式在绘制帧混算（_apply_cmd_update 内反翻旧令），结果经
                # _store_cmd 翻边存储——逐轴 Bernoulli 不跨帧。
                self._cmd = self._store_cmd(self._apply_cmd_update(
                    sample_cmd(self.rng, wyaw_zero_p=self._rw.cmd_wyaw_zero_p)))
            if (self._pivot_seg is None and self._straight_until is None
                    and self._arc_until is None):
                # 段自身维护保持步（deadline/hold；刀 26 直行段截止步同列）
                self._cmd_next = self._steps + self._draw_cmd_hold()
        a_prev = self._last_act.copy()
        # 票 214：档案控制覆盖（红线①动作裁剪幅 ±100；None=既有 ±1.0 口径逐位不变）
        ctl = self._ctl
        _a_lim = ctl.action_clip if ctl is not None else 1.0
        a = np.clip(np.asarray(action, dtype=np.float64).ravel(), -_a_lim, _a_lim)
        if self._mirror:
            # 票 189 刀 37：镜像回合施加镜像动作（clip 与镜像可交换=逐分量保幅值）。
            # _last_act/延迟缓冲/PD 全在施加帧——obs last_act 反馈面经 _obs 出口 M_o
            # 映射回策略动作（契约一致）；act_l2 罚面仍挂下方 raw 入参（策略帧）。
            a = mirror_joint_vec(a)
        self._last_act = a.copy()
        if self._act_buf is not None:
            # 票 195：执行器延迟轴（缺省 0 步缓冲 None = 零变化）——控制用动作换成缓冲内
            # 历史动作（append 后 [0] = 恰 delay 步前发出的动作）；obs last_act 反馈面与
            # act_l2 raw 罚面不动（策略 npz 前向协议不变，两轴正交）。
            self._act_buf.append(a)
            a = self._act_buf[0].copy()
        # 票 214：q_target 基准/逐关节缩放随档案走（红线②髋 0.125；None=STANCE_Q+act_scale）
        _base_q = ctl.default_dof_pos if ctl is not None else STANCE_Q
        _act_scale = ctl.action_scale if ctl is not None else self.robot.act_scale
        q_target = np.clip(_base_q + _act_scale * a, self._jnt_lo, self._jnt_hi)
        _kp = ctl.rl_kp if ctl is not None else self._kp
        _kd = ctl.rl_kd if ctl is not None else self._kd
        _tau_lim = ctl.torque_limits if ctl is not None else None
        tau = None
        for _ in range(FRAME_SKIP):
            q = self.data.qpos[self.qa]
            dq = self.data.qvel[self.qv]
            tau = _kp * (q_target - q) - _kd * dq
            if _tau_lim is not None:  # 票 214：档案力矩上限再钳一道（ctrlrange 兜底不变）
                tau = np.clip(tau, -_tau_lim, _tau_lim)
            self.data.ctrl[self.aa] = np.clip(tau * self._strength,
                                              self.model.actuator_ctrlrange[self.aa, 0],
                                              self.model.actuator_ctrlrange[self.aa, 1])
            mujoco.mj_step(self.model, self.data)
        self._steps += 1
        if self._gait_phase:  # 票 124 刀 1：相位随指令速度积分（冻结阈下 f=0=站立）
            # 现役 = R1 口径（票 124 两轮裁决：R2 频率输入含 wyaw 致基准 body 29% 退化/环线
            # 持平——R1 环线 2.3× 且基准同档，胜出；R2 run t124gp2 留档失败对照，映射差异见票面）
            pc = self._phase_cmd if self._phase_cmd is not None else self._cmd
            self._phase = gp.advance(self._phase, gp.phase_hz(float(np.hypot(pc[0], pc[1]))), CTRL_DT)

        x, y = float(self.data.qpos[0]), float(self.data.qpos[1])
        vx, vy = (x - self._x_prev) / CTRL_DT, (y - self._y_prev) / CTRL_DT
        self._x_prev, self._y_prev = x, y
        yaw = self._yaw()
        # 缺陷 E（票 130 诊断）：旧实现缺 /CTRL_DT——wz 实为 rad/step（量级 ±0.02），与
        # cmd_wyaw（rad/s，±0.6）直接进 ang_tracking 差 50× 量纲，wyaw 跟踪梯度在可达域内
        # 为零 → 历代策略 wyaw 零响应（probe_wyaw_response.py：±0.6 指令下 -0.01~+0.4 反号
        # 漂移）。修为 rad/s 后转向才可学（unicycle 跟随/原地转向的前提）。
        wz = ((yaw - self._yaw_prev + np.pi) % (2 * np.pi) - np.pi) / CTRL_DT  # unwrap 差分 → rad/s
        self._yaw_prev = yaw
        z = float(self.data.qpos[2])
        tilt = self._tilt_deg()

        # 票 117 刀 3：lin_frame=body 时把世界系速度旋到体系再与 cmd 比较（转向与前进解耦，
        # rms/lin_err 口径同步——success 判定与奖励同一参考系）；world = 既有口径零变化
        v_lin = rw.lin_frame_vel([vx, vy], yaw, self._rw.lin_frame)
        lin_err = float(np.hypot(v_lin[0] - self._cmd[0], v_lin[1] - self._cmd[1]))
        self._err_acc.append(lin_err)
        rms = float(np.sqrt(np.mean(np.square(self._err_acc)))) if self._err_acc else float("inf")

        contact_now = self._feet_contact_flags()
        feet_slide = self._feet_slide_speeds(contact_now)
        prev_contact = self._foot_prev_contact
        first_contact = contact_now & ~prev_contact
        completed_air = np.where(first_contact, self._foot_air_time, 0.0)
        self._foot_air_time = np.where(contact_now, 0.0, self._foot_air_time + CTRL_DT)
        self._foot_prev_contact = contact_now
        foot_rel = self.data.geom_xpos[self.foot_gids][:, 2] - float(self.data.qpos[2])
        if self._foot_rel_z0 is None:
            self._foot_rel_z0 = float(np.mean(foot_rel))
        swing_clearance = (foot_rel - self._foot_rel_z0)[~contact_now]
        w = self._rw
        moving = float(np.linalg.norm(self._cmd)) > rw.MOVE_GATE_NORM  # 票 130 刀 1：站立判据
        reward = (
            rw.lin_tracking(v_lin, self._cmd[:2], w)
            + rw.ang_tracking(wz, self._cmd[2], w)
            + rw.upright_reward(tilt, w)
            + rw.slip_penalty(feet_slide, w, moving=moving)
            + rw.torque_penalty(tau, self.data.qvel[self.qv], w)
            # 复盘 A4：参考机制足奖励四项（默认权重 0 = 零变化；全部 moving 门控）
            + rw.feet_air_time_reward(completed_air, first_contact, moving, w)
            + rw.feet_clearance_penalty(swing_clearance, moving, w)
            + rw.action_rate_penalty(a, a_prev, moving, w)
            + rw.pose_penalty(self.data.qpos[self.qa], STANCE_Q, moving, w)
            # 票 189 刀 2：前进进度奖励（默认 0 = 零变化；moving 门控）
            + rw.progress_reward(v_lin, self._cmd, moving, w)
            # 票 189 刀 5：超指令速度惩罚（默认 0 = 零变化；无 moving 门控=枢转漂移同面）
            + rw.overspeed_penalty(v_lin, self._cmd, w)
            # 票 189 刀 11：显式 yaw 符号奖励（默认 0 = 零变化；|cmd_wyaw|<门不计）
            + rw.yaw_sign_reward(wz, self._cmd[2], w)
            # 票 189 刀 13：动作盒超额平方惩罚（默认 0 = 零变化）——挂 raw 入参 action
            # （clip 前幅值；a 已 clip，last_act 反馈面看不到饱和，正是刀 12 死区机理）
            + rw.act_l2_penalty(action, w, ACTION_CLIP)
        )
        # 票 189 刀 27：直行段内奖励面两键（缺省 0 = 零变化；段外不进分支零开销）。
        # 耐力里程碑账本逐段自持（_straight_state 元组回写），漂移罚参考系 = 段起点
        # yaw——ang_tracking 对恒定航向偏角零梯度（d26 段末漂移 −114°~−121° 实锤），
        # 积累量须段级参考（刀 27 臂 B 对症面）。
        if self._straight_until is not None and self._straight_state is not None:
            sx, sy, syaw, paid, err_sum, err_n = self._straight_state
            r_endure, paid = rw.straight_endure_reward(
                float(np.hypot(x - sx, y - sy)), paid, w)
            reward += r_endure
            dyaw_seg = (self._yaw() - syaw + np.pi) % (2 * np.pi) - np.pi
            reward += rw.straight_drift_penalty(dyaw_seg, w)
            # 票 189 刀 32：段内 lin_err 账本累计（体系参考系，与跟踪/success 口径
            # 同源——lin_err 即本步与 cmd 的线跟踪误差；段末质量档在到期分支结算）
            err_sum += lin_err
            err_n += 1
            self._straight_state = (sx, sy, syaw, paid, err_sum, err_n)
        # 票 189 刀 32：段末质量档入账（到期步置付、本步清零；缺省 0 = 加法零变化）
        reward += self._seg_track_pay
        self._seg_track_pay = 0.0
        if not moving:
            reward += rw.stand_still_cost(self.data.qpos[self.qa], STANCE_Q, w)

        fell = z < self.robot.fall_z or tilt > FALL_TILT_DEG
        off_beam = self._kind == "narrow" and abs(y) > self._half_w - NARROW_MARGIN
        terminated = bool(fell or off_beam)
        truncated = bool(self._steps >= self._rw.max_ep_steps and not terminated)  # 票 117 可配
        info = {"vx": vx, "vy": vy, "wz": wz, "cmd": self._cmd.tolist(), "x": x, "y": y,
                "rms": rms, "tilt_deg": tilt, "feature": self._kind, "lin_err": lin_err,
                "quality": rw.tracking_quality(rms)}
        if self._gait_phase:  # 票 124：相位透出（STATE/回放诊断用；off 路径 info 不变）
            info["gait_phase_rad"] = float(self._phase)
        if self._curriculum:
            info["terrain_level"] = (self._kind_levels.get(self._kind, 0)
                                     if self._rw.terrain_kind_grid else self._level)
        if terminated or truncated:
            result = rw.classify_terminal(fell, off_beam, self._steps, rms,
                                          max_steps=self._rw.max_ep_steps,
                                          pass_rms=self._succ_pass)
            info["terminal_result"] = result
            info["rms_final"] = rms
            if self._succ_on:
                # 票 189 刀 19：阈值课程推进（成功收紧/跌倒放宽；drift 不动作）。
                # 默认关 = 不写 info 键、不动作 = 既有路径零变化。
                info["success_rms_pass"] = round(self._succ_pass, 4)
                self._succ_pass = rw.next_success_pass(
                    self._succ_pass, result, self._succ_floor, self._succ_start,
                    self._succ_anneal)
            if result == "success":
                reward += rw.R_SUCCESS
            elif result in ("fall", "off_beam"):
                reward += rw.R_FALL
            if self._curriculum and not self._level_freeze:
                # 票 130 刀 2：晋升门 = episode success（撑满+跟踪达标，r4 教训：位移门太宽
                # 致级晋升后摔峰→站立吸引子塌陷）；跌倒降级，其余保持。
                # 票 130 Phase E：grid 开时记到当回合 kind 的账（B7 混合口径下全局账本
                # 仍同步记账供阶段门使用；grid 单开口径全局账本不动）。
                _promote = result == "success"
                _fell = bool(fell or off_beam)
                if self._rw.terrain_kind_grid:
                    cur = self._kind_levels.get(self._kind, 0)
                    self._kind_levels[self._kind] = terrain_hf.next_level(
                        cur, _fell, _promote, self._rw.terrain_levels)
                if not self._rw.terrain_kind_grid or self._rw.terrain_kind_curriculum:
                    self._level = terrain_hf.next_level(self._level, _fell, _promote,
                                                        self._rw.terrain_levels)
        # 票 189 刀 7：教师动作先刷新（基础段=本步末状态；教师自身 last_act=上一控制步
        # 动作），随后 _obs 尾段追加；默认关 = 零变化零开销。
        if self._skill is not None:
            self._skill_act = self._skill_forward()
            self._skill_act_prev[:] = self._skill_act
        return self._obs(), float(reward), terminated, truncated, info

    def _feet_contact_flags(self) -> np.ndarray:
        """四足是否处于接触（逐足 bool；contact 里 geom1/geom2 任一为足端即算）。"""
        contacts: set[int] = set()
        for i in range(self.data.ncon):
            contacts.add(int(self.data.contact.geom1[i]))
            contacts.add(int(self.data.contact.geom2[i]))
        return np.array([int(g) in contacts for g in self.foot_gids], dtype=bool)

    def _feet_slide_speeds(self, contact: np.ndarray | None = None) -> np.ndarray:
        """接触足端的水平滑动速度（足端 xy 位移/dt）；无接触足不计入。"""
        d = self.data
        foot_xy = d.geom_xpos[self.foot_gids][:, :2]
        if contact is None:
            contact = self._feet_contact_flags()
        if self._foot_prev_xy is None:
            self._foot_prev_xy = foot_xy.copy()
            return np.array([])
        speeds = []
        for k in range(len(self.foot_gids)):
            if bool(contact[k]):
                speeds.append(float(np.linalg.norm(foot_xy[k] - self._foot_prev_xy[k])) / CTRL_DT)
        self._foot_prev_xy = foot_xy.copy()
        return np.array(speeds)

    def render_frame(self, width=640, height=480) -> np.ndarray:
        """证据渲染（仅评估用；训练子进程不调用）。"""
        mujoco.mj_forward(self.model, self.data)
        if not hasattr(self, "_renderer"):
            self._renderer = mujoco.Renderer(self.model, height=height, width=width)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [float(self.data.qpos[0]), 0.0, 0.4]
        cam.distance, cam.azimuth, cam.elevation = 4.0, -90, -12
        self._renderer.update_scene(self.data, camera=cam)
        return self._renderer.render().copy()
