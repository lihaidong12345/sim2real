"""M4 平台自持训练包纯逻辑测试（票据 22 批 1）：reward / cmds / terrain_ext / robots 注册表。

只测不依赖 MuJoCo 的部分；环境/训练冒烟走 code/.venv 脚本（smoke_env.py / train_velocity.py）。
用 importlib 按路径加载（m4_platform 位于 runners/assets 下，非 backend 包命名空间成员）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    spec = importlib.util.spec_from_file_location(f"m4p_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def reward():
    return _load("reward")


@pytest.fixture(scope="module")
def cmds():
    return _load("cmds")


@pytest.fixture(scope="module")
def terrain():
    return _load("terrain_ext")


@pytest.fixture(scope="module")
def robots():
    return _load("robots")


@pytest.fixture(scope="module")
def train_cfg():
    return _load("train_cfg")

@pytest.fixture(scope="module")
def gait_phase():
    return _load("gait_phase")

@pytest.fixture(scope="module")
def gait_fsm():
    return _load("gait_fsm")

@pytest.fixture(scope="module")
def bench():
    return _load("eval_benchmark")


# ---- gait_phase（票 124 刀 1：步态相位发生器纯函数 + 旋钮契约）----

def test_gait_phase_frequency_mapping(gait_phase):
    """冻结阈下 f=0（站立/e_stop 同机制）；线性段 f=F_MIN+gain·v；高速封顶。"""
    assert gait_phase.phase_hz(0.0) == 0.0
    assert gait_phase.phase_hz(gait_phase.FREEZE_BELOW_MS - 1e-6) == 0.0
    assert gait_phase.phase_hz(0.5) == pytest.approx(gait_phase.F_MIN_HZ + gait_phase.F_GAIN_HZ_PER_MS * 0.5)
    assert gait_phase.phase_hz(10.0) == gait_phase.F_MAX_HZ


def test_gait_phase_advance_and_pair(gait_phase):
    """积分推进（1Hz×0.25s=π/2）、hz=0 冻结、wrap [0,2π)、sin/cos 配对模长 1（勿裸相位）。"""
    assert gait_phase.advance(0.0, 1.0, 0.25) == pytest.approx(np.pi / 2)
    assert gait_phase.advance(0.7, 0.0, 0.02) == 0.7
    assert gait_phase.advance(6.2, 1.0, 0.02) < 2 * np.pi
    s, c = gait_phase.obs_pair(0.9)
    assert s * s + c * c == pytest.approx(1.0)
    assert gait_phase.runtime_dict()["freeze_below_ms"] == gait_phase.FREEZE_BELOW_MS


def test_gait_phase_knob_contract(train_cfg, reward):
    """票 124 合同测试 +1 键：默认 False（=obs 45 维零变化）；非布尔拒绝；RewardWeights 透传。"""
    assert train_cfg.parse_reward(None)["gait_phase"] is False
    assert train_cfg.parse_reward({"gait_phase": True})["gait_phase"] is True
    with pytest.raises(ValueError, match="布尔"):
        train_cfg.parse_reward({"gait_phase": "on"})
    with pytest.raises(ValueError, match="布尔"):
        train_cfg.parse_reward({"gait_phase": 1})
    assert reward.RewardWeights(gait_phase=True).gait_phase is True
    assert reward.RewardWeights().gait_phase is False


# ---- gait_fsm（票 124 刀 2：三态最小状态机）----

def test_gait_fsm_stand_walk_hysteresis(gait_fsm):
    """双阈值滞回：≥WALK_ON 进 walk；<WALK_OFF 回 stand；滞回带内保持原态（防边界抖动）。"""
    f = gait_fsm.GaitFSM()
    assert f.state == gait_fsm.STAND
    s, eff = f.update([0.0, 0.0, 0.0])
    assert s == gait_fsm.STAND and np.allclose(eff, 0.0)
    s, eff = f.update([0.5, 0.0, 0.0])
    assert s == gait_fsm.WALK and np.allclose(eff, [0.5, 0.0, 0.0])  # walk 态透传指令
    mid = (gait_fsm.WALK_ON + gait_fsm.WALK_OFF) / 2  # 滞回带内：保持 walk
    assert f.update([mid, 0.0, 0.0])[0] == gait_fsm.WALK
    assert f.update([gait_fsm.WALK_OFF - 0.01, 0.0, 0.0])[0] == gait_fsm.STAND


def test_gait_fsm_yaw_counts_as_motion(gait_fsm):
    """原地旋转也是运动（强度 = ‖xy‖+|wyaw|）——标 walk 诚实。"""
    f = gait_fsm.GaitFSM()
    assert f.update([0.0, 0.0, 0.4])[0] == gait_fsm.WALK
    f2 = gait_fsm.GaitFSM()
    f2.update([0.5, 0.0, 0.0])
    assert f2.update([0.0, 0.0, 0.0])[0] == gait_fsm.STAND


def test_gait_fsm_estop_gates_and_explicit_resume(gait_fsm):
    """e_stop：输出恒零且新指令不解除；恢复需显式 resume（拍板③口径）。"""
    f = gait_fsm.GaitFSM()
    f.update([0.5, 0.0, 0.0])  # 进 walk
    f.estop()
    s, eff = f.update([0.5, 0.0, 0.0])  # 非零指令不解 e_stop
    assert s == gait_fsm.E_STOP and np.allclose(eff, 0.0)
    f.resume()
    assert f.state == gait_fsm.STAND  # 恢复回 stand（非 walk，指令需重新给出）
    f.resume()  # 幂等
    assert f.state == gait_fsm.STAND
    assert f.update([0.5, 0.0, 0.0])[0] == gait_fsm.WALK
    # stand 态 estop 同样生效；STATES 枚举完整
    assert set(gait_fsm.STATES) == {"stand", "walk", "e_stop"}




# ---- reward ----

def test_tracking_perfect_and_sigma(reward):
    v = np.array([0.5, 0.2])
    assert reward.lin_tracking(v, v) == pytest.approx(1.0)
    # 误差 0.5（=σ）时 exp(-1)
    assert reward.lin_tracking(np.array([0.5, 0.0]), np.array([1.0, 0.0])) == pytest.approx(np.exp(-1.0))
    assert reward.ang_tracking(0.0, 0.0) == pytest.approx(0.5)
    assert reward.ang_tracking(0.5, 0.0) == pytest.approx(0.5 * np.exp(-1.0))


def test_slip_penalty_zero_when_airborne(reward):
    assert reward.slip_penalty(np.array([])) == 0.0
    assert reward.slip_penalty(np.zeros(4)) == 0.0
    assert reward.slip_penalty(np.array([0.2, 0.4])) == pytest.approx(-0.05 * 0.3)


def test_torque_penalty_sign_and_scale(reward):
    tau = np.ones(12)
    dq = np.ones(12)
    assert reward.torque_penalty(tau, dq) == pytest.approx(-0.002 * 12 / 12)


def test_classify_terminal(reward):
    assert reward.classify_terminal(True, False, 10, 0.1) == "fall"
    assert reward.classify_terminal(False, True, 10, 0.1) == "off_beam"
    assert reward.classify_terminal(False, False, reward.MAX_EP_STEPS, 0.1) == "success"
    assert reward.classify_terminal(False, False, reward.MAX_EP_STEPS, 0.4) == "drift"
    assert reward.classify_terminal(False, False, 100, 0.1) == "running"
    assert reward.TRACK_RMS_PASS == 0.25  # 拍板口径：tracking σ


def test_tracking_quality_bounds(reward):
    assert reward.tracking_quality(0.0) == 1.0
    assert reward.tracking_quality(0.5) == 0.0
    assert reward.tracking_quality(float("inf")) == 0.0
    assert reward.tracking_quality(0.25) == pytest.approx(0.5)


# ---- cmds ----

def test_cmd_domain_is_adapted_domain(cmds):
    assert (cmds.CMD_LOW == np.array([0.0, -0.4, -0.6])).all()
    assert (cmds.CMD_HIGH == np.array([1.0, 0.4, 0.6])).all()


def test_sample_cmd_within_bounds(cmds):
    rng = np.random.default_rng(0)
    for _ in range(500):
        c = cmds.sample_cmd(rng)
        assert (c >= cmds.CMD_LOW).all() and (c <= cmds.CMD_HIGH).all()


# ---- terrain_ext ----

def test_terrain_delegates_v1_kinds(terrain):
    rng = np.random.default_rng(0)
    for kind in ("flat", "ramp", "stairs", "rough", "mixed"):
        boxes, info = terrain.build_any(kind, rng)
        assert isinstance(boxes, list) and "x_finish" in info
        assert info["x_finish"] > terrain.PAD_START


def test_narrow_geometry_and_bounds(terrain):
    rng = np.random.default_rng(1)
    for _ in range(50):
        boxes, info = terrain.build_any("narrow", rng)
        assert len(boxes) == 1
        b = boxes[0]
        w = info["half_w"] * 2
        assert 0.45 <= w <= 0.65  # 票据 22：窄梁宽 0.45-0.65m
        assert b["size"][2] >= terrain.NARROW_H / 2  # 抬面 0.12m
        assert info["x_finish"] == terrain.PAD_START + b["size"][0] * 2 + 1.2
        assert terrain.NARROW_MARGIN == 0.05


def test_narrow_counts_as_feature(terrain):
    assert "narrow" in terrain.FEATURES
    assert terrain.N_SLOTS >= 1


# ---- train_cfg（票 111 训练配置权威解析）----

def test_train_cfg_defaults_equal_legacy(train_cfg):
    """raw=None 解析结果必须 = 既有硬编码值（票 111 硬约束 1：default/velocity 行为零变化）。"""
    assert train_cfg.parse_reward(None) == {
        "w_track_lin": 1.0, "w_track_ang": 0.5, "w_upright": 0.3,
        "w_slip": 0.05, "w_torque": 0.002, "tracking_sigma2": 0.25,
        "max_ep_steps": 500,  # 票 117：episode 步长可配，默认=既有常量
        "lin_frame": "world",  # 票 117 刀 3：线性跟踪参考系，默认世界系零变化
        "cmd_wyaw_zero_p": 0.0,  # 票 112.0 nav5：wyaw 零质量采样概率，默认关
        "gait_phase": False,  # 票 124 刀 1：步态相位观测开关，默认关=obs 45 维零变化
        "height_scan": False,  # 票 130 刀 3：高度扫描观测（obs 契约 v3），默认关零变化
        # 票 130 刀 1/2：指令鲁棒化三件套 + 地形课程，默认全关=既有路径零变化
        "cmd_resample_s": 0.0, "cmd_nonzero_probs": None, "w_stand_still": 0.0,
        "foot_reward_gate": False, "terrain_curriculum": False, "terrain_levels": 10,
        "terrain_kind_curriculum": False,
        "terrain_kind_grid": False,  # 票 130 Phase E：per-kind 难度格，默认关
        "terrain_lateral_p": 0.0,  # 票 130 斜坡专项：横坡概率，默认 0=既有纵坡口径
            "descent_turn_p": 0.0,  # 票 132 主刀 T1：descent 弧线转耦合概率，默认 0
            "turn_gentle_p": 0.0,  # 票 132 T3：温和转体耦合概率，默认 0
        "w_air_time": 0.0, "w_clearance": 0.0, "w_action_rate": 0.0, "w_pose": 0.0,
        "w_progress": 0.0,  # 票 189 刀 2：前进进度奖励，默认 0=既有路径零变化
        "w_overspeed": 0.0,  # 票 189 刀 5：超指令速度惩罚，默认 0=既有路径零变化
        "cmd_start_struct_p": 0.0,  # 票 189 刀 6：起步段结构注入概率，默认 0=既有路径零变化
        "skill_npz": "",  # 票 189 刀 7：域内技能先验路径，默认 ""=obs 零变化
        "spawn_jitter_m": 0.0,  # 票 189 刀 9：spawn 盘内偏移半径，默认 0=固定 spawn 零变化
        "spawn_yaw_jitter_rad": 0.0,  # 票 189 刀 9：朝向扰动半幅，默认 0=零变化
        "cmd_pivot_seg_p": 0.0,  # 票 189 刀 10：pivot 段注入概率，默认 0=既有路径零变化
        "cmd_pivot_seg_rad": 1.0,  # 票 189 刀 10：pivot 段进展目标，默认 1.0（p=0 不消费）
        "cmd_straight_seg_p": 0.0,  # 票 189 刀 26：长直行段注入概率，默认 0=既有路径零变化
        "cmd_arc_seg_p": 0.0,  # 票 189 刀 30：弧线段注入概率，默认 0=既有路径零变化
        "w_straight_endure": 0.0,  # 票 189 刀 27：段内耐力里程碑奖励，默认 0=零变化
        "w_straight_drift": 0.0,  # 票 189 刀 27：段内航向漂移罚，默认 0=零变化
        "w_straight_track": 0.0,  # 票 189 刀 32：段末跟踪质量分档奖，默认 0=零变化
        "w_yaw_sign": 0.0,  # 票 189 刀 11：显式 yaw 符号奖励，默认 0=既有路径零变化
        "w_act_l2": 0.0,  # 票 189 刀 13：动作盒超额平方惩罚，默认 0=既有路径零变化
        # 票 189 刀 19：success RMS 阈（默认 0.25=既有；start/anneal 0=课程关）
        "success_rms_pass": 0.25, "success_rms_pass_start": 0.0,
        "success_rms_pass_anneal": 0.0}
    assert train_cfg.parse_dr(None) == {
        "friction": (0.5, 1.25), "mass": (0.95, 1.05), "pd": (0.9, 1.1), "torque": (0.85, 1.0),
        # 票 197：F1 补件三轴缺省 None（关）= 既有配方逐位零变化
        "com": None, "armature": None, "frictionloss": None,
        # 票 189 刀 21：F1 逐回合概率开关缺省 1.0（恒开 = 既有路径零变化）
        "f1_p": 1.0,
        # 票 189 刀 37：逐回合镜像增广概率缺省 0.0（恒关不抽 = 既有路径零变化）
        "mirror_p": 0.0,
        # 票 189 刀 47：镜像课程退火 schedule 缺省 None（零回调零推送 = 既有路径零变化）
        "mirror_sched": None}
    assert train_cfg.parse_feature_probs(None) == {
        "flat": 1.2, "ramp": 1.0, "stairs": 1.2, "rough": 1.2, "mixed": 0.6, "narrow": 0.8}
    cfg = train_cfg.parse_cfg(None)
    assert cfg["learning_rate"] == 3e-4 and cfg["net"] == [64, 64]
    # 票 189 刀 42：parse_cfg 键集 +drx（缺省全零 = 既有路径逐位零变化）
    assert set(cfg) == {"feature_probs", "reward", "dr", "drx", "learning_rate", "net"}
    assert cfg["drx"] == {"act_delay_steps": 0, "imu_gyro_sigma": 0.0}


def test_train_cfg_friction_range_compat(train_cfg):
    """eval_command_sweep 低摩擦档经 friction_range 入参传入，dr_cfg 未显式给 friction 时不得覆盖。"""
    assert train_cfg.parse_dr(None, friction_range=(0.35, 0.35))["friction"] == (0.35, 0.35)
    assert train_cfg.parse_dr({"mass": [0.9, 1.1]})["friction"] == (0.5, 1.25)
    assert train_cfg.parse_dr({"friction": None})["friction"] is None  # 显式 null = 关


def test_parse_reward_rejections(train_cfg):
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_reward({"w_track_lin": -1.0})  # 负权重
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_reward({"w_slip": 2.0})
    with pytest.raises(ValueError, match="同时为 0"):
        train_cfg.parse_reward({"w_track_lin": 0, "w_track_ang": 0})  # 奖励无目标
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_reward({"tracking_sigma2": 0})
    with pytest.raises(ValueError, match="未知项"):
        train_cfg.parse_reward({"w_nope": 1.0})
    with pytest.raises(ValueError, match="须为数值"):
        train_cfg.parse_reward({"w_upright": "big"})


def test_parse_feature_probs_subset_and_rejections(train_cfg):
    assert train_cfg.parse_feature_probs({"flat": 1.0}) == {"flat": 1.0}  # 纯平地基线
    assert train_cfg.parse_feature_probs({}) == train_cfg.parse_feature_probs(None)
    with pytest.raises(ValueError, match="未知地形"):
        train_cfg.parse_feature_probs({"flats": 1.0})
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_feature_probs({"stairs": 0})
    with pytest.raises(ValueError, match="须为数值"):
        train_cfg.parse_feature_probs({"stairs": True})  # bool 不当数值


def test_parse_dr_rejections(train_cfg):
    with pytest.raises(ValueError, match="区间倒置"):
        train_cfg.parse_dr({"pd": [1.2, 0.8]})
    with pytest.raises(ValueError, match="越界"):
        # 票 195：mass 上限放宽至 (0.5, 1.5)——拒绝带随之外移（0.5 已合法，0.4 越界）
        train_cfg.parse_dr({"mass": [0.4, 1.1]})
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_dr({"torque": [0.85, 1.2]})  # 力矩强度只削弱，上限 1.0
    with pytest.raises(ValueError, match="未知组"):
        train_cfg.parse_dr({"jitter": [0, 1]})
    with pytest.raises(ValueError, match=r"null（关）或 \[lo, hi\]"):
        train_cfg.parse_dr({"mass": 0.95})
    off = train_cfg.parse_dr({"friction": None, "mass": None, "pd": None, "torque": None})
    # 票 189 刀 21：f1_p 为开关（非扰动域），全关断言按七组轴取值（f1_p 恒有值）
    assert all(off[k] is None for k in ("friction", "mass", "pd", "torque"))  # 全关 = 消融
    assert off["f1_p"] == 1.0


def test_parse_cfg_unknown_top_key_and_lr(train_cfg):
    with pytest.raises(ValueError, match="未知项"):
        train_cfg.parse_cfg({"seed": 1})  # seed 走独立参数，不进 cfg
    assert train_cfg.parse_learning_rate(0.001) == 0.001
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_learning_rate(0.1)
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_learning_rate(0.0)


def test_parse_net_and_arch_label(train_cfg):
    """票 130 候选③：网络宽度开放（深度仍固定 2 隐层），默认 [64,64] 零变化。"""
    assert train_cfg.parse_net(None) == [64, 64]
    assert train_cfg.parse_net([128, 128]) == [128, 128]
    assert train_cfg.parse_cfg({"net": [128, 128]})["net"] == [128, 128]
    assert train_cfg.arch_label([64, 64]) == "mlp_64_64_tanh"  # 与既有 manifest 逐位一致
    assert train_cfg.arch_label([128, 128]) == "mlp_128_128_tanh"
    for bad in ([64], [64, 64, 64], [64.5, 64], [True, 64], "128_128"):
        with pytest.raises(ValueError, match="恰 2 个整数"):
            train_cfg.parse_net(bad)
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_net([8, 64])
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_net([64, 1024])
    with pytest.raises(ValueError, match="未知项"):
        train_cfg.parse_cfg({"net_arch": [128, 128]})  # 键名钉死为 net


# ---- 票 189 刀 42：训练侧 drx 接线（parse_cfg 整包面锚测试）----

def test_parse_cfg_drx_roundtrip(train_cfg):
    """票 189 刀 42：drx 经 parse_cfg 往返=parse_drx 同源解析（延迟步整数 + σ 原值）。"""
    drx = train_cfg.parse_cfg({"drx": {"act_delay_steps": 2, "imu_gyro_sigma": 0.2}})["drx"]
    assert drx["act_delay_steps"] == 2 and isinstance(drx["act_delay_steps"], int)
    assert drx["imu_gyro_sigma"] == 0.2


def test_parse_cfg_drx_default_zero_change(train_cfg):
    """票 189 刀 42：cfg 无 drx 键 → DRX_DEFAULTS 全零填满（与改动前逐位同契约）。"""
    zero = {"act_delay_steps": 0, "imu_gyro_sigma": 0.0}
    assert train_cfg.parse_cfg({})["drx"] == zero
    assert train_cfg.parse_cfg(None)["drx"] == zero
    assert train_cfg.parse_cfg({"net": [128, 128]})["drx"] == zero  # 有其余键无 drx 同契约


def test_parse_cfg_drx_rejects_unknown_key(train_cfg):
    """票 189 刀 42：未知 drx 键拒绝带不变（parse_drx 原样拒绝，防静默走默认）。"""
    with pytest.raises(ValueError, match="drx 未知键"):
        train_cfg.parse_cfg({"drx": {"delay": 1}})
    with pytest.raises(ValueError, match="drx 配置须为对象"):
        train_cfg.parse_cfg({"drx": "on"})  # 非对象同拒
    with pytest.raises(ValueError, match="越界"):
        train_cfg.parse_cfg({"drx": {"act_delay_steps": 11}})  # 越界拒绝带不变


def test_reward_weights_default_equivalence(reward):
    """RewardWeights 默认束下 5 个奖励函数与无常量参调用逐位一致（零变化回归）。"""
    import numpy as np

    w = reward.RewardWeights()
    v, cmd = np.array([0.3, 0.1]), np.array([0.5, 0.0])
    assert reward.lin_tracking(v, cmd) == reward.lin_tracking(v, cmd, w)
    assert reward.ang_tracking(0.2, 0.0) == reward.ang_tracking(0.2, 0.0, w)
    assert reward.upright_reward(10.0) == reward.upright_reward(10.0, w)
    assert reward.slip_penalty(np.array([0.2, 0.4])) == reward.slip_penalty(np.array([0.2, 0.4]), w)
    tau = dq = np.ones(12)
    assert reward.torque_penalty(tau, dq) == reward.torque_penalty(tau, dq, w)


def test_reward_weights_custom_take_effect(reward, train_cfg):
    import numpy as np

    v, cmd = np.array([0.3, 0.1]), np.array([0.5, 0.0])
    w2 = reward.RewardWeights(**train_cfg.parse_reward({"w_track_lin": 2.0, "w_slip": 0.5}))
    assert reward.lin_tracking(v, cmd, w2) == pytest.approx(2.0 * np.exp(-float((v - cmd) @ (v - cmd)) / 0.25))
    assert reward.slip_penalty(np.array([0.3]), w2) == pytest.approx(-0.5 * 0.3)
    # 默认束与 train_cfg 默认解析键名一致（env __init__ 以 **parse_reward 解包构造）
    assert set(train_cfg.parse_reward(None)) == {"w_track_lin", "w_track_ang", "w_upright",
                                                "w_slip", "w_torque", "tracking_sigma2",
                                                "max_ep_steps", "lin_frame",  # 票 117 两键
                                                "cmd_wyaw_zero_p",  # 票 112.0 nav5 一键
                                                "gait_phase",  # 票 124 刀 1 一键
                                                "height_scan",  # 票 130 刀 3 一键（obs 契约 v3）
                                                # 票 130 刀 1/2 六键
                                                "cmd_resample_s", "cmd_nonzero_probs", "w_stand_still",
                                                "foot_reward_gate", "terrain_curriculum", "terrain_levels",
                                                # 复盘 A2/A4 五键
                                                "terrain_kind_curriculum",
                                                # 票 130 Phase E 一键（per-kind 难度格）
                                                "terrain_kind_grid",
                                                # 票 130 斜坡专项一键
                                                "terrain_lateral_p", "descent_turn_p",
                                                "turn_gentle_p",  # 票 132 T3 一键
                                                "w_air_time", "w_clearance", "w_action_rate", "w_pose",
                                                "w_progress",
                                                "w_overspeed",  # 票 189 刀 5 一键（超指令速度惩罚）
                                                "cmd_start_struct_p",  # 票 189 刀 6 一键（起步段结构注入概率）
                                                "skill_npz",  # 票 189 刀 7 一键（域内技能先验路径）
                                                # 票 189 刀 9 两键（场景 spawn 随机化+朝向扰动）
                                                "spawn_jitter_m", "spawn_yaw_jitter_rad",
                                                # 票 189 刀 10 两键（枢转专项段结构）
                                                "cmd_pivot_seg_p", "cmd_pivot_seg_rad",
                                                # 票 189 刀 26 一键（长直行段注入概率）
                                                "cmd_straight_seg_p",
                                                # 票 189 刀 30 一键（弧线段注入概率）
                                                "cmd_arc_seg_p",
                                                # 票 189 刀 27 两键（直行段内奖励面：耐力里程碑/漂移罚）
                                                "w_straight_endure", "w_straight_drift",
                                                # 票 189 刀 32 一键（段末跟踪质量分档奖）
                                                "w_straight_track",
                                                # 票 189 刀 11 一键（显式 yaw 符号奖励）
                                                "w_yaw_sign",
                                                # 票 189 刀 13 一键（动作盒超额平方惩罚）
                                                "w_act_l2",
                                                # 票 189 刀 19 三键（success RMS 阈值课程）
                                                "success_rms_pass", "success_rms_pass_start",
                                                "success_rms_pass_anneal"}


def test_lin_frame_knob(reward, train_cfg):
    """票 117 刀 3：lin_frame 参考系旋钮——解析枚举 + 体系旋转数学 + RewardWeights 校验。"""
    import numpy as np

    # 解析：body 合法 / 非法枚举拒绝 / 默认 world
    assert train_cfg.parse_reward({"lin_frame": "body"})["lin_frame"] == "body"
    assert train_cfg.parse_reward(None)["lin_frame"] == "world"
    with pytest.raises(ValueError, match="非法"):
        train_cfg.parse_reward({"lin_frame": "base"})
    with pytest.raises(ValueError, match="须为"):
        reward.RewardWeights(lin_frame="diagonal")

    # 旋转数学：yaw=0 恒等；yaw=π/2（体朝 +y）世界 (1,0) → 体系 (0,-1)；往返往返一致
    assert np.allclose(reward.lin_frame_vel([1.0, 0.0], 0.0, "body"), [1.0, 0.0])
    assert np.allclose(reward.lin_frame_vel([1.0, 0.0], np.pi / 2, "body"), [0.0, -1.0], atol=1e-12)
    assert np.allclose(reward.lin_frame_vel([0.5, -0.3], 2.1, "world"), [0.5, -0.3])
    v, yaw = np.array([0.4, 0.2]), 1.23
    v_b = reward.lin_frame_vel(v, yaw, "body")
    assert np.isclose(float(np.hypot(*v_b)), float(np.hypot(*v)))  # 旋转保模长

    # 体系下「边转边走」不再被 lin 奖励惩罚（转向激励与前进解耦的存在性证明）：
    # 体系速度精确=cmd 时，无论 yaw 多少，lin 奖励都取满值
    w = reward.RewardWeights(**train_cfg.parse_reward({"lin_frame": "body"}))
    cmd = np.array([0.5, 0.0])
    for yaw in (0.0, 0.7, 1.5, -2.3):
        v_w = np.array([np.cos(yaw) * cmd[0], np.sin(yaw) * cmd[0]])  # 体系前进 0.5 的世界系表现
        assert reward.lin_tracking(reward.lin_frame_vel(v_w, yaw, "body"), cmd, w) == pytest.approx(
            w.w_track_lin, abs=1e-9)


def test_cmd_wyaw_zero_p_knob(cmds, reward, train_cfg):
    """票 112.0 nav5：cmd_wyaw 零质量采样偏置——解析区间 + 采样统计 + RNG 抽取顺序默认零变化。"""
    import numpy as np

    # 解析：默认 0 / 合法值 / 越界与类型拒绝
    assert train_cfg.parse_reward(None)["cmd_wyaw_zero_p"] == 0.0
    assert train_cfg.parse_reward({"cmd_wyaw_zero_p": 0.5})["cmd_wyaw_zero_p"] == 0.5
    for bad in (-0.1, 1.5):
        with pytest.raises(ValueError, match="越界"):
            train_cfg.parse_reward({"cmd_wyaw_zero_p": bad})
    with pytest.raises(ValueError, match="须为数值"):
        train_cfg.parse_reward({"cmd_wyaw_zero_p": "half"})
    assert reward.RewardWeights(**train_cfg.parse_reward({"cmd_wyaw_zero_p": 0.5})).cmd_wyaw_zero_p == 0.5

    # RNG 抽取顺序：p=0 与既有均匀采样（无偏置）同 seed 逐位一致（票 111 硬约束）
    r_old, r_new = np.random.default_rng(7), np.random.default_rng(7)
    for _ in range(200):
        assert (cmds.sample_cmd(r_new, wyaw_zero_p=0.0) == r_old.uniform(cmds.CMD_LOW, cmds.CMD_HIGH)).all()

    # 生效性：p=1 全部 wyaw=0；p=0 无精确零（连续分布）；p=0.5 零占比≈0.5；vx/vy 始终在域内
    rng = np.random.default_rng(0)
    n = 4000
    cmds_all = np.array([cmds.sample_cmd(rng, wyaw_zero_p=1.0) for _ in range(n)])
    assert (cmds_all[:, 2] == 0.0).all()
    assert (cmds_all[:, 0] >= 0.0).all() and (cmds_all[:, 1] >= -0.4).all()  # 其余维度不受偏置影响
    r_none = np.random.default_rng(1)
    cmds_none = np.array([cmds.sample_cmd(r_none, wyaw_zero_p=0.0) for _ in range(n)])
    assert not (cmds_none[:, 2] == 0.0).any()
    r_half = np.random.default_rng(2)
    cmds_half = np.array([cmds.sample_cmd(r_half, wyaw_zero_p=0.5) for _ in range(n)])
    frac = float((cmds_half[:, 2] == 0.0).mean())
    assert abs(frac - 0.5) < 0.03  # 二项分布 3σ ≈ 0.025
    nonzero = cmds_half[cmds_half[:, 2] != 0.0][:, 2]
    assert nonzero.min() > -0.6 and nonzero.max() < 0.6  # 非零部分仍均匀全域


# ---- 票 112.2.3 评估基准（纯函数：聚合/环线形式化/榜单排序）----

def test_bench_agg_rows(bench):
    rows = [{"result": "success", "rms": 0.1}, {"result": "fall", "rms": 0.5},
            {"result": "drift", "rms": 0.3}, {"result": "success", "rms": 0.2}]
    a = bench.agg_rows(rows)
    assert a["episodes"] == 4 and a["pass_rate"] == 0.5 and a["fall_rate"] == 0.25
    assert abs(a["mean_rms"] - 0.275) < 1e-9
    empty = bench.agg_rows([])
    assert empty["pass_rate"] is None and empty["mean_rms"] is None


def test_bench_loop_scores_formalization(bench):
    """票 117→112 接口形式化：loop 模式 success_rate 弃用，判据 = 圈数/航点/ct。"""
    data = {"episodes": [
        {"laps": 6, "waypoints_reached": 50, "cross_track_mean_m": 0.36},
        {"laps": 4, "waypoints_reached": 34, "cross_track_mean_m": 0.50},
    ]}
    s = bench.loop_scores(data)
    assert s["episodes"] == 2 and s["laps_mean"] == 5.0
    assert s["waypoints_mean"] == 42.0 and abs(s["ct_mean"] - 0.43) < 1e-9
    assert bench.loop_scores({"episodes": []})["laps_mean"] is None


def test_bench_rank_and_leaderboard_md(bench):
    """排序 = 地形通过率 desc → 环线圈数 desc → ct asc；None 殿后；MD 表可产出。"""
    entries = [
        {"label": "nav4", "robot": "b2", "lin_frame": "body",
         "overall": {"pass_rate": 0.5}, "loop": {"laps_mean": 6.0, "waypoints_mean": 50, "ct_mean": 0.36}},
        {"label": "nav1", "robot": "b2", "lin_frame": "world",
         "overall": {"pass_rate": 0.5}, "loop": {"laps_mean": 0.0, "waypoints_mean": 1, "ct_mean": 1.05}},
        {"label": "nav5", "robot": "b2", "lin_frame": "body",
         "overall": {"pass_rate": 0.1}, "loop": None},
    ]
    ranked = sorted(entries, key=bench.bench_rank_key)
    assert [e["label"] for e in ranked] == ["nav4", "nav1", "nav5"]
    md = bench.leaderboard_md(entries)
    assert "nav4" in md and "| 1 | nav4" in md and "逐地形通过率" in md
    # 环线判据文案入榜（117 success_rate 口径弃用的说明）
    assert "success_rate 无意义" in md



# ---- robots 注册表 ----

def test_robot_registry_shapes(robots):
    for key in ("b2", "go2"):
        r = robots.get_robot(key)
        assert r.pd_kp.shape == (12,) and r.pd_kd.shape == (12,)
        assert r.act_scale == 0.4
        assert r.spawn_z > r.fall_z > 0.0
        assert len(robots.JOINT_NAMES) == 12 and len(robots.ACT_NAMES) == 12


def test_spawn_z_matches_stance_geometry(robots):
    # z = 2·L·cos(0.9) + 足端半径 + 1cm 起浮
    for key, leg_len, foot_r in (("b2", 0.35, 0.032), ("go2", 0.213, 0.022)):
        r = robots.get_robot(key)
        assert r.leg_len == leg_len and r.foot_r == foot_r
        assert r.spawn_z == pytest.approx(2 * leg_len * np.cos(0.9) + foot_r + 0.01)
    assert robots.get_robot("b2").fall_z == 0.18  # v1 同口径
    assert robots.get_robot("go2").fall_z < 0.18  # 小机型按站高比例


def test_get_robot_rejects_unknown(robots):
    with pytest.raises(ValueError):
        robots.get_robot("g1")
