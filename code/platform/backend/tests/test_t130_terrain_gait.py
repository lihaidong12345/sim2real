"""票 130 · 真地形步态课程与指令鲁棒化单测（刀 1 三件套 / 刀 2 hfield 课程）。

覆盖契约：
  1. train_cfg 新键解析——默认全关（既有路径零变化）、显式值合法、越界/类型非法拒绝。
  2. reward 三件套——stand_still 姿态代价、slip 门控（foot_reward_gate 开 + 站立 → 0；
     门控关 = 既有口径）。
  3. terrain_hf 课程地形——形状/高程界/出发坪恒零/确定性复现、升级记账纯函数、
     hfield data 归一化口径。
  4. env 集成（mujoco，base 跳过 venv 复验）——课程世界构建/步进/难度钉扎/升级记账、
     重采样器确定性。
  5. 缺陷 E（wz 量纲）+ 斜坡专项（lateral_p）。
  6. 票 130 Phase E：per-kind 难度格（terrain_kind_grid）——解析互斥校验、level=0 全
     kind 暴露（rough 起步档）、per-kind 记账、钉级语义。
  7. 票 130 候选③：网络宽度开放（cfg.net）——npz 导出 arch 随实际权重形状、obs 契约
     与 [64,64] 默认路径零变化。

mujoco 项 base 跳过，venv 探针同口径复验（t128a/t128b 惯例）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t130_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t130_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


@pytest.fixture(scope="module")
def thf():
    return _load("terrain_hf")


# ---- 1. train_cfg 新键 ----

def test_t130_defaults_zero_change(tc):
    """新键默认全关：解析结果与票 124 末态默认一致（既有路径零变化）。"""
    cfg = tc.parse_reward(None)
    assert cfg["cmd_resample_s"] == 0.0
    assert cfg["cmd_nonzero_probs"] is None
    assert cfg["w_stand_still"] == 0.0
    assert cfg["foot_reward_gate"] is False
    assert cfg["terrain_curriculum"] is False
    assert cfg["terrain_levels"] == 10
    assert cfg["terrain_kind_curriculum"] is False
    assert cfg["terrain_kind_grid"] is False
    assert (cfg["w_air_time"], cfg["w_clearance"], cfg["w_action_rate"], cfg["w_pose"]) == (0, 0, 0, 0)
    # 既有键不动
    assert cfg["lin_frame"] == "world" and cfg["gait_phase"] is False


def test_t130_explicit_cfg_accepted(tc):
    cfg = tc.parse_reward({"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                           "w_stand_still": 1.0, "foot_reward_gate": True,
                           "terrain_curriculum": True, "terrain_levels": 8,
                           "terrain_kind_curriculum": True,
                           "w_air_time": 1.0, "w_clearance": 0.5,
                           "w_action_rate": 0.01, "w_pose": 0.1})
    assert cfg["cmd_resample_s"] == 5.0
    assert cfg["cmd_nonzero_probs"] == [0.9, 0.25, 0.5]
    assert cfg["terrain_levels"] == 8 and isinstance(cfg["terrain_levels"], int)
    assert cfg["w_air_time"] == 1.0 and cfg["terrain_kind_curriculum"] is True


def test_t130_invalid_rejected(tc):
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_resample_s": -1.0})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_resample_s": 999.0})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_nonzero_probs": [0.9, 0.25]})          # 长度
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_nonzero_probs": [0.9, 0.25, 1.5]})     # 概率域
    with pytest.raises(ValueError):
        tc.parse_reward({"w_stand_still": 9.0})
    with pytest.raises(ValueError):
        tc.parse_reward({"w_air_time": 9.0})
    with pytest.raises(ValueError):
        tc.parse_reward({"terrain_levels": 1})                    # < 2
    with pytest.raises(ValueError):
        tc.parse_reward({"terrain_levels": 7.5})                  # 非整数
    with pytest.raises(ValueError):
        tc.parse_reward({"terrain_curriculum": "yes"})
    with pytest.raises(ValueError):
        tc.parse_reward({"terrain_kind_curriculum": 1})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_zero_probs": [0.9, 0.25, 0.5]})     # 旧键已废弃（语义反了）
    with pytest.raises(ValueError):
        tc.parse_reward({"unknown_t130_key": 1})


# ---- 2. reward 三件套 ----

def test_t130_stand_still_cost(rw):
    w_on = rw.RewardWeights(w_stand_still=1.0)
    w_off = rw.RewardWeights()
    q_stance = np.zeros(12)
    assert rw.stand_still_cost(q_stance, q_stance, w_on) == 0.0      # 精确站姿零代价
    q_flail = q_stance + 0.3
    c = rw.stand_still_cost(q_flail, q_stance, w_on)
    assert c < 0.0 and abs(c + float(np.mean((0.3 / 0.5) ** 2))) < 1e-9
    assert rw.stand_still_cost(q_flail, q_stance, w_off) == 0.0      # 权重 0 = 关


def test_t130_slip_gate(rw):
    w_gate = rw.RewardWeights(foot_reward_gate=True)
    w_plain = rw.RewardWeights()
    speeds = np.array([0.4, 0.2])
    base = rw.slip_penalty(speeds, w_plain)
    assert base < 0.0
    assert rw.slip_penalty(speeds, w_gate, moving=False) == 0.0      # 门控开+站立 → 0
    assert rw.slip_penalty(speeds, w_gate, moving=True) == base      # 行走口径不变
    assert rw.slip_penalty(speeds, w_plain, moving=False) == base    # 门控关 = 既有口径


def test_t130_move_gate_norm(rw):
    assert rw.MOVE_GATE_NORM == 0.01


def test_t130_update_command_semantics(rw):
    """复盘 A3：非零概率是**非零**（旧实现反了）；逐轴 Bernoulli 保持、不整帧重采样。
    稳态 P(vx≠0)≈0.9；全零命令比例 ≈0.1×0.75×0.5≈3.75%。"""
    rng = np.random.default_rng(0)
    cmd = np.array([0.5, 0.1, 0.2])
    seen_vx = 0
    all_zero = 0
    n = 10000
    for _ in range(n):
        y = np.array([rng.uniform(-1.0, 1.0), rng.uniform(-0.4, 0.4),
                      rng.uniform(-0.6, 0.6)])
        cmd = rw.update_command(cmd, y, [0.9, 0.25, 0.5], rng)
        seen_vx += int(abs(cmd[0]) > 1e-12)
        all_zero += int(np.all(np.abs(cmd) < 1e-12))
    p_vx = seen_vx / n
    assert 0.87 < p_vx < 0.93, f"P(vx≠0)={p_vx:.3f} 应≈0.9（非零概率语义）"
    assert all_zero / n < 0.06, f"全零命令比例 {all_zero / n:.3f} 异常（参考分布≈3.75%）"
    # 旧语义（把 0.9 当置零概率）会得到 ~0.1，回归即失败
    # None = 既有重采样语义（全轴直接取新值）
    y = np.array([0.3, -0.2, 0.1])
    assert np.array_equal(rw.update_command(cmd, y, None, rng), y)


def test_t130_foot_rewards_gated(rw):
    """复盘 A4：四项足奖励在站立（moving=False）与权重 0 时恒 0；行走时非零。"""
    w = rw.RewardWeights(w_air_time=1.0, w_clearance=0.5, w_action_rate=0.01, w_pose=0.1)
    w0 = rw.RewardWeights()
    air = np.array([0.2, 0.05, 0.15, 0.0])
    first = np.array([True, True, False, False])
    q = np.full(12, 0.3)
    stance = np.zeros(12)
    a, a_prev = np.full(12, 0.4), np.zeros(12)
    swings = np.array([0.02, 0.2])
    for moving in (False,):
        assert rw.feet_air_time_reward(air, first, moving, w) == 0.0
        assert rw.feet_clearance_penalty(swings, moving, w) == 0.0
        assert rw.action_rate_penalty(a, a_prev, moving, w) == 0.0
        assert rw.pose_penalty(q, stance, moving, w) == 0.0
    assert rw.feet_air_time_reward(air, first, True, w) > 0.0
    assert rw.feet_clearance_penalty(swings, True, w) < 0.0
    assert rw.action_rate_penalty(a, a_prev, True, w) < 0.0
    assert rw.pose_penalty(q, stance, True, w) < 0.0
    # 默认权重 0 = 关
    assert rw.feet_air_time_reward(air, first, True, w0) == 0.0
    assert rw.feet_clearance_penalty(swings, True, w0) == 0.0
    assert rw.action_rate_penalty(a, a_prev, True, w0) == 0.0
    assert rw.pose_penalty(q, stance, True, w0) == 0.0
    # 容差带内 clearance 不罚
    assert rw.feet_clearance_penalty(np.array([0.08]), True, w) == 0.0


# ---- 3. terrain_hf 课程地形 ----

def test_t130_terrain_build_contract(thf):
    rng = np.random.default_rng(0)
    for kind in thf.KINDS:
        z, info = thf.build(kind, 0.5, rng)
        assert z.shape == (thf.N_ROWS, thf.N_COLS)
        assert 0.0 <= z.min() and z.max() <= thf.HF_ZMAX
        assert np.allclose(z[:, : thf.PAD_IX], 0.0)                  # 出发坪恒零
        assert info["x_finish"] == thf.x_finish()
    # narrow 出 half_w，其余 inf
    _, info_n = thf.build("narrow", 0.0, np.random.default_rng(1))
    assert 0.15 <= info_n["half_w"] <= 0.4
    _, info_f = thf.build("flat", 0.0, np.random.default_rng(1))
    assert info_f["half_w"] == float("inf")


def test_t130_terrain_deterministic_and_difficulty(thf):
    """同 (kind, d, rng 状态) 逐位一致；难度分改变幅度（flat/rough 单调不降）。"""
    z1, _ = thf.build("rough", 1.0, np.random.default_rng(7))
    z2, _ = thf.build("rough", 1.0, np.random.default_rng(7))
    assert np.array_equal(z1, z2)
    amp = []
    for d in (0.0, 1.0):
        z, _ = thf.build("rough", d, np.random.default_rng(7))
        amp.append(float(z[:, thf.PAD_IX:].std()))
    assert amp[1] > amp[0] > 0.0                                     # 难度越高越粗糙


def test_t130_terrain_spawn_pad_flat(thf):
    """128c 失效面 = 平 hfield：flat@难度 0 必须近全平（<1cm 起伏），且 spawn 段恒零。"""
    z, _ = thf.build("flat", 0.0, np.random.default_rng(3))
    assert float(np.abs(z).max()) < 0.01


def test_t130_terrain_geometry_matches_deployment(thf):
    """复盘 A2：0.2m 分辨率与部署同构；条带世界 x∈[-2,6]，spawn x=0 在平地内、
    后方 ≥2m；hfield geom pos = 条带中心。"""
    assert thf.HF_RES == 0.2
    x_lo, x_hi, y_lo, y_hi = thf.strip_bounds()
    assert (x_lo, x_hi) == (-2.0, 11.0) and y_lo == -6.0 and y_hi == 6.0
    # spawn x=0 落在出发平地段内（PAD 从 x=-2 到 x=+0.4）
    assert x_lo + thf.HF_PAD >= 0.4 - 1e-9
    _, world = thf.world_xml()
    assert f'pos="{thf.HF_CENTER_X:.3f} 0 0"' in world
    assert f'margin="{thf.HF_MARGIN:.3f}"' in world  # B1 诊断：hfield 接触预判壳
    assert thf.HF_CENTER_X == (x_lo + x_hi) / 2


def test_t130_kind_curriculum_stages(thf):
    """复盘 A2/B2：分 kind 课程按难度级逐阶段放开（flat→ramp→stairs→全量）。
    票 132 主刀 T1：descent/threshold 从 0.50 档（frac∈[0.25,0.50)）进入；T2：stairclimb
    同节奏进 0.50 档；票 158 刀 1：slope_rough（坡×纹理叠加）同节奏进 0.50/0.75 档——
    既有 6 kind 的暴露档位不变（env 侧 avail∩_kinds 过滤，不配新 kind 的 cfg 行为
    逐位不变）。"""
    assert thf.kinds_for_level(0, 10) == ("flat",)
    assert thf.kinds_for_level(2, 10) == ("flat",)
    assert thf.kinds_for_level(3, 10) == ("flat", "ramp", "descent", "threshold", "stairclimb", "slope_rough")
    assert thf.kinds_for_level(5, 10) == ("flat", "ramp", "stairs", "descent", "threshold", "stairclimb", "slope_rough")
    assert thf.kinds_for_level(9, 10) == thf.KINDS
    # n_levels 缩放：levels=5 时 level 1 已进入 ramp 档、level 2 进 stairs 档
    assert thf.kinds_for_level(1, 5) == ("flat", "ramp", "descent", "threshold", "stairclimb", "slope_rough")
    assert thf.kinds_for_level(2, 5) == ("flat", "ramp", "stairs", "descent", "threshold", "stairclimb", "slope_rough")


def test_t130_next_level(thf):
    f = thf.next_level
    assert f(0, fell=True, promote=False, n_levels=10) == 0            # 降级封底
    assert f(5, fell=True, promote=True, n_levels=10) == 4             # 跌倒优先降级
    assert f(5, fell=False, promote=True, n_levels=10) == 6            # 达标晋升
    assert f(9, fell=False, promote=True, n_levels=10) == 9            # 晋升封顶
    assert f(5, fell=False, promote=False, n_levels=10) == 5           # 保持


def test_t130_to_hfield_data(thf):
    z = np.array([[0.0, 0.5], [1.0, 2.0]])
    data = thf.to_hfield_data(z)
    assert data.shape == (4,)
    assert data.max() <= 1.0 and data[2] == 1.0 and data[0] == 0.0   # 归一化截断
    assert data[1] == pytest.approx(0.5)


# ---- 4. env 集成（mujoco） ----

T130_CFG = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5],
            "w_stand_still": 1.0, "foot_reward_gate": True,
            "terrain_curriculum": True, "terrain_levels": 10}


def test_t130_curriculum_env_builds_and_steps():
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=3,
                              feature_probs={"flat": 1.0, "stairs": 1.0},
                              reward_cfg=dict(T130_CFG))
    obs, info = env.reset(seed=1)
    assert obs.shape == (45,)
    assert info["terrain_level"] == 0
    for _ in range(50):
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            env.reset()
    env.set_terrain_level(9, freeze=True)
    obs, info = env.reset(seed=5)
    z9 = env.model.hfield_data.copy()
    assert info["terrain_level"] == 9
    env.set_terrain_level(0, freeze=True)
    env.reset(seed=5)
    z0 = env.model.hfield_data.copy()
    assert float(np.abs(z9 - z0).max()) > 0.02                       # 难度级真实改变地形
    # 同 seed 复现（钉级后）
    env.set_terrain_level(9, freeze=True)
    env.reset(seed=5)
    assert np.array_equal(env.model.hfield_data, z9)


def test_t130_curriculum_level_promotes():
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=3, feature_probs={"flat": 1.0},
                              reward_cfg=dict(T130_CFG))
    env.reset(seed=2)
    env.set_terrain_level(3)
    obs, *_ = env.reset(seed=2)
    for _ in range(600):  # 12s：零动作狗走不出半块地（4m）→ 级保持不误升
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            break
    assert env._level == 3


def test_t130_resampler_deterministic():
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(seed):
        env = VelocityTrackingEnv(robot="b2", seed=seed,
                                  feature_probs={"flat": 1.0},
                                  reward_cfg={"cmd_resample_s": 5.0,
                                              "cmd_nonzero_probs": [1.0, 0.0, 0.0]})
        env.reset(seed=seed)
        seq = []
        for _ in range(300):
            o, r, term, trunc, inf = env.step(np.zeros(12))
            seq.append(tuple(np.round(inf["cmd"], 3)))
            if term or trunc:
                env.reset()
        return seq
    assert run(11) == run(11)                                        # 同 seed 逐位一致
    # nonzero_probs=[0,0,0]：重采样事件后逐轴归零（w~0.5，几个事件内必到全零）
    env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                              reward_cfg={"cmd_resample_s": 5.0,
                                          "cmd_nonzero_probs": [0.0, 0.0, 0.0]})
    obs, info = env.reset(seed=11)
    seen_all_zero_after_resample = False
    for i in range(900):
        o, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            env.reset()
        if i > 250 and inf["cmd"] == [0.0, 0.0, 0.0]:
            seen_all_zero_after_resample = True
    assert seen_all_zero_after_resample


def test_t130_curriculum_env_pure_hfield():
    """复盘 A2：课程世界无 plane、hfield pos=条带中心、spawn 四脚在条带内、不坠落。"""
    pytest.importorskip("mujoco")
    import mujoco
    import terrain_hf
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=4, feature_probs={"flat": 1.0},
                              reward_cfg={"terrain_curriculum": True})
    assert mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_GEOM, "floor") < 0,\
        "课程世界不得有 plane 兜底（复盘 A2：纯 hfield）"
    gid = mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_GEOM, "m4p_hf_curriculum")
    assert gid >= 0
    assert env.model.geom_pos[gid][0] == pytest.approx(terrain_hf.HF_CENTER_X)
    obs, info = env.reset(seed=4)
    x_lo, x_hi, y_lo, y_hi = terrain_hf.strip_bounds()
    for _ in range(50):
        feet = env.data.geom_xpos[env.foot_gids][:, :2]
        assert np.all(feet[:, 0] > x_lo) and np.all(feet[:, 0] < x_hi)
        assert np.all(feet[:, 1] > y_lo) and np.all(feet[:, 1] < y_hi)
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            break
    assert env.data.qpos[2] > -1.0, "课程世界不得掉穿"


def test_t130_kind_curriculum_env():
    """复盘 A2：分 kind 课程按难度级选类型（0 级只 flat，高档放开全部）。"""
    pytest.importorskip("mujoco")
    import terrain_hf
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=5,
                              feature_probs={k: 1.0 for k in terrain_hf.KINDS},
                              reward_cfg={"terrain_curriculum": True,
                                          "terrain_kind_curriculum": True,
                                          "terrain_levels": 10})
    env.set_terrain_level(0, freeze=True)
    _, info = env.reset(seed=5)
    assert info["feature"] == "flat"
    env.set_terrain_level(9, freeze=True)
    _, info = env.reset(seed=5)
    assert info["feature"] in terrain_hf.KINDS


# ---- 5. 缺陷 E 修复（wz 量纲）+ 斜坡专项（票 130 诊断） ----

def test_t130_cfg_terrain_lateral_p(tc):
    """terrain_lateral_p：默认 0（既有纵坡口径）、显式值合法、越界拒绝。"""
    cfg = tc.parse_reward(None)
    assert cfg["terrain_lateral_p"] == 0.0
    assert tc.parse_reward({"terrain_lateral_p": 0.5})["terrain_lateral_p"] == 0.5
    for bad in (-0.1, 1.5):
        with pytest.raises(ValueError, match="terrain_lateral_p"):
            tc.parse_reward({"terrain_lateral_p": bad})
    rw_mod = _load("reward")
    w = rw_mod.RewardWeights(terrain_lateral_p=0.5)
    assert w.terrain_lateral_p == 0.5
    assert rw_mod.RewardWeights().terrain_lateral_p == 0.0


def test_t130_terrain_lateral_ramp(thf):
    """斜坡专项：lateral_p=1.0 时 ramp 剖面沿 y（横坡）——列内 y 向高差显著、pad 后
    x 向近常数（仅噪声）；出发坪恒零 + 坪边 taper 平滑（无 x 向悬崖）。"""
    z, info = thf.build("ramp", 0.5, np.random.default_rng(11), lateral_p=1.0)
    assert info["lateral"] is True
    j0 = thf.PAD_IX + 14  # taper 按每列 ≤SLOPE_A1×RES 加宽（最高 12 列），取其后再量
    var_y = float(z[:, j0:].std(axis=0).mean())   # 同一列内沿 y 的高差（横坡剖面）
    var_x = float(z[:, j0:].std(axis=1).mean())   # 同一行内沿 x 的高差（taper 后应仅噪声）
    assert var_y > 0.05, f"横坡剖面应沿 y 变化（var_y={var_y:.4f}）"
    assert var_x < 0.05, f"x 向应近常数（var_x={var_x:.4f}）"
    assert np.allclose(z[:, : thf.PAD_IX], 0.0)   # 出发坪恒零
    # 坪边过渡平滑：相邻列最大高差 ≤ 最陡训练纵坡档 + 噪声裕量（无悬崖）
    step = float(np.abs(np.diff(z, axis=1))[:, thf.PAD_IX - 1:].max())
    assert step < 0.13, f"坪边 taper 过陡（相邻列高差 {step:.3f}）"
    # 确定性：同 seed 同参数逐位一致
    z2, _ = thf.build("ramp", 0.5, np.random.default_rng(11), lateral_p=1.0)
    assert np.array_equal(z, z2)


def test_t130_terrain_lateral_p_zero_no_rng_draw(thf):
    """lateral_p=0 短路：不消耗 RNG 抽取——与缺省调用的地形场逐位一致（既有口径零变化）。"""
    z1, i1 = thf.build("ramp", 0.7, np.random.default_rng(21))
    z2, i2 = thf.build("ramp", 0.7, np.random.default_rng(21), lateral_p=0.0)
    assert np.array_equal(z1, z2) and i1 == i2


def test_t130_wz_units_rad_per_s():
    """缺陷 E 回归锁：info['wz'] 必须是 rad/s（= 逐步 yaw 差分 / CTRL_DT）。
    旧口径 wz 为 rad/step（|wz|≤~0.02），ang_tracking 与 cmd_wyaw(rad/s) 差 50× 量纲，
    wyaw 跟踪梯度为零 → 历代策略转向不可学。"""
    pytest.importorskip("mujoco")
    import mujoco
    from env_velocity import CTRL_DT, VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=9)
    obs, _ = env.reset(seed=9, options={"feature": "flat", "cmd": [0.5, 0.0, 0.0]})
    rng = np.random.default_rng(0)
    yaw_prev = None
    max_abs = 0.0
    for _ in range(300):
        obs, _r, term, _trunc, info = env.step(rng.uniform(-1, 1, 12))
        wq, xq, yq, zq = env.data.qpos[3:7]
        yaw = float(np.arctan2(2 * (wq * zq + xq * yq), 1 - 2 * (yq * yq + zq * zq)))
        if yaw_prev is not None:
            dyaw = (yaw - yaw_prev + np.pi) % (2 * np.pi) - np.pi
            assert info["wz"] == pytest.approx(dyaw / CTRL_DT, abs=1e-6)
            total = info["wz"] * CTRL_DT
            assert abs(total - dyaw) < 1e-9  # rad/s × dt 还原为逐步差分
        yaw_prev = yaw
        max_abs = max(max_abs, abs(float(info["wz"])))
        if term:
            break
    assert max_abs > 0.05, f"wz 应为 rad/s 量级（实测 max|wz|={max_abs:.4f}，旧口径 ≤0.02）"
    _ = mujoco  # importorskip 后保持引用一致


def test_t130_lateral_ramp_env():
    """课程 env 透传 lateral_p：feature_probs 只含 ramp + lateral_p=1.0 → hfield 场沿 y 变化。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv  # 先 import：包内 sys.path 注入 terrain_hf
    import terrain_hf

    env = VelocityTrackingEnv(robot="b2", seed=6, feature_probs={"ramp": 1.0},
                              reward_cfg={"terrain_curriculum": True,
                                          "terrain_lateral_p": 1.0, "terrain_levels": 10})
    env.set_terrain_level(5, freeze=True)
    obs, info = env.reset(seed=6)
    hid = mujoco_name(env, "m4p_hf_curriculum")
    z = env.model.hfield_data.reshape(terrain_hf.N_ROWS, terrain_hf.N_COLS) * terrain_hf.HF_ZMAX
    j0 = terrain_hf.PAD_IX + 5
    var_y = float(z[:, j0:].std(axis=0).mean())
    assert info["feature"] == "ramp"
    assert var_y > 0.05, f"lateral_p=1.0 下 ramp 应为横坡（var_y={var_y:.4f}）"


# ---- 6. 票 130 Phase E：per-kind 难度格（terrain_kind_grid） ----

GRID_CFG = {"terrain_curriculum": True, "terrain_kind_grid": True, "terrain_levels": 10}


def test_t130_cfg_terrain_kind_grid(tc):
    """terrain_kind_grid：默认关（零变化）、显式开合法、非布尔拒绝、依赖校验；
    与 terrain_kind_curriculum 正交可组合（B6 单开证伪后 B7 混合口径）。"""
    assert tc.parse_reward(None)["terrain_kind_grid"] is False
    cfg = tc.parse_reward({"terrain_curriculum": True, "terrain_kind_grid": True})
    assert cfg["terrain_kind_grid"] is True and cfg["terrain_kind_curriculum"] is False
    combo = tc.parse_reward({"terrain_curriculum": True, "terrain_kind_grid": True,
                             "terrain_kind_curriculum": True})
    assert combo["terrain_kind_grid"] and combo["terrain_kind_curriculum"]
    with pytest.raises(ValueError, match="布尔"):
        tc.parse_reward({"terrain_kind_grid": 1})
    with pytest.raises(ValueError, match="terrain_curriculum"):
        tc.parse_reward({"terrain_kind_grid": True})                 # 缺课程世界


def test_t130_kind_grid_rough_exposed_at_level0():
    """核心修复面：grid 模式 level=0 即有 rough 暴露（KIND_STAGES 下 rough 耦合 level≥7，
    常数率上界 ~1.8% episode 且全在近最大难度——B4 wp4 rough 带摔倒的对症缺口）。"""
    pytest.importorskip("mujoco")
    import terrain_hf
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=5,
                              feature_probs={k: 1.0 for k in terrain_hf.KINDS},
                              reward_cfg=dict(GRID_CFG))
    env.set_terrain_level(0, freeze=True)
    seen = {}
    for s in range(40):
        _, info = env.reset(seed=s)
        seen.setdefault(info["feature"], info["terrain_level"])
    assert set(seen) == set(terrain_hf.KINDS), f"level=0 应全 kind 参与抽签，实测 {sorted(seen)}"
    assert seen["rough"] == 0
    assert all(v == 0 for v in seen.values())
    # d=0 rough 是起步档：rough 0.02m + flat 0.005m 低通量级（远低于 KIND_STAGES 尾档的
    # 近最大幅值 0.12m）
    z, _ = terrain_hf.build("rough", 0.0, np.random.default_rng(0))
    assert float(z.max()) < 0.05, f"rough@0 应为低难度起步档（max={float(z.max()):.3f}）"


def test_t130_kind_grid_per_kind_ledger():
    """每 kind 独立记账：零指令站立 episode=success → 当回合 kind 晋升，全局 _level 不动；
    info['terrain_level'] 透出当回合 kind 的级。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=5, feature_probs={"flat": 1.0},
                              reward_cfg=dict(GRID_CFG))
    for expect in (0, 1, 2):
        obs, info = env.reset(seed=9, options={"cmd": [0.0, 0.0, 0.0]})
        assert info["terrain_level"] == expect
        for _ in range(env._rw.max_ep_steps):
            obs, r, term, trunc, inf = env.step(np.zeros(12))
            if term or trunc:
                break
        assert inf["terminal_result"] == "success"                     # 站立刻画成功门
        assert env._kind_levels == {"flat": expect + 1}                # 记到当回合 kind
        assert env._level == 0                                         # 全局账本不动


def test_t130_kind_grid_pin_all_kinds():
    """set_terrain_level 在 grid 模式钉全部 kind（外部单一难度级语义不变，探针/评测兼容）。"""
    pytest.importorskip("mujoco")
    import terrain_hf
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=5,
                              feature_probs={k: 1.0 for k in terrain_hf.KINDS},
                              reward_cfg=dict(GRID_CFG))
    env.set_terrain_level(5, freeze=True)
    for s in range(8):
        _, info = env.reset(seed=s)
        assert info["terrain_level"] == 5
    # freeze 下终局不记账
    env.reset(seed=0, options={"cmd": [0.0, 0.0, 0.0]})
    for _ in range(env._rw.max_ep_steps):
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            break
    assert env._kind_levels == {k: 5 for k in terrain_hf.KINDS}


def test_t130_kind_grid_drift_holds_level():
    """零动作不达标（drift）→ 级保持：grid 记账复用 next_level 语义（无 reward 面改动）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=5, feature_probs={"rough": 1.0},
                              reward_cfg=dict(GRID_CFG))
    obs, info = env.reset(seed=9, options={"cmd": [0.7, 0.0, 0.0]})
    for _ in range(env._rw.max_ep_steps):
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            break
    assert inf["terminal_result"] == "drift"
    assert env._kind_levels.get("rough", 0) == 0


def test_t130_kind_grid_hybrid_stage_gate():
    """B7 混合口径（grid+kind_curriculum）：暴露时机仍由阶段门管（level 0 只有 flat），
    d 来源换 per-kind 账本——stage 开档后 rough 从自己的 d=0 起暴露（全局 level 不绑架
    rough 难度，KIND_STAGES 缺口的对症形态）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv  # 先 import：包内 sys.path 注入 terrain_hf
    import terrain_hf

    cfg = {"terrain_curriculum": True, "terrain_kind_curriculum": True,
           "terrain_kind_grid": True, "terrain_levels": 10}
    env = VelocityTrackingEnv(robot="b2", seed=5, feature_probs={"flat": 1.0, "rough": 1.0},
                              reward_cfg=dict(cfg))
    env.set_terrain_level(0, freeze=True)
    for s in range(10):
        _, info = env.reset(seed=s)
        assert info["feature"] == "flat", f"level 0 阶段门应只放 flat，seed{s} 出了 {info['feature']}"
        assert info["terrain_level"] == 0
    # stage 开档（level 8）：rough 可抽到，且其 d 来自自身账本（pinned=8，弹出账本 → d=0）
    env.set_terrain_level(8, freeze=True)
    env._kind_levels.pop("rough")
    seen = set()
    rough_hit = False
    for s in range(30):
        _, info = env.reset(seed=s)
        seen.add(info["feature"])
        if info["feature"] == "rough":
            rough_hit = True
            assert info["terrain_level"] == 0                     # rough 自己的账本，非全局
            z = env.model.hfield_data.reshape(terrain_hf.N_ROWS, terrain_hf.N_COLS)
            # d=0 起步档：0.02m 幅值低通场 3σ 尾部 <0.1m（近最大档 d=1 幅值 0.12m→max>0.2）
            assert float(z.max() * terrain_hf.HF_ZMAX) < 0.10, "rough 应为 d≈0 起步档"
    assert rough_hit and seen == {"flat", "rough"}
    # flat 的 d 仍跟全局（账本被 pin 到 8）
    for s in range(30):
        _, info = env.reset(seed=s)
        if info["feature"] == "flat":
            assert info["terrain_level"] == 8
            break


# ---- 7. 票 130 候选③：网络宽度开放（npz 导出 arch 契约） ----

class _NS:
    """export_policy_npz 只摸 model.policy.mlp_extractor.policy_net / action_net，桩即可。"""


def _stub_model(h0: int, h1: int, obs: int = 47, act: int = 12):
    torch = pytest.importorskip("torch")
    from torch import nn

    model = _NS()
    model.policy = _NS()
    model.policy.mlp_extractor = _NS()  # SB3 MlpExtractor：policy_net/value_net 两枝
    model.policy.mlp_extractor.policy_net = nn.Sequential(
        nn.Linear(obs, h0), nn.Tanh(), nn.Linear(h0, h1), nn.Tanh())
    model.policy.action_net = nn.Linear(h1, act)
    return model


def test_t130_export_npz_arch_width(tmp_path):
    """[128,128] 导出：arch 从实际权重形状生成、npz 键面与 obs 契约（obs_version=2）不变；
    [64,64] 与既有 manifest 逐位一致（零变化回归）。"""
    tv = _load("train_velocity")
    reward_cfg = _load("train_cfg").parse_reward(None)  # _reward_desc 需全量权重键
    model = _stub_model(128, 128)
    tv.export_policy_npz(model, tmp_path, "b2", reward_cfg=reward_cfg)
    manifest = (tmp_path / "policy_manifest.json").read_text(encoding="utf-8")
    import json
    m = json.loads(manifest)
    assert m["arch"] == "mlp_128_128_tanh"
    assert m["obs_dim"] == 47 and m["obs_version"] == 2  # obs 契约不随宽度变
    z = np.load(tmp_path / "policy.npz")
    assert set(z.files) == {"W0", "b0", "W1", "b1", "W2", "b2"}
    assert z["W0"].shape == (128, 47) and z["W1"].shape == (128, 128) and z["W2"].shape == (12, 128)


def test_t130_export_npz_arch_default_unchanged(tmp_path):
    tv = _load("train_velocity")
    reward_cfg = _load("train_cfg").parse_reward(None)
    tv.export_policy_npz(_stub_model(64, 64), tmp_path, "b2", reward_cfg=reward_cfg)
    import json
    m = json.loads((tmp_path / "policy_manifest.json").read_text(encoding="utf-8"))
    assert m["arch"] == "mlp_64_64_tanh"
    z = np.load(tmp_path / "policy.npz")
    assert z["W0"].shape == (64, 47) and z["W1"].shape == (64, 64)


def mujoco_name(env, name):
    import mujoco
    return mujoco.mj_name2id(env.model, mujoco.mjtObj.mjOBJ_HFIELD, name)
