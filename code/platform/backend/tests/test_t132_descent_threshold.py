"""票 132 主刀 T1 · descent/threshold 两 kind 与弧线转指令耦合。

覆盖（预注册 .scratch/sim2real-v3/132/prereg_throat_t1.md b 节）：
  1. cfg 面：新 kind 进 feature_probs 合法域、默认分布不变、descent_turn_p 解析与越界。
  2. terrain_hf.build：descent 爬升-肩-下坡剖面 / threshold 门槛台-粗糙带-爬升，确定性、
     d 缩放、坪零、z≥0、HF_ZMAX 内。
  3. KIND_STAGES：descent/threshold 从 0.50 档暴露；既有 6-kind cfg 经 avail∩_kinds
     过滤后可用集与旧口径逐位一致（零变化守卫）。
  4. env 指令耦合：descent_turn_p=1 时 cmd 落在故障形态域；=0 时不抽额外随机数。
  5. box 世界 fail-fast：HFIELD_ONLY_KINDS 在非课程世界 reset 报错。

（需 mujoco，base 套件 importorskip；随 venv 侧口径运行。）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

import terrain_hf  # noqa: E402
from train_cfg import DEFAULT_FEATURE_PROBS, FEATURES, parse_feature_probs, parse_reward  # noqa: E402

mujoco = pytest.importorskip("mujoco")


# ---- 1. cfg 面 ----

def test_feature_probs_accept_new_kinds_and_default_unchanged():
    probs = parse_feature_probs({"flat": 1.0, "descent": 0.9, "threshold": 0.7})
    assert set(probs) == {"flat", "descent", "threshold"}
    assert "descent" in FEATURES and "threshold" in FEATURES
    # 默认分布不含新 kind（既有路径 opt-in 才暴露）
    assert set(DEFAULT_FEATURE_PROBS) == {"flat", "ramp", "stairs", "rough", "mixed", "narrow"}


def test_descent_turn_p_parse_and_bounds():
    cfg = parse_reward({"descent_turn_p": 0.5})
    assert cfg["descent_turn_p"] == 0.5
    assert parse_reward(None)["descent_turn_p"] == 0.0  # 默认关
    with pytest.raises(ValueError, match="越界"):
        parse_reward({"descent_turn_p": 1.5})
    with pytest.raises(ValueError):
        parse_reward({"descent_turn_p": "high"})


# ---- 2. terrain_hf.build ----

def _profile(z):
    return z[terrain_hf.N_ROWS // 2]


def test_build_descent_profile_and_scaling():
    rng = np.random.default_rng(0)
    z1, info = terrain_hf.build("descent", 1.0, np.random.default_rng(0))
    assert z1.shape == (terrain_hf.N_ROWS, terrain_hf.N_COLS)
    assert info["x_finish"] == terrain_hf.x_finish()
    p1 = _profile(z1)
    assert float(z1.min()) >= 0.0
    i_top = int(round((terrain_hf.DES_CLIMB_X - terrain_hf.HF_X0) / terrain_hf.HF_RES))
    assert abs(float(p1[i_top]) - terrain_hf.DES_H1) <= 0.06, \
        f"肩高应≈{terrain_hf.DES_H1}，实测 {p1[i_top]:.3f}"
    # 下坡段（肩与坡脚中点）约半肩高；坡脚回到近 0
    i_mid = (i_top + int(round((terrain_hf.DES_RUN_X - terrain_hf.HF_X0) / terrain_hf.HF_RES))) // 2
    assert 0.3 * terrain_hf.DES_H1 <= float(p1[i_mid]) <= 0.7 * terrain_hf.DES_H1
    assert abs(float(p1[-1])) <= 0.08
    # 坪恒零（build 统一清零）
    assert float(np.abs(z1[:, :terrain_hf.PAD_IX]).max()) == 0.0
    # d 缩放：d=0 肩高≈DES_H0，明显低于 d=1
    z0, _ = terrain_hf.build("descent", 0.0, np.random.default_rng(0))
    assert float(_profile(z0)[i_top]) <= terrain_hf.DES_H0 + 0.06
    # 确定性：同 rng 状态逐位一致
    za, _ = terrain_hf.build("descent", 1.0, np.random.default_rng(7))
    zb, _ = terrain_hf.build("descent", 1.0, np.random.default_rng(7))
    np.testing.assert_array_equal(za, zb)


def test_build_threshold_profile():
    z, _ = terrain_hf.build("threshold", 1.0, np.random.default_rng(0))
    p = _profile(z)
    assert float(z.min()) >= 0.0
    i_sill1 = terrain_hf.PAD_IX + int(round(terrain_hf.THR_SILL_RUN / terrain_hf.HF_RES))
    i_rough1 = i_sill1 + int(round(terrain_hf.THR_ROUGH_LEN / terrain_hf.HF_RES))
    i_climb1 = i_rough1 + int(round(terrain_hf.THR_CLIMB_RUN / terrain_hf.HF_RES))
    # 门槛台+带内噪声均值≈台高（白噪 σ=0.1 单点容差无意义，用带均值；N=15 → σ_mean≈0.03）
    band = p[i_sill1:i_rough1]
    assert abs(float(band.mean()) - terrain_hf.THR_SILL1) <= 0.08
    # 带内粗糙度真实存在（点级 std 与带内最大邻步都在噪声量级——门槛带不是平顶）
    assert float(band.std()) >= 0.02
    # 爬升顶 = 台 + 堤
    assert abs(float(p[i_climb1 - 1]) - (terrain_hf.THR_SILL1 + terrain_hf.THR_CLIMB1)) <= 0.08
    # 条带端收回 0（长堤远侧下坡，防条带端边缘摔——ramp 惯例同款）
    assert abs(float(p[-1])) <= 0.05
    assert float(np.abs(z[:, :terrain_hf.PAD_IX]).max()) == 0.0
    za, _ = terrain_hf.build("threshold", 0.7, np.random.default_rng(3))
    zb, _ = terrain_hf.build("threshold", 0.7, np.random.default_rng(3))
    np.testing.assert_array_equal(za, zb)


def test_build_all_kinds_smoke():
    for kind in terrain_hf.KINDS:
        z, info = terrain_hf.build(kind, 0.8, np.random.default_rng(1))
        assert z.shape == (terrain_hf.N_ROWS, terrain_hf.N_COLS)
        assert float(z.min()) >= 0.0 and float(z.max()) <= terrain_hf.HF_ZMAX + 1e-9


# ---- 3. KIND_STAGES 暴露与既有 cfg 零变化 ----

def test_kind_stages_expose_new_kinds_from_half_stage():
    lv = terrain_hf.kinds_for_level
    assert lv(2, 10) == ("flat",)                     # frac 0.222 < 0.25 → flat 档
    # 0.25≤frac<0.50（level 3~4，d≈0.375 起低幅版暴露）→ flat+ramp+新 kind
    # （票 132 T2：stairclimb 同节奏进 0.50 档；票 158 刀 1：slope_rough 同节奏）
    assert lv(3, 10) == ("flat", "ramp", "descent", "threshold", "stairclimb", "slope_rough")
    assert lv(4, 10) == ("flat", "ramp", "descent", "threshold", "stairclimb", "slope_rough")
    # 0.50≤frac<0.75 → 加 stairs；frac≥0.75 → 全 kind
    assert set(lv(6, 10)) >= {"flat", "ramp", "stairs", "descent", "threshold", "stairclimb"}
    assert set(lv(9, 10)) == set(terrain_hf.KINDS)
    # 既有 6-kind cfg：过滤后可用集与旧口径逐位一致（RNG choice 分布不变）
    old_kinds = ("flat", "ramp", "stairs", "rough", "mixed", "narrow")
    assert [k for k in lv(3, 10) if k in old_kinds] == ["flat", "ramp"]
    assert [k for k in lv(9, 10) if k in old_kinds] == list(old_kinds)


# ---- 4. env 指令耦合 ----

def _make_env(reward_extra):
    from env_velocity import VelocityTrackingEnv
    return VelocityTrackingEnv(robot="b2", seed=0, feature_probs={"flat": 1.0, "descent": 1.0},
                               reward_cfg={"terrain_curriculum": True,
                                           "terrain_kind_curriculum": True, **reward_extra})


def test_descent_turn_coupling_pattern():
    env = _make_env({"descent_turn_p": 1.0})
    for seed in (3, 4, 5):
        env.reset(seed=seed, options={"feature": "descent"})
        vx, vy, wyaw = (float(v) for v in env._cmd)
        assert 0.2 <= vx <= 0.4, f"cmd_v 应落在弧线转地板域 [0.2,0.4]，实测 {vx}"
        assert abs(vy) <= 0.1
        assert 0.4 <= abs(wyaw) <= 0.6, f"wyaw 应落在故障转体域 ±[0.4,0.6]，实测 {wyaw}"


def test_descent_turn_p_zero_keeps_normal_sampling():
    env0 = _make_env({"descent_turn_p": 0.0})
    env1 = _make_env({"descent_turn_p": 0.0})
    cmds = []
    for env in (env0, env1):
        env.reset(seed=11, options={"feature": "descent"})
        cmds.append(np.asarray(env._cmd, dtype=np.float64).copy())
    # p=0 走既有 sample_cmd 路径：同 seed 两次独立 env 指令逐位一致（未受耦合分支扰动）
    np.testing.assert_array_equal(cmds[0], cmds[1])
    from cmds import CMD_LOW, CMD_HIGH
    assert np.all(cmds[0] >= CMD_LOW - 1e-9) and np.all(cmds[0] <= CMD_HIGH + 1e-9)


# ---- 5. box 世界 fail-fast ----

def test_hfield_only_kind_rejected_in_box_world():
    from env_velocity import VelocityTrackingEnv
    env = VelocityTrackingEnv(robot="b2", seed=0, feature_probs={"flat": 1.0, "descent": 1.0})
    with pytest.raises(ValueError, match="仅支持 hfield"):
        env.reset(seed=1, options={"feature": "descent"})
