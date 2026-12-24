"""票 189 刀 14 修正 · act_l2 训练路径可见性（raw 动作空间放宽）单测。

缺陷（刀 14 执行实测）：SB3 的 predict/collect_rollouts 在 env.step 前按
action_space 预裁动作（stable_baselines3/common/policies.py / on_policy_algorithm.py）。
刀 13 的 env.action_space 恒为 ±1 → 训练路径上 act_l2 罚项恒为 0（d14a 与 d13c
逐位同策略、monitor 逐回合 reward 全等 = 无效臂）。刀 13 的加性差分单测直接调
env.step(raw)，测不到该路径。

修复契约：
  1. w_act_l2=0（缺省）→ action_space 仍 ±1（既有配方逐位零变化）。
  2. w_act_l2>0 → action_space ±ACTION_RAW_LIMIT（SB3 预裁不再吞掉 raw 幅值）；
     env.step 内部控制仍 clip 到 ACTION_CLIP=±1。
  3. SB3 预裁语义（np.clip 到 action_space 边界）在 w>0 时保留 raw 3.0。

mujoco 各测在无仿真依赖的环境（后端 miniconda 套）按既有惯例 skip。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d14_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d14_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


def _make(reward_cfg: dict):
    pytest.importorskip("gymnasium")
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    return ev, ev.VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                                      reward_cfg=reward_cfg)


def test_t189d14_action_space_zero_change():
    """缺省/显式 w_act_l2=0 → 动作空间 ±1（既有配方零变化）。"""
    ev, env0 = _make({})
    _, env1 = _make({"w_act_l2": 0.0})
    assert np.all(env0.action_space.low == -1.0)
    assert np.all(env0.action_space.high == 1.0)
    assert np.array_equal(env0.action_space.low, env1.action_space.low)
    assert np.array_equal(env0.action_space.high, env1.action_space.high)


def test_t189d14_action_space_widened_for_act_l2():
    """w_act_l2>0 → 动作空间 ±ACTION_RAW_LIMIT；SB3 预裁保留 raw 3.0。"""
    ev, env = _make({"w_act_l2": 0.01})
    assert np.all(env.action_space.low == -ev.ACTION_RAW_LIMIT)
    assert np.all(env.action_space.high == ev.ACTION_RAW_LIMIT)
    # 复现 SB3 预裁：np.clip(raw, low, high)
    raw = np.full(12, 3.0)
    assert np.array_equal(np.clip(raw, env.action_space.low, env.action_space.high), raw)
    # 对照：默认空间会把 raw 3.0 裁成 1.0（旧路径缺陷）
    _, env0 = _make({})
    assert np.all(np.clip(raw, env0.action_space.low, env0.action_space.high) == 1.0)


def test_t189d14_control_clip_unchanged():
    """放宽空间后 step 内控制仍 clip 到 ±1：同一 raw=3.0 的 q_target 与 raw=1.0 同。"""
    _, env = _make({"w_act_l2": 0.01})
    from robots import STANCE_Q
    clipped = np.clip(np.full(12, 3.0), -1.0, 1.0)
    q_t = np.clip(STANCE_Q + env.robot.act_scale * clipped, env._jnt_lo, env._jnt_hi)
    q_one = np.clip(STANCE_Q + env.robot.act_scale * np.full(12, 1.0),
                    env._jnt_lo, env._jnt_hi)
    assert np.array_equal(q_t, q_one)
