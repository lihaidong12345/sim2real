"""票 189 刀 26（长直线专项·指令结构注入）· 段内保持长直行 单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝；
     RewardWeights 默认与常量带一致（STRAIGHT_SEG_S/STRAIGHT_SEG_VX）。
  2. env 段注入（mujoco）——p=1.0 时重采样事件开启直行段（cmd=[vx∈带,0,0]），
     段活动期普通重采样不覆盖（截止步 = _cmd_next）、保持 ≥20s 步数。
  3. 段到期语义——截止步解除段、接普通重采样节奏（新 hold）；reset 清段。
  4. 缺省零变化——p=0（缺省）与既有路径逐位同（RNG 流零漂移）。

沿 test_t189d10_pivot_segment 同式（importlib 按文件路径装载；mujoco 项 base 跳过）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d26_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d26_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d26_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["cmd_straight_seg_p"] == 0.0
    assert tc.parse_reward({"cmd_straight_seg_p": 0.5})["cmd_straight_seg_p"] == 0.5
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_straight_seg_p": 1.5})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_straight_seg_p": -0.1})
    # RewardWeights 默认与常量带一致（不传 cfg 的调用方零变化）
    w = rw.RewardWeights()
    assert w.cmd_straight_seg_p == 0.0
    assert rw.STRAIGHT_SEG_S == (20.0, 30.0)   # handoff v215 推荐形态逐字
    assert rw.STRAIGHT_SEG_VX == rw.PIVOT_SEG_ADV_VX  # 网关 v_cmd 0.5 同带


def _env(extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5]}
    base.update(extra)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=base)
    env.reset(seed=seed)
    return env


def test_t189d26_straight_segment_injection():
    """p=1.0：重采样事件开启直行段（cmd=[vx∈带,0,0]），段活动期指令不被普通重采样改写。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_straight_seg_p": 1.0})
    env._cmd_next = 1  # 强制首步后触发重采样事件（段从第 2 步起生效）
    seen = False
    for _ in range(40):
        env.step(np.zeros(12))
        if env._straight_until is not None:
            seen = True
            break
    assert seen, "40 步内未开启直行段"
    c = np.asarray(env._cmd, dtype=float)
    assert 0.4 <= float(c[0]) <= 0.6 and float(c[1]) == 0.0 and float(c[2]) == 0.0
    # 段活动期：截止步 = _cmd_next（普通重采样被屏蔽），步数 ≥ 20s/0.02
    assert env._cmd_next == env._straight_until
    assert env._straight_until - env._steps >= int(round(20.0 / 0.02)) - 1
    cmd_now = env._cmd.copy()
    for _ in range(30):
        env.step(np.zeros(12))
        assert env._straight_until is not None, "段活动期内被提前解除"
        assert np.array_equal(env._cmd, cmd_now), "段活动期指令被普通重采样改写"
    # reset 清段
    env.reset(seed=11)
    assert env._straight_until is None


def test_t189d26_straight_segment_expiry():
    """到截止步 → 解除段、接普通重采样节奏（新 hold > 当前步）。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_straight_seg_p": 1.0})
    env._cmd_next = 1
    for _ in range(40):
        env.step(np.zeros(12))
        if env._straight_until is not None:
            break
    assert env._straight_until is not None
    env._steps = env._straight_until  # 快进到截止步
    hold_before = env._cmd_next
    env.step(np.zeros(12))
    assert env._straight_until is None, "到截止步应解除段"
    assert env._cmd_next > hold_before, "解除后应接普通重采样节奏（新 hold）"


def test_t189d26_default_rng_zero_drift():
    """p=0（缺省）与既有路径逐位同：指令/观测序列一致 = RNG 流零漂移。"""
    pytest.importorskip("mujoco")

    def run(extra: dict):
        env = _env(extra)
        cmds, obss = [], []
        for _ in range(200):
            obs, _r, term, trunc, inf = env.step(np.zeros(12))
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            obss.append(obs.copy())
            if term or trunc:
                env.reset()
        return np.asarray(cmds), np.asarray(obss)

    c0, o0 = run({})
    c1, o1 = run({"cmd_straight_seg_p": 0.0})
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
