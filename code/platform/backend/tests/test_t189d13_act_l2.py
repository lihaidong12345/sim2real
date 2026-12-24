"""票 189 刀 13（候选①动作工作点/饱和修复）· 动作盒超额平方惩罚单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. reward.act_l2_penalty 纯函数——盒内零代价/盒外二次/±对称/权重线性缩放/clip 归一/
     权重 0 缺省 0。
  3. 缺省零变化（mujoco）——w_act_l2=0（缺省）与显式 0 的 obs/cmd/reward 逐位同；
     加性差分——同一饱和动作序列下 w=0.01 的 reward 恰差 −w·mean(excess²)（env clip
     保证轨迹逐位同，差值全部来自惩罚项）。

沿 test_t189d11_yaw_sign 同式（importlib 按文件路径装载；mujoco 项 base 跳过）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d13_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d13_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d13_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["w_act_l2"] == 0.0
    assert tc.parse_reward({"w_act_l2": 0.01})["w_act_l2"] == 0.01
    with pytest.raises(ValueError):
        tc.parse_reward({"w_act_l2": -0.1})    # 域下界 0
    with pytest.raises(ValueError):
        tc.parse_reward({"w_act_l2": 1.1})     # 域上界 1
    # RewardWeights 默认与常量带一致（不传 cfg 的调用方零变化）
    w = rw.RewardWeights()
    assert w.w_act_l2 == 0.0


def test_t189d13_act_l2_pure(rw):
    w1 = rw.RewardWeights(w_act_l2=1.0)
    # 盒内零代价（|a|≤clip 不罚——不折损盒内行为、不加剧冻走）
    assert rw.act_l2_penalty(np.zeros(12), w1) == 0.0
    assert rw.act_l2_penalty(np.full(12, 0.5), w1) == 0.0
    assert rw.act_l2_penalty(np.full(12, 1.0), w1) == 0.0
    # 盒外二次：单维 |a|=3、clip=1 → 超额 2 → mean(2²)/12 = 4/12
    a = np.zeros(12)
    a[0] = 3.0
    assert rw.act_l2_penalty(a, w1) == pytest.approx(-4.0 / 12.0)
    # ±对称
    a[0] = -3.0
    assert rw.act_l2_penalty(a, w1) == pytest.approx(-4.0 / 12.0)
    # 多维均值：[3,3,0…] → mean(4,4,0…)/12 维 = 8/12
    a[1] = 3.0
    assert rw.act_l2_penalty(a, w1) == pytest.approx(-8.0 / 12.0)
    # clip 归一：clip=2 时 |a|=3 → 逐维超额 0.5 → 两维 mean(0.25×2)/12 = 0.5/12
    assert rw.act_l2_penalty(a, w1, action_clip=2.0) == pytest.approx(-0.5 / 12.0)
    # 权重 0/缺省 = 0；权重线性缩放
    assert rw.act_l2_penalty(a) == 0.0
    assert rw.act_l2_penalty(a, rw.RewardWeights(w_act_l2=0.0)) == 0.0
    assert rw.act_l2_penalty(a, rw.RewardWeights(w_act_l2=0.01)) == pytest.approx(-0.08 / 12.0)
    # 列表入参/空数组
    assert rw.act_l2_penalty([0.0] * 12, w1) == 0.0
    assert rw.act_l2_penalty(np.array([]), w1) == 0.0


def test_t189d13_default_zero_change_mujoco():
    """w_act_l2=0（缺省）与显式 0：200 步 obs/cmd/reward 逐位同 = additive 零变化。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(extra: dict):
        base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5]}
        base.update(extra)
        env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                                  reward_cfg=base)
        env.reset(seed=11)
        obss, cmds, rews = [], [], []
        for _ in range(200):
            obs, r, term, trunc, inf = env.step(np.zeros(12))
            obss.append(obs.copy())
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            rews.append(float(r))
            if term or trunc:
                env.reset()
        return np.asarray(obss), np.asarray(cmds), np.asarray(rews)

    o0, c0, r0 = run({})
    o1, c1, r1 = run({"w_act_l2": 0.0})
    assert np.array_equal(o0, o1)
    assert np.array_equal(c0, c1)
    assert np.array_equal(r0, r1)


def test_t189d13_saturated_action_additive_mujoco():
    """饱和动作加性差分：env clip 保证两轨迹逐位同，reward 恰差 −w·mean(excess²)
    （raw 入参 3.0 → 超额 2 → w=0.01 时每步 −0.04；success/fall 终局奖励同加）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(w_val: float):
        base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                "w_act_l2": w_val}
        env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                                  reward_cfg=base)
        env.reset(seed=11)
        rews = []
        for _ in range(200):
            obs, r, term, trunc, inf = env.step(np.full(12, 3.0))  # raw 超盒=2/维
            rews.append(float(r))
            if term or trunc:
                env.reset()
        return np.asarray(rews)

    r0 = run(0.0)
    r1 = run(0.01)
    assert np.array_equal(r0 - 0.04, r1)  # 12 维全 3.0 → mean(2²)=4 → w=0.01 → 每步 −0.04
