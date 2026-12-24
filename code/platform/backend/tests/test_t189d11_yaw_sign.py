"""票 189 刀 11（枢转符号专项）· 显式 yaw 符号奖励单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. reward.yaw_sign_reward 纯函数——符号对=正/符号反=负/过冲钳幅/近零指令不计/
     权重线性缩放/缺省 0。
  3. 缺省零变化（mujoco）——w_yaw_sign=0（缺省）与显式 0 的 obs/cmd/reward 逐位同。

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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d11_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d11_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d11_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["w_yaw_sign"] == 0.0
    assert tc.parse_reward({"w_yaw_sign": 1.0})["w_yaw_sign"] == 1.0
    with pytest.raises(ValueError):
        tc.parse_reward({"w_yaw_sign": -0.1})    # 域下界 0
    with pytest.raises(ValueError):
        tc.parse_reward({"w_yaw_sign": 5.5})     # 域上界 5
    # RewardWeights 默认与常量带一致（不传 cfg 的调用方零变化）
    w = rw.RewardWeights()
    assert w.w_yaw_sign == 0.0


def test_t189d11_yaw_sign_reward_pure(rw):
    w1 = rw.RewardWeights(w_yaw_sign=1.0)
    # 符号对=正（钳到指令幅值，过冲不加奖）
    assert rw.yaw_sign_reward(0.6, 0.6, w1) == pytest.approx(0.6)
    assert rw.yaw_sign_reward(-0.6, -0.6, w1) == pytest.approx(0.6)
    assert rw.yaw_sign_reward(2.0, 0.6, w1) == pytest.approx(0.6)
    # 符号反=负（指数角跟踪无负代价的缺口由本项补上）
    assert rw.yaw_sign_reward(-0.6, 0.6, w1) == pytest.approx(-0.6)
    assert rw.yaw_sign_reward(0.6, -0.6, w1) == pytest.approx(-0.6)
    assert rw.yaw_sign_reward(-2.0, 0.6, w1) == pytest.approx(-0.6)
    # 指令近零（直行小角度噪声）=不计
    assert rw.yaw_sign_reward(0.6, 0.0, w1) == 0.0
    assert rw.yaw_sign_reward(0.6, 0.1, w1) == 0.0
    # 权重 0/缺省 = 0；权重线性缩放
    assert rw.yaw_sign_reward(0.6, 0.6) == 0.0
    assert rw.yaw_sign_reward(0.6, 0.6, rw.RewardWeights(w_yaw_sign=0.0)) == 0.0
    assert rw.yaw_sign_reward(-0.3, 0.6, rw.RewardWeights(w_yaw_sign=2.0)) == pytest.approx(-0.6)


def test_t189d11_default_zero_change_mujoco():
    """w_yaw_sign=0（缺省）与显式 0：200 步 obs/cmd/reward 逐位同 = additive 零变化。"""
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
    o1, c1, r1 = run({"w_yaw_sign": 0.0})
    assert np.array_equal(o0, o1)
    assert np.array_equal(c0, c1)
    assert np.array_equal(r0, r1)
