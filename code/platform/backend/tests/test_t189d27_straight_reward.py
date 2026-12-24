"""票 189 刀 27（长直线成立面·奖励面加项单变量双臂）· 直行段内奖励面两键 单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝；
     RewardWeights 默认 0 + 常量 STRAIGHT_ENDURE_M。
  2. 纯函数数学——straight_endure_reward 里程碑一次性跨档计奖（不重复计）/
     weight 0 短路；straight_drift_penalty 线性 + weight 0 短路。
  3. env 段生命周期（mujoco）——段开启记录 _straight_state=(x0,y0,yaw0,0)、
     到期解除清账本、reset 清账本。
  4. env 计奖路径（mujoco，配对双 env 同 seed 逐位同状态）——瞬移 +6m 跨里程碑
     → 奖励差恰 = w·1；设 yaw 偏角 → 奖励差恰 = −w·|Δψ|。
  5. 缺省/显式 0 零变化——p=0.5 段活跃域下 keys=0 与 keys 缺省逐位同
     （cmd/obs/reward 序列，RNG 流零漂移——账本维护不扰流）。

沿 test_t189d26_straight_seg 同式（importlib 按文件路径装载；mujoco 项 base 跳过）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d27_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d27_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d27_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["w_straight_endure"] == 0.0
    assert cfg["w_straight_drift"] == 0.0
    assert tc.parse_reward({"w_straight_endure": 1.0})["w_straight_endure"] == 1.0
    assert tc.parse_reward({"w_straight_drift": 0.5})["w_straight_drift"] == 0.5
    with pytest.raises(ValueError):
        tc.parse_reward({"w_straight_endure": 5.1})
    with pytest.raises(ValueError):
        tc.parse_reward({"w_straight_drift": -0.1})
    w = rw.RewardWeights()
    assert w.w_straight_endure == 0.0 and w.w_straight_drift == 0.0
    assert rw.STRAIGHT_ENDURE_M == 5.0


def test_t189d27_pure_function_math(rw):
    # 耐力里程碑：一次性跨档计奖，同档内不重复计；weight 0 短路零变化
    w1 = rw.RewardWeights(w_straight_endure=1.0)
    assert rw.straight_endure_reward(0.0, 0, w1) == (0.0, 0)
    assert rw.straight_endure_reward(4.999, 0, w1) == (0.0, 0)
    assert rw.straight_endure_reward(5.0, 0, w1) == (1.0, 1)      # 恰跨一档
    assert rw.straight_endure_reward(5.1, 1, w1) == (0.0, 1)      # 同档不重复
    assert rw.straight_endure_reward(12.0, 1, w1) == (1.0, 2)     # 跨第 2 档只补差额
    assert rw.straight_endure_reward(12.0, 0, w1) == (2.0, 2)     # 跨两档补两档
    w0 = rw.RewardWeights()
    assert rw.straight_endure_reward(50.0, 0, w0) == (0.0, 0)     # 权重 0 = 零变化
    # 漂移罚：线性 −w·|Δψ|；权重 0 短路
    w05 = rw.RewardWeights(w_straight_drift=0.5)
    assert rw.straight_drift_penalty(0.0, w05) == 0.0
    assert rw.straight_drift_penalty(0.6, w05) == pytest.approx(-0.3)
    assert rw.straight_drift_penalty(-0.6, w05) == pytest.approx(-0.3)  # 对称（abs）
    assert rw.straight_drift_penalty(3.0, rw.RewardWeights()) == 0.0


def _env(extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5]}
    base.update(extra)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=base)
    env.reset(seed=seed)
    return env


def _enter_segment(env) -> bool:
    """p=1.0 强制首步后触发重采样事件进入直行段（沿 d26 测试同式）。"""
    for _ in range(40):
        env.step(np.zeros(12))
        if env._straight_until is not None:
            return True
    return False


def test_t189d27_seg_state_lifecycle():
    """段开启记录段级参考系（pose+yaw+账本 0）；到期解除/ reset 清账本。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_straight_seg_p": 1.0, "w_straight_endure": 1.0,
                "w_straight_drift": 0.5})
    env._cmd_next = 1
    yaw_before = env._yaw()
    assert _enter_segment(env)
    assert env._straight_state is not None, "段开启应记录段级参考系"
    sx, sy, syaw, paid, _es, _en = env._straight_state  # 刀 32：账本扩展 err_sum/err_n 两槽
    assert paid == 0
    assert abs(syaw - yaw_before) < 0.05, "段起点 yaw 应为触发步入口 yaw（站立近似不动）"
    assert abs(sx - float(env.data.qpos[0])) < 0.2  # 触发步内位移量级
    # 到期解除清账本
    env._steps = env._straight_until
    env.step(np.zeros(12))
    assert env._straight_until is None and env._straight_state is None
    # reset 清账本
    env._straight_until = 10**9
    env._straight_state = (1.0, 2.0, 0.3, 7, 0.0, 0)  # 刀 32：账本 6 元组口径
    env.reset(seed=11)
    assert env._straight_state is None


def test_t189d27_endure_pays_in_env():
    """配对双 env（同 seed 同动作同瞬移）：跨里程碑步奖励差恰 = +w·1。"""
    pytest.importorskip("mujoco")

    def run(w_endure: float):
        import mujoco
        env = _env({"cmd_straight_seg_p": 1.0, "w_straight_endure": w_endure})
        env._cmd_next = 1
        rewards = []
        entered = False
        teleported = False
        for i in range(80):
            if entered and not teleported:
                env.data.qpos[0] += 6.0  # 瞬移 +6m（双 env 同刻同移，其余项逐位同）
                mujoco.mj_forward(env.model, env.data)
                teleported = True
            _o, r, term, trunc, _i = env.step(np.zeros(12))
            rewards.append(float(r))
            if env._straight_until is not None:
                entered = True
            if term or trunc:
                break
        return rewards

    r0 = run(0.0)
    r1 = run(1.0)
    assert len(r0) == len(r1)
    diffs = [round(b - a, 9) for a, b in zip(r0, r1)]
    pays = [d for d in diffs if d != 0.0]
    assert pays and all(d == 1.0 for d in pays), \
        f"里程碑计奖应恰 +w·1 一次性（非逐帧）：diffs={diffs}"


def test_t189d27_drift_penalizes_in_env():
    """配对双 env：段内设 yaw 偏角后，奖励差恰 = −w·|wrap(yaw−yaw_seg0)|。"""
    pytest.importorskip("mujoco")
    import mujoco

    def run(w_drift: float):
        env = _env({"cmd_straight_seg_p": 1.0, "w_straight_drift": w_drift})
        env._cmd_next = 1
        rewards, yaws = [], []
        entered = False
        rotated = False
        for i in range(80):
            if entered and not rotated:
                ang = 0.6
                env.data.qpos[3:7] = [np.cos(ang / 2), 0.0, 0.0, np.sin(ang / 2)]
                mujoco.mj_forward(env.model, env.data)
                rotated = True
            _o, r, term, trunc, _i = env.step(np.zeros(12))
            rewards.append(float(r))
            yaws.append(env._yaw())
            if env._straight_until is not None:
                entered = True
            if term or trunc:
                break
        return rewards, yaws, env._straight_state

    r0, y0_, st0 = run(0.0)
    r1, y1_, st1 = run(0.5)
    assert len(r0) == len(r1) and st0 == st1
    diffs = [b - a for a, b in zip(r0, r1)]
    nz = [i for i, d in enumerate(diffs) if d != 0.0]
    assert nz, "漂移罚应在设偏角后出现非零差"
    i = nz[0]
    syaw = st1[2]
    dyaw = (y1_[i] - syaw + np.pi) % (2 * np.pi) - np.pi
    assert diffs[i] == pytest.approx(-0.5 * abs(dyaw), abs=1e-12)


def test_t189d27_default_rng_zero_drift_under_active_seg():
    """p=0.5 段活跃域：keys 显式 0 与缺省（键缺席）逐位同（cmd/obs/reward 序列）
    ——段账本维护零 RNG 零扰流（刀 27 缺省零变化的核心承诺）。"""
    pytest.importorskip("mujoco")
    base = {"cmd_straight_seg_p": 0.5, "max_ep_steps": 3000, "cmd_resample_s": 0.5}

    def run(extra: dict):
        env = _env({**base, **extra})
        cmds, obss, rews = [], [], []
        seen_seg = False
        for _ in range(400):
            obs, r, term, trunc, inf = env.step(np.zeros(12))
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            obss.append(obs.copy())
            rews.append(float(r))
            seen_seg = seen_seg or env._straight_state is not None
            if term or trunc:
                env.reset()
        assert seen_seg, "400 步窗口应出现直行段（否则本测未覆盖活跃段路径）"
        return np.asarray(cmds), np.asarray(obss), np.asarray(rews)

    c0, o0, r0 = run({})
    c1, o1, r1 = run({"w_straight_endure": 0.0, "w_straight_drift": 0.0})
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
    assert np.array_equal(r0, r1)
