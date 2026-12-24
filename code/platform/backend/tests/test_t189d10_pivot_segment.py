"""票 189 刀 10（枢转专项段结构）· 段内闭环 pivot→前进 单测。

覆盖契约：
  1. train_cfg 解析——默认 0/1.0（既有路径零变化）、显式值合法、越界拒绝。
  2. env 段注入（mujoco）——p=1.0 时重采样事件开启 pivot 段（vx=vy=0、|wyaw| ∈
     枢转带），段活动期普通重采样不覆盖；reset 清段。
  3. 段完成语义——signed yaw 进展 ≥ 目标 → 立即接前进段（vx ∈ 前进带、vy=wyaw=0）；
     无进展（错误方向/停摆）→ 超时判停后同样接前进段。
  4. 缺省零变化——p=0（缺省）与既有路径逐位同（RNG 流零漂移）。

沿 test_t189d6_start_struct 同式（importlib 按文件路径装载；mujoco 项 base 跳过）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d10_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d10_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d10_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["cmd_pivot_seg_p"] == 0.0
    assert cfg["cmd_pivot_seg_rad"] == 1.0
    assert tc.parse_reward({"cmd_pivot_seg_p": 0.5})["cmd_pivot_seg_p"] == 0.5
    assert tc.parse_reward({"cmd_pivot_seg_rad": 0.6})["cmd_pivot_seg_rad"] == 0.6
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_pivot_seg_p": 1.5})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_pivot_seg_rad": 0.1})   # 进展目标过小（域 [0.2, 3.0]）
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_pivot_seg_rad": 3.5})
    # RewardWeights 默认与常量带一致（不传 cfg 的调用方零变化）
    w = rw.RewardWeights()
    assert (w.cmd_pivot_seg_p, w.cmd_pivot_seg_rad) == (0.0, 1.0)
    assert rw.PIVOT_SEG_WYAW == rw.START_STRUCT_PIVOT_WYAW


def _env(extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5]}
    base.update(extra)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=base)
    env.reset(seed=seed)
    return env


def test_t189d10_pivot_segment_injection():
    """p=1.0：重采样事件后开启 pivot 段（指令=纯枢转带），段活动期不被普通重采样覆盖。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_pivot_seg_p": 1.0, "cmd_pivot_seg_rad": 1.0})
    env._cmd_next = 1  # 强制首步后触发重采样事件（段从第 2 步起生效）
    seen = False
    for _ in range(40):
        env.step(np.zeros(12))
        if env._pivot_seg is not None:
            seen = True
            break
    assert seen, "40 步内未开启 pivot 段"
    yaw0, side, target, deadline = env._pivot_seg
    c = env._cmd
    assert float(c[0]) == 0.0 and float(c[1]) == 0.0
    assert 0.4 <= abs(float(c[2])) <= 0.6
    # 段活动期：保持步号 = deadline（普通重采样被屏蔽），指令不变
    assert env._cmd_next == deadline
    cmd_now = env._cmd.copy()
    for _ in range(30):
        env.step(np.zeros(12))
        assert np.array_equal(env._cmd, cmd_now), "段活动期指令被普通重采样改写"
    # reset 清段
    env.reset(seed=11)
    assert env._pivot_seg is None


def test_t189d10_pivot_segment_completion_and_timeout():
    """signed 进展达标 → 接前进段；无进展 → 超时判停后同样接前进段。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_pivot_seg_p": 1.0, "cmd_pivot_seg_rad": 0.6})
    env._cmd_next = 1
    for _ in range(40):
        env.step(np.zeros(12))
        if env._pivot_seg is not None:
            break
    assert env._pivot_seg is not None
    yaw0, side, target, deadline = env._pivot_seg

    # (a) 方向正确且达标：yaw 进展 = side×target → 完成
    env._yaw = lambda: yaw0 + side * target  # type: ignore[assignment]
    env._maybe_end_pivot_seg()
    assert env._pivot_seg is None
    c = np.asarray(env._cmd, dtype=float)
    assert rw_adv(c), f"完成后指令不是前进段: {c.tolist()}"
    # 段结束后保持步=新 hold（普通重采样恢复）
    assert env._cmd_next > env._steps

    # (b) 反方向（错误符号）：yaw 反向 → 不发生进展 → 未到 deadline 不结束
    env = _env({"cmd_pivot_seg_p": 1.0, "cmd_pivot_seg_rad": 0.6})
    env._cmd_next = 1
    for _ in range(40):
        env.step(np.zeros(12))
        if env._pivot_seg is not None:
            break
    yaw0, side, target, deadline = env._pivot_seg
    env._yaw = lambda: yaw0 - side * target  # type: ignore[assignment]
    env._maybe_end_pivot_seg()
    assert env._pivot_seg is not None, "错误方向不应被判为完成"
    env._steps = deadline
    env._maybe_end_pivot_seg()
    assert env._pivot_seg is None, "到超时应判停结束"
    assert rw_adv(np.asarray(env._cmd, dtype=float))


def rw_adv(c: np.ndarray) -> bool:
    return (0.4 <= float(c[0]) <= 0.6) and float(c[1]) == 0.0 and float(c[2]) == 0.0


def test_t189d10_default_rng_zero_drift():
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
    c1, o1 = run({"cmd_pivot_seg_p": 0.0, "cmd_pivot_seg_rad": 1.0})
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
