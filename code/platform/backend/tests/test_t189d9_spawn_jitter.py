"""票 189 刀 9(候选②)· 场景 spawn 随机化 + 朝向扰动单测。

覆盖契约:
  1. train_cfg 两键默认 0(既有固定 spawn 零变化)、区间校验收口(半径≤10m/半幅≤π)、
     越界拒绝、RewardWeights 透传。
  2. env 缺省关:spawn 逐位等于 dog_loop spawn,同 seed 两次 reset 逐位同(零抽取)。
  3. env 开(spawn_jitter_m/spawn_yaw_jitter_rad):spawn 在盘内/朝向上界内、种子间
     有差异、显式 spawn 选项优先(评测路径不受扰动)。
  4. 随机化不影响行隔离:历史后 reset 仍回到新回合确定性状态(票 194 复位段同守)。

mujoco 项 base 跳过,venv 探针同口径复验(t128a/t130 惯例)。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d9_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d9_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


@pytest.fixture(scope="module")
def scene_mod():
    pytest.importorskip("mujoco")
    return _load("env_scene")


def test_cfg_defaults_off_and_limits(tc):
    cfg = tc.parse_reward(None)
    assert cfg["spawn_jitter_m"] == 0.0 and cfg["spawn_yaw_jitter_rad"] == 0.0
    cfg = tc.parse_reward({"spawn_jitter_m": 2.0, "spawn_yaw_jitter_rad": 1.5})
    assert cfg["spawn_jitter_m"] == 2.0 and cfg["spawn_yaw_jitter_rad"] == 1.5
    with pytest.raises(ValueError, match="spawn_jitter_m"):
        tc.parse_reward({"spawn_jitter_m": 11.0})
    with pytest.raises(ValueError, match="spawn_yaw_jitter_rad"):
        tc.parse_reward({"spawn_yaw_jitter_rad": 4.0})


def test_reward_weights_passthrough(rw):
    w = rw.RewardWeights(spawn_jitter_m=2.0, spawn_yaw_jitter_rad=1.0)
    assert w.spawn_jitter_m == 2.0 and w.spawn_yaw_jitter_rad == 1.0
    assert rw._DEFAULT_W.spawn_jitter_m == 0.0 and rw._DEFAULT_W.spawn_yaw_jitter_rad == 0.0


def _env(scene_mod, cfg=None):
    pytest.importorskip("mujoco")
    return scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True,
                                      reward_cfg=cfg)


def test_env_default_off_spawn_exact_and_no_draws(scene_mod):
    env = _env(scene_mod)
    _, i1 = env.reset(seed=7)
    _, i2 = env.reset(seed=7)
    assert i1["spawn"] == i2["spawn"]
    assert i1["spawn"][:2] == env.default_spawn[:2]
    assert i1["spawn"][2] == env.default_spawn[2]


def test_env_jitter_within_bounds_and_seed_dependent(scene_mod):
    env = _env(scene_mod, {"spawn_jitter_m": 2.0, "spawn_yaw_jitter_rad": 1.0})
    d0 = np.asarray(env.default_spawn[:2], dtype=float)
    yaw0 = float(env.default_spawn[2])
    seen = set()
    for seed in (7, 8, 9, 10, 11):
        _, info = env.reset(seed=seed)
        x, y, yaw = info["spawn"]
        assert float(np.hypot(x - d0[0], y - d0[1])) <= 2.0 + 1e-9
        assert abs((yaw - yaw0 + np.pi) % (2 * np.pi) - np.pi) <= 1.0 + 1e-9
        seen.add((round(x, 6), round(y, 6)))
    assert len(seen) >= 4, "不同 seed 应产生不同 spawn(随机化生效)"


def test_env_explicit_spawn_overrides_jitter(scene_mod):
    env = _env(scene_mod, {"spawn_jitter_m": 5.0, "spawn_yaw_jitter_rad": 1.0})
    want = [float(env.default_spawn[0]) + 1.0, float(env.default_spawn[1]) - 1.0, 0.5]
    for seed in (7, 8, 9):
        _, info = env.reset(seed=seed, options={"spawn": want})
        np.testing.assert_allclose(info["spawn"], want, atol=1e-9)


def test_env_jitter_keeps_row_isolation(scene_mod):
    env = _env(scene_mod, {"spawn_jitter_m": 2.0, "spawn_yaw_jitter_rad": 1.0})
    env.reset(seed=7)
    first = env._obs().copy()
    env.set_cmd([0.3, 0.0, 0.2])
    for _ in range(150):
        env.step(np.zeros(12))
    obs, _ = env.reset(seed=7)
    np.testing.assert_array_equal(first, obs)
    assert env._phase == 0.0
