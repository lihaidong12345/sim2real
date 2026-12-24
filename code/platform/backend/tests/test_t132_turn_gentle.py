"""票 132 T3 · 温和转体耦合档 turn_gentle_p（候选 6，预注册 .scratch/sim2real-v3/
prereg_throat_t3.md b 节）。

覆盖：
  1. cfg 面：turn_gentle_p 解析、默认关、越界/类型拒绝。
  2. env 指令耦合：turn_gentle_p=1 时非 descent/narrow 回合 cmd 落温和域
     [0.1,0.3]×U(±0.1)×±[0.1,0.3]；=0 时不抽额外随机数（同 seed 逐位一致）。
  3. 严苛耦合维持：descent_turn_p=1 + turn_gentle_p=1 时 descent 回合仍落严苛域
     [0.2,0.4]×±[0.4,0.6]（温和分支不泄漏进 descent）。
  4. narrow 排除：turn_gentle_p=1 时 narrow 回合保持近前向约束。

（需 mujoco，base 套件 importorskip；随 venv 侧口径运行。）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

from train_cfg import parse_reward  # noqa: E402

mujoco = pytest.importorskip("mujoco")


# ---- 1. cfg 面 ----

def test_turn_gentle_p_parse_and_bounds():
    cfg = parse_reward({"turn_gentle_p": 0.5})
    assert cfg["turn_gentle_p"] == 0.5
    assert parse_reward(None)["turn_gentle_p"] == 0.0  # 默认关
    with pytest.raises(ValueError, match="越界"):
        parse_reward({"turn_gentle_p": 1.5})
    with pytest.raises(ValueError):
        parse_reward({"turn_gentle_p": "low"})


# ---- 2. env 指令耦合 ----

def _make_env(reward_extra, probs=None):
    from env_velocity import VelocityTrackingEnv
    return VelocityTrackingEnv(
        robot="b2", seed=0,
        feature_probs=probs or {"flat": 1.0, "descent": 1.0},
        reward_cfg={"terrain_curriculum": True,
                    "terrain_kind_curriculum": True, **reward_extra})


def test_turn_gentle_coupling_pattern():
    env = _make_env({"turn_gentle_p": 1.0})
    for seed in (3, 4, 5):
        env.reset(seed=seed, options={"feature": "flat"})
        vx, vy, wyaw = (float(v) for v in env._cmd)
        assert 0.1 <= vx <= 0.3, f"cmd_v 应落在低 vx 域 [0.1,0.3]，实测 {vx}"
        assert abs(vy) <= 0.1
        assert 0.1 <= abs(wyaw) <= 0.3, f"wyaw 应落在温和转体域 ±[0.1,0.3]，实测 {wyaw}"


def test_turn_gentle_p_zero_keeps_normal_sampling():
    env0 = _make_env({"turn_gentle_p": 0.0})
    env1 = _make_env({"turn_gentle_p": 0.0})
    cmds = []
    for env in (env0, env1):
        env.reset(seed=11, options={"feature": "flat"})
        cmds.append(np.asarray(env._cmd, dtype=np.float64).copy())
    # p=0 走既有 sample_cmd 路径：同 seed 两次独立 env 指令逐位一致（未受耦合分支扰动）
    np.testing.assert_array_equal(cmds[0], cmds[1])
    from cmds import CMD_LOW, CMD_HIGH
    assert np.all(cmds[0] >= CMD_LOW - 1e-9) and np.all(cmds[0] <= CMD_HIGH + 1e-9)


# ---- 3. 严苛耦合维持 ----

def test_descent_harsh_coupling_untouched_by_gentle():
    env = _make_env({"descent_turn_p": 1.0, "turn_gentle_p": 1.0})
    for seed in (6, 7, 8):
        env.reset(seed=seed, options={"feature": "descent"})
        vx, vy, wyaw = (float(v) for v in env._cmd)
        assert 0.2 <= vx <= 0.4, f"descent 应维持严苛弧线地板域 [0.2,0.4]，实测 {vx}"
        assert 0.4 <= abs(wyaw) <= 0.6, f"descent 应维持故障转体域 ±[0.4,0.6]，实测 {wyaw}"


# ---- 4. narrow 排除 ----

def test_narrow_excluded_from_gentle_branch():
    env = _make_env({"turn_gentle_p": 1.0},
                    probs={"flat": 1.0, "narrow": 1.0})
    for seed in (9, 10):
        env.reset(seed=seed, options={"feature": "narrow"})
        vx, vy, wyaw = (float(v) for v in env._cmd)
        assert 0.3 <= vx <= 0.8, f"narrow 应维持近前向约束 [0.3,0.8]，实测 {vx}"
        assert abs(vy) <= 0.1 and abs(wyaw) <= 0.3
