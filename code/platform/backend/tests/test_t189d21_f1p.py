"""票 189 刀 21（F1 × nominal 双协议配方）· dr.f1_p 逐回合概率开关单测。

覆盖契约：
  1. parse_dr f1_p 键面——缺省 1.0（恒开 = 既有 d20 逐位口径）；显式 [0,1] 合法；
     越界 / 非数值 / bool 拒绝；三轴全关时显式 f1_p fail-fast（防静默无效）。
  2. 缺省零变化（mujoco）——f1_p 缺省与显式 1.0 的 obs 逐位同（恒开不耗额外 RNG）。
  3. 恒关等价（mujoco）——f1_p=0 与三轴 None 的 obs 逐位同（关时不抽 RNG、只回基线）。
  4. 逐回合语义（mujoco）——0<p<1 时每 reset 抽一次：开关序列同 seed 逐位复现；
     episode 内动力学参数不随 step 变化（开关只在 reset 生效）。
  5. 概率近似——p=0.5 下 N 次 reset 中开/关两态都出现且比例在二项带内。

沿 test_t197_dr_ext 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
DR_OFF4 = {"friction": None, "mass": None, "pd": None, "torque": None}
F1_BANDS = {"com": (-0.05, 0.05), "armature": (1.0, 1.05),
            "frictionloss": (0.0, 0.15)}


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t189d21_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d21_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


# ---- 1. parse_dr f1_p 键面 ----

def test_f1p_default_always_on(tc):
    for cfg in (tc.parse_dr(None), tc.parse_dr({}), tc.parse_cfg({"dr": {}})["dr"]):
        assert cfg["f1_p"] == 1.0
        assert cfg["com"] is None and cfg["armature"] is None and cfg["frictionloss"] is None


def test_f1p_explicit_ok(tc):
    cfg = tc.parse_dr({"com": [0.05, 0.05], "f1_p": 0.5})
    assert cfg["f1_p"] == 0.5
    assert cfg["com"] == (0.05, 0.05)
    for p in (0.0, 1.0):  # 两端闭合
        assert tc.parse_dr({"armature": [1.0, 1.05], "f1_p": p})["f1_p"] == p
    assert tc.parse_cfg({"dr": {"com": [-0.05, 0.05], "f1_p": 0.4}})["dr"]["f1_p"] == 0.4


def test_f1p_rejects(tc):
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"com": [0.05, 0.05], "f1_p": 1.1})
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"com": [0.05, 0.05], "f1_p": -0.1})
    with pytest.raises(ValueError, match="须为数值"):
        tc.parse_dr({"com": [0.05, 0.05], "f1_p": "half"})
    with pytest.raises(ValueError, match="须为数值"):
        tc.parse_dr({"com": [0.05, 0.05], "f1_p": True})


def test_f1p_requires_f1_axis(tc):
    """显式 f1_p 而三轴全关 = 静默无效，须 fail-fast。"""
    with pytest.raises(ValueError, match="至少开启一个 F1 轴"):
        tc.parse_dr({"com": None, "armature": None, "frictionloss": None, "f1_p": 0.5})
    with pytest.raises(ValueError, match="至少开启一个 F1 轴"):
        tc.parse_dr({"f1_p": 0.5})
    # 一轴开即合法（其余两轴缺省关）
    assert tc.parse_dr({"frictionloss": [0.0, 0.15], "f1_p": 0.5})["f1_p"] == 0.5


# ---- 2~5. 环境面（mujoco） ----

def _make_env(f1_p=None, f1_axes=None, seed=11):
    ev = _load("env_velocity")
    dr = dict(DR_OFF4)
    dr.update(F1_BANDS if f1_axes is None else f1_axes)
    if f1_p is not None:
        dr["f1_p"] = f1_p
    return ev.VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                                  dr_cfg=dr)


def _rollout(env, n=30, seed=123):
    acts = [np.full(12, 0.4 * np.sin(0.7 * i), dtype=np.float32) for i in range(n)]
    obs, _ = env.reset(seed=seed)
    seen = [obs.copy()]
    for a in acts:
        obs, r, term, trunc, info = env.step(a)
        seen.append(obs.copy())
    return np.asarray(seen)


def _f1_episode(env) -> bool:
    """本回合 F1 轴是否叠加（armature 乘性域 ≠ 基线即开）。"""
    jd = env._jdof
    return bool(np.max(np.abs(env.model.dof_armature[jd] / env._arm0[jd] - 1.0)) > 1e-9)


def test_f1p_default_matches_explicit_one():
    """缺省 1.0 = 显式 1.0 逐位同（恒开路径不耗额外 RNG）。"""
    pytest.importorskip("mujoco")
    e1 = _make_env()              # f1_p 缺省
    e2 = _make_env(f1_p=1.0)      # 显式恒开
    assert np.array_equal(_rollout(e1), _rollout(e2))


def test_f1p_zero_equals_axes_off():
    """f1_p=0 与三轴 None 逐位同（关时不抽 RNG，只回基线）。"""
    pytest.importorskip("mujoco")
    e1 = _make_env(f1_p=0.0)
    e2 = _make_env(f1_axes={"com": None, "armature": None, "frictionloss": None})
    assert np.array_equal(_rollout(e1), _rollout(e2))


def test_f1p_per_episode_and_deterministic():
    """0<p<1：开关序列同 seed 复现；episode 内参数不随 step 变化。"""
    pytest.importorskip("mujoco")
    e1 = _make_env(f1_p=0.5)
    e2 = _make_env(f1_p=0.5)
    seq1, seq2 = [], []
    for i in range(20):
        e1.reset(seed=1000 + i)
        e2.reset(seed=1000 + i)
        seq1.append(_f1_episode(e1))
        seq2.append(_f1_episode(e2))
    assert seq1 == seq2, "同 seed 开关序列须逐位复现"
    assert any(seq1) and not all(seq1), f"p=0.5 应出现两态，实为 {seq1}"

    # 开关只在 reset 生效：episode 内 armature 不变
    e1.reset(seed=123)
    before = e1.model.dof_armature[e1._jdof].copy()
    for i in range(10):
        e1.step(np.full(12, 0.3, dtype=np.float32))
    assert np.array_equal(e1.model.dof_armature[e1._jdof], before)


def test_f1p_probability_band():
    """p=0.5 / N=40：开关比例落在二项带内（非精确断言，只防恒开/恒关 bug）。"""
    pytest.importorskip("mujoco")
    env = _make_env(f1_p=0.5)
    n_on = 0
    for i in range(40):
        env.reset(seed=2000 + i)
        n_on += int(_f1_episode(env))
    assert 10 <= n_on <= 30, f"p=0.5 N=40 开关数 {n_on} 越出二项带 [10,30]"


def test_f1p_on_off_episodes_differ():
    """开/关回合的动力学参数与轨迹应可区分（开关真的改变本回合分布）。"""
    pytest.importorskip("mujoco")
    env = _make_env(f1_p=0.5)
    states = []
    for i in range(6):
        env.reset(seed=3000 + i)
        states.append((_f1_episode(env), env.model.dof_frictionloss[env._jdof].copy()))
    off_seen = [s[1] for s in states if not s[0]]
    on_seen = [s[1] for s in states if s[0]]
    assert off_seen and on_seen, f"6 回合未同时出现两态：{[s[0] for s in states]}"
    assert all(np.array_equal(s, env._fl0[env._jdof]) for s in off_seen)  # 关回合摩擦增量恒 0
