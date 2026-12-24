"""票 197（F1 补件三轴 · COM / armature / frictionloss）· 域随机化补件单测。

覆盖契约：
  1. parse_dr 七键面——前三轴缺省 None（关）= 既有配方 parse_dr(None/{}) 逐位零变化；
     显式开合法（com 带符号偏移 / armature 乘性 / frictionloss 绝对增量）、越界/倒置拒绝。
  2. 缺省零变化（mujoco）——新键缺省与显式 None 的 obs/奖励逐位同；旧四轴全开时新键
     缺省不改变 RNG 流（逐位同轨迹）。
  3. 三轴施加面（mujoco）——com 只动躯干 body_ipos、armature 只乘 12 关节 dof_armature、
     frictionloss 只加 12 关节 dof_frictionloss；逐 reset 恢复基线（关轴回名义）。
  4. 开轴轨迹分叉（物理量真生效，不只是数组被改）。

沿 test_t195_drx 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
DR_OFF4 = {"friction": None, "mass": None, "pd": None, "torque": None}


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t197_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t197_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


# ---- 1. parse_dr 七键面 ----

def test_dr_ext_defaults_off(tc):
    for cfg in (tc.parse_dr(None), tc.parse_dr({}), tc.parse_cfg({"dr": {}})["dr"]):
        assert cfg["com"] is None and cfg["armature"] is None and cfg["frictionloss"] is None
        # 旧四轴缺省不动（既有配方零变化）
        assert cfg["friction"] == (0.5, 1.25) and cfg["mass"] == (0.95, 1.05)
        assert cfg["pd"] == (0.9, 1.1) and cfg["torque"] == (0.85, 1.0)
    # 票 189 刀 21：键面 = 七组轴 + f1_p 开关（开关非扰动域，缺省 1.0 恒开）
    # 票 189 刀 37：键面再扩 mirror_p 开关（缺省 0.0 恒关不抽 = 既有路径零变化）
    # 票 189 刀 47：键面再扩 mirror_sched 课程退火 schedule（缺省 None = 零变化）
    assert set(tc.parse_dr(None)) == set(tc.DR_KEYS + ("f1_p", "mirror_p", "mirror_sched"))
    assert tc.parse_dr(None)["f1_p"] == 1.0
    assert tc.parse_dr(None)["mirror_p"] == 0.0
    assert tc.parse_dr(None)["mirror_sched"] is None


def test_dr_ext_explicit_ok(tc):
    cfg = tc.parse_dr({"friction": None, "mass": None, "pd": None, "torque": None,
                       "com": [-0.05, 0.05], "armature": [1.0, 1.05],
                       "frictionloss": [0.0, 0.3]})
    assert cfg["com"] == (-0.05, 0.05)          # 带符号偏移（上游 +U(±0.05 m) 同量级）
    assert cfg["armature"] == (1.0, 1.05)       # 乘性（上游 ×U(1.0,1.05)）
    assert cfg["frictionloss"] == (0.0, 0.3)    # 绝对增量（B2 基线 0）
    # 边界值合法
    edge = tc.parse_dr({"com": [-0.2, 0.2], "armature": [0.5, 2.0],
                        "frictionloss": [0.0, 2.0]})
    assert edge["com"] == (-0.2, 0.2) and edge["armature"] == (0.5, 2.0)


def test_dr_ext_rejects(tc):
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"com": [0.25, 0.25]})          # 超 ±20cm 上限
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"armature": [0.4, 1.0]})       # 低于 0.5×
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"frictionloss": [-0.1, 0.1]})  # 增量不许为负
    with pytest.raises(ValueError, match="区间倒置"):
        tc.parse_dr({"com": [0.1, -0.1]})
    with pytest.raises(ValueError, match="未知组"):
        tc.parse_dr({"drift": [0.0, 0.1]})          # 未知键仍拒绝


# ---- 2~4. 环境面（mujoco） ----

def _make_env(dr_extra=None, core=None, seed=11):
    ev = _load("env_velocity")
    dr = dict(DR_OFF4 if core is None else core)
    dr.update(dr_extra or {})
    return ev.VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                                  dr_cfg=dr)


def _rollout(env, n=30):
    acts = [np.full(12, 0.4 * np.sin(0.7 * i), dtype=np.float32) for i in range(n)]
    obs, _ = env.reset(seed=123)
    seen = [obs.copy()]
    for a in acts:
        obs, r, term, trunc, info = env.step(a)
        seen.append(obs.copy())
    return np.asarray(seen)


def test_env_zero_change_contract():
    pytest.importorskip("mujoco")
    e1 = _make_env()                                        # 新键缺省
    e2 = _make_env({"com": None, "armature": None, "frictionloss": None})  # 显式关
    assert np.array_equal(_rollout(e1), _rollout(e2))


def test_env_old_dr_stream_unchanged():
    """旧四轴全开时，新三键缺省不得改变 RNG 流（新增抽取必须只在开轴时发生）。"""
    pytest.importorskip("mujoco")
    core = {"friction": (0.5, 1.25), "mass": (0.95, 1.05),
            "pd": (0.9, 1.1), "torque": (0.85, 1.0)}
    e1 = _make_env(core=core)
    e2 = _make_env({"com": None, "armature": None, "frictionloss": None}, core=core)
    assert np.array_equal(_rollout(e1), _rollout(e2))


def test_com_offset_only_torso_and_restored():
    pytest.importorskip("mujoco")
    env = _make_env({"com": [0.05, 0.05]})  # 恒定偏移便于逐位断言
    env.reset(seed=123)
    bid = env._base_bid
    assert np.allclose(env.model.body_ipos[bid], env._ipos0[bid] + 0.05)
    other = np.ones(env.model.nbody, dtype=bool)
    other[bid] = False
    assert np.array_equal(env.model.body_ipos[other], env._ipos0[other])  # 非躯干体不动
    env._dr["com"] = None                   # 关轴 → 下个 reset 恢复基线
    env.reset(seed=123)
    assert np.array_equal(env.model.body_ipos, env._ipos0)


def test_armature_multiplied_on_joint_dofs_only():
    pytest.importorskip("mujoco")
    env = _make_env({"armature": [1.05, 1.05]})
    env.reset(seed=123)
    jd = env._jdof
    assert len(jd) == 12
    assert np.allclose(env.model.dof_armature[jd], env._arm0[jd] * 1.05)
    assert float(env._arm0[jd].min()) > 0.0     # B2 基线非零（官方 armature=0.1）——乘性情性轴有效
    free = np.ones(env.model.nv, dtype=bool)
    free[jd] = False
    assert np.array_equal(env.model.dof_armature[free], env._arm0[free])  # 浮动基 6 DOF 不动
    env._dr["armature"] = None
    env.reset(seed=123)
    assert np.array_equal(env.model.dof_armature, env._arm0)


def test_frictionloss_added_on_joint_dofs_only():
    pytest.importorskip("mujoco")
    env = _make_env({"frictionloss": [0.3, 0.3]})
    env.reset(seed=123)
    jd = env._jdof
    assert np.allclose(env.model.dof_frictionloss[jd], env._fl0[jd] + 0.3)
    free = np.ones(env.model.nv, dtype=bool)
    free[jd] = False
    assert np.array_equal(env.model.dof_frictionloss[free], env._fl0[free])
    env._dr["frictionloss"] = None
    env.reset(seed=123)
    assert np.array_equal(env.model.dof_frictionloss, env._fl0)


def test_ext_axes_diverge_trajectory():
    pytest.importorskip("mujoco")
    o0 = _rollout(_make_env())
    for axis, band in (("com", [0.05, 0.05]), ("armature", [1.05, 1.05]),
                       ("frictionloss", [0.3, 0.3])):
        o = _rollout(_make_env({axis: band}))
        assert not np.array_equal(o[-1], o0[-1]), f"{axis} 轴未改变状态演化"
