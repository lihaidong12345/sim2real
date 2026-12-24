"""票 195（域扰动敏感性+评估方差 · 推荐位）· 部署现实轴单测。

覆盖契约：
  1. train_cfg.parse_drx——缺省双 0（既有路径零变化）、显式值合法、未知键/越界/
     非整数延迟/bool 拒绝。
  2. DR_LIMITS 放宽（mass/pd ±50% OOD 压力带）——新带合法、越出仍拒绝、既有默认不变。
  3. 缺省零变化（mujoco）——drx_cfg=None 与显式双 0 的 obs/reward 逐位同。
  4. 延迟缓冲语义——delay=2 缓冲开局零填充、append 后 [0] = 恰 2 步前动作；
     delay>0 轨迹与 delay=0 分叉。
  5. IMU 加噪——同 seed 复现（逐位）、σ=0 与 σ>0 的 gyro 段分叉且其余段不动。

沿 test_t189d13_act_l2 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t195_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t195_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


# ---- 1. parse_drx ----

def test_drx_defaults_zero(tc):
    cfg = tc.parse_drx(None)
    assert cfg == {"act_delay_steps": 0, "imu_gyro_sigma": 0.0}


def test_drx_explicit_ok(tc):
    cfg = tc.parse_drx({"act_delay_steps": 2, "imu_gyro_sigma": 0.3})
    assert cfg["act_delay_steps"] == 2 and isinstance(cfg["act_delay_steps"], int)
    assert cfg["imu_gyro_sigma"] == 0.3
    assert tc.parse_drx({}) == {"act_delay_steps": 0, "imu_gyro_sigma": 0.0}  # 缺键沿缺省


def test_drx_rejects(tc):
    with pytest.raises(ValueError):
        tc.parse_drx({"nope": 1})                       # 未知键
    with pytest.raises(ValueError):
        tc.parse_drx({"act_delay_steps": -1})           # 负延迟
    with pytest.raises(ValueError):
        tc.parse_drx({"act_delay_steps": 11})           # 越上限
    with pytest.raises(ValueError):
        tc.parse_drx({"act_delay_steps": 0.5})          # 非整数步
    with pytest.raises(ValueError):
        tc.parse_drx({"act_delay_steps": True})         # bool 拒绝
    with pytest.raises(ValueError):
        tc.parse_drx({"imu_gyro_sigma": -0.1})          # 负 σ
    with pytest.raises(ValueError):
        tc.parse_drx({"imu_gyro_sigma": 2.1})           # 越上限
    with pytest.raises(ValueError):
        tc.parse_drx("x")                               # 非对象


# ---- 2. DR_LIMITS 放宽 ----

def test_dr_limits_widened_mass_pd(tc):
    assert tc.parse_dr({"friction": None, "mass": [0.5, 1.5], "pd": [0.5, 1.5],
                        "torque": None})["mass"] == (0.5, 1.5)
    assert tc.parse_dr({"friction": None, "mass": [0.5, 1.5], "pd": [0.5, 1.5],
                        "torque": None})["pd"] == (0.5, 1.5)


def test_dr_limits_still_reject_outside(tc):
    with pytest.raises(ValueError):
        tc.parse_dr({"mass": [0.4, 1.5]})
    with pytest.raises(ValueError):
        tc.parse_dr({"pd": [1.6, 1.6]})


def test_dr_nominal_defaults_unchanged(tc):
    cfg = tc.parse_dr(None)
    assert cfg["mass"] == (0.95, 1.05) and cfg["pd"] == (0.9, 1.1)
    assert cfg["friction"] == (0.5, 1.25) and cfg["torque"] == (0.85, 1.0)


# ---- 3~5. mujoco 环境面 ----

def _make_env(drx=None, seed=11):
    ev = _load("env_velocity")
    return ev.VelocityTrackingEnv(
        robot="b2", seed=seed, feature_probs={"flat": 1.0},
        dr_cfg={"friction": None, "mass": None, "pd": None, "torque": None},
        drx_cfg=drx)


def _rollout(env, n=30):
    acts = [np.full(12, 0.4 * np.sin(0.7 * i), dtype=np.float32) for i in range(n)]
    obs, _ = env.reset(seed=123)
    seen = [obs.copy()]
    for a in acts:
        obs, r, term, trunc, info = env.step(a)
        seen.append(obs.copy())
    return np.asarray(seen), np.asarray([env.data.qpos[7:].copy() for _ in range(1)])


def test_env_zero_change_contract():
    pytest.importorskip("mujoco")
    e1 = _make_env(drx=None)
    e2 = _make_env(drx={"act_delay_steps": 0, "imu_gyro_sigma": 0.0})
    o1, _ = _rollout(e1)
    o2, _ = _rollout(e2)
    assert np.array_equal(o1, o2)


def test_act_delay_buffer_semantics():
    pytest.importorskip("mujoco")
    env = _make_env(drx={"act_delay_steps": 2})
    env.reset(seed=123)
    assert env._act_buf is not None and len(env._act_buf) == 3  # maxlen = delay+1
    assert all(np.array_equal(b, np.zeros(12)) for b in env._act_buf)  # 开局零填充
    a1, a2, a3 = np.full(12, 0.1), np.full(12, 0.2), np.full(12, 0.3)
    env._act_buf.append(a1); assert np.array_equal(env._act_buf[0], np.zeros(12))  # t=1 执行零
    env._act_buf.append(a2); assert np.array_equal(env._act_buf[0], np.zeros(12))  # t=2 执行零
    env._act_buf.append(a3); assert np.array_equal(env._act_buf[0], a1)  # t=3 执行恰 2 步前 a1


def test_act_delay_diverges_trajectory():
    pytest.importorskip("mujoco")
    e0 = _make_env(drx=None)
    e2 = _make_env(drx={"act_delay_steps": 2})
    o0, _ = _rollout(e0)
    o2, _ = _rollout(e2)
    assert o0.shape == o2.shape
    assert not np.array_equal(o0, o2)  # 延迟轴生效（开局零动作排队语义）


def test_imu_noise_reproducible_and_localized():
    pytest.importorskip("mujoco")
    en = _make_env(drx={"imu_gyro_sigma": 0.3})
    ez = _make_env(drx=None)
    on, _ = _rollout(en)
    on2, _ = _rollout(en)          # 同 seed 同 σ → 逐位复现
    assert np.array_equal(on, on2)
    oz, _ = _rollout(ez)
    assert not np.array_equal(on[:, 3:6], oz[:, 3:6])   # gyro 段分叉
    assert np.array_equal(on[:, 0:3], oz[:, 0:3])       # 重力投影段不动
    # σ 加噪只进 obs 读数面：状态演化（q/dq/last_act 段）不受影响（无后续 RNG 消费进状态）
    assert np.array_equal(on[:, 6:], oz[:, 6:])
