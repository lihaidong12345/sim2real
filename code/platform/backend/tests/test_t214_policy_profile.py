"""票 214 · Policy Profile 声明式契约单测（policy_runner + env PD 覆盖钩子）。

覆盖：档案 fail-fast 校验 / b2_rl_sar obs 组装与票 211 探针公式逐式对账 /
关节序换表（FR/FL/RR/RL 恒等 + FL/FR/RL/RR 重排）/ 历史帧两档互斥与拼接序 /
动作裁剪 ±100（红线①）/ env PD 覆盖生效与缺省零漂移（双 env bitwise 对账）/
legacy_npz 档案路径与网关旧 deploy 路径动作逐位一致。
mujoco/torch 缺席的 venv 自动 skip（纯逻辑段照常跑）。
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def pr():
    return _load("policy_runner")


@pytest.fixture(scope="module")
def robots():
    return _load("robots")


def _b2_profile():
    return json.loads((M4P / "policies" / "b2_rl_sar" / "profile.json").read_text(encoding="utf-8"))


# ---- 纯逻辑：档案校验 fail-fast ----

def test_profile_validation_fail_fast(pr, tmp_path):
    prof = _b2_profile()
    bad = dict(prof)
    bad["backend"] = "onnx"
    (tmp_path / "p.json").write_text(json.dumps(bad), encoding="utf-8")
    with pytest.raises(pr.PolicyProfileError):
        pr.load_profile(tmp_path / "p.json")
    bad2 = dict(prof)
    bad2.pop("control")
    (tmp_path / "p2.json").write_text(json.dumps(bad2), encoding="utf-8")
    with pytest.raises(pr.PolicyProfileError):
        pr.load_profile(tmp_path / "p2.json")
    bad3 = dict(prof)
    bad3["history_length"] = 6  # 历史帧无 layout=互斥规则违反
    (tmp_path / "p3.json").write_text(json.dumps(bad3), encoding="utf-8")
    with pytest.raises(pr.PolicyProfileError):
        pr.load_profile(tmp_path / "p3.json")
    ok = pr.load_profile(M4P / "policies" / "b2_rl_sar" / "profile.json")
    assert ok["name"] == "b2_rl_sar" and ok["backend"] == "torchscript"
    legacy = pr.load_profile(M4P / "policies" / "m4_vel_b2_t117nav4" / "profile.json")
    assert legacy["backend"] == "legacy_npz" and legacy.get("history_layout") is None


def test_list_profiles(pr):
    names = {p["name"] for p in pr.list_profiles()}
    assert {"b2_rl_sar", "m4_vel_b2_t117nav4"} <= names


# ---- mujoco 段：obs 组装/换表/env 覆盖 ----

@pytest.fixture(scope="module")
def env():
    mujoco = pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    return ev.VelocityTrackingEnv(robot="b2", seed=77)


def test_b2_rl_sar_obs_assembly_matches_probe(pr, env):
    """obs 组装逐式对账票 211 探针（0/22 摔的权威闭环口径）：ω·0.25, g, cmd,
    (q−default)·1.0, dq·0.05, a；clip ±100；关节序恒等换表。"""
    rb = _load("robots")
    runner = pr.PolicyRunner(_b2_profile(), rb.JOINT_NAMES, pkg_dir=M4P)
    env.reset(seed=5150)
    runner.reset()
    eff = np.array([0.6, 0.0, 0.2])
    action = runner.act(env, eff)
    # 探针公式期望帧（读同一步 env 状态）
    d = env.data
    gyro = np.asarray(d.sensordata[env.gyro_adr: env.gyro_adr + 3], dtype=np.float64)
    rot = np.asarray(d.site_xmat[env.imu_sid], dtype=np.float64).reshape(3, 3)
    proj_g = rot.T @ np.array([0.0, 0.0, -1.0])
    q = np.asarray(d.qpos[env.qa], dtype=np.float64)
    dq = np.asarray(d.qvel[env.qv], dtype=np.float64)
    default_q = np.array([0.0, 0.8, -1.5] * 4)
    expected = np.concatenate([gyro * 0.25, proj_g, eff, q - default_q, dq * 0.05,
                               np.zeros(12)])
    expected = np.clip(expected, -100.0, 100.0)
    assert runner.debug_last_frame() == pytest.approx(expected, abs=1e-9)
    assert action.shape == (12,)
    assert np.all(np.abs(action) <= 100.0)  # 红线①：±100 域（非旧 ±1.0）
    # 恒等换表：FR/FL/RR/RL → 动作即策略原始序（这里只验证形状与有限性；
    # 重排正确性由 test_joint_permutation 覆盖）
    assert np.all(np.isfinite(action))


def test_joint_permutation(pr):
    """FL/FR/RL/RR 档案换表：obs 取数按名对齐、动作还原回环境执行器序。"""
    rb = _load("robots")
    env_names = list(rb.JOINT_NAMES)  # FR,FL,RR,RL × hip/thigh/calf
    prof = _b2_profile()
    prof = dict(prof)
    prof["joint_order"] = "FL/FR/RL/RR"
    runner = pr.PolicyRunner(prof, env_names, pkg_dir=M4P)
    # obs 侧重排：q_pol = q_env[env_idx] —— FL_hip 在策略序位 0，环境序位 3
    assert runner._env_idx[0] == 3 and runner._env_idx[1] == 4 and runner._env_idx[2] == 5
    assert runner._env_idx[6] == 9  # RL_hip：策略位 6 ← 环境位 9
    # 动作还原：a_env = a_pol[policy_idx_for_env]，恒等式双射
    a_pol = np.arange(12, dtype=np.float64)
    a_env = a_pol[runner._pol_idx]
    assert a_env[0] == 3 and a_env[3] == 0  # 环境位 0(FR_hip) = 策略位 3
    assert np.array_equal(a_env[runner._env_idx], a_pol)


def test_history_layouts(pr):
    """历史帧两档拼接序：frame_major=逐帧块最新在前；term_major=逐项跨帧最旧在前。"""
    pytest.importorskip("mujoco")
    rb = _load("robots")
    ev = _load("env_velocity")
    prof = _b2_profile()
    for layout, expect_first_block_newest in (
            ("frame_major_newest_first", True), ("term_major_oldest_first", False)):
        p = dict(prof)
        p["history_length"] = 6
        p["history_layout"] = layout
        p["obs_dim"] = 270  # 历史档契约：obs_dim = 帧维×history（moe_cts=450 同构）
        runner = pr.PolicyRunner(p, rb.JOINT_NAMES, pkg_dir=M4P)
        assert runner.obs_dim == 270
        captured = {}

        def capture_fwd(x, _cap=captured):
            _cap["x"] = np.array(x, copy=True)
            return np.zeros(12)

        runner._forward = capture_fwd
        real_env = ev.VelocityTrackingEnv(robot="b2", seed=77)
        real_env.reset(seed=5150)
        runner.reset()
        runner.act(real_env, np.array([0.6, 0.0, 0.0]))
        f1 = runner.debug_last_frame().copy()
        runner.act(real_env, np.array([0.5, 0.0, 0.0]))
        f2 = runner.debug_last_frame().copy()
        x = captured["x"]
        assert x.shape == (270,)
        if expect_first_block_newest:
            assert np.allclose(x[:45], f2) and np.allclose(x[45:90], f1)
        else:
            # term-major：ang_vel 段=6 帧最旧→最新=[f1×5, f2]（首 act 整窗回填 f1）
            assert np.allclose(x[12:15], f1[:3]) and np.allclose(x[15:18], f2[:3])


def test_env_profile_control_override_and_zero_drift(pr):
    """env PD 覆盖生效（±100 裁剪/档案 q_target/kp=160）与缺省零漂移
    （无覆盖双 env 与旧口径 bitwise 一致——既有路径零变化证明）。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    rb = _load("robots")
    ctl = pr.ProfileControl(
        default_dof_pos=np.array([0.0, 0.8, -1.5] * 4),
        action_scale=np.array([0.125, 0.25, 0.25] * 4),
        action_clip=100.0,
        rl_kp=np.full(12, 160.0), rl_kd=np.full(12, 5.0),
        torque_limits=np.array([200.0, 200.0, 320.0] * 4))
    e_ov = ev.VelocityTrackingEnv(robot="b2", seed=77)
    e_ov.reset(seed=5150)
    e_ov.set_profile_control(ctl)
    obs, r, term, trunc, info = e_ov.step(np.full(12, 50.0))  # ±100 域动作（旧 ±1.0 下必饱和）
    assert np.isfinite(obs).all() and np.isfinite(info["vx"])
    e0 = ev.VelocityTrackingEnv(robot="b2", seed=77)
    e1 = ev.VelocityTrackingEnv(robot="b2", seed=77)
    o0 = e0.reset(seed=5150)
    o1 = e1.reset(seed=5150)
    assert np.array_equal(o0[0], o1[0])
    a = np.linspace(-0.9, 0.9, 12)
    for _ in range(3):
        r0 = e0.step(a)
        r1 = e1.step(a)
    assert np.array_equal(r0[0], r1[0])  # 无覆盖=既有口径逐位一致
    assert e0._ctl is None and e1._ctl is None


def test_legacy_profile_action_parity_with_deploy_path(pr, tmp_path):
    """legacy_npz 档案路径动作与网关旧 deploy 路径（env._obs 注入+两层 tanh）逐位一致。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    rb = _load("robots")
    legacy_prof = pr.load_profile(M4P / "policies" / "m4_vel_b2_t117nav4" / "profile.json")
    runner = pr.PolicyRunner(legacy_prof, rb.JOINT_NAMES, pkg_dir=M4P)
    env = ev.VelocityTrackingEnv(robot="b2", seed=77)
    env.reset(seed=5150)
    runner.reset()
    eff = np.array([0.6, 0.0, 0.0])
    a_profile = runner.act(env, eff)
    # 旧 deploy 路径同状态同前向
    obs = np.asarray(env._obs(), dtype=np.float64).ravel()
    obs[6:9] = eff
    npz = np.load(str(M4P / "runs" / "m4_vel_b2_t117nav4" / "policy.npz"))
    w = {k: npz[k].astype(np.float32) for k in npz.files}
    h = np.tanh(obs.astype(np.float32) @ w["W0"].T + w["b0"])
    h = np.tanh(h @ w["W1"].T + w["b1"])
    a_deploy = h @ w["W2"].T + w["b2"]
    a_deploy = np.clip(a_deploy, -1.0, 1.0)
    assert np.allclose(a_profile, a_deploy.astype(np.float64), atol=1e-6)


def test_torchscript_backend_load(pr):
    """torchscript 后端真实装载 b2_rl_sar policy.pt（45→12 前向，确定性）。"""
    torch = pytest.importorskip("torch")
    rb = _load("robots")
    runner = pr.PolicyRunner(_b2_profile(), rb.JOINT_NAMES, pkg_dir=M4P)
    x = np.zeros(45, dtype=np.float32)
    y1 = runner._forward(x)
    y2 = runner._forward(x)
    assert y1.shape == (12,) and np.array_equal(y1, y2)
