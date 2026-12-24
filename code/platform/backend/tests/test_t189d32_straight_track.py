"""票 189 刀 32（奖励面收入轴延伸·走廊跟踪奖励）· 段末跟踪质量分档奖 单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝；带常量在场。
  2. 纯函数分档——均值 ≤band1 顶档 +w·1.0 / ≤band2 中档 +w·0.5 / 否则 0（正向
     稀疏档零罚项）；权重 0 / err_n=0 → 0。
  3. env 段末入账（mujoco，账本注入法定时）——paired 双 env（base / +w_straight_track）
     同 seed 同动作：cmd/obs 逐位同（RNG 流零漂移）；缩短段到 5 笔账、注入顶档均值
     账本 → 到期步奖励差 == w·1.0 逐位。
  4. paired 全程守卫——零动作域逐段到期：奖励差 == 离线复算 straight_track_reward
     （真实账本；零动作域均值>band2 → 差 0 亦须逐位吻合），非到期步零差。
  5. 缺省零变化——刀 27 基座域（straight p=0.5）下 w_straight_track=0.0 显式与
     缺省（键缺席）逐位同（cmd/obs/reward）。
  6. 场景 reset 清零（mujoco，SceneVelocityEnv）——段活跃时场景 reset 后
     _straight_until/_straight_state/_seg_track_pay 全清（刀 30 泄漏修复同族补齐）。

沿 test_t189d30 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d32_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d32_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


class _W:
    """纯函数 cfg 桩（只暴露 w_straight_track）。"""

    def __init__(self, w: float):
        self.w_straight_track = float(w)


def test_t189d32_defaults_limits_and_bands(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["w_straight_track"] == 0.0
    assert tc.parse_reward({"w_straight_track": 1.0})["w_straight_track"] == 1.0
    with pytest.raises(ValueError):
        tc.parse_reward({"w_straight_track": 5.1})
    with pytest.raises(ValueError):
        tc.parse_reward({"w_straight_track": -0.1})
    # 带常量在场且有序（拍板值=calib_d32 前置暂定；calib 后冻结）
    b1, b2 = rw.STRAIGHT_TRACK_BANDS
    assert 0.0 < b1 < b2, rw.STRAIGHT_TRACK_BANDS


def test_t189d32_tier_pure_function(rw):
    b1, b2 = rw.STRAIGHT_TRACK_BANDS
    # 顶档/中档/零档（均值=和/笔数）
    assert rw.straight_track_reward(b1 * 10, 10, _W(1.0)) == pytest.approx(1.0)
    assert rw.straight_track_reward((b1 + b2) * 5, 10, _W(1.0)) == pytest.approx(0.5)
    assert rw.straight_track_reward((b2 + 0.01) * 10, 10, _W(1.0)) == 0.0
    # 零变化门：权重 0 / 空账本
    assert rw.straight_track_reward(0.0, 10, _W(0.0)) == 0.0
    assert rw.straight_track_reward(0.0, 0, _W(1.0)) == 0.0
    # 权重线性缩放
    assert rw.straight_track_reward(b1 * 10, 10, _W(2.0)) == pytest.approx(2.0)


def _env(extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    base = {"cmd_resample_s": 0.5, "cmd_nonzero_probs": [0.9, 0.25, 0.5],
            "cmd_straight_seg_p": 1.0, "max_ep_steps": 3000}
    base.update(extra)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=base)
    env.reset(seed=seed)
    return env


def test_t189d32_payout_top_tier_injected(rw):
    """账本注入法（定时确定性）：paired 双 env cmd/obs 逐位同；段缩短至 5 笔账后
    注入顶档均值（band1/2 ≤ band1）→ 到期步奖励差 == w·1.0 逐位；到期后段状态
    +待付额清零。"""
    pytest.importorskip("mujoco")
    w0 = 1.0
    b1, _ = rw.STRAIGHT_TRACK_BANDS
    env0 = _env({"w_straight_track": 0.0})
    env1 = _env({"w_straight_track": w0})
    for e in (env0, env1):
        e._cmd_next = 0
    o0, o1 = env0.step(np.zeros(12)), env1.step(np.zeros(12))
    assert env1._straight_until is not None, "p=1.0 首个重采样事件应开启直行段"
    assert np.array_equal(o0[0], o1[0])
    # 缩短本段：4 步后到期（打开步已计 1 笔 → 到期时账本 5 笔）
    env0._straight_until = env0._steps + 4
    env1._straight_until = env1._steps + 4
    while env1._steps < env1._straight_until:
        o0, o1 = env0.step(np.zeros(12)), env1.step(np.zeros(12))
        assert np.array_equal(o0[0], o1[0]), "配对 obs 漂移（RNG 面污染）"
        assert o1[1] - o0[1] == 0.0, "到期前奖励差须为 0"
    sx, sy, syaw, paid, _es, en = env1._straight_state
    assert en >= 4, f"到期前账本应 ≥4 笔（实际 {en}）"
    env1._straight_state = (sx, sy, syaw, paid, (b1 / 2.0) * en, en)  # 注入顶档均值
    r0 = env0.step(np.zeros(12))[1]
    r1 = env1.step(np.zeros(12))[1]
    assert r1 - r0 == pytest.approx(w0 * 1.0), f"到期步差 {r1 - r0} ≠ 顶档 {w0}"
    assert env1._straight_until is None and env1._straight_state is None \
        and env1._seg_track_pay == 0.0, "到期入账后段状态+待付额应清零"


def test_t189d32_payout_paired_full_guard(rw):
    """paired 全程守卫：非到期步零差；逐段到期步奖励差 == 离线复算段末质量档
    （真实账本；零动作域均值>band2 → 差 0 亦须逐位吻合）。"""
    pytest.importorskip("mujoco")
    w0 = 1.0
    env0 = _env({"w_straight_track": 0.0})
    env1 = _env({"w_straight_track": w0})
    n_exp = 0
    for _ in range(3600):
        led_prev = env1._straight_state
        o0 = env0.step(np.zeros(12))
        o1 = env1.step(np.zeros(12))
        assert np.array_equal(np.asarray(o0[4]["cmd"], dtype=float),
                              np.asarray(o1[4]["cmd"], dtype=float)), "配对 cmd 漂移"
        assert np.array_equal(o0[0], o1[0]), "配对 obs 漂移"
        d = o1[1] - o0[1]
        if env1._straight_until is None and led_prev is not None:
            err_sum, err_n = led_prev[4], led_prev[5]
            expect = rw.straight_track_reward(err_sum, err_n, _W(w0))
            assert err_n > 0
            assert d == pytest.approx(expect), (d, expect, err_sum, err_n)
            n_exp += 1
        else:
            assert d == 0.0, f"非到期步奖励差 {d}（面污染）"
        if o0[2] or o0[3]:
            env0.reset()
            env1.reset()
    assert n_exp >= 2, f"3600 步窗口应到期 ≥2 段（实际 {n_exp}）"


def test_t189d32_default_zero_change():
    """刀 27 基座域（straight p=0.5）下：w_straight_track=0.0 显式与缺省逐位同
    （cmd/obs/reward——0 = 短路，RNG 流零漂移）。"""
    pytest.importorskip("mujoco")
    base = {"cmd_straight_seg_p": 0.5, "cmd_resample_s": 0.5, "max_ep_steps": 3000}

    def run(extra: dict):
        env = _env({**base, **extra})
        cmds, obss, rews = [], [], []
        seen_seg = False
        for _ in range(500):
            obs, r, term, trunc, inf = env.step(np.zeros(12))
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            obss.append(obs.copy())
            rews.append(float(r))
            seen_seg = seen_seg or env._straight_until is not None
            if term or trunc:
                env.reset()
        assert seen_seg
        return np.asarray(cmds), np.asarray(obss), np.asarray(rews)

    c0, o0, r0 = run({})
    c1, o1, r1 = run({"w_straight_track": 0.0})
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
    assert np.array_equal(r0, r1)


def test_t189d32_scene_reset_clears_pay():
    """场景 reset 清零补齐（刀 30 泄漏修复同族）：SceneVelocityEnv 直行段活跃时
    reset 后 _straight_until/_straight_state/_seg_track_pay 全清。"""
    pytest.importorskip("mujoco")
    from env_scene import SceneVelocityEnv
    env = SceneVelocityEnv(robot="b2", scene="hautefort_scan",
                           reward_cfg={"cmd_resample_s": 5.0,
                                       "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                                       "cmd_straight_seg_p": 1.0,
                                       "w_straight_track": 1.0,
                                       "max_ep_steps": 3000},
                           seed=11)
    env.reset(seed=11)
    env._cmd_next = 0
    env.step(np.zeros(12))
    assert env._straight_until is not None, "前置：场景 env 重采样事件应开启直行段"
    env._seg_track_pay = 3.0  # 人为置付额，验证 reset 清零
    env.reset(seed=12)
    assert env._straight_until is None and env._straight_state is None \
        and env._seg_track_pay == 0.0, "场景 reset 应清段状态+待付额（泄漏修复同族）"
