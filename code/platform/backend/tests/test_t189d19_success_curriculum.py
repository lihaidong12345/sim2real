"""票 189 刀 19（时域轴连动 success 判据课程化）· 单测。

覆盖契约：
  1. 缺省零变化——parse_reward/RewardWeights 默认 = 0.25 / 0.0 / 0.0；classify_terminal
     默认与显式 pass_rms=0.25 逐位同（既有 10s 口径不动）。
  2. classify_terminal pass_rms 参数——阈值收紧/放宽直接改变 success/drift 判决。
  3. next_success_pass 纯函数——success 收紧至 floor、fall/off_beam 放宽至 start、
     drift 不动作、anneal≤0 不动作、边界不越。
  4. parse_reward 守卫——start<pass 拒绝；anneal>0 无 start 拒绝；越界拒绝。
  5. mujoco 接线——阈=1.0 时 2s 撑满判 success 且恰 +R_SUCCESS（对照默认 drift），
     课程状态按回合推进；缺省关 = info 无新键。
  6. mujoco 缺省零变化——缺省与显式三零 200 步 obs/cmd/reward 逐位同（additive）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d19_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d19_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d19_defaults_zero_change(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["success_rms_pass"] == rw.TRACK_RMS_PASS == 0.25
    assert cfg["success_rms_pass_start"] == 0.0
    assert cfg["success_rms_pass_anneal"] == 0.0
    w = rw.RewardWeights()
    assert w.success_rms_pass == 0.25
    assert w.success_rms_pass_start == 0.0
    assert w.success_rms_pass_anneal == 0.0
    # 默认判决与显式 0.25 逐位同（既有口径零变化）
    for rms in (0.10, 0.2499, 0.25, 0.40):
        for steps in (100, rw.MAX_EP_STEPS):
            assert rw.classify_terminal(False, False, steps, rms) == \
                rw.classify_terminal(False, False, steps, rms, pass_rms=0.25)


def test_t189d19_classify_pass_rms(rw):
    # 0.30 在默认 0.25 口径下 drift，放宽到 0.35 后 success（刀 16 塌方的直接开关）
    assert rw.classify_terminal(False, False, 1500, 0.30) == "drift"
    assert rw.classify_terminal(False, False, 1500, 0.30, pass_rms=0.35) == "success"
    assert rw.classify_terminal(False, False, 1500, 0.36, pass_rms=0.35) == "drift"
    # fall/off_beam 优先于阈值；未撑满不判 success
    assert rw.classify_terminal(True, False, 1500, 0.10, pass_rms=0.35) == "fall"
    assert rw.classify_terminal(False, True, 1500, 0.10, pass_rms=0.35) == "off_beam"
    assert rw.classify_terminal(False, False, 1400, 0.10, pass_rms=0.35,
                                max_steps=1500) == "running"


def test_t189d19_next_success_pass(rw):
    # 成功收紧、跌倒/出梁放宽、drift 不动作
    assert rw.next_success_pass(0.45, "success", 0.30, 0.45, 0.05) == pytest.approx(0.40)
    assert rw.next_success_pass(0.45, "fall", 0.30, 0.45, 0.05) == pytest.approx(0.45)
    assert rw.next_success_pass(0.40, "fall", 0.30, 0.45, 0.05) == pytest.approx(0.45)
    assert rw.next_success_pass(0.40, "off_beam", 0.30, 0.45, 0.05) == pytest.approx(0.45)
    assert rw.next_success_pass(0.40, "drift", 0.30, 0.45, 0.05) == pytest.approx(0.40)
    # 边界不越：floor / start
    assert rw.next_success_pass(0.31, "success", 0.30, 0.45, 0.05) == pytest.approx(0.30)
    assert rw.next_success_pass(0.44, "fall", 0.30, 0.45, 0.05) == pytest.approx(0.45)
    # anneal≤0 = 零变化（默认路径）
    assert rw.next_success_pass(0.40, "success", 0.30, 0.45, 0.0) == pytest.approx(0.40)
    assert rw.next_success_pass(0.40, "fall", 0.30, 0.45, 0.0) == pytest.approx(0.40)


def test_t189d19_parse_guards(tc):
    ok = tc.parse_reward({"success_rms_pass": 0.35,
                          "success_rms_pass_start": 0.45,
                          "success_rms_pass_anneal": 0.01})
    assert ok["success_rms_pass"] == 0.35
    assert ok["success_rms_pass_start"] == 0.45
    assert ok["success_rms_pass_anneal"] == 0.01
    # 固定阈值模式（无课程）：pass 可单独改
    assert tc.parse_reward({"success_rms_pass": 0.35})["success_rms_pass"] == 0.35
    with pytest.raises(ValueError):  # 起点低于下限 = 反向课程
        tc.parse_reward({"success_rms_pass": 0.35, "success_rms_pass_start": 0.30})
    with pytest.raises(ValueError):  # 无起点时 anneal 无意义
        tc.parse_reward({"success_rms_pass_anneal": 0.01})
    with pytest.raises(ValueError):  # 越界
        tc.parse_reward({"success_rms_pass": 0.0})
    with pytest.raises(ValueError):
        tc.parse_reward({"success_rms_pass_start": 1.5})
    with pytest.raises(ValueError):
        tc.parse_reward({"success_rms_pass_anneal": 0.6})


def _run_episode(reward_cfg: dict) -> tuple:
    """2s 撑满回合（100 步=max_ep_steps 下限），零动作站姿 + 固定直行指令。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                              reward_cfg={"max_ep_steps": 100, **reward_cfg})
    env.reset(seed=11)
    env._cmd = np.asarray([0.5, 0.0, 0.0], dtype=np.float64)  # 直写指令（基类无 set_cmd）
    last = None
    for _ in range(100):
        obs, r, term, trunc, info = env.step(np.zeros(12))
        last = (float(r), term, trunc, dict(info))
        if term or trunc:
            break
    return env, last


def test_t189d19_mujoco_wiring():
    pytest.importorskip("mujoco")
    # 默认：2s 累计 RMS≈0.5 → drift，info 不带课程键（零变化）
    _env_a, (r_a, _t_a, _tr_a, info_a) = _run_episode({})
    assert info_a["terminal_result"] == "drift"
    assert "success_rms_pass" not in info_a
    # 阈=1.0：同一轨迹判 success，恰好 +R_SUCCESS（8.0）——终端奖励通路恢复的直接证据
    _env_b, (r_b, _t_b, _tr_b, info_b) = _run_episode({"success_rms_pass": 1.0})
    assert info_b["terminal_result"] == "success"
    assert r_b - r_a == pytest.approx(8.0)
    # 课程：起点 1.0 / 下限 0.9 / 步长 0.05 → 本回合按 1.0 判决，随后收紧到 0.95
    env_c, (_r_c, _t_c, _tr_c, info_c) = _run_episode(
        {"success_rms_pass": 0.9, "success_rms_pass_start": 1.0,
         "success_rms_pass_anneal": 0.05})
    assert info_c["terminal_result"] == "success"
    assert info_c["success_rms_pass"] == pytest.approx(1.0)
    assert env_c._succ_pass == pytest.approx(0.95)


def test_t189d19_default_zero_change_mujoco():
    """缺省与显式三零：200 步 obs/cmd/reward 逐位同 = additive 零变化。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(extra: dict):
        env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                                  reward_cfg={"cmd_resample_s": 5.0,
                                              "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                                              **extra})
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
    o1, c1, r1 = run({"success_rms_pass": 0.25, "success_rms_pass_start": 0.0,
                      "success_rms_pass_anneal": 0.0})
    assert np.array_equal(o0, o1)
    assert np.array_equal(c0, c1)
    assert np.array_equal(r0, r1)
