"""票 189 刀 30（G7/G8 运动面·回线/环线专项）· 弧线段结构注入 单测。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. env 段生命周期（mujoco）——p=1.0 重采样事件开启弧线段：cmd 形状
     [vx∈(0.2,0.4),0,±wyaw∈(0.4,0.6)]、_arc_until 置段屏蔽普通重采样（段内 cmd
     恒定）、到期解除接普通节奏、reset 清段。
  3. 链序优先级（mujoco）——straight p=1.0 + arc p=1.0 时先直行段（straight 优先
     =保刀 27 耐力收入面不动）；straight p=0 + arc p=1.0 时弧线段开启。
  4. 缺省零变化——base 直行段域（p=0.5）下 cmd_arc_seg_p=0.0 显式与缺省逐位同
     （cmd/obs/reward 序列，RNG 流零漂移——p=0 短路零抽取）。
  5. 场景 reset 段状态清零补齐（mujoco，SceneVelocityEnv）——直行/弧线段活跃时
     场景 reset 后 _straight_until/_straight_state/_arc_until 全 None（刀 30 场景
     路径泄漏修复：基类 reset 有、场景 reset 漏补=票 194 同族）。

沿 test_t189d27 同式（importlib 按文件路径装载；mujoco 项 base 跳过）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d30_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d30_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d30_defaults_and_limits(tc, rw):
    cfg = tc.parse_reward(None)
    assert cfg["cmd_arc_seg_p"] == 0.0
    assert tc.parse_reward({"cmd_arc_seg_p": 0.5})["cmd_arc_seg_p"] == 0.5
    assert tc.parse_reward({"cmd_arc_seg_p": 1.0})["cmd_arc_seg_p"] == 1.0
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_arc_seg_p": 1.1})
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_arc_seg_p": -0.1})
    # 带常量复用系谱带（刀 6 起步弧线 vx 带 / 刀 10 枢转 wyaw 带）
    assert rw.ARC_SEG_S == (15.0, 25.0)
    assert rw.ARC_SEG_VX == (0.2, 0.4)
    assert rw.ARC_SEG_WYAW == (0.4, 0.6)


def _env(extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    base = {"cmd_resample_s": 5.0, "cmd_nonzero_probs": [0.9, 0.25, 0.5]}
    base.update(extra)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=base)
    env.reset(seed=seed)
    return env


def test_t189d30_arc_seg_lifecycle():
    """p=1.0：重采样事件开启弧线段——cmd 形状/段内屏蔽重采样/到期解除/reset 清段。
    （_steps 在链判定后自增：_cmd_next=0 使首步即进重采样分支。）"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_straight_seg_p": 0.0, "cmd_start_struct_p": 0.0,
                "cmd_arc_seg_p": 1.0})
    env._cmd_next = 0
    env.step(np.zeros(12))
    assert env._arc_until is not None, "重采样事件应以 p=1.0 开启弧线段"
    vx, vy, wy = (float(v) for v in env._cmd)
    assert 0.2 <= vx <= 0.4 and vy == 0.0 and 0.4 <= abs(wy) <= 0.6, \
        f"弧线段 cmd 应在 ARC_SEG_VX/WYAW 带内: {env._cmd}"
    # 段活动期屏蔽普通重采样：cmd 恒定（零动作策略下段未到期不改令）
    cmd0 = env._cmd.copy()
    until = env._arc_until
    for _ in range(min(until - env._steps - 1, 30)):
        env.step(np.zeros(12))
        assert env._arc_until == until and np.array_equal(env._cmd, cmd0)
    # 到期解除（步进口径）→ 接普通节奏（_cmd_next 前移、段字段 None）
    env._steps = until
    env.step(np.zeros(12))
    assert env._arc_until is None
    assert env._cmd_next > env._steps
    # reset 清段
    env._arc_until = 10**9
    env.reset(seed=11)
    assert env._arc_until is None


def test_t189d30_chain_priority_straight_first():
    """链序优先级：straight 与 arc 同时 p=1.0 → 直行段开启（straight 优先）；仅 arc
    p=1.0（straight p=0 短路零抽取）→ 弧线段开启。"""
    pytest.importorskip("mujoco")
    env = _env({"cmd_straight_seg_p": 1.0, "cmd_arc_seg_p": 1.0,
                "cmd_start_struct_p": 0.0})
    env._cmd_next = 0
    env.step(np.zeros(12))
    assert env._straight_until is not None and env._arc_until is None, \
        "straight 优先于 arc（保刀 27 耐力收入面）"

    env2 = _env({"cmd_straight_seg_p": 0.0, "cmd_arc_seg_p": 1.0,
                 "cmd_start_struct_p": 0.0}, seed=12)
    env2._cmd_next = 0
    env2.step(np.zeros(12))
    assert env2._arc_until is not None and env2._straight_until is None


def test_t189d30_default_rng_zero_drift_with_base_straight():
    """刀 27 基座域（straight p=0.5）下：cmd_arc_seg_p=0.0 显式与缺省（键缺席）
    逐位同（cmd/obs/reward 序列）——p=0 短路零抽取，RNG 流零漂移。"""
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
            seen_seg = seen_seg or env._straight_until is not None
            if term or trunc:
                env.reset()
        assert seen_seg, "400 步窗口应出现直行段（否则本测未覆盖基座域路径）"
        return np.asarray(cmds), np.asarray(obss), np.asarray(rews)

    c0, o0, r0 = run({})
    c1, o1, r1 = run({"cmd_arc_seg_p": 0.0})
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
    assert np.array_equal(r0, r1)


def test_t189d30_scene_reset_clears_segment_state():
    """场景 reset 段状态清零补齐（刀 30 修复）：SceneVelocityEnv 直行段活跃时 reset
    后 _straight_until/_straight_state/_arc_until 全 None（票 194 同族泄漏修复）。"""
    pytest.importorskip("mujoco")
    from env_scene import SceneVelocityEnv
    env = SceneVelocityEnv(robot="b2", scene="hautefort_scan",
                           reward_cfg={"cmd_resample_s": 5.0,
                                       "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                                       "cmd_straight_seg_p": 1.0,
                                       "cmd_arc_seg_p": 1.0,
                                       "max_ep_steps": 3000},
                           seed=11)
    env.reset(seed=11)
    env._cmd_next = 0
    env.step(np.zeros(12))
    assert env._straight_until is not None, "前置：场景 env 重采样事件应开启直行段"
    env.reset(seed=12)
    assert env._straight_until is None and env._straight_state is None \
        and env._arc_until is None, "场景 reset 应清全部段状态（泄漏修复）"
