"""票 189 刀 7（候选⑤）· 域内技能先验 obs 段单测（skill_npz 加性键 + skill_prior 模块）。

覆盖契约：
  1. train_cfg 解析——默认 ""（既有路径零变化）、显式路径合法、非字符串拒绝、
     RewardWeights 透传。
  2. skill_prior 前向——与 eval_scene_loop.forward_npz 数值逐位同（同式锚）；
     act 维/缺键校验拒绝。
  3. env 注入面（mujoco）——默认关：obs 维/RNG 流零漂移；开：obs 47→59、尾段=教师
     前向（教师自身 last_act 上下文，独立实例复算）、reset 尾段零、obs_dim 不符
     fail-fast、同 seed 确定性复现。
  4. 暖启动零列扩展——扩展后前向与原策略在既有段逐位同（零影响初始化性质），
     不可收缩拒绝。

沿 test_t189d6_start_struct 同式（importlib 按文件路径装载；测试 npz 自造，不依赖
scratch 留盘工件）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d7_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d7_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


def _make_teacher_npz(tmp_path: Path, obs_dim: int = 47, act_dim: int = 12,
                      seed: int = 3) -> Path:
    """自造 2 隐层 npz 教师（float32，形状=网络约定 W0[h0,obs]/W2[act,h1]）。"""
    rng = np.random.default_rng(seed)
    W0 = rng.normal(size=(8, obs_dim)).astype(np.float32)
    b0 = rng.normal(size=8).astype(np.float32)
    W1 = rng.normal(size=(8, 8)).astype(np.float32)
    b1 = rng.normal(size=8).astype(np.float32)
    W2 = rng.normal(size=(act_dim, 8)).astype(np.float32)
    b2 = rng.normal(size=act_dim).astype(np.float32)
    p = tmp_path / f"teacher_{obs_dim}.npz"
    np.savez(p, W0=W0, b0=b0, W1=W1, b1=b1, W2=W2, b2=b2)
    return p


# ---- 1. train_cfg 解析 ----

def test_t189d7_cfg_default_and_validation():
    tc = _load("train_cfg")
    cfg = tc.parse_reward(None)
    assert cfg["skill_npz"] == ""  # 默认关 = 既有路径零变化
    # 既有刀键不动（刀 2/5/6 系谱逐键）
    assert cfg["w_progress"] == 0.0 and cfg["w_overspeed"] == 0.0
    assert cfg["cmd_start_struct_p"] == 0.0
    # 显式路径合法 + RewardWeights 透传
    assert tc.parse_reward({"skill_npz": "runs/teacher.npz"})["skill_npz"] == "runs/teacher.npz"
    rw = _load("reward")
    w = rw.RewardWeights(**tc.parse_reward({"skill_npz": "runs/teacher.npz"}))
    assert w.skill_npz == "runs/teacher.npz"
    # 非字符串拒绝（路径键专项校验；空串=关合法）
    with pytest.raises(ValueError, match="字符串"):
        tc.parse_reward({"skill_npz": 123})


# ---- 2. skill_prior 前向同式锚 ----

def test_t189d7_forward_matches_eval_forward(tmp_path):
    """SkillPrior.forward 与 eval_scene_loop.forward_npz 数值逐位同（同一 npz 同一输入）。"""
    sp = _load("skill_prior")
    p = _make_teacher_npz(tmp_path)
    sk = sp.load(str(p))
    assert sk.obs_dim == 47 and sk.source.endswith("teacher_47.npz")
    from eval_scene_loop import forward_npz
    npz = {k: v for k, v in np.load(p).items()}
    o = np.random.default_rng(4).normal(size=(5, 47)).astype(np.float32)
    np.testing.assert_array_equal(sk.forward(o), forward_npz(npz, o))


def test_t189d7_load_validation(tmp_path):
    """act 维不符 / 缺键 → ValueError（env 装载 fail-fast 前置）。"""
    sp = _load("skill_prior")
    with pytest.raises(ValueError, match="act_dim"):
        sp.load(str(_make_teacher_npz(tmp_path, act_dim=10)))
    p = tmp_path / "partial.npz"
    np.savez(p, W0=np.zeros((8, 47), dtype=np.float32), b0=np.zeros(8, dtype=np.float32),
             W1=np.zeros((8, 8), dtype=np.float32), b1=np.zeros(8, dtype=np.float32),
             W2=np.zeros((12, 8), dtype=np.float32))
    with pytest.raises(ValueError, match="缺键"):
        sp.load(str(p))
    # 输入维度不符（前向面校验）
    sk = sp.load(str(_make_teacher_npz(tmp_path)))
    with pytest.raises(ValueError, match="obs_dim"):
        sk.forward(np.zeros((1, 46), dtype=np.float32))


# ---- 3. env 注入面（mujoco） ----

def test_t189d7_env_default_zero_change():
    """默认（键缺省/显式 ""）与既有路径逐位同：obs 字节+奖励+指令序列一致 = RNG 流零漂移。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(extra: dict, seed=11):
        env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                                  reward_cfg={"gait_phase": True, **extra})
        env.reset(seed=seed)
        seq = []
        for _ in range(300):
            o, r, term, trunc, inf = env.step(np.zeros(12))
            seq.append((o.tobytes(), round(r, 9), tuple(np.round(inf["cmd"], 6))))
            if term or trunc:
                env.reset()
        return seq

    assert run({}) == run({"skill_npz": ""})  # 显式 "" = 缺省 = 既有逐位同


def test_t189d7_env_skill_segment(tmp_path):
    """开：obs 47→59；reset 尾段零；步进尾段 = 教师前向（教师自身 last_act 上下文，
    用独立教师实例+返回 obs 基础段复算，非 env 内部对象）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    sp = _load("skill_prior")
    npz = _make_teacher_npz(tmp_path)
    teacher = sp.load(str(npz))

    env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                              reward_cfg={"gait_phase": True, "skill_npz": str(npz)})
    assert env.observation_space.shape == (59,)
    obs, _ = env.reset(seed=11)
    assert np.all(obs[-12:] == 0.0)  # reset 尾段零（教师静止态）

    prev = np.zeros(12)
    steps = 0
    for i in range(60):
        act = np.clip(np.sin(np.arange(12) + i * 0.37), -1.0, 1.0)
        obs, _r, term, trunc, _inf = env.step(act)
        if term or trunc:
            env.reset()
            prev = np.zeros(12)
            continue
        ctx = obs[:-12].astype(np.float32).copy()
        ctx[33:45] = prev  # last_act 槽 = 教师自身上一动作（45 维布局中 33:45）
        expect = np.clip(teacher.forward(ctx), -1.0, 1.0)
        np.testing.assert_allclose(obs[-12:], expect, atol=1e-6)
        prev = obs[-12:].astype(np.float64)
        steps += 1
    assert steps > 30  # 足量步进均通过尾段锚

    # obs_dim 不符 fail-fast：教师 47 vs 基础 45（gait_phase 关）
    with pytest.raises(ValueError, match="不一致"):
        VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                            reward_cfg={"skill_npz": str(npz)})


def test_t189d7_env_deterministic(tmp_path):
    """同 seed 同动作流 → obs 流（含技能尾段）逐位复现（教师段确定性零 RNG）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    npz = str(_make_teacher_npz(tmp_path, seed=9))

    def run(seed=11):
        env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                                  reward_cfg={"gait_phase": True, "skill_npz": npz})
        env.reset(seed=seed)
        out = []
        for i in range(200):
            obs, _r, term, trunc, _inf = env.step(
                np.clip(np.sin(np.arange(12) + i * 0.11), -1.0, 1.0))
            out.append(obs.tobytes())
            if term or trunc:
                env.reset()
        return out

    assert run() == run()


# ---- 4. 暖启动零列扩展（零影响初始化） ----

def test_t189d7_expand_init_weights():
    """policy/value 输入层零列扩展：新增列零权重、既有列原样；零影响前向=扩展后输出
    与原策略逐位同；不可收缩拒绝。"""
    torch = pytest.importorskip("torch")
    tv = _load("train_velocity")
    # SB3 state_dict 键面（mlp_extractor 前缀，实勘 model.state_dict()）
    sd = {"mlp_extractor.policy_net.0.weight": torch.randn(6, 47),
          "mlp_extractor.policy_net.0.bias": torch.randn(6),
          "mlp_extractor.value_net.0.weight": torch.randn(6, 47),
          "mlp_extractor.value_net.0.bias": torch.randn(6),
          "mlp_extractor.policy_net.2.weight": torch.randn(6, 6)}
    out = tv.expand_init_obs_weights(sd, 59)
    assert out["mlp_extractor.policy_net.0.weight"].shape == (6, 59)
    assert out["mlp_extractor.value_net.0.weight"].shape == (6, 59)
    assert torch.equal(out["mlp_extractor.policy_net.2.weight"],
                       sd["mlp_extractor.policy_net.2.weight"])  # 其余张量原样
    w0 = out["mlp_extractor.policy_net.0.weight"].numpy()
    assert np.all(w0[:, 47:] == 0.0)
    assert np.allclose(w0[:, :47], sd["mlp_extractor.policy_net.0.weight"].numpy())
    # 零影响前向：任取输入，拼零扩展输入后输出与原策略逐位同（policy+value 两层同性质）
    x = np.random.default_rng(0).normal(size=(3, 47)).astype(np.float32)
    x59 = np.concatenate([x, np.zeros((3, 12), dtype=np.float32)], axis=1)
    for key in ("mlp_extractor.policy_net.0", "mlp_extractor.value_net.0"):
        w_old = sd[f"{key}.weight"].numpy()
        b = sd[f"{key}.bias"].numpy()
        y_old = np.tanh(x @ w_old.T + b)
        y_new = np.tanh(x59 @ out[f"{key}.weight"].numpy().T + b)
        np.testing.assert_array_equal(y_old, y_new)
    with pytest.raises(ValueError, match="不可收缩"):
        tv.expand_init_obs_weights(sd, 45)
    with pytest.raises(ValueError, match="obs 输入层"):
        tv.expand_init_obs_weights({}, 59)
