"""票 189 刀 6（候选⑦）· 起步段结构指令族单测（cmd_start_struct_p 加性键）。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. reward.sample_start_struct 语义——三态（pivot/arc/crab）各 1/3、侧向 ±1 对称、
     各态幅值带与零字段精确（pivot vy=vx=0 / arc vy=0 / crab wyaw=0）。
  3. env 重采样注入（mujoco）——p=1.0 时重采样事件后指令恒落结构族；p=0（含缺省）
     与既有路径逐位同（RNG 流零漂移=默认键零变化契约）。

沿 test_t189d5_overspeed_reward 同式（importlib 按文件路径装载；env 面沿
test_t130_resampler_deterministic 同式，零动作短跑读 info["cmd"]）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d6_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d6_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d6_defaults_zero_change(tc):
    """cmd_start_struct_p 默认 0：解析缺省与刀 5 末态一致（既有路径零变化）。"""
    cfg = tc.parse_reward(None)
    assert cfg["cmd_start_struct_p"] == 0.0
    # 既有键不动（刀 2/4/5 系谱逐键；默认束权重均 0,配方层才置非零）
    assert cfg["w_progress"] == 0.0 and cfg["w_overspeed"] == 0.0
    assert cfg["cmd_nonzero_probs"] is None


def test_t189d6_explicit_cfg_and_bounds(tc):
    cfg = tc.parse_reward({"cmd_start_struct_p": 0.5})
    assert cfg["cmd_start_struct_p"] == 0.5
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_start_struct_p": 1.5})  # 越界（概率域 [0, 1]）
    with pytest.raises(ValueError):
        tc.parse_reward({"cmd_start_struct_p": -0.1})  # 负概率拒绝


def test_t189d6_start_struct_semantics(rw):
    """三态结构：零字段精确、幅值带精确、三态均匀、侧向对称（大样本统计锚）。"""
    rng = np.random.default_rng(6)
    n = 3000
    forms = {"pivot": 0, "arc": 0, "crab": 0}
    sides = {"pos": 0, "neg": 0}
    for _ in range(n):
        c = rw.sample_start_struct(rng)
        vx, vy, wy = (float(c[0]), float(c[1]), float(c[2]))
        if vx == 0.0 and vy == 0.0:
            forms["pivot"] += 1
            assert rw.START_STRUCT_PIVOT_WYAW[0] <= abs(wy) <= rw.START_STRUCT_PIVOT_WYAW[1]
        elif vy == 0.0:
            forms["arc"] += 1
            assert rw.START_STRUCT_ARC_VX[0] <= vx <= rw.START_STRUCT_ARC_VX[1]
            assert rw.START_STRUCT_PIVOT_WYAW[0] <= abs(wy) <= rw.START_STRUCT_PIVOT_WYAW[1]
        else:
            forms["crab"] += 1
            assert wy == 0.0
            assert rw.START_STRUCT_CRAB_VX[0] <= vx <= rw.START_STRUCT_CRAB_VX[1]
            assert rw.START_STRUCT_CRAB_VY[0] <= abs(vy) <= rw.START_STRUCT_CRAB_VY[1]
        (sides.__setitem__("pos", sides["pos"] + 1) if wy > 0 or (wy == 0.0 and vy > 0)
         else sides.__setitem__("neg", sides["neg"] + 1))
    # 三态均匀（1/3 ±4σ 量级容差）+ 侧向对称
    for k, v in forms.items():
        assert abs(v - n / 3) < 0.06 * n, f"form {k} 偏离 1/3: {v}/{n}"
    assert abs(sides["pos"] - sides["neg"]) < 0.06 * n
    # 抽取顺序确定（同 seed 逐位同）
    r1 = np.random.default_rng(7)
    r2 = np.random.default_rng(7)
    assert all(np.array_equal(rw.sample_start_struct(r1), rw.sample_start_struct(r2))
               for _ in range(32))


def test_t189d6_env_resampler_structured():
    """env 注入面：p=1.0 时重采样事件后指令恒落结构族（abrupt 置令语义）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                              reward_cfg={"cmd_resample_s": 5.0,
                                          "cmd_start_struct_p": 1.0})
    env.reset(seed=11)

    def in_family(c) -> bool:
        vx, vy, wy = float(c[0]), float(c[1]), float(c[2])
        if vx == 0.0 and vy == 0.0:
            return 0.4 <= abs(wy) <= 0.6
        if vy == 0.0:
            return (0.2 <= vx <= 0.4) and (0.4 <= abs(wy) <= 0.6)
        return wy == 0.0 and (0.25 <= vx <= 0.5) and (0.25 <= abs(vy) <= 0.4)

    seen_resample = False
    prev_cmd = env._cmd.copy()
    for i in range(1200):
        obs, r, term, trunc, inf = env.step(np.zeros(12))
        if term or trunc:
            env.reset()
            prev_cmd = env._cmd.copy()  # reset 置新均匀指令（reset 采样不动,非结构族属既有口径）
            continue
        cur = np.asarray(inf["cmd"], dtype=float)
        if np.allclose(cur, prev_cmd, atol=1e-12):
            pass  # 未重采样：指令保持
        else:
            seen_resample = True
            assert in_family(cur), \
                f"step {i}: 重采样后指令脱离结构族 {cur.tolist()}（前值 {prev_cmd.tolist()}）"
        prev_cmd = cur.copy()
    assert seen_resample, "1200 步内未见重采样事件（hold 均值 5s×50Hz,不应发生）"


def test_t189d6_env_resampler_zero_change():
    """默认（键缺省/显式 0）与既有路径逐位同：指令序列一致 = RNG 流零漂移。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv

    def run(extra: dict, seed=11):
        env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                                  reward_cfg={"cmd_resample_s": 5.0,
                                              "cmd_nonzero_probs": [0.9, 0.25, 0.5],
                                              **extra})
        env.reset(seed=seed)
        seq = []
        for _ in range(400):
            o, r, term, trunc, inf = env.step(np.zeros(12))
            seq.append(tuple(np.round(inf["cmd"], 6)))
            if term or trunc:
                env.reset()
        return seq

    assert run({}) == run({"cmd_start_struct_p": 0.0})  # 显式 0 = 缺省 = 既有逐位同
