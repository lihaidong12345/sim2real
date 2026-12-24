"""票 189 刀 5（候选⑥子刀）· 超指令速度惩罚单测（w_overspeed 加性键）。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. reward.overspeed_penalty 语义——超指令部分线性负奖励、指令内零惩罚（欠速
     不罚）、原地枢转指令（平移分量≤门）任何平移全计（漂移域同面受罚）、
     权重 0 = 关、幅值口径对参考系旋转不变。
  3. 默认束零变化——RewardWeights() 超速项恒 0（奖励和不随本刀漂移）。

沿 test_t189d2_progress_reward 同式（importlib 按文件路径装载，纯 numpy 项 base 直测）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d5_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d5_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d5_defaults_zero_change(tc):
    """w_overspeed 默认 0：解析缺省与刀 4 末态一致（既有路径零变化）。"""
    cfg = tc.parse_reward(None)
    assert cfg["w_overspeed"] == 0.0
    # 既有键不动
    assert cfg["w_progress"] == 0.0 and cfg["cmd_nonzero_probs"] is None


def test_t189d5_explicit_cfg_and_bounds(tc):
    cfg = tc.parse_reward({"w_overspeed": 1.0})
    assert cfg["w_overspeed"] == 1.0
    with pytest.raises(ValueError):
        tc.parse_reward({"w_overspeed": 5.5})  # 越界（合法区间 [0, 5]）
    with pytest.raises(ValueError):
        tc.parse_reward({"w_overspeed": -0.1})  # 负权重拒绝


def test_t189d5_overspeed_semantics(rw):
    """超速语义：超出指令幅值部分线性计罚、指令内零罚、枢转全计、权重 0 关。"""
    w = rw.RewardWeights(w_overspeed=1.0)
    fwd = np.array([0.5, 0.0])
    # 超速 0.15：-1.0 × 0.15
    assert rw.overspeed_penalty(np.array([0.65, 0.0]), fwd, w) == pytest.approx(-0.15)
    # 恰在指令幅值：零惩罚
    assert rw.overspeed_penalty(np.array([0.5, 0.0]), fwd, w) == 0.0
    # 欠速：零惩罚（欠速由跟踪项承担）
    assert rw.overspeed_penalty(np.array([0.35, 0.0]), fwd, w) == 0.0
    # 蟹行指令 |cmd|=0.5，速度 0.4+0.3=0.5：零惩罚（幅值口径）
    assert rw.overspeed_penalty(np.array([0.4, 0.3]), np.array([0.4, 0.3]), w) == 0.0
    # 原地枢转指令（平移分量 0）：任何平移速度全计 = 漂移域同面受罚
    assert rw.overspeed_penalty(np.array([0.12, 0.0]), np.array([0.0, 0.0, 0.6]), w) \
        == pytest.approx(-0.12)
    # 幅值口径对参考系旋转不变（|v|=1.0、cmd 0.5 → 超速 0.5，旋转后同罚）
    assert rw.overspeed_penalty(np.array([0.6, 0.8]), fwd, w) \
        == rw.overspeed_penalty(np.array([0.8, 0.6]), fwd, w) == pytest.approx(-0.5)
    # 权重 0 = 关（默认束）
    w0 = rw.RewardWeights()
    assert rw.overspeed_penalty(np.array([2.0, 0.0]), fwd, w0) == 0.0


def test_t189d5_default_bundle_identity(rw):
    """默认束（权重 0）下任意输入超速项恒 0 = 奖励和逐位不变。"""
    w = rw.RewardWeights()
    rng = np.random.default_rng(0)
    for _ in range(64):
        v = rng.uniform(-1.5, 1.5, 2)
        cmd = rng.uniform(-1.0, 1.0, 3)
        assert rw.overspeed_penalty(v, cmd, w) == 0.0
