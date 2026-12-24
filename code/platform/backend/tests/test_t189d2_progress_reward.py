"""票 189 刀 2（候选②）· 前进进度型奖励项单测（w_progress 加性键）。

覆盖契约：
  1. train_cfg 解析——默认 0（既有路径零变化）、显式值合法、越界拒绝。
  2. reward.progress_reward 语义——沿指令方向速度投影、钳到指令幅值、反向不罚、
     原地枢转指令（平移分量≤门）不计、moving 门控、权重 0 = 关。
  3. 默认束零变化——RewardWeights() 进度项恒 0（奖励和不随本刀漂移）。

沿 test_t130_terrain_gait 同式（importlib 按文件路径装载，纯 numpy 项 base 直测）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d2_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d2_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def rw():
    return _load("reward")


def test_t189d2_defaults_zero_change(tc):
    """w_progress 默认 0：解析缺省与刀 1 末态一致（既有路径零变化）。"""
    cfg = tc.parse_reward(None)
    assert cfg["w_progress"] == 0.0
    # 既有键不动
    assert cfg["lin_frame"] == "world" and cfg["w_air_time"] == 0.0


def test_t189d2_explicit_cfg_and_bounds(tc):
    cfg = tc.parse_reward({"w_progress": 0.5})
    assert cfg["w_progress"] == 0.5
    with pytest.raises(ValueError):
        tc.parse_reward({"w_progress": 2.5})   # 越界（合法区间 [0, 2]）
    with pytest.raises(ValueError):
        tc.parse_reward({"w_progress": -0.1})  # 负权重拒绝


def test_t189d2_progress_semantics(rw):
    """投影语义：沿指令方向计、钳幅值、反向不罚、枢转不计、门控/权重 0 关。"""
    w = rw.RewardWeights(w_progress=0.5)
    fwd = np.array([0.7, 0.0])
    # 半速前进：0.5 × 0.35
    assert rw.progress_reward(np.array([0.35, 0.0]), fwd, True, w) == pytest.approx(0.175)
    # 超速钳到指令幅值：0.5 × 0.7
    assert rw.progress_reward(np.array([2.0, 0.0]), fwd, True, w) == pytest.approx(0.35)
    # 反向/横偏：钳 0 不罚（罚则归跟踪项）
    assert rw.progress_reward(np.array([-0.4, 0.0]), fwd, True, w) == 0.0
    # 蟹行对齐：0.5 × 0.5（|cmd|=0.5）
    assert rw.progress_reward(np.array([0.4, 0.3]), np.array([0.4, 0.3]), True, w) \
        == pytest.approx(0.25)
    # 原地枢转指令（平移分量 ≤ 门）：不计
    assert rw.progress_reward(np.array([0.3, 0.4]), np.array([0.0, 0.0, 0.6]), True, w) == 0.0
    # 站立门控（moving=False）：不计
    assert rw.progress_reward(np.array([0.35, 0.0]), fwd, False, w) == 0.0
    # 权重 0 = 关（默认束）
    w0 = rw.RewardWeights()
    assert rw.progress_reward(np.array([0.35, 0.0]), fwd, True, w0) == 0.0


def test_t189d2_default_bundle_identity(rw):
    """默认束（权重 0）下任意输入进度项恒 0 = 奖励和逐位不变。"""
    w = rw.RewardWeights()
    rng = np.random.default_rng(0)
    for _ in range(64):
        v = rng.uniform(-1.0, 1.0, 2)
        cmd = rng.uniform(-1.0, 1.0, 3)
        assert rw.progress_reward(v, cmd, True, w) == 0.0
        assert rw.progress_reward(v, cmd, False, w) == 0.0
