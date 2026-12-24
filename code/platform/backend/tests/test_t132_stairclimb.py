"""票 132 主刀 T2 · stairclimb（阶梯爬升）kind。

覆盖（预注册 .scratch/sim2real-v3/132/prereg_throat_t2.md b 节）：
  1. cfg 面：stairclimb 进 feature_probs 合法域、默认分布不变。
  2. terrain_hf.build：连续多级台阶剖面（总升 d 缩放 0.2→0.65m、级数 5~8、块首升至
     累计高、条带端收回 0）、确定性、坪零、z∈[0,HF_ZMAX]。
  3. KIND_STAGES/HFIELD_ONLY_KINDS/FEATURES 三面接线；既有 6-kind cfg avail∩_kinds
     过滤不变（零变化守卫）。
  4. box 世界 fail-fast。

（需 mujoco 的用例 importorskip；随 venv 侧口径运行。）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

import terrain_hf  # noqa: E402
from train_cfg import DEFAULT_FEATURE_PROBS, FEATURES, parse_feature_probs  # noqa: E402

mujoco = pytest.importorskip("mujoco")


def _profile(z):
    return z[terrain_hf.N_ROWS // 2]


# ---- 1. cfg 面 ----

def test_feature_probs_accept_stairclimb_and_default_unchanged():
    probs = parse_feature_probs({"flat": 1.0, "stairclimb": 0.9})
    assert set(probs) == {"flat", "stairclimb"}
    assert "stairclimb" in FEATURES
    # 默认分布不含新 kind（既有路径 opt-in 才暴露）
    assert set(DEFAULT_FEATURE_PROBS) == {"flat", "ramp", "stairs", "rough", "mixed", "narrow"}
    with pytest.raises(ValueError, match="未知地形"):
        parse_feature_probs({"stair_climb": 0.9})


# ---- 2. terrain_hf.build 剖面 ----

def test_build_stairclimb_profile_d1():
    z, info = terrain_hf.build("stairclimb", 1.0, np.random.default_rng(0))
    assert z.shape == (terrain_hf.N_ROWS, terrain_hf.N_COLS)
    assert info["x_finish"] == terrain_hf.x_finish()
    p = _profile(z)
    assert float(z.min()) >= 0.0 and float(z.max()) <= terrain_hf.HF_ZMAX + 1e-9
    # 坪恒零（build 统一清零）
    assert float(np.abs(z[:, :terrain_hf.PAD_IX]).max()) == 0.0
    # 爬升段内：台阶块首格升至累计高——总升（噪声容差内）在爬升段末端取得
    i_run = int(round(terrain_hf.SC_RUN / terrain_hf.HF_RES))
    seg = p[terrain_hf.PAD_IX:terrain_hf.PAD_IX + i_run]
    assert float(seg.max()) >= terrain_hf.SC_TOTAL1 - 0.05, \
        f"爬升段顶应≈{terrain_hf.SC_TOTAL1}，实测 {seg.max():.3f}"
    assert float(seg.max()) <= terrain_hf.SC_TOTAL1 + 0.05
    # 级数域：剖面上行阶梯数 ∈ [SC_N0, SC_N1]（按段内逐格增量>0.02 计级）
    rises = np.diff(seg)
    n_up = int((rises > 0.02).sum())
    assert terrain_hf.SC_N0 <= n_up <= terrain_hf.SC_N1, f"级数应 5~8，实测 {n_up}"
    # 单级台阶高在抽取域归一缩放后的量级（0.65m/5~8 级 → 0.05~0.18m）
    ups = rises[rises > 0.02]
    assert ups.min() >= 0.03 and ups.max() <= 0.20, f"单级高域外: {ups}"
    # sustained 结构 vs threshold 单台阶：爬升段内上行级数 ≥5（连续多级，非单台）
    assert n_up >= 5
    # 条带端收回 0（threshold 惯例同款）
    assert abs(float(p[-1])) <= 0.05


def test_build_stairclimb_scaling_and_determinism():
    # d 缩放：d=0 爬升段顶 ≈ SC_TOTAL0
    z0, _ = terrain_hf.build("stairclimb", 0.0, np.random.default_rng(0))
    i_run = int(round(terrain_hf.SC_RUN / terrain_hf.HF_RES))
    top0 = float(_profile(z0)[terrain_hf.PAD_IX:terrain_hf.PAD_IX + i_run].max())
    assert abs(top0 - terrain_hf.SC_TOTAL0) <= 0.05, f"d=0 总升应≈{terrain_hf.SC_TOTAL0}，实测 {top0:.3f}"
    # 确定性：同 rng 状态逐位一致
    za, _ = terrain_hf.build("stairclimb", 0.7, np.random.default_rng(7))
    zb, _ = terrain_hf.build("stairclimb", 0.7, np.random.default_rng(7))
    np.testing.assert_array_equal(za, zb)
    # 级数随机性真实发生（不同 rng 种子级数可不同——5~8 域内抽样）
    ns = set()
    for seed in range(6):
        zz, _ = terrain_hf.build("stairclimb", 1.0, np.random.default_rng(seed))
        seg = _profile(zz)[terrain_hf.PAD_IX:terrain_hf.PAD_IX + i_run]
        ns.add(int((np.diff(seg) > 0.02).sum()))
    assert len(ns) > 1, f"级数应随 rng 变化，实测恒 {ns}"


def test_build_all_kinds_smoke_includes_stairclimb():
    assert "stairclimb" in terrain_hf.KINDS
    for kind in terrain_hf.KINDS:
        z, _ = terrain_hf.build(kind, 0.8, np.random.default_rng(1))
        assert z.shape == (terrain_hf.N_ROWS, terrain_hf.N_COLS)
        assert float(z.min()) >= 0.0 and float(z.max()) <= terrain_hf.HF_ZMAX + 1e-9


# ---- 3. 接线与既有 cfg 零变化 ----

def test_stages_and_features_wiring():
    assert "stairclimb" in terrain_hf.HFIELD_ONLY_KINDS
    lv = terrain_hf.kinds_for_level
    assert "stairclimb" in lv(3, 10) and "stairclimb" in lv(6, 10)
    assert terrain_hf.KIND_STAGES[-1][1] == terrain_hf.KINDS
    # 既有 6-kind cfg：过滤后可用集与旧口径逐位一致（RNG choice 分布不变）
    old_kinds = ("flat", "ramp", "stairs", "rough", "mixed", "narrow")
    for level in range(10):
        avail = [k for k in lv(level, 10) if k in old_kinds]
        assert avail == [k for k in lv(level, 10) if k in avail]  # 过滤保序
    assert [k for k in lv(3, 10) if k in old_kinds] == ["flat", "ramp"]
    assert [k for k in lv(9, 10) if k in old_kinds] == list(old_kinds)


# ---- 4. box 世界 fail-fast ----

def test_stairclimb_rejected_in_box_world():
    from env_velocity import VelocityTrackingEnv
    env = VelocityTrackingEnv(robot="b2", seed=0, feature_probs={"flat": 1.0, "stairclimb": 1.0})
    with pytest.raises(ValueError, match="仅支持 hfield"):
        env.reset(seed=1, options={"feature": "stairclimb"})
