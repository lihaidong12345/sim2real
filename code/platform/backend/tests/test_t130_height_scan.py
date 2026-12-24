"""票 130 刀 3 · 高度扫描 obs v3 单测（187 点体前向扫描，obs_dim 47→234）。

覆盖契约：
  1. train_cfg 新键——height_scan 默认关（既有路径零变化）、显式开合法、
     依赖 fail-fast（须 gait_phase）、非布尔拒绝。
  2. height_scan 纯函数——几何（17×11=187、端点、x-major 序）、合成网格双线性
     已知值、yaw 旋转、出界钳制、平地恒零、manifest 参数块。
  3. apply_obs_switch 三档分派（45=v1 / 47=v2 / 234=v3，维度即判据）。
  4. npz 导出 v3——obs_version=3、obs_layout 尾项、manifest.height_scan 块、
     W0 形状（torch 桩；与 t130 候选③同式样）。
  5. env 集成（mujoco，base 跳过 venv 复验）——课程世界平地扫描段恒零、rough
     网格扫描值与独立最近邻读回一致、kannonzaki wp4 rough 带可见（std>0）。

mujoco/torch 项 base 跳过，venv 探针同口径复验（t128a/t130 惯例）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t130hs_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t130hs_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def hsm():
    return _load("height_scan")


# ---- 1. train_cfg height_scan 键 ----

def test_t130hs_cfg_default_off(tc):
    """height_scan 默认 False，且既有键默认面不动（零变化回归）。"""
    cfg = tc.parse_reward(None)
    assert cfg["height_scan"] is False
    assert cfg["gait_phase"] is False and cfg["terrain_curriculum"] is False


def test_t130hs_cfg_explicit_on(tc):
    cfg = tc.parse_reward({"gait_phase": True, "height_scan": True})
    assert cfg["height_scan"] is True and cfg["gait_phase"] is True


def test_t130hs_cfg_requires_gait_phase(tc):
    """v3 契约 = v2 前缀 + 扫描段：不开相位 → 232 维第四契约面，fail-fast。"""
    with pytest.raises(ValueError, match="height_scan"):
        tc.parse_reward({"gait_phase": False, "height_scan": True})


def test_t130hs_cfg_bool_only(tc):
    with pytest.raises(ValueError, match="布尔"):
        tc.parse_reward({"gait_phase": True, "height_scan": 1})


# ---- 2. height_scan 纯函数 ----

def test_t130hs_geometry(hsm):
    """17×11=187、端点 ±0.8/±0.5、x-major 展平（ix 外层 iy 内层）。"""
    dx, dy = hsm.scan_offsets()
    assert dx.size == dy.size == hsm.SCAN_DIM == 187
    assert dx.min() == -0.8 and dx.max() == 0.8
    assert dy.min() == -0.5 and dy.max() == 0.5
    # x-major：同列（同 dx）相邻索引 dy 递增 0.1；换列跳 0.1×17
    assert abs(dy[1] - dy[0] - 0.1) < 1e-12 and abs(dx[11] - dx[0] - 0.1) < 1e-12
    p = hsm.scan_params()
    assert p["points"] == 187 and p["grid"] == "17x11" and p["order"] == "x-major"
    assert p["ref"] == "ground_at_base" and p["z_div"] == 0.5


def test_t130hs_bilinear_ramp(hsm):
    """z=0.1x 斜坡（米制格 z_max=1）：值 = 0.1·dx/0.5 = 0.2·dx（yaw=0 前向为世界 x）。"""
    xs = np.linspace(0.0, 4.0, 41)          # res 0.1
    ys = np.linspace(0.0, 4.0, 41)
    grid = np.broadcast_to(xs[None, :] * 0.1, (41, 41))  # z(x,y)=0.1x，行=y 列=x
    obs = hsm.scan_obs(grid, 0.0, 0.0, 0.1, 0.1, 1.0, 2.0, 2.0, 0.0)
    dx, _ = hsm.scan_offsets()
    assert np.allclose(obs, 0.2 * dx, atol=1e-9)
    assert obs[0] < 0 < obs[-1]  # 前方上坡为正、身后为负


def test_t130hs_yaw_rotation(hsm):
    """yaw=π/2：体前向 → 世界 +y；z=0.1y 场上前方读数 = 0.2×0.8 = 0.16（float32 容差）。"""
    ys = np.linspace(0.0, 4.0, 41)
    grid = np.broadcast_to(ys[:, None] * 0.1, (41, 41))  # z(x,y)=0.1y
    obs = hsm.scan_obs(grid, 0.0, 0.0, 0.1, 0.1, 1.0, 2.0, 2.0, np.pi / 2)
    assert abs(float(obs[-1]) - 0.16) < 1e-6    # 前方点（dx=+0.8）
    assert abs(float(obs[0]) + 0.16) < 1e-6     # 身后点（dx=-0.8）
    assert abs(float(np.median(obs))) < 1e-6    # 正下方行 dx=0


def test_t130hs_clamp_and_flat(hsm):
    """出界钳制 = 边缘外推；平地扫描段恒 ≈0（参考 = 机体正下方同格常值相消）。"""
    grid = np.full((31, 21), 0.37)  # 3m×2m 平台，z=0.37
    obs = hsm.scan_obs(grid, 0.0, 0.0, 0.1, 0.1, 1.0, 0.05, 0.05, 0.7)
    assert float(np.abs(obs).max()) < 1e-9      # 平地恒零
    # 机体贴角：扫描越界点全部钳到平台值 → 仍恒零
    obs_edge = hsm.scan_obs(grid, 0.0, 0.0, 0.1, 0.1, 1.0, 0.0, 0.0, 0.0)
    assert float(np.abs(obs_edge).max()) < 1e-9


def test_t130hs_normalized_grid(hsm):
    """归一化格（×z_max 回米制）：米制 z=0.5x → heights=0.25x，z_max=2 → 读回 0.5x，
    扫描值 = 0.5dx/0.5 = dx（与 ramp 测试 0.2dx 不同斜率，专测 z_max 缩放）。"""
    xs = np.linspace(0.0, 4.0, 41)
    grid = (np.broadcast_to(xs[None, :] * 0.5, (41, 41)) / 2.0)  # 归一化 heights
    obs = hsm.scan_obs(grid, 0.0, 0.0, 0.1, 0.1, 2.0, 2.0, 2.0, 0.0)
    dx, _ = hsm.scan_offsets()
    assert np.allclose(obs, dx, atol=1e-6)


# ---- 3. apply_obs_switch 三档分派 ----

class _FakeEnv:
    def __init__(self):
        self.gait = None
        self.scan = None

    def set_gait_phase(self, on):
        self.gait = bool(on)

    def set_height_scan(self, on):
        self.scan = bool(on)


def test_t130hs_apply_obs_switch(hsm):
    env = _FakeEnv()
    for dim, gait, scan in ((45, False, False), (47, True, False), (234, True, True)):
        hsm.apply_obs_switch(env, dim)
        assert env.gait is gait and env.scan is scan, f"obs_dim={dim}"


# ---- 4. npz 导出 v3（torch 桩，t130 候选③同式样） ----

class _NS:
    """export_policy_npz 只摸 model.policy.mlp_extractor.policy_net / action_net，桩即可。"""


def _stub_model(h0: int, h1: int, obs: int = 234, act: int = 12):
    torch = pytest.importorskip("torch")
    from torch import nn

    model = _NS()
    model.policy = _NS()
    model.policy.mlp_extractor = _NS()
    model.policy.mlp_extractor.policy_net = nn.Sequential(
        nn.Linear(obs, h0), nn.Tanh(), nn.Linear(h0, h1), nn.Tanh())
    model.policy.action_net = nn.Linear(h1, act)
    return model


def test_t130hs_export_v3(tmp_path, hsm):
    """234 维导出：obs_version=3、layout 尾项、manifest.height_scan 参数块、W0 形状。"""
    tv = _load("train_velocity")
    reward_cfg = _load("train_cfg").parse_reward({"gait_phase": True, "height_scan": True})
    tv.export_policy_npz(_stub_model(64, 64), tmp_path, "b2", reward_cfg=reward_cfg)
    m = json.loads((tmp_path / "policy_manifest.json").read_text(encoding="utf-8"))
    assert m["obs_dim"] == 234 and m["obs_version"] == 3
    assert m["obs_layout"][-2:] == ["gait_sin_cos:2", "height_scan_17x11:187"]
    assert m["height_scan"] == hsm.scan_params()
    z = np.load(tmp_path / "policy.npz")
    assert z["W0"].shape == (64, 234) and z["W1"].shape == (64, 64) and z["W2"].shape == (12, 64)


def test_t130hs_export_v2_unchanged(tmp_path):
    """47 维导出回归：obs_version=2、无 height_scan 块（零变化）。"""
    tv = _load("train_velocity")
    reward_cfg = _load("train_cfg").parse_reward({"gait_phase": True})
    tv.export_policy_npz(_stub_model(64, 64, obs=47), tmp_path, "b2", reward_cfg=reward_cfg)
    m = json.loads((tmp_path / "policy_manifest.json").read_text(encoding="utf-8"))
    assert m["obs_dim"] == 47 and m["obs_version"] == 2
    assert "height_scan" not in m and m["obs_layout"][-1] == "gait_sin_cos:2"


# ---- 5. env 集成（mujoco，base 跳过） ----

_V3_CFG = {"gait_phase": True, "height_scan": True, "terrain_curriculum": True}
_SCAN_CENTER = 47 + 8 * 11 + 5  # dx=0,dy=0 自参考点（z(机体正下方) − z_base ≡ 0）


def test_t130hs_env_flat_scan_zero():
    """课程平地：obs 234、中心自参考点恒精确 0、扫描段 = flat d0 微起伏口径
    （_build_flat 有意 ±5mm——「128c 失效面就是平 hfield 必须入域」，/0.5 → ≤0.01）。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    env = ev.VelocityTrackingEnv(robot="b2", seed=3, feature_probs={"flat": 1.0},
                                 reward_cfg=dict(_V3_CFG))
    assert env.observation_space.shape == (234,)
    obs, info = env.reset(seed=3, options={"feature": "flat"})
    assert obs.shape == (234,)
    assert float(obs[_SCAN_CENTER]) == 0.0
    assert float(np.abs(obs[47:]).max()) < 0.05
    obs2, _, _, _, _ = env.step(np.zeros(12))
    assert float(obs2[_SCAN_CENTER]) == 0.0


def test_t130hs_env_rough_parity():
    """rough 课程世界：扫描段与独立最近邻读回一致（钳 0.25 容差 = 双线性 vs
    nearest 的格内极差界；索引翻转类接线错会给 O(1) 差）。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    thf = _load("terrain_hf")
    hsm = _load("height_scan")
    env = ev.VelocityTrackingEnv(robot="b2", seed=5, feature_probs={"rough": 1.0},
                                 reward_cfg=dict(_V3_CFG))
    env.set_terrain_level(9, freeze=True)
    obs, _ = env.reset(seed=5, options={"feature": "rough"})
    z = env._terrain_z
    assert z is not None and z.shape == (thf.N_ROWS, thf.N_COLS)
    scan = obs[47:]
    assert float(np.abs(scan).max()) > 0.0  # rough 世界非全零
    # 独立最近邻读回（与双线性实现的索引/旋转解耦）
    dx, dy = hsm.scan_offsets()
    yaw = env._yaw()
    c, s = np.cos(yaw), np.sin(yaw)
    wx = env.data.qpos[0] + c * dx - s * dy
    wy = env.data.qpos[1] + s * dx + c * dy
    ix = np.clip(np.round((wx - thf.HF_X0) / thf.HF_RES).astype(int), 0, thf.N_COLS - 1)
    iy = np.clip(np.round((wy + thf.HF_HALF_W) / thf.HF_RES).astype(int), 0, thf.N_ROWS - 1)
    px = min(max(int(round((env.data.qpos[0] - thf.HF_X0) / thf.HF_RES)), 0), thf.N_COLS - 1)
    py = min(max(int(round((env.data.qpos[1] + thf.HF_HALF_W) / thf.HF_RES)), 0), thf.N_ROWS - 1)
    z_pt = z[iy, ix]
    z_base = z[py, px]
    expected = np.clip((z_pt - z_base) / 0.5, -3.0, 3.0)
    assert np.allclose(scan, expected, atol=0.25)


def test_t130hs_scene_kannonzaki_wp4_visible():
    """kannonzaki 混合世界（mesh 模式 + hfield 块）：obs 234 且 wp4 rough 带可见。
    断言锚定 probe_height_scan 实测（2026-10-31，seed7，yaw 朝 wp5）：
    中心自参考点恒 0；wp4 扫描段 std≈0.068、min≈−0.228（前向 11cm 深坑入 obs，
    B4 摔点地形确实进了感知面）。"""
    pytest.importorskip("mujoco")
    evs = _load("env_scene")
    env = evs.SceneVelocityEnv(robot="b2", scene="kannonzaki", dog_cfg="dog_stress.json",
                               dr_cfg={"friction": None, "mass": None, "pd": None, "torque": None},
                               gait_phase=True, height_scan=True)
    assert env.observation_space.shape == (234,)
    obs0, _ = env.reset(seed=7)  # spawn 坪：apron 前向为外推平格，中心自参考恒 0
    assert float(obs0[_SCAN_CENTER]) == 0.0
    l0 = _load("scene_l0")
    plan = json.loads((l0.scenes_root() / "kannonzaki" / "coverage_stress.json")
                      .read_text(encoding="utf-8"))
    wp4 = plan["waypoints_enu"][4][:2]  # wp4 rough 带（B4 两朝向摔点）
    obs4, _ = env.reset(seed=7, options={"spawn": [wp4[0], wp4[1], -np.pi / 2], "cmd": [0, 0, 0]})
    scan = obs4[47:]
    assert float(scan.std()) > 0.04
    assert float(scan.min()) < -0.15  # 深坑（实测 −0.228）入感知面
    assert float(obs4[_SCAN_CENTER]) == 0.0
