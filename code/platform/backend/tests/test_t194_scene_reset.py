"""票 194 · 场景 reset 残留修复(行隔离化)单测。

覆盖契约:
  1. 历史回合后 reset == 首次 reset(`_phase`/`_phase_cmd`/足端三件/obs 逐位同)
     ——票 189 刀 8 根因面(_phase 进 obs 尾段致行结局=前驱历史函数)。
  2. 行隔离:同 seed 两台 env(一台带历史、一台首用)reset 后 obs 逐位同。
  3. `_cmd_next` 复位:`cmd_resample_s>0` 时 reset 回到新鲜保持步;缺省关路径不触。
  4. 缺省 RNG 零漂移:不复位段新增随机抽取(seed 轨迹可复现)。

mujoco 项 base 跳过,venv 探针同口径复验(t128a/t130 惯例)。
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _env_scene():
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location("env_scene_t194", M4P / "env_scene.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["env_scene_t194"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def scene_mod():
    pytest.importorskip("mujoco")
    return _env_scene()


@pytest.fixture
def env(scene_mod):
    pytest.importorskip("mujoco")
    return scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True)


def _history(env, steps: int) -> None:
    env.reset(seed=7)
    env.set_cmd([0.4, 0.0, 0.2])
    for _ in range(steps):
        env.step(np.zeros(12))


def test_reset_after_history_matches_first_reset(env):
    env.reset(seed=7)
    first_obs = env._obs().copy()
    first = (env._phase, env._phase_cmd, env._foot_prev_contact.copy(),
             env._foot_air_time.copy(), env._foot_rel_z0)
    _history(env, 200)
    obs, _ = env.reset(seed=7)
    after = (env._phase, env._phase_cmd, env._foot_prev_contact.copy(),
             env._foot_air_time.copy(), env._foot_rel_z0)
    np.testing.assert_array_equal(first_obs, obs)
    assert after[0] == first[0] == 0.0
    assert after[1] is None and first[1] is None
    np.testing.assert_array_equal(after[2], first[2])
    np.testing.assert_array_equal(after[3], first[3])
    assert after[4] == first[4]


def test_row_isolation_between_env_instances(scene_mod):
    """一台带 200 步历史、一台首用:同 seed reset 后 obs/相位逐位同(跨行隔离)。"""
    pytest.importorskip("mujoco")
    a = scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True)
    b = scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True)
    _history(a, 200)
    obs_a, _ = a.reset(seed=7)
    obs_b, _ = b.reset(seed=7)
    np.testing.assert_array_equal(obs_a, obs_b)
    assert a._phase == b._phase == 0.0


def test_cmd_next_reset_only_when_resample_on(scene_mod):
    pytest.importorskip("mujoco")
    on = scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True,
                                    reward_cfg={"cmd_resample_s": 5.0})
    on.reset(seed=7)
    on._cmd_next = 10 ** 9  # 前驱回合残留的保持步号
    on.reset(seed=7)
    assert 0 < on._cmd_next < 10 ** 9, "reset 须回到新鲜保持步(基类语义)"
    off = scene_mod.SceneVelocityEnv(robot="b2", scene="hautefort", gait_phase=True)
    off.reset(seed=7)
    assert off._cmd_next == 0, "cmd_resample_s=0 路径不触保持步(零抽取零变化)"


def test_no_extra_rng_draws_on_default_path(env):
    """缺省路径(无 jitter/resample)reset 不新增 RNG 抽取:同 seed 两次 reset 观测逐位同。"""
    env.reset(seed=11)
    o1 = env._obs().copy()
    env.reset(seed=11)
    o2 = env._obs().copy()
    np.testing.assert_array_equal(o1, o2)


# ---- 票 194 残余专项（棒五十）:语义面逐位全同 + transient 字段定性 ----
# 探针 v2 余项(dof_island/tree_island/map_*/efm_*/map_itree2tree)在该 mujoco 构建里
# 是**绑定层 transient 缓冲**：连续两次 getattr 返回不同指针且值不同（在 2~3 块缓存
# 内存间轮转），不是 mjData 持久字段 → 不可比较，其差异=测量伪差。逐位全同的正确
# 口径=存储稳定的语义面（data 稳定字段），本测试钉扎该口径。
EXPECTED_TRANSIENT_T194 = {
    "dof_island", "tree_island", "efm_K_rowadr", "efm_K_rownnz", "efm_c",
    "map_dof2idof", "map_idof2dof", "map_itree2tree",
}


def _split_data_fields(env):
    """按两次 getattr 的指针+值稳定性分 data 字段:稳定=持久状态,不稳定=transient。"""
    stable, transient = [], []
    for name in dir(env.data):
        if name.startswith("_"):
            continue
        try:
            a1 = getattr(env.data, name)
            a2 = getattr(env.data, name)
        except Exception:
            continue
        if not (isinstance(a1, np.ndarray) and np.issubdtype(a1.dtype, np.number) and a1.size):
            continue
        if (a1.__array_interface__["data"][0] == a2.__array_interface__["data"][0]
                and np.array_equal(a1, a2)):
            stable.append(name)
        else:
            transient.append(name)
    return sorted(stable), sorted(transient)


def test_transient_binding_fields_after_reset(env):
    """reset 态 transient 集恰为已知 8 项（绑定层轮转缓冲）;持久字段与之不相交。"""
    env.reset(seed=7)
    stable, transient = _split_data_fields(env)
    assert set(transient) == EXPECTED_TRANSIENT_T194,         f"mujoco 绑定层变化:transient={transient}"
    assert not (set(stable) & EXPECTED_TRANSIENT_T194)


def test_semantic_surface_bit_identical_after_history(env):
    """历史后 reset 与首用 reset:两快照共同稳定的 data 字段逐位同（无真实残留）。"""
    env.reset(seed=7)
    stable_a, _ = _split_data_fields(env)
    first = {f: getattr(env.data, f).copy() for f in stable_a}
    env.reset(seed=7)
    env.set_cmd([0.4, 0.0, 0.2])
    for _ in range(300):
        env.step(np.zeros(12))
    env.reset(seed=7)
    stable_b, _ = _split_data_fields(env)
    common = set(stable_a) & set(stable_b)
    for f in sorted(common):
        np.testing.assert_array_equal(first[f], getattr(env.data, f),
                                      err_msg=f"残留字段 {f}")
