"""票 189 刀 47（镜像课程退火臂）· dr.mirror_sched 单测。

覆盖契约（prereg_retrain_d47 §2 冻结语义）：
  1. train_cfg 解析——缺省 None（零变化）、合法四键解析、缺键/未知键/越界/非整数/
     p0==p1 退化拒绝、与显式 mirror_p 互斥 fail-fast、mirror_sched_p 曲线单一来源
     （hold 段恒 p0/线性段两端与中点/ramp 后恒 p1/远超界恒 p1，边界语义
     t≤hold / t≥hold+ramp 钉死）。
  2. env 构造——sched 在场构造期 p=p0；p0=0/p1>0 + height_scan 仍 fail-fast
     （端点任一 >0 同拒=曲线中段仍会镜像）。
  3. set_mirror_p setter——区间校验拒绝越界；p=1.0 全镜像 / p=0.0 全不镜像 /
     中间值伯努利占比带内（标定面同点驱动=占比判据真实路径）。
  4. 缺省零变化——无 sched env 的 _mirror_sched 为 None 且行为与 mirror_p 缺席
     逐位同（刀 37 判据③ RNG 恒等式在 sched 路径复用，抽取单点未动）。
  5. 回调 push 粒度——1000 步内不重复推送、跨粒度推送曲线值正确、t=0 推 p0
     （stub venv；SB3 BaseCallback 面构造即挂）。

沿 test_t189d37 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d47_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d47_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def ev():
    pytest.importorskip("mujoco")  # env_velocity 模块级依赖 mujoco/gymnasium（主解释器 skip 纪律）
    return _load("env_velocity")


SCHED = {"p0": 1.0, "p1": 0.0, "hold_steps": 2_500_000, "ramp_steps": 2_500_000}


def test_t189d47_sched_parse(tc):
    assert tc.parse_dr(None)["mirror_sched"] is None
    assert tc.parse_dr({})["mirror_sched"] is None
    got = tc.parse_dr({"mirror_sched": dict(SCHED)})["mirror_sched"]
    assert got == SCHED and got["hold_steps"] == 2_500_000 and got["ramp_steps"] == 2_500_000
    # 互斥 fail-fast（schedule 拥有 p 的整个时间轴）
    with pytest.raises(ValueError, match="互斥"):
        tc.parse_dr({"mirror_p": 0.5, "mirror_sched": dict(SCHED)})
    with pytest.raises(ValueError, match="互斥"):
        tc.parse_dr({"mirror_p": 0.0, "mirror_sched": dict(SCHED)})
    # 未知键 / 缺键 / 非对象
    with pytest.raises(ValueError, match="未知键"):
        tc.parse_dr({"mirror_sched": {**SCHED, "shape": "cosine"}})
    with pytest.raises(ValueError, match="缺键"):
        tc.parse_dr({"mirror_sched": {"p0": 1.0, "p1": 0.0}})
    with pytest.raises(ValueError, match="须为对象"):
        tc.parse_dr({"mirror_sched": [1.0, 0.0, 100, 100]})
    # 越界 / 退化 / 非整数
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"mirror_sched": {**SCHED, "p0": 1.1}})
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"mirror_sched": {**SCHED, "p1": -0.1}})
    with pytest.raises(ValueError, match="退化"):
        tc.parse_dr({"mirror_sched": {**SCHED, "p1": 1.0}})
    with pytest.raises(ValueError, match="非负整数"):
        tc.parse_dr({"mirror_sched": {**SCHED, "hold_steps": -1}})
    with pytest.raises(ValueError, match="非负整数"):
        tc.parse_dr({"mirror_sched": {**SCHED, "hold_steps": 2.5}})
    with pytest.raises(ValueError, match="正整数"):
        tc.parse_dr({"mirror_sched": {**SCHED, "ramp_steps": 0}})
    with pytest.raises(ValueError, match="正整数"):
        tc.parse_dr({"mirror_sched": {**SCHED, "ramp_steps": True}})


def test_t189d47_sched_curve(tc):
    s = dict(SCHED)
    assert tc.mirror_sched_p(s, 0) == 1.0
    assert tc.mirror_sched_p(s, 2_500_000) == 1.0          # 边界：t ≤ hold 恒 p0
    assert tc.mirror_sched_p(s, 2_500_001) == pytest.approx(1.0 + (0.0 - 1.0) / 2_500_000)
    assert tc.mirror_sched_p(s, 3_750_000) == pytest.approx(0.5)  # 线性中点
    assert tc.mirror_sched_p(s, 5_000_000) == 0.0           # 边界：t ≥ hold+ramp 恒 p1
    assert tc.mirror_sched_p(s, 9_000_000) == 0.0           # 远超界恒 p1
    # 上升曲线同式（p0<p1）
    up = {"p0": 0.0, "p1": 1.0, "hold_steps": 100, "ramp_steps": 400}
    assert tc.mirror_sched_p(up, 100) == 0.0
    assert tc.mirror_sched_p(up, 300) == pytest.approx(0.5)
    assert tc.mirror_sched_p(up, 500) == 1.0
    # 非零 p1 终点同式
    nz = {"p0": 1.0, "p1": 0.25, "hold_steps": 100, "ramp_steps": 100}
    assert tc.mirror_sched_p(nz, 150) == pytest.approx(0.625)
    assert tc.mirror_sched_p(nz, 200) == pytest.approx(0.25)


def _env(dr_extra: dict, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    dr = {"friction": None, "mass": None, "pd": None, "torque": None}
    dr.update(dr_extra)
    return VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                               reward_cfg={"cmd_resample_s": 0.0, "max_ep_steps": 3000},
                               dr_cfg=dr)


def test_t189d47_env_init_p0(ev):
    """sched 在场：构造期 p=p0（hold 相起点）；t=0 曲线值即 p0（回调 t=0 推送对齐）。"""
    env = _env({"mirror_sched": dict(SCHED)})
    assert env._mirror_sched == SCHED
    assert env._mirror_p == 1.0
    obs, _ = env.reset(seed=11)
    assert env._mirror is True, "p0=1.0 构造期首回合 reset 应恒镜像"
    tc = _load("train_cfg")
    assert tc.mirror_sched_p(SCHED, 0) == env._mirror_p


def test_t189d47_env_sched_scan_failfast(ev):
    """端点任一 >0 + height_scan 开 → 构造器拒绝（p0=0/p1>0 中段仍会镜像=半镜像防线）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv
    # p0=0 / p1>0：曲线中段仍会镜像 → 端点任一 >0 同拒
    dr = {"friction": None, "mass": None, "pd": None, "torque": None,
          "mirror_sched": {"p0": 0.0, "p1": 0.5, "hold_steps": 100, "ramp_steps": 100}}
    with pytest.raises(ValueError, match="mirror_p"):
        VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                            reward_cfg={"gait_phase": True, "height_scan": True},
                            dr_cfg=dr)


def test_t189d47_setter_roundtrip(ev):
    """set_mirror_p：区间校验拒绝；p=1.0 全镜像 / p=0.0 全不镜像 / 0.5 伯努利带内
    （标定面同点驱动=占比判据真实路径；抽取单点机制=下一 reset 起生效）。"""
    env = _env({"mirror_sched": dict(SCHED)})
    with pytest.raises(ValueError, match="越界"):
        env.set_mirror_p(1.5)
    with pytest.raises(ValueError, match="越界"):
        env.set_mirror_p(-0.1)
    env.set_mirror_p(1.0)
    env.reset(seed=11)
    assert env._mirror is True
    env.set_mirror_p(0.0)
    for _ in range(20):
        env.reset()
        assert env._mirror is False, "p=0.0 短路零抽取应全不镜像"
    env.set_mirror_p(0.5)
    mirrored = 0
    n = 100
    for _ in range(n):
        env.reset()
        mirrored += int(env._mirror)
    frac = mirrored / n
    assert 0.35 <= frac <= 0.65, f"p=0.5 伯努利占比应带内（3σ≈±0.15），得 {frac}"
    # setter 只改抽取概率，不改抽取机制（旗标布尔面不变）
    assert isinstance(env._mirror, bool)


def test_t189d47_default_sched_absent_zero_change(ev):
    """缺省零变化：无 sched env 的 _mirror_sched 为 None、_mirror_p=0.0，且行为与
    mirror_p 缺席逐位同（刀 37 判据③同式——sched 路径缺席=抽取单点未动）。"""
    env0 = _env({})
    assert env0._mirror_sched is None and env0._mirror_p == 0.0
    dr = {"friction": None, "mass": None, "pd": None, "torque": None, "mirror_p": 0.0}

    def run(extra: dict):
        env = _env(extra)
        obs, _ = env.reset(seed=11)
        cmds, rews = [], []
        for _ in range(200):
            obs, r, term, trunc, inf = env.step(np.clip(np.sin(np.arange(12) + obs[0]), -1, 1))
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            rews.append(float(r))
            if term or trunc:
                obs, _ = env.reset()
        return np.asarray(cmds), np.asarray(rews)

    c0, r0 = run({})
    c1, r1 = run({"mirror_p": 0.0})
    assert np.array_equal(c0, c1) and np.array_equal(r0, r1)


class _StubVenv:
    def __init__(self):
        self.calls = []

    def env_method(self, name, *args):
        self.calls.append((name, args))


def test_t189d47_cb_push_granularity():
    """回调 push 粒度：t=0 推 p0；1000 步内不重复推送；跨粒度推送曲线值正确
    （hold 段恒 p0；ramp 段随钟走线性值；ramp 完成后恒 p1）。
    构造面经 object.__new__ 绕开 SB3 BaseCallback（backend 套件解释器无 sb3=mujoco/
    sb3 族 skip 纪律同源；构造路径由训练冒烟 log「镜像课程退火回调已挂」实证）。"""
    tv = _load("train_velocity")
    venv = _StubVenv()
    sched = {"p0": 1.0, "p1": 0.0, "hold_steps": 10_000, "ramp_steps": 10_000}
    cb = object.__new__(tv.MirrorSchedCB)
    cb.venv = venv
    cb.sched = sched
    cb._last_t = None
    cb.pushes = 0
    cb.push(0)
    assert venv.calls == [("set_mirror_p", (1.0,))]
    for t in (1, 500, 999):
        cb.push(t)
    assert len(venv.calls) == 1, "粒度内不重复推送"
    cb.push(1000)                                   # t ≤ hold → p0
    assert len(venv.calls) == 2 and venv.calls[-1] == ("set_mirror_p", (1.0,))
    cb.push(15_000)                                 # ramp 中段 → 线性 0.5
    assert len(venv.calls) == 3
    assert venv.calls[-1][0] == "set_mirror_p"
    assert venv.calls[-1][1][0] == pytest.approx(0.5)
    cb.push(20_000)                                 # t ≥ hold+ramp → p1
    assert len(venv.calls) == 4 and venv.calls[-1] == ("set_mirror_p", (0.0,))
    cb.push(20_001)                                 # 粒度内不推
    assert len(venv.calls) == 4
    cb.push(30_000)                                 # 远超界仍恒 p1
    assert len(venv.calls) == 5 and venv.calls[-1] == ("set_mirror_p", (0.0,))
    assert cb.pushes == 5
