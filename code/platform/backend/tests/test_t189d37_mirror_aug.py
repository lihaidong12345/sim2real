"""票 189 刀 37（镜像增广训练臂）· dr.mirror_p 单测。

覆盖契约（prereg_retrain_d37 §2/§4 冻结语义）：
  1. train_cfg 解析——缺省 0.0（既有路径零变化）、显式值合法、越界拒绝、未知键拒绝。
  2. 镜像映射纯函数——动作/obs/指令三映射与 t189d12 asym_probe 正源逐位同
     （对合性 M(M(x))=x + 手工样例）。
  3. 缺省零变化——d31a 基座域（straight_seg p=0.5）下 mirror_p=0.0 显式与键缺席
     逐位同（cmd/obs/reward 序列，RNG 流零漂移——p=0 短路零抽取）。
  4. 闭环恒等式（p=1.0，激活直接证据）——镜像臂（reset 传 c）vs 孪生正常臂
     （reset 传 M_c(c)、动作源=M_a(镜像臂策略动作)、resample 关）：逐步 reward
     逐位同 + obs_twin 经 M_o 后与 obs_mirror 逐位同 + 终局 qpos 逐位同
     （同一物理轨迹；接口三件=施加动作/返回 obs/指令存储帧一次性验证）。
  5. 镜像回合不变量（p=1.0，resample 开）——逐步 obs cmd 块 == M_c(info["cmd"])
     （策略看绘制帧、账本存施加帧）；straight 段自镜像；段账本不跨帧。
  6. pivot 段侧别不变量——两模式下 sign(_pivot_seg[1]) == sign(_cmd[2])
     （完成判据与 ang_tracking 驱动方向恒一致）。
  7. 边界 fail-fast——mirror_p>0 + height_scan 开 → 构造器拒绝。
  8. 场景 reset 旗标点（mujoco，SceneVelocityEnv）——缺省零抽取 + p=1.0 旗标生效
     且初始 obs 为镜像出口（对称站立下与手算 M_o 一致）。

沿 test_t189d30 同式（importlib 按文件路径装载；mujoco 项 importorskip）。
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
    spec = importlib.util.spec_from_file_location(f"m4p_t189d37_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t189d37_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def tc():
    return _load("train_cfg")


@pytest.fixture(scope="module")
def ev():
    pytest.importorskip("mujoco")  # env_velocity 模块级依赖 mujoco/gymnasium（主解释器 skip 纪律）
    return _load("env_velocity")


def test_t189d37_mirror_p_parse(tc):
    cfg = tc.parse_dr(None)
    assert cfg["mirror_p"] == 0.0
    assert tc.parse_dr({"mirror_p": 0.5})["mirror_p"] == 0.5
    assert tc.parse_dr({"mirror_p": 1.0})["mirror_p"] == 1.0
    assert tc.parse_dr({"mirror_p": 0})["mirror_p"] == 0.0
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"mirror_p": 1.1})
    with pytest.raises(ValueError, match="越界"):
        tc.parse_dr({"mirror_p": -0.1})
    with pytest.raises(ValueError, match="未知组"):
        tc.parse_dr({"mirror": 0.5})
    with pytest.raises(ValueError, match="须为数值"):
        tc.parse_dr({"mirror_p": True})


def test_t189d37_mirror_maps(ev):
    """映射纯函数 vs t189d12 asym_probe 正源（SWAP/SIGN 逐位）+ 对合性 + 手工样例。"""
    rng = np.random.default_rng(7)
    v = rng.normal(size=12)
    m = ev.mirror_joint_vec(v)
    # 正源：out[i] = SIGN[i]·v[SWAP[i]]，SWAP=[3,4,5,0,1,2,9,10,11,6,7,8]，SIGN=[-1,1,1]×4
    ref = np.concatenate([[-v[3], v[4], v[5]], [-v[0], v[1], v[2]],
                          [-v[9], v[10], v[11]], [-v[6], v[7], v[8]]])
    assert np.array_equal(m, ref)
    assert np.allclose(ev.mirror_joint_vec(m), v)  # 对合
    c = np.array([0.4, 0.3, -0.6])
    assert np.array_equal(ev.mirror_cmd(c), [0.4, -0.3, 0.6])
    assert np.array_equal(ev.mirror_cmd(ev.mirror_cmd(c)), c)  # 对合
    o = rng.normal(size=47)
    mo = ev.mirror_obs_vec(o)
    assert np.allclose(ev.mirror_obs_vec(mo), o)  # 对合
    assert np.array_equal(mo[45:47], o[45:47])    # 相位对不镜像（边界条款）
    assert np.array_equal(mo[1], -o[1]) and np.array_equal(mo[3], -o[3]) \
        and np.array_equal(mo[5], -o[5]) and np.array_equal(mo[7], -o[7]) \
        and np.array_equal(mo[8], -o[8])
    # 45 维契约（gait_phase off）同式闭合
    o45 = rng.normal(size=45)
    assert np.allclose(ev.mirror_obs_vec(ev.mirror_obs_vec(o45)), o45)


def _env(extra_dr: dict, extra_reward: dict | None = None, seed: int = 11):
    from env_velocity import VelocityTrackingEnv
    reward = {"cmd_resample_s": 0.0, "max_ep_steps": 3000}
    if extra_reward:
        reward.update(extra_reward)
    dr = {"friction": None, "mass": None, "pd": None, "torque": None}  # 名义 DR（配对确定）
    dr.update(extra_dr)
    env = VelocityTrackingEnv(robot="b2", seed=seed, feature_probs={"flat": 1.0},
                              reward_cfg=reward, dr_cfg=dr)
    return env


def test_t189d37_default_rng_zero_drift():
    """d31a 基座域（straight_seg p=0.5 + resample 0.5s）下：mirror_p=0.0 显式与键
    缺席逐位同（cmd/obs/reward 序列）——p=0 短路零抽取，RNG 流零漂移。"""
    pytest.importorskip("mujoco")
    base_reward = {"cmd_straight_seg_p": 0.5, "cmd_resample_s": 0.5, "max_ep_steps": 3000}

    def run(with_key: bool):
        from env_velocity import VelocityTrackingEnv
        dr = {"friction": None, "mass": None, "pd": None, "torque": None}
        if with_key:
            dr["mirror_p"] = 0.0
        env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                                  reward_cfg=dict(base_reward), dr_cfg=dr)
        obs, _ = env.reset(seed=11)
        cmds, obss, rews, seen_seg = [], [], [], False
        for _ in range(400):
            obs, r, term, trunc, inf = env.step(np.clip(np.sin(np.arange(12) + obs[0]), -1, 1))
            cmds.append(np.asarray(inf["cmd"], dtype=float).copy())
            obss.append(obs.copy())
            rews.append(float(r))
            seen_seg = seen_seg or env._straight_until is not None
            if term or trunc:
                obs, _ = env.reset()
        assert seen_seg, "400 步窗口应出现直行段（覆盖基座域路径）"
        return np.asarray(cmds), np.asarray(obss), np.asarray(rews)

    c0, o0, r0 = run(False)
    c1, o1, r1 = run(True)
    assert np.array_equal(c0, c1)
    assert np.array_equal(o0, o1)
    assert np.array_equal(r0, r1)


def test_t189d37_closed_loop_identity_p1():
    """闭环恒等式（prereg 判据 2）：镜像臂 vs 孪生正常臂（动作源=M_a(镜像臂动作)）
    ——reward/obs(经 M_o)/qpos 逐位同 = 接口三件一次性验证 + 同一物理轨迹。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    cmd = np.array([0.5, 0.3, -0.4])  # 镜像臂绘制指令（非自镜像，区分度高）
    rng = np.random.default_rng(3)

    env_m = _env({"mirror_p": 1.0})
    obs_m, _ = env_m.reset(seed=21, options={"cmd": cmd})   # 存储帧 = M_c(cmd)
    env_t = _env({})
    cmd_twin = ev.mirror_cmd(cmd)
    obs_t, _ = env_t.reset(seed=21, options={"cmd": cmd_twin})  # 存储帧 = M_c(cmd) 同
    assert np.array_equal(env_m._cmd, env_t._cmd), "两臂存储帧指令应逐位同"

    n_steps = 120
    term_m = trunc_m = term_t = trunc_t = False
    for _ in range(n_steps):
        a_m = 0.3 * rng.normal(size=12)  # 策略动作源（非零、非对称——镜像映射可判别）
        obs_m, r_m, term_m, trunc_m, info_m = env_m.step(a_m)
        obs_t, r_t, term_t, trunc_t, info_t = env_t.step(ev.mirror_joint_vec(a_m))
        assert np.array_equal(obs_t.astype(np.float64), ev.mirror_obs_vec(obs_m)), \
            "孪生 obs 经 M_o 后应与镜像臂 obs 逐位同"
        assert r_m == r_t, f"逐步奖励应逐位同（{r_m} vs {r_t}）"
        assert np.array_equal(info_m["cmd"], info_t["cmd"])
        if term_m or trunc_m or term_t or trunc_t:
            break
    assert term_m == term_t and trunc_m == trunc_t, "两臂终止态应一致"
    assert np.array_equal(env_m.data.qpos, env_t.data.qpos), "终局 qpos 应逐位同（同一物理轨迹）"


def test_t189d37_mirror_invariants_resample_on():
    """镜像回合不变量（resample 开）：逐步 obs cmd 块 == M_c(info["cmd"])；镜像旗标
    占比语义（p=1.0 恒镜像）；straight 段自镜像（存储帧 [vx,0,0]）。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    from env_velocity import VelocityTrackingEnv
    dr = {"friction": None, "mass": None, "pd": None, "torque": None, "mirror_p": 1.0}
    env = VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                              reward_cfg={"cmd_resample_s": 0.5, "cmd_straight_seg_p": 0.5,
                                          "max_ep_steps": 3000},
                              dr_cfg=dr)
    obs, _ = env.reset(seed=11)
    assert env._mirror is True, "p=1.0 应恒镜像"
    events = 0
    prev_next = env._cmd_next
    for _ in range(400):
        obs, r, term, trunc, inf = env.step(np.clip(np.sin(np.arange(12)), -1, 1))
        oc = np.asarray(obs[6:9], dtype=np.float64)
        assert np.allclose(oc, ev.mirror_cmd(np.asarray(inf["cmd"], dtype=np.float64))), \
            "obs cmd 块应恒等于 M_c(存储指令)（策略看绘制帧）"
        if env._cmd_next != prev_next or env._straight_until is not None \
                or env._pivot_seg is not None or env._arc_until is not None:
            events += 1
        prev_next = env._cmd_next
        if env._straight_until is not None:
            assert abs(float(inf["cmd"][1])) == 0.0 and abs(float(inf["cmd"][2])) == 0.0, \
                "直行段存储帧指令应自镜像 [vx,0,0]"
        if term or trunc:
            obs, _ = env.reset()
            assert env._mirror is True, "p=1.0 逐回合重抽应恒 True"
            prev_next = env._cmd_next
    assert events >= 1, "resample 0.5s 域 400 步应出现重采样/段事件（覆盖 _store_cmd 路径）"


def test_t189d37_pivot_seg_side_invariant():
    """pivot 段侧别不变量：sign(_pivot_seg[1]) == sign(_cmd[2])（镜像/正常两模式；
    重采样开 + _cmd_next=0 强制首步进重采样分支——d30 同式）。"""
    pytest.importorskip("mujoco")
    for mirror_p, seed in ((0.0, 11), (1.0, 11)):
        env = _env({"mirror_p": mirror_p},
                   extra_reward={"cmd_resample_s": 5.0, "cmd_pivot_seg_p": 1.0})
        env.reset(seed=seed)
        env._cmd_next = 0
        env.step(np.zeros(12))
        assert env._pivot_seg is not None, "p=1.0 重采样事件应开启 pivot 段"
        side, w = float(env._pivot_seg[1]), float(env._cmd[2])
        assert np.sign(side) == np.sign(w), \
            f"段侧别应与存储指令同号（mirror_p={mirror_p}）: side={side} cmd_wyaw={w}"
        assert 0.4 <= abs(w) <= 0.6


def test_t189d37_height_scan_failfast():
    """边界 fail-fast：mirror_p>0 + height_scan 开 → 构造器拒绝（45/47 契约外不半镜像）。"""
    pytest.importorskip("mujoco")
    from env_velocity import VelocityTrackingEnv
    with pytest.raises(ValueError, match="mirror_p"):
        VelocityTrackingEnv(robot="b2", seed=11, feature_probs={"flat": 1.0},
                            reward_cfg={"gait_phase": True, "height_scan": True},
                            dr_cfg={"mirror_p": 0.5})


def test_t189d37_scene_reset_mirror_flag():
    """场景 reset 旗标点：缺省零抽取（_mirror 恒 False）；p=1.0 旗标生效且 obs 出口
    为镜像映射（对称站立 + 零指令下 obs 逐位不变=镜像映射在对称态的自洽）。"""
    pytest.importorskip("mujoco")
    ev = _load("env_velocity")
    from env_scene import SceneVelocityEnv

    env0 = SceneVelocityEnv(robot="b2", scene="hautefort_scan",
                            reward_cfg={"max_ep_steps": 3000},
                            dr_cfg={"friction": None, "mass": None, "pd": None,
                                    "torque": None},
                            seed=11)
    obs0, _ = env0.reset(seed=11)
    assert env0._mirror is False

    env1 = SceneVelocityEnv(robot="b2", scene="hautefort_scan",
                            reward_cfg={"max_ep_steps": 3000},
                            dr_cfg={"friction": None, "mass": None, "pd": None,
                                    "torque": None, "mirror_p": 1.0},
                            seed=11)
    obs1, _ = env1.reset(seed=11)
    assert env1._mirror is True
    # 对称站立 + [0,0,0] 指令（自镜像）→ 镜像出口逐位等于手算 M_o(未镜像 obs)
    # ——两 env 同 seed 同 spawn 同状态，obs1 应等于 mirror_obs_vec(obs0)。
    assert np.array_equal(obs1.astype(np.float64), ev.mirror_obs_vec(obs0)), \
        "场景镜像回合 reset obs 应等于 M_o(正常 obs)（站立对称态下逐位）"
