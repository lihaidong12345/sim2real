# M4 平台自持训练包 · 环境冒烟（B2/Go2：能站/能走/不崩，批 1 验收前置）
# 用法（code/.venv）：python smoke_env.py [--steps 300]
import argparse
import sys
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))


def smoke_robot(robot: str, steps: int) -> None:
    from env_velocity import VelocityTrackingEnv
    from robots import get_robot

    cfg = get_robot(robot)
    env = VelocityTrackingEnv(robot=robot, seed=7)
    obs, info = env.reset(seed=11, options={"feature": "flat", "cmd": [0.5, 0.0, 0.0]})
    assert obs.shape == (45,), f"obs 维度 {obs.shape} != 45"
    rng = np.random.default_rng(3)
    zs, tilts, rewards = [], [], []
    term_reason = "survived"
    for i in range(steps):
        action = np.zeros(12) if i < steps // 2 else rng.uniform(-0.4, 0.4, 12)  # 先静止站立再小幅随机
        obs, r, term, trunc, info = env.step(action)
        assert np.isfinite(obs).all(), "obs 出现 NaN/Inf"
        zs.append(info["x"] * 0 + float(env.data.qpos[2]))
        tilts.append(info["tilt_deg"])
        rewards.append(r)
        if term or trunc:
            term_reason = info.get("terminal_result", "?")
            break
    frame = env.render_frame()  # 渲染管线可用性
    assert frame.shape[0] > 0
    print(f"[smoke] {robot}: steps={len(rewards)} result={term_reason} "
          f"z_mean={np.mean(zs):.3f} z_min={np.min(zs):.3f} (fall_z<{cfg.fall_z}) "
          f"tilt_max={max(tilts):.1f}deg reward_mean={np.mean(rewards):.3f} rms={info['rms']:.3f}")
    if len(rewards) == steps:
        assert np.mean(zs) > cfg.fall_z * 1.2, f"{robot} 静止+小动作阶段塌陷（z 均值过低）"
    # 指令域采样自检
    env2 = VelocityTrackingEnv(robot=robot, seed=7)
    cmds = np.array([env2.reset(seed=100 + i)[1]["cmd"] for i in range(200)])
    from cmds import CMD_HIGH, CMD_LOW
    assert (cmds >= CMD_LOW - 1e-9).all() and (cmds <= CMD_HIGH + 1e-9).all(), "指令越界"
    print(f"[smoke] {robot}: 指令域 200 回合采样全部在适配域内 ✓")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=300)
    args = ap.parse_args()
    for robot in ("b2", "go2"):
        smoke_robot(robot, args.steps)
    print("[smoke] 双机器人环境冒烟通过")


if __name__ == "__main__":
    main()
