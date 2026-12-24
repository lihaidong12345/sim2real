# M4 I1 · B2 资产冒烟：加载官方 MJCF + 站姿 PD 静置 3s + 截图/曲线证据
# 出处：模型 = unitree_mujoco (b2/)；PD 内环风格参考 legged_gym / unitree_rl_gym
import sys
from pathlib import Path

import numpy as np

M4_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(M4_DIR))

import mujoco

from b2_common import (
    CTRL_RANGE,
    HOME_QPOS,
    JOINT_NAMES,
    PD_KD,
    PD_KP,
    SPAWN_QPOS,
    STANCE_Q,
    ensure_b2_copy,
    foot_geom_ids,
    joint_indices,
    make_flat_scene,
)


def main() -> int:
    ensure_b2_copy()
    scene = make_flat_scene()
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)

    print(f"[smoke] xml={scene}")
    print(f"[smoke] nq={model.nq} nu={model.nu} nbody={model.nbody} timestep={model.opt.timestep}")
    assert model.nq == 19 and model.nu == 12, "B2 应为 nq=19 nu=12（手册 1.8 验证基线）"
    qpos_adr, qvel_adr, act_adr = joint_indices(model)  # 自校验关节/执行器顺序与 ctrlrange
    foot_ids = foot_geom_ids(model)
    print(f"[smoke] joints ok: {JOINT_NAMES[:3]}... x4, ctrlrange ok")

    # 复位：官方 home keyframe 仅校验存在性；站立用直立站姿 SPAWN_QPOS（home 深蹲姿态 PD 托不住，见票据 14 日志）
    # 注意：qpos 关节序 = body 定义序 (FL,FR,RL,RR) ≠ 执行器序 (FR,FL,RR,RL)，必须用按名解析的 qa/qv/aa 索引
    home_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    assert home_id >= 0, "b2.xml 应含 home keyframe"
    assert np.allclose(model.key_qpos[home_id], HOME_QPOS, atol=1e-6), "home keyframe 与常量不符"
    mujoco.mj_resetDataKeyframe(model, data, home_id)
    data.qpos[7:] = SPAWN_QPOS[7:]
    mujoco.mj_forward(model, data)
    q_target = STANCE_Q.copy()

    frame_skip = max(1, round(0.02 / model.opt.timestep))
    n_steps = int(3.0 / (model.opt.timestep * frame_skip))
    z_log, tilt_log, foot_z_log = [], [], []
    for i in range(n_steps):
        q = data.qpos[qpos_adr]
        dq = data.qvel[qvel_adr]
        tau = PD_KP * (q_target - q) - PD_KD * dq
        data.ctrl[act_adr] = np.clip(tau, CTRL_RANGE[:, 0], CTRL_RANGE[:, 1])
        mujoco.mj_step(model, data, nstep=frame_skip)
        z = data.qpos[2]
        w, x, y, zq = data.qpos[3:7]
        roll = np.arctan2(2 * (w * x + y * zq), 1 - 2 * (x * x + y * y))
        pitch = np.arcsin(np.clip(2 * (w * y - zq * x), -1, 1))
        z_log.append(z)
        tilt_log.append(max(abs(roll), abs(pitch)))
        foot_z_log.append(min(float(data.geom_xpos[g][2]) for g in foot_ids))
        if i % 25 == 0:
            print(f"[smoke] t={data.time:4.2f}s z={z:.3f} tilt={np.degrees(tilt_log[-1]):5.1f}deg foot_min_z={foot_z_log[-1]:+.3f}")

    z_arr, tilt_arr = np.array(z_log), np.array(tilt_log)
    settle = slice(int(len(z_arr) * 0.6), None)
    z_last, tilt_last = float(z_arr[settle].mean()), float(np.degrees(tilt_arr[settle]).mean())
    foot_last = float(np.mean(foot_z_log[settle]))
    print(f"[smoke] 静置末段: z={z_last:.3f}m tilt={tilt_last:.1f}deg foot_min_z={foot_last:+.3f}m")
    ok = 0.25 < z_last < 0.55 and tilt_last < 10.0 and abs(foot_last) < 0.03
    print(f"[smoke] RESULT: {'PASS' if ok else 'FAIL'}")

    # 证据：曲线 + 截图
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t_axis = np.arange(len(z_arr)) * model.opt.timestep * frame_skip
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    axes[0].plot(t_axis, z_arr)
    axes[0].set_ylabel("base z [m]")
    axes[1].plot(t_axis, np.degrees(tilt_arr))
    axes[1].set_ylabel("tilt [deg]")
    axes[2].plot(t_axis, foot_z_log)
    axes[2].set_ylabel("min foot z [m]")
    axes[2].set_xlabel("t [s]")
    fig.suptitle("M4 I1 B2 smoke: PD stance hold (home keyframe)")
    fig.savefig(M4_DIR / "smoke_b2_curve.png", dpi=110)
    print(f"[smoke] 曲线已存 {M4_DIR / 'smoke_b2_curve.png'}")

    try:
        r = mujoco.Renderer(model, height=480, width=640)
        mujoco.mj_forward(model, data)
        r.update_scene(data)
        png = (M4_DIR / "smoke_b2_snapshot.png").resolve()
        png.write_bytes(r.render().tobytes())
        r.close()
        print(f"[smoke] 截图已存 {png}")
    except Exception as e:
        print(f"[smoke] 截图失败（非阻塞）: {e}")

    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
