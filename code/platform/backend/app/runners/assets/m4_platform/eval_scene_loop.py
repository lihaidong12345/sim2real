# M4 平台自持训练包 · 场景环线评测（票 117 刀 3）
# 狗航点跟随走完场景地面环线 → 原始指标（成功率/跟踪误差/卡脚/掉落）落 JSON+CSV+俯视图 PNG。
# ⚠ 指标定义与榜单形式化归票 112——本脚本只产原始指标（接口关系，不重复实现）。
# 跟随器 = waypoint_nav.WaypointFollower（刀 2 同一模块，网关场景模式共用）。
# 场景 = scene_l0.mesh 模式（刀 1 决策门选定；--mode hfield 保留作对照）。
# 用法（code/.venv）：python eval_scene_loop.py --scene kannonzaki --robot b2 \
#   --policy runs/m4_vel_b2_v1/policy.npz --out eval_out/loop_kannonzaki \
#   [--episodes 3] [--budget 1800] [--v-cmd 0.5] [--mode mesh] [--render-every 0]
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from waypoint_nav import PursuitConfig, WaypointFollower  # noqa: E402
import height_scan as hs  # noqa: E402  (票 130 刀 3：obs 契约分派)


def forward_npz(npz: dict, obs: np.ndarray) -> np.ndarray:
    h = np.tanh(obs @ npz["W0"].T + npz["b0"])
    h = np.tanh(h @ npz["W1"].T + npz["b1"])
    return h @ npz["W2"].T + npz["b2"]


STUCK_WINDOW = 1000      # 1000 控制步(20s)位移 < 0.05m = 卡滞（枢转速率 ~0.05rad/s 的
                         # 45° 转向需 ~15-22s——窗口必须覆盖一次完整枢转，3s 实测误判）
STUCK_DIST = 0.05


def run_episode(env, follower: WaypointFollower, npz: dict, seed: int, budget_s: float,
                render_every: int = 0, frames: list | None = None) -> tuple[dict, list[dict]]:
    obs, info = env.reset(seed=seed)
    spawn = info["spawn"]
    follower.reset(spawn[0], spawn[1], spawn[2])
    follower.set_start_segment([spawn[0], spawn[1]])
    dt = 0.02  # CTRL_DT（policy_runtime 同口径）：一行 = 一次 env.step = 0.02s 仿真
    max_steps = int(budget_s / dt)
    rows = []
    fell = False
    stuck = False
    result = "completed"
    wp_times: dict[int, float] = {}
    lap_times: dict[str, float] = {}
    last_lap = 0
    still_pos: list[tuple[float, float]] = []
    prev_v = (0.0, 0.0)
    t_wall0 = time.perf_counter()
    for i in range(max_steps):
        nav = follower.update(float(env.data.qpos[0]), float(env.data.qpos[1]), _yaw(env),
                              prev_v[0], prev_v[1])
        env.set_cmd(np.asarray(nav["cmd"])[:3])   # 票 205 刀 14：4 通道契约切片（RL 3 维域零变更）
        obs, _r, term, trunc, info = env.step(np.clip(forward_npz(npz, obs), -1, 1))
        prev_v = (float(info["vx"]), float(info["vy"]))
        t = round((i + 1) * dt, 2)
        # 航点/圈抵达时刻（以抵达判定后的下标为准）
        for k in nav["reached"]:
            wp_times.setdefault(k, t)
        if nav["laps"] > last_lap:
            lap_times[str(nav["laps"])] = t
            last_lap = nav["laps"]
        # 卡滞检测：150 控制步(3s)窗口位移 < 0.05m 且任务未完成（欠跟踪策略的既有水平下，
        # 以位移窗口判定真实停滞，非指令跟随质量）
        x, y = float(env.data.qpos[0]), float(env.data.qpos[1])
        still_pos.append((x, y))
        if len(still_pos) > STUCK_WINDOW:
            still_pos.pop(0)
            if not nav["done"] and np.hypot(x - still_pos[0][0], y - still_pos[0][1]) < STUCK_DIST:
                stuck = True
                result = "stuck"
                break
        rows.append({
            "t": t, "x": round(x, 4), "y": round(y, 4), "z": round(float(env.data.qpos[2]), 4),
            "yaw": round(_yaw(env), 4),
            "cmd_vx": round(float(nav["cmd"][0]), 3), "cmd_vy": round(float(nav["cmd"][1]), 3),
            "cmd_wyaw": round(float(nav["cmd"][2]), 3),
            "vx": round(float(info["vx"]), 3), "vy": round(float(info["vy"]), 3),
            "wz": round(float(info["wz"]), 3),
            "wp_index": nav["wp_index"], "wp_dist": round(nav["wp_dist"], 3),
            "cross_track": round(nav["cross_track"], 4),
            "laps": nav["laps"], "tilt_deg": round(float(info["tilt_deg"]), 1),
        })
        if render_every and i % render_every == 0 and frames is not None:
            frames.append((t, env.render_frame(width=640, height=480)))
        if term:
            fell = True
            result = info.get("terminal_result", "fall")
            break
        if nav["done"]:
            break
    else:
        result = "timeout"  # 预算耗尽（for 无 break）——不得误记 completed
    wall_s = time.perf_counter() - t_wall0
    ct = np.array([r["cross_track"] for r in rows]) if rows else np.array([np.inf])
    verr = []
    for r in rows:
        verr.append(float(np.hypot(r["vx"] - r["cmd_vx"], r["vy"] - r["cmd_vy"])))
    verr = np.array(verr) if verr else np.array([np.inf])
    return {
        "seed": seed, "result": result, "success": result == "completed",
        "fell": fell, "stuck": stuck,
        "waypoints_reached": len(follower.reached),
        "waypoints_total": len(follower.wps), "laps": follower.laps,
        "wp_times_s": wp_times, "lap_times_s": lap_times,
        "sim_s": rows[-1]["t"] if rows else 0.0, "wall_s": round(wall_s, 1),
        "steps": len(rows),
        "cross_track_mean_m": round(float(ct.mean()), 4),
        "cross_track_max_m": round(float(ct.max()), 4),
        "vel_err_mean": round(float(verr.mean()), 4),
        "path_len_m": round(float(np.sum(np.hypot(np.diff([r["x"] for r in rows], append=[rows[0]["x"] if rows else 0]),
                                                   np.diff([r["y"] for r in rows], append=[rows[0]["y"] if rows else 0])))) if len(rows) > 1 else 0.0, 2),
        "final_xy": [rows[-1]["x"], rows[-1]["y"]] if rows else None,
    }, rows


def _yaw(env) -> float:
    w, x, y, z = env.data.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def plot_topdown(env, episodes_rows: list[list[dict]], out_png: Path, title: str):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(10, 10 * max(1, (env.scene_info["bbox_max"][1] - env.scene_info["bbox_min"][1]) /
                                          max(env.scene_info["bbox_max"][0] - env.scene_info["bbox_min"][0], 1e-6))))
    lo, hi = np.asarray(env.scene_info["bbox_min"]), np.asarray(env.scene_info["bbox_max"])
    ax.set_xlim(lo[0] - 1, hi[0] + 1)
    ax.set_ylim(lo[1] - 1, hi[1] + 1)
    ax.set_aspect("equal")
    ax.set_title(title)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.plot(env.default_spawn[0], env.default_spawn[1], "g^", ms=10, label="spawn")
    wps = np.asarray(env.default_waypoints)
    ax.plot(np.append(wps[:, 0], wps[0, 0]), np.append(wps[:, 1], wps[0, 1]), "k--o", ms=4,
            lw=1, label="waypoints")
    for k, rows in enumerate(episodes_rows):
        ax.plot([r["x"] for r in rows], [r["y"] for r in rows], lw=1.2, alpha=0.85,
                label=f"ep{k}")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--robot", default="b2", choices=("b2", "go2"))
    ap.add_argument("--policy", required=True, help="policy.npz 路径（相对本包或绝对）")
    ap.add_argument("--out", required=True)
    ap.add_argument("--mode", default=None, choices=(None, "mesh", "hfield"),
                    help="缺省=dog_loop.json l0_mode 分派（决策门终局）")
    ap.add_argument("--episodes", type=int, default=3)
    ap.add_argument("--budget", type=float, default=1800.0,
                    help="单回合仿真时长上限 s（真实仿真时间；旧双步口径的等效值）")
    ap.add_argument("--v-cmd", type=float, default=0.5)
    ap.add_argument("--steer", default="crab", choices=("crab", "unicycle"))
    ap.add_argument("--tolerance", type=float, default=0.6)
    ap.add_argument("--render-every", type=int, default=0, help="每 N 步渲染一帧（0=不渲染）")
    ap.add_argument("--seed0", type=int, default=7)
    args = ap.parse_args()

    from env_scene import SceneVelocityEnv

    policy_path = Path(args.policy)
    if not policy_path.is_absolute():
        policy_path = PKG_DIR / policy_path
    npz = np.load(policy_path)

    # 评测 = 名义动力学（DR 四组全关），场景几何用刀 1 决策门选定 mode；
    # 票 124/130：obs 维度即判据（47=相位 / 234=相位+高度扫描）同口径出 obs
    nominal_dr = {"friction": None, "mass": None, "pd": None, "torque": None}
    obs_dim = int(npz["W0"].shape[1])
    env = SceneVelocityEnv(robot=args.robot, scene=args.scene, mode=args.mode, dr_cfg=nominal_dr,
                           gait_phase=bool(obs_dim >= 47),
                           height_scan=bool(obs_dim >= 47 + hs.SCAN_DIM))
    follower = WaypointFollower(env.default_waypoints,
                                cfg=PursuitConfig(v_cmd=args.v_cmd, tolerance=args.tolerance,
                                                  steer=args.steer),
                                loop=True)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    episodes = []
    all_rows = []
    for ep in range(args.episodes):
        seed = args.seed0 + ep
        frames: list = []
        res, rows = run_episode(env, follower, npz, seed, args.budget,
                                render_every=args.render_every, frames=frames)
        episodes.append(res)
        all_rows.append(rows)
        with open(out / f"trajectory_ep{ep}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["t"])
            w.writeheader()
            w.writerows(rows)
        if frames:
            from PIL import Image
            for t, img in frames[:12]:
                Image.fromarray(img).save(out / f"frame_ep{ep}_{t:08.2f}.png")
        print(f"[eval] ep{ep} seed={seed} result={res['result']} laps={res['laps']} "
              f"wp={res['waypoints_reached']}/{res['waypoints_total']} "
              f"ct_mean={res['cross_track_mean_m']} v_err={res['vel_err_mean']} "
              f"sim={res['sim_s']}s wall={res['wall_s']}s", flush=True)

    summary = {
        "scene": env.export_scene_json(),
        "policy": str(policy_path), "robot": args.robot, "mode": args.mode,
        "follower": {"v_cmd": args.v_cmd, "tolerance": args.tolerance, "loop": True,
                     "steer": args.steer},
        "budget_s": args.budget, "episodes": episodes,
        "success_rate": sum(1 for e in episodes if e["success"]) / len(episodes),
        "falls": sum(1 for e in episodes if e["fell"]),
        "stucks": sum(1 for e in episodes if e["stuck"]),
    }
    (out / "loop_eval.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                        encoding="utf-8")
    plot_topdown(env, all_rows, out / "topdown.png",
                 f"{args.scene} {args.mode} loop eval (success {summary['success_rate']:.0%})")
    print(f"[saved] {out / 'loop_eval.json'}", flush=True)


if __name__ == "__main__":
    main()
