# M4 平台自持训练包 · 覆盖巡检评测（票 118 覆盖巡检刀）
# 离线蛇形规划（coverage_plan.py 产物 coverage_patrol.json）→ 现有 WaypointFollower 执行
# （零新控制代码,crab 律）→ 雷达扫描随行（L1）→ 已知位姿建图（L2）→ 覆盖率双口径:
#   cov_proximity = 可走格中距轨迹 ≤ 雷达量程的比例（规划/跟随质量的传感器足印上界）
#   cov_observed  = 可走格中被建图观测到(!=unknown)的比例（雷达实测口径,主指标）
# 验收口径 = 可走区域覆盖率 %（非 100% 全场,断头段/墙影空洞如实标注——票面拍板）。
# 终局 = completed(全部航点) / timeout(预算耗尽) / stuck / fall;卡滞 20s 窗(117 口径)。
# 用法（code/.venv）:python eval_coverage.py --scene kannonzaki \
#   --policy runs/m4_vel_b2_t117nav4/policy.npz --out eval_out/coverage_kannonzaki [--budget 5000]
#   [--dump-scans]  # 票 127 刀 1:逐帧扫描落盘 scans_ep{n}.npz(dists/t/row_index/angles,
#                   # ~35MB/集;endpoints 由 dists+位姿零损重构不落盘,slam_io.load_replay 回放)
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from coverage_plan import load_walk_cache  # noqa: E402
from grid_map import GridMap, save_png as save_map_png  # noqa: E402
import height_scan as hs  # noqa: E402  (票 130 刀 3：obs 契约分派)
from lidar_sim import CloudAccumulator, LidarParams, scan as lidar_scan  # noqa: E402
from slam_io import MagSim, ScanDumper  # noqa: E402
from waypoint_nav import PursuitConfig, WaypointFollower  # noqa: E402
import scene_l0  # noqa: E402

STUCK_WINDOW = 1000
STUCK_DIST = 0.05
DEFAULT_IMU = {"bias_deg_s": 0.01, "noise_deg_s": 0.02}  # 校准后残余零偏/白噪声量级


class ImuSim:
    """陀螺模拟（票 129 P1）：每回合固定零偏 + 逐样本白噪声（单位 deg/s 配置）。

    通道语义 = 扫描区间内 body 角速度均值（rad/s）；估计器用 cmd_dt 积分。
    真值角速度来自 MuJoCo `imu_gyro` sensor；零偏/噪声只加在落盘侧，物理仿真不受影响。
    """

    def __init__(self, cfg: dict | None = None, seed: int = 0):
        cfg = DEFAULT_IMU if cfg is None else cfg
        self.bias_deg_s = float(cfg.get("bias_deg_s", 0.0))
        self.noise_deg_s = float(cfg.get("noise_deg_s", 0.0))
        self.rng = np.random.default_rng(int(seed) * 7919 + 13)
        self.bias = np.deg2rad(self.rng.normal(0.0, self.bias_deg_s, 3))

    def measure(self, gyro_mean: np.ndarray) -> np.ndarray:
        noise = self.rng.normal(0.0, np.deg2rad(self.noise_deg_s), 3)
        return np.asarray(gyro_mean, dtype=np.float64) + self.bias + noise

    def meta(self) -> dict:
        return {"bias_deg_s": self.bias_deg_s, "noise_deg_s": self.noise_deg_s,
                "units": "rad/s (interval mean)", "dt": "cmd_dt"}


def forward_npz(npz: dict, obs: np.ndarray) -> np.ndarray:
    h = np.tanh(obs @ npz["W0"].T + npz["b0"])
    h = np.tanh(h @ npz["W1"].T + npz["b1"])
    return h @ npz["W2"].T + npz["b2"]


def _yaw(env) -> float:
    w, x, y, z = env.data.qpos[3:7]
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _roll_pitch(env) -> np.ndarray:
    """扫描时刻基座瞬时姿态 (roll, pitch) rad（票 160 姿态通道;与 _yaw 同一
    qpos[3:7] 读数口径,ZYX Euler 分解——理想 AHRS 上界,非真值位姿通道）。"""
    w, x, y, z = env.data.qpos[3:7]
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    return np.array([roll, pitch], dtype=np.float64)


def _feet_snapshot(env):
    """扫描时刻足端内感快照（票 161 通道）→ (contact (4,), feet_pos_body (4,3))。

    contact = MuJoCo contact 求解态（env._feet_contact_flags,足端 geom 在接触对
    即算——足端接触传感器等效面）;feet_pos_body = 足端 geom 中心在基座体系坐标
    = R_base^T·(x_foot−x_base),纯关节编码器 FK 等效（基座姿态旋转相消,不含世界
    位姿真值）。读数用 env.step 后 data 的现有运动学/接触态（与基类足奖励同一
    solve 态）,**不额外 mj_forward**——其会更新 qacc_warmstart 改动后续求解,
    破坏同种子逐位确定性契约（票 160 array_equal 口径）。非四足环境返回 (None,
    None) = 通道缺省不落,旧口径零变化。"""
    foot_gids = getattr(env, "foot_gids", None)
    if foot_gids is None or len(foot_gids) == 0:
        return None, None
    if not hasattr(env, "_feet_contact_flags"):
        return None, None
    import mujoco
    jid = np.where(env.model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)[0]
    if len(jid) == 0:
        return None, None
    bid = int(env.model.jnt_bodyid[jid[0]])
    d = env.data
    R = d.xmat[bid].reshape(3, 3)
    feet_body = (d.geom_xpos[foot_gids] - d.xpos[bid]) @ R  # 行式 = R^T·v
    contact = env._feet_contact_flags().astype(np.float64)
    return contact, feet_body


def run_episode(env, follower: WaypointFollower, npz: dict, lidar_params: LidarParams,
                seed: int, budget_s: float, gmap: GridMap, cloud: CloudAccumulator,
                dumper: ScanDumper | None = None, imu: ImuSim | None = None,
                mag: MagSim | None = None):
    obs, info = env.reset(seed=seed)
    spawn = info["spawn"]
    follower.reset(spawn[0], spawn[1], spawn[2])
    follower.set_start_segment([spawn[0], spawn[1]])
    dt = 0.02  # CTRL_DT：一行 = 一次 env.step = 0.02s 仿真（50Hz，网关同口径）
    max_steps = int(budget_s / dt)
    rows = []
    fell = stuck = False
    result = "completed"
    wp_times: dict[int, float] = {}
    still_pos = []
    prev_v = (0.0, 0.0)
    scan_ms = []
    last_scan_t = -1e9
    gyro_adr = getattr(env, "gyro_adr", None)
    gyro_acc: list[np.ndarray] = []
    t_wall0 = time.perf_counter()
    for i in range(max_steps):
        nav = follower.update(float(env.data.qpos[0]), float(env.data.qpos[1]), _yaw(env),
                              prev_v[0], prev_v[1])
        env.set_cmd(np.asarray(nav["cmd"])[:3])   # 票 205 刀 14：4 通道契约切片（RL 3 维域零变更）
        obs, _r, term, trunc, info = env.step(np.clip(forward_npz(npz, obs), -1, 1))
        prev_v = (float(info["vx"]), float(info["vy"]))
        t = round((i + 1) * dt, 2)
        for k in nav["reached"]:
            wp_times.setdefault(k, t)
        # 陀螺采样（body 角速度;只有需要落盘时累积,零仿真开销）
        if dumper is not None and gyro_adr is not None:
            gyro_acc.append(np.asarray(env.data.sensordata[gyro_adr:gyro_adr + 3],
                                       dtype=np.float64))
        # 雷达扫描（仿真时钟节流,与网关同口径；t = 本次 step 后的仿真时刻）
        t_now = t
        if t_now - last_scan_t >= 1.0 / lidar_params.rate_hz - 1e-9:
            yaw_true = _yaw(env)
            fr = lidar_scan(env.model, env.data, lidar_params,
                            float(env.data.qpos[0]), float(env.data.qpos[1]),
                            float(env.data.qpos[2]), yaw_true)
            cloud.integrate(fr["hit_xyz"])
            gmap.integrate(float(env.data.qpos[0]), float(env.data.qpos[1]),
                           fr["endpoints"][:, :2], fr["dists"] > 0)
            if dumper is not None:
                gyro_meas = None
                if gyro_acc:
                    mean_w = np.mean(np.asarray(gyro_acc), axis=0)
                    gyro_meas = imu.measure(mean_w) if imu is not None else mean_w
                    gyro_acc = []
                # 扫描与行 i 位姿同刻（同一 qpos 读数）;票 160 姿态通道随扫落盘,
                # 票 161 足端内感通道（contact 求解态+基座体系足端 FK,缺省不落）,
                # 票 168 磁力计等效航向（--mag 显式开启,MagSim 独立 RNG 零扰动,缺省不落）
                fc, fxyz = _feet_snapshot(env)
                mag_meas = mag.measure(yaw_true) if mag is not None else None
                dumper.add(i, t, fr["dists"], gyro=gyro_meas,
                           attitude=_roll_pitch(env),
                           feet_contact=fc, feet_pos_body=fxyz,
                           mag_yaw=mag_meas)
            scan_ms.append(fr["elapsed_ms"])
            last_scan_t = t_now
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
            "wp_index": nav["wp_index"], "wp_dist": round(float(nav["wp_dist"]), 3),
            "cross_track": round(nav["cross_track"], 4), "tilt_deg": round(float(info["tilt_deg"]), 1),
        })
        if i % 500 == 0:  # 心跳:10s 仿真一报(长任务在无输出的托管通道下会被挂起——实测踩坑)
            print(f"[run] t={t}s wp={nav['wp_index']}/{len(follower.wps)} "
                  f"xy=({x:.1f},{y:.1f}) scans={len(scan_ms)}", flush=True)
        if term:
            fell = True
            result = info.get("terminal_result", "fall")
            break
        if nav["done"]:
            break
    else:
        result = "timeout"  # 预算耗尽——不误记 completed
    wall_s = time.perf_counter() - t_wall0
    return {
        "seed": seed, "result": result, "fell": fell, "stuck": stuck,
        "waypoints_reached": len(follower.reached),
        "waypoints_total": len(follower.wps),
        "wp_times_s": {str(k): v for k, v in wp_times.items()},
        "sim_s": rows[-1]["t"] if rows else 0.0, "wall_s": round(wall_s, 1),
        "steps": len(rows),
        "path_len_m": round(float(np.sum(np.hypot(np.diff([r["x"] for r in rows], prepend=[rows[0]["x"] if rows else 0]),
                                                   np.diff([r["y"] for r in rows], prepend=[rows[0]["y"] if rows else 0])))) if len(rows) > 1 else 0.0, 2),
        "n_scans": len(scan_ms),
        "scan_ms_mean": round(float(np.mean(scan_ms)), 3) if scan_ms else None,
        "scan_ms_max": round(float(np.max(scan_ms)), 3) if scan_ms else None,
        "final_xy": [rows[-1]["x"], rows[-1]["y"]] if rows else None,
    }, rows


def coverage_metrics(rows, walk, wmeta, gmap: GridMap, lidar_range: float, spacing: float):
    """覆盖率双口径:proximity(轨迹足印上界)/ observed(建图实测)。"""
    res_w = wmeta["res"]
    yy, xx = np.mgrid[0:walk.shape[0], 0:walk.shape[1]]
    wx = wmeta["x0"] + (xx + 0.5) * res_w
    wy = wmeta["y0"] + (yy + 0.5) * res_w
    d2min = np.full(walk.shape, np.inf)
    traj = [(r["x"], r["y"]) for k, r in enumerate(rows) if k % 10 == 0]  # 0.2s 采样
    for px, py in traj:
        d2min = np.minimum(d2min, (wx - px) ** 2 + (wy - py) ** 2)
    band = max(lidar_range, spacing / 2 + 2.0)
    n_walk = int(walk.sum())
    cov_prox = float((walk & (d2min <= band ** 2)).sum()) / max(n_walk, 1)
    # observed: 可走格中心落进建图网格,状态 != unknown
    snap = gmap.snapshot()
    obs_cnt = 0
    for iy, ix in np.argwhere(walk):
        gx = int((wx[iy, ix] - gmap.x0) / gmap.res)
        gy = int((wy[iy, ix] - gmap.y0) / gmap.res)
        if 0 <= gx < gmap.nx and 0 <= gy < gmap.ny and snap[gy, gx] != 0:
            obs_cnt += 1
    cov_obs = obs_cnt / max(n_walk, 1)
    return {"walkable_cells": n_walk, "band_m": round(band, 1),
            "cov_proximity": round(cov_prox, 4), "cov_observed": round(cov_obs, 4)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--robot", default="b2", choices=("b2", "go2"))
    ap.add_argument("--policy", required=True)
    ap.add_argument("--plan", default=None, help="缺省=assets/scenes/<scene>/coverage_patrol.json")
    ap.add_argument("--out", required=True)
    ap.add_argument("--budget", type=float, default=5000.0,
                    help="仿真时长上限 s（真实仿真时间；kannonzaki 全程 ≈4790s）")
    ap.add_argument("--v-cmd", type=float, default=0.5)
    ap.add_argument("--tolerance", type=float, default=0.6)
    ap.add_argument("--steer", default="crab", choices=("crab", "unicycle"),
                    help="跟随律（票 130 诊断：crab 律目标在体后 |err|>~70° 时速度矢量不可达，"
                         "控制死锁原地打转；unicycle=先转向后前进对照，默认 crab=既有口径零变化）")
    ap.add_argument("--turn-vx-floor", type=float, default=0.0,
                    help="转体期前向弧线地板 m/s（|航向差|>90° 时 vx 下限；原地转是未训技能，"
                         "B3 实测 ~75° 停摆——route A 口径 0.25，默认 0=既有口径零变化）")
    ap.add_argument("--lidar", type=str,
                    default='{"fov_deg":360,"range_m":12,"rays":360,"layers":[-0.25],"rate_hz":10}')
    ap.add_argument("--seed0", type=int, default=7)
    ap.add_argument("--episodes", type=int, default=1)
    ap.add_argument("--dump-scans", action="store_true",
                    help="逐帧扫描落盘 scans_ep{n}.npz（票 127 SLAM 回放评测数据集）")
    ap.add_argument("--imu", type=str, default=json.dumps(DEFAULT_IMU),
                    help="陀螺模拟配置 deg/s（票 129：零偏+白噪声；--dump-scans 时落 gyro 通道）")
    ap.add_argument("--no-imu", action="store_true", help="不落 gyro 通道（旧数据集口径）")
    ap.add_argument("--mag", type=str, default=None,
                    help="磁力计等效航向通道 JSON（票 168:{\"bias_deg\":2.0,"
                         "\"noise_deg\":1.0}=预注册值;--dump-scans 时落 mag_yaw 键,"
                         "缺省不落=旧集键面零变化）")
    ap.add_argument("--dog-cfg", default=None,
                    help="备用狗配置文件名（场景目录下，如 dog_stress.json；票 128b 压测路线"
                         "——spawn/航点/l0_ground 独立成文件，dog_loop.json 不动）")
    ap.add_argument("--walk-cache", default=None,
                    help="可走性栅格 npz 路径覆盖（缺省=场景 coverage_walk.npz；压测口径随"
                         "地面表示变化，须配对压测的可走性基线，票 128b）")
    ap.add_argument("--terrain-gate", action="store_true",
                    help="票 133 刀 1b：开跑前地形符合性预检（terrain_gate.py 五层）；"
                         "verdict=FAIL 不开跑（exit 2，结果落 coverage_eval.json）")
    ap.add_argument("--gate-render-z", dest="gate_render_z", default=None,
                    help="预检层③渲染层 z 网格 npz（可选；缺省=层③ SKIP 注记）")
    ap.add_argument("--gate-hull-clearance", dest="gate_hull_clearance", action="store_true",
                    help="预检第六层凸包净空（票 158 刀 5；mujoco 射线三查，缺省关）")
    args = ap.parse_args()

    plan_path = Path(args.plan) if args.plan else scene_l0.scenes_root() / args.scene / "coverage_patrol.json"
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    wps = plan["waypoints_enu"]
    policy_path = Path(args.policy)
    if not policy_path.is_absolute():
        policy_path = PKG_DIR / policy_path
    npz = np.load(policy_path)
    lidar_params = LidarParams.from_json(args.lidar)

    # 票 133 刀 1b：地形符合性预检（五层；FAIL 不开跑，PASS/WARN 照跑并随 summary 落盘）
    gate_report = None
    if args.terrain_gate:
        import terrain_gate
        spawn = None
        if args.dog_cfg:
            spawn = json.loads((scene_l0.scenes_root() / args.scene / args.dog_cfg)
                               .read_text(encoding="utf-8")).get("spawn_enu")
        if spawn is None:
            cfg = scene_l0.load_dog_cfg(args.scene)
            spawn = cfg.get("spawn_enu") if cfg else None
        if spawn is None:
            spawn = plan.get("spawn_enu", [0.0, 0.0])
        gate_segs = terrain_gate.route_from_plan(plan, spawn)
        gg = terrain_gate.load_dog_grid(args.scene)
        gate_report = terrain_gate.run_gate(gate_segs, gg, terrain_gate.grid_features(gg),
                                            terrain_gate.load_src_grid(args.scene),
                                            terrain_gate.load_render_z(args.gate_render_z))
        if args.gate_hull_clearance:
            hc = terrain_gate.hull_clearance_report(gate_segs, args.scene)
            gate_report["hull_clearance"] = hc
            gate_report["verdict"] = terrain_gate.worst_verdict(gate_report["verdict"],
                                                                hc["verdict"])
        gate_report["scene"] = args.scene
        gate_report["route_source"] = str(plan_path)
        if gate_report["verdict"] == "FAIL":
            out = Path(args.out)
            out.mkdir(parents=True, exist_ok=True)
            (out / "coverage_eval.json").write_text(json.dumps(
                {"plan": str(plan_path), "policy": str(policy_path), "robot": args.robot,
                 "terrain_gate": gate_report, "episodes": [],
                 "aborted": "terrain_gate FAIL 预检不开跑（票 133 刀 1b 契约）"},
                ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"[gate] FAIL——不开跑: snap={gate_report['snap']} segments="
                  f"{ {s['name']: s['verdict'] for s in gate_report['segments']} }", flush=True)
            sys.exit(2)
        print(f"[gate] verdict={gate_report['verdict']} 预检通过，开跑", flush=True)

    walk_npz = Path(args.walk_cache) if args.walk_cache else None
    if walk_npz is not None:
        z = np.load(walk_npz)
        wmeta = {"res": float(z["meta_res"]), "x0": float(z["meta_x0"]), "y0": float(z["meta_y0"]),
                 "nx": int(z["meta_nx"]), "ny": int(z["meta_ny"]),
                 "bbox": (z["bbox"][0].tolist(), z["bbox"][1].tolist())}
        walk = z["walk"].astype(bool)
    else:
        cached = load_walk_cache(args.scene)
        if cached is None:
            print("[eval] coverage_walk.npz 缺失——先跑 coverage_plan.py(评测需同一可走性口径)", flush=True)
            sys.exit(2)
        walk, wmeta = cached

    nominal_dr = {"friction": None, "mass": None, "pd": None, "torque": None}
    # 票 124/130：obs 维度即判据（47=相位 / 234=相位+高度扫描）
    obs_dim = int(npz["W0"].shape[1])
    from env_scene import SceneVelocityEnv  # noqa: E402  (mujoco；预检 FAIL 路径不触达)
    env = SceneVelocityEnv(robot=args.robot, scene=args.scene, dr_cfg=nominal_dr,
                           dog_cfg=args.dog_cfg, gait_phase=bool(obs_dim >= 47),
                           height_scan=bool(obs_dim >= 47 + hs.SCAN_DIM))
    lo, hi = np.asarray(env.scene_info["bbox_min"]), np.asarray(env.scene_info["bbox_max"])
    mg = lidar_params.range_m + 2.0
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    episodes = []
    all_rows = []
    for ep in range(args.episodes):
        gmap = GridMap.from_bbox(res=0.25, bbox=(lo[0] - mg, lo[1] - mg, hi[0] + mg, hi[1] + mg))
        cloud = CloudAccumulator(voxel=0.15)
        follower = WaypointFollower(wps, cfg=PursuitConfig(v_cmd=args.v_cmd,
                                                           tolerance=args.tolerance,
                                                           steer=args.steer,
                                                           turn_vx_floor=args.turn_vx_floor),
                                    loop=False)
        dumper = ScanDumper(lidar_params, meta={
            "scene": args.scene, "robot": args.robot,
            "policy": str(policy_path), "seed": args.seed0 + ep,
            "row_dt": 0.02,
            "imu": None if args.no_imu else json.loads(args.imu)}) if args.dump_scans else None
        imu = None if (args.no_imu or dumper is None) else ImuSim(json.loads(args.imu),
                                                                  seed=args.seed0 + ep)
        mag = None if (args.mag is None or dumper is None) else MagSim(json.loads(args.mag),
                                                                       seed=args.seed0 + ep)
        res, rows = run_episode(env, follower, npz, lidar_params, args.seed0 + ep,
                                args.budget, gmap, cloud, dumper=dumper, imu=imu,
                                mag=mag)
        cov = coverage_metrics(rows, walk, wmeta, gmap, lidar_params.range_m,
                               float(plan.get("lane_spacing_m", 12.0)))
        res["coverage"] = cov
        res["cloud_n"] = len(cloud)
        episodes.append(res)
        all_rows.append(rows)
        with open(out / f"trajectory_ep{ep}.csv", "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["t"])
            w.writeheader()
            w.writerows(rows)
        # 证据:三态地图 PNG + 轨迹/规划俯视图 + 点云 PLY
        save_map_png(gmap.snapshot(), out / f"map_ep{ep}.png", bbox=gmap.bbox(),
                     traj=[(r["x"], r["y"]) for r in rows],
                     title=f"{args.scene} coverage patrol L2 known-pose mapping ep{ep}")
        plot_topdown(env, plan, walk, wmeta, rows, out / f"topdown_ep{ep}.png",
                     f"{args.scene} 覆盖巡检 ep{ep} ({res['result']}, "
                     f"cov_obs {cov['cov_observed']:.1%})")
        write_ply(cloud.array(), out / f"cloud_ep{ep}.ply")
        if args.dump_scans and dumper is not None and len(dumper):
            npz_path = dumper.save(out / f"scans_ep{ep}.npz")
            print(f"[saved] {npz_path} ({len(dumper)} scans)", flush=True)
        print(f"[eval] ep{ep} result={res['result']} wp={res['waypoints_reached']}/"
              f"{res['waypoints_total']} cov_prox={cov['cov_proximity']:.1%} "
              f"cov_obs={cov['cov_observed']:.1%} path={res['path_len_m']}m "
              f"sim={res['sim_s']}s wall={res['wall_s']}s scans={res['n_scans']} "
              f"({res['scan_ms_mean']}ms mean)", flush=True)

    summary = {
        "scene": env.export_scene_json(), "plan": str(plan_path),
        "policy": str(policy_path), "robot": args.robot,
        "lidar": lidar_params.to_dict(),
        "imu": None if args.no_imu else json.loads(args.imu),
        "follower": {"v_cmd": args.v_cmd, "tolerance": args.tolerance, "loop": False,
                     "steer": args.steer},
        "budget_s": args.budget, "dump_scans": bool(args.dump_scans),
        "terrain_gate": gate_report,
        "episodes": episodes,
    }
    (out / "coverage_eval.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2),
                                            encoding="utf-8")
    print(f"[saved] {out / 'coverage_eval.json'}", flush=True)


def plot_topdown(env, plan, walk, wmeta, rows, out_png, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(12, 6))
    ny, nx = walk.shape
    ax.imshow(np.where(walk, 1, 0), cmap="Greens", vmin=0, vmax=2, origin="lower", alpha=0.35,
              extent=[wmeta["x0"], wmeta["x0"] + nx * wmeta["res"],
                      wmeta["y0"], wmeta["y0"] + ny * wmeta["res"]])
    wps = np.asarray(plan["waypoints_enu"])
    ax.plot(wps[:, 0], wps[:, 1], "k--", lw=0.8, alpha=0.6, label="plan")
    if rows:
        ax.plot([r["x"] for r in rows], [r["y"] for r in rows], color="#e8b74a", lw=1.1,
                alpha=0.9, label="trajectory")
    sx, sy = plan["spawn_enu"][:2]
    ax.plot(sx, sy, "g^", ms=10, label="spawn")
    ax.set_title(title)
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_aspect("equal")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def write_ply(pts: np.ndarray, out_path: Path):
    """累积点云 ASCII PLY(世界系 m;可导入任意点云工具核验)。"""
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(f"ply\nformat ascii 1.0\nelement vertex {len(pts)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n")
        for p in pts:
            f.write(f"{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}\n")


if __name__ == "__main__":
    main()
