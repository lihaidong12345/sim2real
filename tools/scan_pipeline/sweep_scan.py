# 票 177 刀 1 · 离线稠密扫描工具(t176_sweep.py 收编,去 hautefort 硬编码)。
# 离线扫描 = 直接 mj_ray 多环稠密(缺省冻结档=票 176 实测:48 环 -85°..+55° ×
# 720 方位,12m 量程,2Hz,传感器=基座中心),绕过 LidarParams 校验(t169c 先例,
# 48 环超在线 LAYERS_RANGE(1,4) 域=票 174 离线档同口径);进程内 monkeypatch
# eval_coverage.lidar_scan,零产品代码。RL 主线零触碰契约:扫描不回灌控制,
# 附轨迹零扰动收据(--ref-traj 给定时,trajectory 逐位 array_equal 口径)。
# 用法: code/.venv/Scripts/python.exe -I -X utf8 tools/scan_pipeline/sweep_scan.py \
#         --scene hautefort --ckpt <dir>/K03.8 --out <dir> [--budget-s 600] \
#         [--plan coverage_patrol.json] [--ref-traj <trajectory_ep0.csv>] [--vCmd 0.5]
# 产物: <out>/{cloud_raw.ply,cloud_voxel.ply,frames.npz,trajectory_ep0.csv,
#       coverage_eval.json,sweep_summary.json}
import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
M4P = REPO / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(M4P))

# ---- 冻结扫描器参数(票 176 实测档;CLI 仅暴露预算/路线,几何档不开放=口径冻结) ----
N_RINGS = 48
ELEV_DEG = (-85.0, 55.0)      # 仰角线性均匀含端点
N_AZ = 720                    # 方位均匀,全向
RANGE_M = 12.0
RATE_HZ = 2.0                 # 仿真时钟节流
STEER = "unicycle"
TURN_VX_FLOOR = 0.25
SEED = 7

_elev = None
_az = None
BASE = None
N_RAYS = None
GRP = None
_frames = []   # 每帧 dict: origin(3,), yaw, hit_xyz(M,3), scan_ms


def _init_rays():
    global _elev, _az, BASE, N_RAYS, GRP
    import numpy as np
    import lidar_sim

    _elev = np.deg2rad(np.linspace(ELEV_DEG[0], ELEV_DEG[1], N_RINGS))
    _az = 2.0 * np.pi * np.arange(N_AZ) / N_AZ
    _ce = np.repeat(np.cos(_elev), N_AZ)
    _se = np.repeat(np.sin(_elev), N_AZ)
    BASE = np.stack([_ce * np.tile(np.cos(_az), N_RINGS),
                     _ce * np.tile(np.sin(_az), N_RINGS),
                     _se], axis=1)
    N_RAYS = N_RINGS * N_AZ
    GRP = lidar_sim.RAY_GROUP_SCENE


def scan_3d(model, data, params, x, y, z_base, yaw, geomgroup=None):
    """一帧 3D 稠密扫描(冻结口径):基座中心全向多环 mj_ray,世界系。"""
    import time as _t

    import numpy as np

    t0 = _t.perf_counter()
    c, s = np.cos(yaw), np.sin(yaw)
    bx, by, bz = BASE[:, 0], BASE[:, 1], BASE[:, 2]
    dirs = np.stack([c * bx - s * by, s * bx + c * by, bz], axis=1)  # (N,3) 单位向量
    pnt = np.array([x, y, z_base], dtype=np.float64)
    dists = np.empty(N_RAYS, dtype=np.float64)
    gid = np.array([-1], dtype=np.int32)
    grp = GRP if geomgroup is None else geomgroup
    import mujoco  # noqa: E402

    for i in range(N_RAYS):
        dists[i] = mujoco.mj_ray(model, data, pnt, dirs[i], grp, True, -1, gid)
    hit = (dists >= 0.0) & (dists <= RANGE_M)   # 量程语义同 lidar_sim.scan
    d = np.where(hit, dists, RANGE_M)
    endp = pnt[None, :] + d[:, None] * dirs     # hit=命中点 / miss=量程端点
    hxyz = endp[hit]
    ms = (_t.perf_counter() - t0) * 1000.0
    _frames.append({"origin": pnt.copy(), "yaw": float(yaw),
                    "hit_xyz": hxyz.astype(np.float32), "scan_ms": ms})
    return {
        "params": params,
        "dists": np.where(hit, dists, -1.0).astype(np.float32),
        "endpoints": endp.astype(np.float32),
        "hit_xyz": hxyz.astype(np.float32),
        "n_hits": int(hit.sum()),
        "n_rays": N_RAYS,
        "elapsed_ms": round(ms, 3),
    }


def write_ply_binary(pts, path: str):
    """binary_little_endian PLY(float32 x/y/z;世界系)。"""
    import numpy as np

    pts = np.ascontiguousarray(pts, dtype="<f4")
    with open(path, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\n"
                 "property float x\nproperty float y\nproperty float z\nend_header\n").encode("ascii"))
        f.write(pts.tobytes())


def occ_footprint(x, y, cell=0.5):
    """0.5m 占格足迹面积与密度(t169b 同式,覆盖率代理)。"""
    import numpy as np

    cx = np.floor(np.asarray(x) / cell).astype(np.int64)
    cy = np.floor(np.asarray(y) / cell).astype(np.int64)
    ncell = len(np.unique(cx * 1000003 + cy))
    area = ncell * cell * cell
    return {"n_cells": int(ncell), "area_m2": round(area, 1),
            "density_pts_m2": round(float(len(x) / area), 1) if area > 0 else None}


def main():
    import numpy as np

    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--ckpt", required=True, help="策略 ckpt 目录(含 policy.npz)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--plan", default=None, help="航点计划 JSON(缺省=场景 coverage_patrol.json)")
    ap.add_argument("--budget-s", type=float, default=600.0)
    ap.add_argument("--ref-traj", default=None, help="参照轨迹 CSV(零扰动收据;缺省跳过)")
    ap.add_argument("--vCmd", type=float, default=0.5)
    args = ap.parse_args()

    import eval_coverage as ec
    import height_scan as hs
    import lidar_sim
    from env_scene import SceneVelocityEnv
    from lidar_sim import CloudAccumulator
    from slam_io import load_trajectory_csv
    import scene_l0
    from waypoint_nav import PursuitConfig, WaypointFollower

    _init_rays()
    global GRP
    t_all = time.perf_counter()
    os.makedirs(args.out, exist_ok=True)

    plan_path = (Path(args.plan) if args.plan
                 else scene_l0.scenes_root() / args.scene / "coverage_patrol.json")
    plan = json.loads(plan_path.read_text(encoding="utf-8"))
    policy_path = os.path.join(args.ckpt, "policy.npz")
    npz = np.load(policy_path)
    obs_dim = int(npz["W0"].shape[1])

    ec.lidar_scan = scan_3d  # 进程内替换,零产品代码改动
    nominal_dr = {"friction": None, "mass": None, "pd": None, "torque": None}
    env = SceneVelocityEnv(robot="b2", scene=args.scene, dr_cfg=nominal_dr,
                           dog_cfg=None, gait_phase=bool(obs_dim >= 47),
                           height_scan=bool(obs_dim >= 47 + hs.SCAN_DIM))
    lo, hi = np.asarray(env.scene_info["bbox_min"]), np.asarray(env.scene_info["bbox_max"])

    class NoGrid:
        """离线扫描不需要占据栅格(覆盖率用点足迹口径);no-op 免 34k 射线/帧 Bresenham。"""
        def integrate(self, *a, **k):
            return 0

    follower = WaypointFollower(plan["waypoints_enu"],
                                cfg=PursuitConfig(v_cmd=args.vCmd, tolerance=0.6,
                                                  steer=STEER, turn_vx_floor=TURN_VX_FLOOR),
                                loop=False)
    cloud = CloudAccumulator(voxel=0.15)
    res, rows = ec.run_episode(env, follower, npz, type("DuckLidar", (), {
        "rate_hz": RATE_HZ, "range_m": RANGE_M})(), seed=SEED, budget_s=args.budget_s,
        gmap=NoGrid(), cloud=cloud, dumper=None, imu=None, mag=None)
    wall_s = time.perf_counter() - t_all

    pts = [f["hit_xyz"] for f in _frames if len(f["hit_xyz"])]
    P = np.concatenate(pts, axis=0) if pts else np.zeros((0, 3), np.float32)
    write_ply_binary(P, os.path.join(args.out, "cloud_raw.ply"))
    write_ply_binary(cloud.array(), os.path.join(args.out, "cloud_voxel.ply"))
    origins = np.stack([f["origin"] for f in _frames])
    np.savez_compressed(os.path.join(args.out, "frames.npz"),
                        origins=origins, yaw=np.array([f["yaw"] for f in _frames]),
                        scan_ms=np.array([f["scan_ms"] for f in _frames]),
                        n_hits=np.array([f["hit_xyz"].shape[0] for f in _frames], dtype=np.int64),
                        elev_deg_lo=ELEV_DEG[0], elev_deg_hi=ELEV_DEG[1],
                        n_rings=N_RINGS, n_az=N_AZ, range_m=RANGE_M, rate_hz=RATE_HZ)
    fields = ["t", "x", "y", "z", "yaw", "cmd_vx", "cmd_vy", "cmd_wyaw", "vx", "vy", "wz",
              "wp_index", "wp_dist", "cross_track", "tilt_deg"]
    with open(os.path.join(args.out, "trajectory_ep0.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)

    # 零扰动收据:与参照轨迹前缀逐位比较(合同=RL 主线零触碰)
    traj_ok = None
    if args.ref_traj and os.path.isfile(args.ref_traj):
        ref = load_trajectory_csv(args.ref_traj)
        mine = {k: np.array([r[k] for r in rows], dtype=np.float64) for k in ("t", "x", "y", "z", "yaw")}
        n = min(len(mine["t"]), len(ref["t"]))
        prefix_ok = all(np.array_equal(mine[k][:n], ref[k][:n]) for k in ("t", "x", "y", "z", "yaw"))
        traj_ok = {"prefix_rows_compared": int(n), "prefix_array_equal": bool(prefix_ok),
                   "my_rows": int(len(mine["t"])), "ref_rows": int(len(ref["t"])),
                   "full_length_match": len(mine["t"]) == len(ref["t"])}

    scan_ms = np.array([f["scan_ms"] for f in _frames])
    nh = np.array([f["hit_xyz"].shape[0] for f in _frames], dtype=np.int64)
    summary = {
        "tool": "tools/scan_pipeline/sweep_scan.py(票 177 刀 1;t176_sweep 收编)",
        "date": time.strftime("%Y-%m-%d"),
        "scene": args.scene, "plan": str(plan_path), "policy": policy_path,
        "seed": SEED, "budget_s": args.budget_s,
        "scanner": {"n_rings": N_RINGS, "elev_deg": list(ELEV_DEG), "n_az": N_AZ,
                    "rays_per_frame": N_RAYS, "range_m": RANGE_M, "rate_hz": RATE_HZ,
                    "mount": "dog base center (z_base), no offset",
                    "bypass": "direct mj_ray, LidarParams not constructed(t169c 先例;票 174 离线档同口径)"},
        "episode": {"result": res["result"], "fell": res["fell"], "stuck": res["stuck"],
                    "waypoints_reached": res["waypoints_reached"],
                    "waypoints_total": res["waypoints_total"],
                    "sim_s": res["sim_s"], "wall_s": res["wall_s"],
                    "steps": res["steps"], "path_len_m": res["path_len_m"],
                    "route_complete": res["result"] == "completed"},
        "scan": {"n_frames": len(_frames), "n_points_raw": int(len(P)),
                 "n_points_voxel015": int(len(cloud)),
                 "hits_per_frame_mean": round(float(nh.mean()), 1) if len(nh) else 0,
                 "scan_ms_mean": round(float(scan_ms.mean()), 1) if len(scan_ms) else 0,
                 "scan_ms_p95": round(float(np.percentile(scan_ms, 95)), 1) if len(scan_ms) else 0,
                 "wall_s_total": round(wall_s, 1)},
        "coverage_proxy": occ_footprint(P[:, 0], P[:, 1]) if len(P) else None,
        "scene_bbox": {"min": lo.tolist(), "max": hi.tolist()},
        "cloud_z_range_m": [round(float(P[:, 2].min()), 3), round(float(P[:, 2].max()), 3)] if len(P) else None,
        "trajectory_perturbation_free": traj_ok,
        "ref_trajectory": args.ref_traj,
    }
    with open(os.path.join(args.out, "sweep_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    cov = json.loads(json.dumps({
        "scene": env.export_scene_json(), "plan": str(plan_path), "policy": policy_path,
        "robot": "b2", "lidar": {"kind": "offline_3d_dense", **summary["scanner"]},
        "episodes": [res]}))
    with open(os.path.join(args.out, "coverage_eval.json"), "w", encoding="utf-8") as f:
        json.dump(cov, f, ensure_ascii=False, indent=1, default=str)
    print(json.dumps({k: summary[k] for k in ("episode", "scan", "coverage_proxy",
                                              "trajectory_perturbation_free")}, ensure_ascii=False, indent=1))
    print(f"[saved] {args.out}  wall={wall_s:.0f}s", flush=True)


if __name__ == "__main__":
    main()
