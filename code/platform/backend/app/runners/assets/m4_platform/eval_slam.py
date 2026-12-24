# M4 平台自持训练包 · SLAM 回放评测（票 127 刀 1）
# 离线回放 --dump-scans 数据集 → 估计器（slam_pose.METHODS,零真值输入）→ 评测三件
# （slam_eval）→ 报告 JSON + 证据 PNG。真值只进本 runner 的评测段,估计器可见面 =
# EstInput（slam_io 物理隔离）。
# 用法（code/.venv）:python eval_slam.py --run eval_out/coverage_kannonzaki_scans \
#   --method dead_reckoning|icp_odometry [--ep 0]
# 产物（--run 目录内）:slam_report_<method>.json + slam_traj_<method>.png +
#   slam_drift_<method>.png + map_ref_ep{n}.npz/png（真值建图,方法间共享缓存）+
#   map_est_<method>.png。两基线入册后,刀 2 CSM 以同 runner 同口径对比。
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from grid_map import GridMap, save_png as save_map_png  # noqa: E402
from slam_csm import (CsmConfig, CsmReport, LioConfig, csm_odometry,  # noqa: E402
                      lio_odometry)
from slam_eval import (RpeDelta, align_poses, ate, cum_arclength,  # noqa: E402
                       drift_bins, drift_curve, map_score,
                       wallline_offset)
from slam_io import load_replay  # noqa: E402
from slam_pose import IcpConfig, IcpReport, METHODS  # noqa: E402

ALL_METHODS = sorted({**METHODS, "csm_odometry": csm_odometry,
                      "lio_odometry": lio_odometry})

RPE_DELTAS = [RpeDelta("time", 1.0), RpeDelta("time", 10.0), RpeDelta("time", 30.0),
              RpeDelta("dist", 10.0), RpeDelta("dist", 50.0), RpeDelta("dist", 100.0)]
MAP_RES = 0.25  # 与 grid_map/118 口径一致


def method_label(method: str) -> str:
    """PNG 标题短标签（中文可读,避免长方法名撑破图）。"""
    return {"dead_reckoning": "DR 纯航位推算", "icp_odometry": "ICP",
            "csm_odometry": "CSM", "lio_odometry": "LIO 激光-惯性"}.get(method, method)


def scan_endpoints_world(dists: np.ndarray, angles: np.ndarray, pose: np.ndarray,
                         range_m: float) -> tuple[np.ndarray, np.ndarray]:
    """一帧扫描世界系终点 (N,2) + hit 掩码（miss 线 = 量程端点,free 积分口径与
    lidar_sim/grid_map 在线语义一致:dists 里 miss=-1,端点按量程重构）。"""
    d_eff = np.where(dists > 0, dists, range_m)
    body = d_eff[:, None] * np.stack([np.cos(angles), np.sin(angles)], axis=1)
    c, s = np.cos(pose[2]), np.sin(pose[2])
    R = np.array([[c, -s], [s, c]])
    return body @ R.T + pose[:2], dists > 0


def map_bbox(dists: np.ndarray, angles: np.ndarray, poses: np.ndarray,
             range_m: float, pad: float = 1.0) -> tuple[float, float, float, float]:
    d_eff = np.where(dists > 0, dists, range_m)
    pts = []
    for k in range(0, len(poses), 10):  # bbox 用 1s 采样足够
        body = d_eff[k][:, None] * np.stack([np.cos(angles), np.sin(angles)], axis=1)
        c, s = np.cos(poses[k, 2]), np.sin(poses[k, 2])
        pts.append(body[::10] @ np.array([[c, -s], [s, c]]).T + poses[k, :2])
    pts = np.concatenate(pts)
    return (float(pts[:, 0].min() - pad), float(pts[:, 1].min() - pad),
            float(pts[:, 0].max() + pad), float(pts[:, 1].max() + pad))


def build_map(dists: np.ndarray, angles: np.ndarray, poses: np.ndarray, range_m: float,
              bbox: tuple, res: float = MAP_RES) -> GridMap:
    """离线三态建图（同 GridMap.integrate 语义:hit 格 occupied 计数,沿途 free 计数）。"""
    gmap = GridMap.from_bbox(res=res, bbox=bbox)
    t0 = time.perf_counter()
    for k in range(len(poses)):
        end, hit = scan_endpoints_world(dists[k], angles, poses[k], range_m)
        gmap.integrate(poses[k, 0], poses[k, 1], end, hit)
        if k % 2000 == 0:
            print(f"[map] {k}/{len(poses)} scans "
                  f"({time.perf_counter() - t0:.0f}s)", flush=True)
    return gmap


def comparison_grid(hits: np.ndarray, passes: np.ndarray) -> np.ndarray:
    """SLAM 建图对比专用口径:occupied = hits>0,free = passes>0,其余 unknown。

    GridMap.snapshot 的 hits≥passes 规则在 24k 扫描累积下被掠射穿越淹没
    （Bresenham 整数路径贴墙行→表面格 passes ≫ hits,实测全墙翻 free;118 在线
    L2 图同规则同样 0 占格——新旧 map png 像素级核验,如实入册）。本仿真 mj_ray
    精确几何无传感器噪声,任一命中即真实表面;grid_map 本体不动（L2 契约/UI/
    cov_obs 非 unknown 语义不受影响）,本规则仅用于 eval 侧建图对比。
    """
    return np.where(hits > 0, 2, np.where(passes > 0, 1, 0)).astype(np.uint8)


def plot_traj(ref: np.ndarray, est: np.ndarray, out_png: Path, title: str):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    fig, ax = plt.subplots(figsize=(11, 7))
    ax.plot(ref[:, 0], ref[:, 1], color="#8a8f98", lw=1.0, label="真值（评测专用）")
    ax.plot(est[:, 0], est[:, 1], color="#e8b74a", lw=1.0, ls="--", label="估计（零真值输入）")
    ax.set_aspect("equal")
    ax.set_title(title)
    ax.legend()
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def plot_drift(s: np.ndarray, errs: np.ndarray, bins: dict, out_png: Path, title: str):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    matplotlib.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(11, 7), height_ratios=[2, 1])
    a1.plot(s, errs, lw=0.9, color="#d97474")
    a1.set_ylabel("对齐后 ATE (m)")
    a1.set_title(title)
    a1.grid(alpha=0.25)
    bs = bins["bins"]
    centers = [(b["s0"] + b["s1"]) / 2 for b in bs]
    a2.bar(centers, [b["mean"] for b in bs], width=bins["bin_m"] * 0.8, color="#7ea4c9")
    a2.set_xlabel("参考累计里程 (m)")
    a2.set_ylabel("每段 ATE 均值 (m)")
    a2.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def _estimate(method: str, inp, min_corr: int | None = None,
              lio_yaw_gain: float | None = None,
              lio_bias_gain: float | None = None) -> tuple[np.ndarray, dict | None]:
    """方法派发（各估计器报告统一转 dict;无报告方法返回 None）。"""
    if method == "icp_odometry":
        cfg = IcpConfig(min_corr=min_corr) if min_corr else IcpConfig()
        r = IcpReport()
        poses = METHODS[method](inp, cfg, report=r)
        return poses, {"n_fallback": r.n_fallback,
                       "d_max_last": round(r.d_max_hist[-1], 3),
                       "resid_median_last": round(r.resid_hist[-1], 4)}
    if method in ("csm_odometry", "lio_odometry"):
        r = CsmReport()
        if method == "lio_odometry":
            cfg = LioConfig(min_hits=min_corr) if min_corr else LioConfig()
            if lio_yaw_gain is not None:
                cfg.lio_yaw_gain = float(lio_yaw_gain)
            if lio_bias_gain is not None:
                cfg.bias_gain = float(lio_bias_gain)
            poses = lio_odometry(inp, cfg, report=r)
            return poses, {"n_fallback": r.n_fallback, "n_degraded": r.n_degraded,
                           "degrade_w_mean": round(float(np.mean(r.degrade_w_hist)), 4)
                           if r.degrade_w_hist else None,
                           "gyro": bool(inp.gyro is not None),
                           "lio_yaw_gain": cfg.lio_yaw_gain,
                           "bias_gain": cfg.bias_gain,
                           "bias_last_deg_s": round(float(np.rad2deg(r.bias_hist[-1])), 4)
                           if r.bias_hist else None}
        else:
            cfg = CsmConfig(min_hits=min_corr) if min_corr else CsmConfig()
            poses = csm_odometry(inp, cfg, report=r)
        return poses, {"n_fallback": r.n_fallback, "n_degraded": r.n_degraded,
                       "degrade_w_mean": round(float(np.mean(r.degrade_w_hist)), 4)
                       if r.degrade_w_hist else None,
                       "gyro": bool(inp.gyro is not None),
                       "bias_last_deg_s": round(float(np.rad2deg(r.bias_hist[-1])), 4)
                       if r.bias_hist else None}
    return METHODS[method](inp), None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", required=True, help="eval_coverage --dump-scans 产物目录")
    ap.add_argument("--method", required=True, choices=ALL_METHODS)
    ap.add_argument("--ep", type=int, default=0)
    ap.add_argument("--min-corr", type=int, default=None,
                    help="有效命中/对应下限（稀疏数据集调低;缺省=各方法默认）")
    ap.add_argument("--lio-yaw-gain", type=float, default=None,
                    help="LIO 扫描 yaw 慢修正增益（缺省=配置默认 0.05;0=纯陀螺）")
    ap.add_argument("--lio-bias-gain", type=float, default=None,
                    help="LIO 陀螺零偏在线估计增益（缺省=0 关闭）")
    ap.add_argument("--skip-map", action="store_true",
                    help="跳过估计建图/地图指标（48k 扫描约 10min/方法;轨迹指标不受影响）")
    ap.add_argument("--drift-bin-m", type=float, default=100.0,
                    help="漂移-距离分段粒度（米;票 134 短环口径=每圈分段,如 58.5;"
                         "缺省 100=既有口径）")
    args = ap.parse_args()

    t0 = time.perf_counter()
    rep = load_replay(args.run, args.ep)
    inp, truth, meta = rep.est, rep.truth, rep.meta
    print(f"[replay] {len(inp.t)} scans, rays={inp.dists.shape[1]}, "
          f"range={inp.range_m}m (load {time.perf_counter() - t0:.1f}s)", flush=True)

    t1 = time.perf_counter()
    est, rep_extra = _estimate(args.method, inp, args.min_corr,
                               args.lio_yaw_gain, args.lio_bias_gain)
    est_s = time.perf_counter() - t1
    print(f"[estimate] {args.method} done in {est_s:.1f}s"
          + (f", {rep_extra}" if rep_extra else ""), flush=True)

    ref = truth.pose
    errs_se2, stats_se2 = ate(est, ref, "se2")
    errs_org, stats_org = ate(est, ref, "origin")
    s_ref = cum_arclength(ref[:, :2])
    rpe_all = _rpe_safe(est, ref, inp.t, s_ref)
    s, curve = drift_curve(est, ref, "se2")
    bins = drift_bins(s, curve, bin_m=args.drift_bin_m)

    # 建图对比:两图同 bbox 同分辨率;估计图先用 ATE 主口径 SE(2) 对齐（survey §3 口径）
    est_al = align_poses(est, ref, "se2")
    gref = gest = None
    bbox = None
    if args.skip_map:
        ms, wl = {"skipped": True}, {"skipped": True}
        print("[map] skipped (--skip-map)", flush=True)
    else:
        ref_npz = rep.run_dir / f"map_ref_ep{args.ep}.npz"
        if ref_npz.exists():
            with np.load(ref_npz) as z:
                gref = comparison_grid(z["hits"], z["passes"])
                bbox = tuple(z["bbox"])
            print(f"[map] ref cached {ref_npz.name}", flush=True)
        else:
            bbox = map_bbox(inp.dists, inp.angles, ref, inp.range_m)
            gref_raw = build_map(inp.dists, inp.angles, ref, inp.range_m, bbox)
            gref = comparison_grid(gref_raw.hits, gref_raw.passes)
            np.savez(ref_npz, hits=gref_raw.hits.astype(np.uint32),
                     passes=gref_raw.passes.astype(np.uint32), bbox=np.asarray(bbox))
        gest_raw = build_map(inp.dists, inp.angles, est_al, inp.range_m, bbox)
        gest = comparison_grid(gest_raw.hits, gest_raw.passes)
        ms = map_score(gref, gest)
        ref_occ = np.argwhere(gref == 2)
        est_occ = np.argwhere(gest == 2)
        ref_xy = np.stack([bbox[0] + (ref_occ[:, 1] + 0.5) * MAP_RES,
                           bbox[1] + (ref_occ[:, 0] + 0.5) * MAP_RES], axis=1)
        est_xy = np.stack([bbox[0] + (est_occ[:, 1] + 0.5) * MAP_RES,
                           bbox[1] + (est_occ[:, 0] + 0.5) * MAP_RES], axis=1)
        wl = wallline_offset(ref_xy, est_xy)

    report = {
        "method": args.method, "run_dir": str(rep.run_dir), "ep": args.ep,
        "meta": meta, "n_scans": int(len(inp.t)),
        "path_len_m": round(float(s_ref[-1]), 2),
        "estimate_s": round(est_s, 1),
        "estimate_report": rep_extra,
        "ate_se2": stats_se2, "ate_origin": stats_org,
        "rpe": rpe_all,
        "drift_bin_m": args.drift_bin_m,
        "drift_bins": bins,
        "map_score": ms, "map_bbox": [round(v, 2) for v in bbox] if bbox else None,
        "wallline_offset": wl,
        "truth_isolation": "estimator input = EstInput(dists/angles/cmd_twist/t) only",
    }
    tag = args.method
    if args.min_corr is not None:
        tag += f"_mc{args.min_corr}"
    if args.method == "lio_odometry":
        if args.lio_yaw_gain is not None:
            tag += f"_yg{args.lio_yaw_gain:g}"
        if args.lio_bias_gain is not None:
            tag += f"_bg{args.lio_bias_gain:g}"
    out_json = rep.run_dir / f"slam_report_{tag}.json"
    out_json.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    plot_traj(ref, est_al, rep.run_dir / f"slam_traj_{tag}.png",
              f"{method_label(args.method)} vs 真值（ATE_se2 RMSE {stats_se2['rmse']:.2f} m / "
              f"{s_ref[-1]:.0f} m）")
    plot_drift(s, curve, bins, rep.run_dir / f"slam_drift_{tag}.png",
               f"漂移-距离曲线（{method_label(args.method)}）")
    if gref is not None:
        save_map_png(gref, rep.run_dir / f"map_ref_ep{args.ep}.png", bbox=bbox,
                     traj=[(r[0], r[1]) for r in ref], title="参考建图（真值位姿,L2 口径）")
        save_map_png(gest, rep.run_dir / f"map_est_{tag}.png", bbox=bbox,
                     traj=[(r[0], r[1]) for r in est_al],
                     title=f"估计建图（{method_label(args.method)},SE(2) 对齐后）")
    print(f"[saved] {out_json}", flush=True)
    print(f"[summary] {args.method}: ATE_se2 RMSE={stats_se2['rmse']}m mean={stats_se2['mean']}m "
          f"max={stats_se2['max']}m | origin RMSE={stats_org['rmse']}m | "
          f"map IoU={ms.get('iou', '-')} P={ms.get('precision', '-')} R={ms.get('recall', '-')} | "
          f"wallline median={wl.get('median', '-')}m p95={wl.get('p95', '-')}m", flush=True)


def _rpe_safe(est, ref, t, s_ref):
    try:
        return rpe_with_deltas(est, ref, t, s_ref)
    except Exception as e:  # 评测不因单指标异常整体失败,如实记录
        return {"error": repr(e)}


def rpe_with_deltas(est, ref, t, s_ref):
    from slam_eval import rpe

    return rpe(est, ref, t, RPE_DELTAS, s_ref=s_ref)


if __name__ == "__main__":
    main()
