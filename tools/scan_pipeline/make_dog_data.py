# 票 177 刀 3 · 狗端数据件四件套生成器(176 案头坐实的真实差距:mesh 场景包
# 有了,数据件全缺)。从扫描/重建产物派生:
#   dog_loop.json        spawn_enu=轨迹首点,yaw=首段航向;航点=轨迹弧长均匀抽稀
#                        (loop 环线口径;非闭合轨迹尾首直连补环)
#   coverage_walk.npz    可走栅格=扫描云足迹占用格(0.5m)∩ 地面高程带
#                        (格 z p25-p75 带宽 ≤1.2m 的格=可立;v1 云导出口径,
#                        mesh ray-ground 探针版=刀 4 E2E 后校准)
#   coverage_patrol.json 覆盖计划=复用平台 patrol_plan 蛇形/周界环回退(票 175
#                        同口径;对足迹范围 bbox 规划)
#   ground_terrain.npz   地面高程栅格(格 z p25,0.5m)——v1.1 起为 128b 混合世界
#                        schema(scene_l0.load_ground_terrain 直读),src 1=观测 0=兜底
# dog_loop.json 写入 l0_ground=terrain + cull_ground_hulls=true(混合世界=hautefort
# 同构:街面归 terrain hfield,凸包近似鼓包不进脚底——票 131 教训);结构=CoACD 凸包。
# 用法: python -I tools/scan_pipeline/make_dog_data.py \
#         --traj <trajectory_ep0.csv> --cloud <cloud_voxel.ply> --out-dir <场景包目录> \
#         [--scene-name scan_scene] [--spacing 8.0]
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "code" / "platform" / "backend"))


def read_ply_binary_xyz(path):
    with open(path, "rb") as f:
        hdr = []
        while True:
            line = f.readline().decode("ascii", "ignore").strip()
            hdr.append(line)
            if line == "end_header":
                break
        n = int(next(l.split()[-1] for l in hdr if l.startswith("element vertex")))
        data = f.read(n * 3 * 4)
    return np.frombuffer(data, dtype="<f4").reshape(n, 3).astype(np.float64)


def load_traj(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--traj", required=True)
    ap.add_argument("--cloud", required=True, help="cloud_voxel.ply(0.15m 体素云,足迹口径)")
    ap.add_argument("--out-dir", required=True, help="场景包目录(四件套落此)")
    ap.add_argument("--scene-name", default="scan_scene")
    ap.add_argument("--spacing", type=float, default=8.0, help="覆盖 lane 间距 m")
    ap.add_argument("--turn-r", type=float, default=5.0)
    ap.add_argument("--wp-step", type=float, default=5.0, help="环线航点抽稀步长 m")
    args = ap.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)

    # ---- 轨迹 → dog_loop.json ----
    rows = load_traj(args.traj)
    xy = np.array([[float(r["x"]), float(r["y"])] for r in rows])
    yaw0 = float(rows[0]["yaw"])
    # 弧长均匀抽稀;步长自适应=路径长/20(clamp 2-8m)。按累计弧长采样(非
    # 距上保留点距离——环形轨迹半径<步长时后者永不触发,E2E 实勘)
    seg = np.hypot(*(xy[1:] - xy[:-1]).T)
    path_len = float(seg.sum())
    wp_step = float(np.clip(path_len / 20.0, 2.0, args.wp_step))
    cum = np.concatenate([[0.0], np.cumsum(seg)])
    keep = [xy[0]]
    target = wp_step
    for i, c in enumerate(cum):
        if c >= target:
            keep.append(xy[i])
            target += wp_step
    if float(np.hypot(*(keep[0] - keep[-1]))) >= 3.0:
        pass  # 非闭合:WaypointFollower 尾首直连走回(loop=True 时自然成环)
    # 票 179 · 曲率连续化:弧长抽稀点过 _fillet_ring(单步转向 ≤45° 按构造,
    # 177 刀 4① 密集转角签名根治)+曲率审计入 note;patrol_plan 不可达时保原点列
    loop_wps = [[float(a), float(b)] for a, b in keep]
    curv_note = ""
    try:
        import sys as _sys
        _svcs = str(REPO / "code" / "platform" / "backend" / "app" / "services")
        if _svcs not in _sys.path:
            _sys.path.insert(0, _svcs)
        import patrol_plan as _pp
        loop_wps = _pp._fillet_ring(loop_wps)
        _curv = _pp._curvature_audit(loop_wps, True)
        curv_note = (f";票 179 曲率化 max_turn={_curv['max_turn_deg']}°/"
                     f"min_seg={_curv['min_seg_m']}m/超域 {_curv['n_over_domain']}")
    except Exception as e:
        curv_note = f";票 179 曲率化跳过({str(e)[:40]})"
    spawn = [round(float(xy[0][0]), 3), round(float(xy[0][1]), 3), round(yaw0, 3)]
    dog_loop = {
        "frame": "scene_local_enu_zup(与场景包 meta 同帧)",
        "profile": "custom_from_scan",
        "l0_ground": "terrain",
        "cull_ground_hulls": True,
        "spawn_enu": spawn,
        "waypoints_enu": [[round(float(a), 3), round(float(b), 3)] for a, b in loop_wps],
        "loop": True,
        "note": (f"票 177 刀 3:扫描轨迹派生环线(路径 {path_len:.0f}m,步长 "
                 f"{wp_step:.1f}m 抽稀 {len(keep)} 点;轨迹源={Path(args.traj).name})"
                 + curv_note),
    }
    (out / "dog_loop.json").write_text(json.dumps(dog_loop, ensure_ascii=False, indent=1),
                                       encoding="utf-8")

    # ---- 云足迹 → 可走/地面栅格(0.5m) ----
    P = read_ply_binary_xyz(args.cloud)
    res = 0.5
    ix = np.floor((P[:, 0] - P[:, 0].min()) / res).astype(np.int64)
    iy = np.floor((P[:, 1] - P[:, 1].min()) / res).astype(np.int64)
    nx, ny = int(ix.max()) + 1, int(iy.max()) + 1
    x0, y0 = float(P[:, 0].min()), float(P[:, 1].min())
    zgrid = np.full((ny, nx), np.nan)
    occ = np.zeros((ny, nx), dtype=bool)
    # 向量化分格 z 统计(格内 p25/p75 带宽 ≤1.2m=可立;地面 z=p25)
    idx1d = iy * nx + ix
    order = np.argsort(idx1d)
    idx_sorted = idx1d[order]
    zs_sorted = P[:, 2][order]
    bounds = np.searchsorted(idx_sorted, np.arange(nx * ny + 1) * 1)
    for cell in np.unique(idx_sorted):
        zc = zs_sorted[bounds[cell]:bounds[cell + 1]] if cell + 1 <= nx * ny else zs_sorted[bounds[cell]:]
        if len(zc) < 4:
            continue
        cy, cx = divmod(int(cell), nx)
        lo_z, hi_z = np.percentile(zc, [25, 75])
        if hi_z - lo_z <= 1.2:  # 薄带=可立地面;厚带=立面/结构
            zgrid[cy, cx] = lo_z
            occ[cy, cx] = True
    walk = occ & np.isfinite(zgrid)
    # 刀 4 E2E 校准(v1 缺陷实证:整格同面屋顶/立面 p25-p75 带宽也窄,烟测 67/846 格
    # 假阳性、最高 z=8.89m 顶格污染 z_max)——加全局地面带窗:格 z p25 须落在
    # 场景地面带 p50±0.6m 内。带内 0 格时(纯立面扫描等)退回旧口径如实注记。
    ground_p50 = float(np.nanpercentile(zgrid, 50)) if np.isfinite(zgrid).any() else 0.0
    band = walk & (np.abs(zgrid - ground_p50) <= 0.6)
    band_note = ""
    if band.sum() > 0:
        walk = band
    else:
        band_note = "(带窗 0 格,退回旧口径)"
    np.savez_compressed(out / "coverage_walk.npz", walk=walk,
                        meta_res=np.float64(res), meta_x0=np.float64(x0),
                        meta_y0=np.float64(y0))
    # ground_terrain.npz = 128b 混合世界 schema(scene_l0.load_ground_terrain 直读;
    # 刀 4 E2E 校准:v1 的 ground_z/meta_* 键面不为场景库所识别)。节点系=格心系
    # 平移半格:node j ↔ cell j 中心,lo=x0+res/2、hi=x0+(n-0.5)res——ground_z_at
    # 的 round((x-lo)/res) 映射回同格。src:1=地面带观测格,0=未观测/带外
    # (兜底 z=0 同语义;屋顶立面归凸包结构不进地形)。
    z_max = float(max(np.nanmax(zgrid[walk]), 0.05)) if walk.any() else 0.05
    z_fill = np.where(walk, zgrid, 0.0)
    np.savez_compressed(out / "ground_terrain.npz",
                        res=np.float64(res),
                        lo=np.array([x0 + res / 2, y0 + res / 2, 0.0]),
                        hi=np.array([x0 + (nx - 0.5) * res, y0 + (ny - 0.5) * res, z_max]),
                        nrow=np.int64(ny), ncol=np.int64(nx),
                        z_max=np.float64(z_max),
                        heights=np.clip(z_fill / z_max, 0.0, 1.0).astype(np.float32),
                        z=z_fill.astype(np.float32),
                        src=walk.astype(np.uint8),
                        note=("票 177 刀 3:扫描云地面带栅格(格 z p25,p50±0.6m 带窗);"
                              "src 1=地面带观测 0=未观测/带外兜底 z=0;几何源自仿真扫描,"
                              "GT 场景 Hautefort CC BY 4.0"))
    ground_z_m = round(ground_p50, 3) if np.isfinite(ground_p50) else None

    # ---- 覆盖计划(票 175 口径:对足迹 bbox 直规划,复用 _orient/_chamfer 几何) ----
    sys.path.insert(0, str(REPO / "code" / "platform" / "backend" / "app" / "services"))
    import patrol_plan as pp

    poly = [[x0, y0], [x0 + nx * res, y0], [x0 + nx * res, y0 + ny * res], [x0, y0 + ny * res]]
    # 直接用 patrol_plan 内核:_load_walk 读的是场景库路径——此处以已生成 npz 构造等价调用
    pp._load_walk = lambda scene: (walk, {"res": res, "x0": x0, "y0": y0,
                                          "nx": nx, "ny": ny})
    pp._scene_spawn = lambda scene: spawn[:2]
    try:
        plan = pp.plan_custom_range(args.scene_name, poly, spacing=args.spacing, turn_r=args.turn_r)
        plan_wps, plan_mode = plan["waypoints_enu"], plan["mode"]
        plan_reason, plan_wp_n = plan["fallback_reason"], plan["n_waypoints"]
    except Exception as e:  # 足迹带状周界断裂等 → 扫描航迹自身回退(已验证可走的覆盖路径)
        plan_wps, plan_mode = dog_loop["waypoints_enu"], "scan_route"
        plan_reason, plan_wp_n = f"足迹规划失败({str(e)[:44]})→ 扫描航迹回退(实走覆盖路径)", len(dog_loop["waypoints_enu"])
    cov = {
        "frame": "scene_local_enu_zup",
        "profile": "coverage_patrol",
        "spawn_enu": spawn,
        "waypoints_enu": plan_wps,
        "loop": True,
        "lane_spacing_m": args.spacing,
        "mode": plan_mode,
        "fallback_reason": plan_reason,
        "note": ("票 177 刀 3:云足迹可走栅格上的覆盖规划(蛇形主案/窄区周界环回退,"
                 "票 175 同口径);断裂/退化时回退扫描航迹自身=已验证可走覆盖路径"),
    }
    (out / "coverage_patrol.json").write_text(json.dumps(cov, ensure_ascii=False, indent=1),
                                              encoding="utf-8")

    summary = {
        "tool": "tools/scan_pipeline/make_dog_data.py(票 177 刀 3)",
        "scene": args.scene_name,
        "dog_loop": {"spawn_enu": spawn, "n_waypoints": len(keep), "loop": True},
        "walkable": {"cells": int(walk.sum()), "res_m": res,
                     "area_m2": round(int(walk.sum()) * res * res, 1)},
        "coverage_plan": {"mode": plan_mode, "n_waypoints": plan_wp_n,
                          "fallback_reason": plan_reason},
        "ground_z_m_suggested": ground_z_m,
        "ground_terrain": {"schema": "128b(scene_l0.load_ground_terrain 直读)",
                           "nrow": ny, "ncol": nx, "res_m": res,
                           "z_max": round(z_max, 3), "ground_band_cells": int(walk.sum()),
                           "observed_cells": int(occ.sum())},
        "walkable_caliber": f"足迹占用格∩薄高程带(≤1.2m)∩地面带窗(p50{ground_z_m:+.2f}±0.6m){band_note}",
        "l0_mode": "mesh + l0_ground=terrain + cull_ground_hulls(已写入 dog_loop.json;"
                   "混合世界=hautefort 同构,街面归 terrain,凸包近似鼓包不进脚底)",
        "note": ("v1.1 刀 4 E2E 校准:ground_terrain.npz 升 128b schema+dog_loop 写入"
                 "混合世界键+可走口径加全局地面带窗(烟测 67/846 屋顶立面假阳性剔除)。"
                 "多台阶/大高差场景(带窗外另有地面层)另行校准"),
    }
    (out / "dog_data_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1),
                                               encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
