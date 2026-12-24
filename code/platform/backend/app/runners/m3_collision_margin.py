"""M3 碰撞余量/穿模检测(票据 24):trace 全轨迹 vs 场景 CoACD 凸包集合量化。

口径(票据 24 验收 A4):
  - 穿模硬判:轨迹点是否落入任一碰撞凸包内部(凸包半空间精确判,非采样近似)
  - 净空量化:轨迹点到凸包表面的最小距离(凸包表面按 ~5cm 网格采样后 KDTree,近似值)
  - 机体半径:x500 机臂 ~0.3m,clearance < body_radius 记接近事件(不判穿模)

trace.csv 为 m3_fly_offboard 实时轨迹:世界系 NED(x_ned=北=世界 y,y_ned=东=世界 x,
z_ned=-z_world,OriginCalib 已消 EKF 原点歧义)→ ned_to_enu_world 直转场景系(同 gz 世界系)。
场景凸包 = assets/scenes/<scene>/model/meshes/collision/part_*.obj(scene_import 产物,
场景系 xy 居中/地板 z=0)。

用后端 venv python 运行(Windows 直接跑,证据分析件,不进 runner 链):
  python -m app.runners.m3_collision_margin --trace <trace.csv> --scene-dir <assets/scenes/<scene>> --out margin.json
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from app.runners.m3_frames import ned_to_enu_world

# 轨迹阶段过滤:idle=上电地面段、land=触地段(贴地非飞行事件,不参与穿模口径)
DEFAULT_EXCLUDE_PHASES = ("idle", "land")
SAMPLE_PITCH_M = 0.05  # 凸包表面采样间距
SAMPLE_CAP = 20_000  # 单凸包采样上限


def load_trace(path: Path, exclude_phases: tuple[str, ...] = DEFAULT_EXCLUDE_PHASES) -> tuple[np.ndarray, list[str], list[float]]:
    """读 trace.csv → (ENU 点集 [N,3], phase 列表, t_s 列表)。世界系 NED→ENU。"""
    pts, phases, times = [], [], []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                phase = (row.get("phase") or "").strip()
                if phase in exclude_phases:
                    continue
                n, e, d = float(row["x_ned"]), float(row["y_ned"]), float(row["z_ned"])
                x_e, y_n, z_u = ned_to_enu_world(n, e, d)
                pts.append((x_e, y_n, z_u))
                phases.append(phase)
                times.append(float(row["t_s"]))
            except (KeyError, TypeError, ValueError):
                continue  # 跳过残行(尾行/截断行)
    if not pts:
        raise ValueError(f"trace 无可用飞行点(排除 {exclude_phases} 后为空):{path}")
    return np.asarray(pts, dtype=np.float64), phases, times


def load_hulls(scene_dir: Path) -> list[trimesh.Trimesh]:
    """读场景碰撞凸包(chunk 由 CoACD 产出,应为凸;非凸件保留做表面采样但跳过 inside 精判)。"""
    coll = Path(scene_dir) / "model" / "meshes" / "collision"
    chunks = sorted([*coll.glob("part_*.obj"), *coll.glob("shell_*.obj")])
    if not chunks:
        raise FileNotFoundError(f"碰撞 chunk 缺失:{coll}(scene_import 产物)")
    return [trimesh.load(c, force="mesh", process=False) for c in chunks]


def _hull_planes(mesh: trimesh.Trimesh) -> tuple[np.ndarray, np.ndarray]:
    """凸包面平面外推:(outward normals [F,3], offsets [F]),offset = dot(n, 面顶点)。"""
    normals = np.asarray(mesh.face_normals, dtype=np.float64)
    tris = np.asarray(mesh.triangles, dtype=np.float64)
    centers = tris.mean(axis=1)
    # 面法线统一朝外(以包围盒中心为内参考,凸包上等价于质心)
    inner = mesh.bounds.mean(axis=0)
    flip = ((normals * (centers - inner)).sum(axis=1) < 0)
    normals = np.where(flip[:, None], -normals, normals)
    offsets = np.einsum("ij,ij->i", normals, tris[:, 0, :])
    return normals, offsets


def _inside_depths(points: np.ndarray, mesh: trimesh.Trimesh) -> np.ndarray:
    """逐点对单个凸包的「内部深度」:inside 时 = 到最近面平面的距离(深度下界),outside = 0。"""
    normals, offsets = _hull_planes(mesh)
    s = points @ normals.T - offsets  # [N, F] 平面符号距(外正)
    s_max = s.max(axis=1)
    return np.maximum(-s_max, 0.0)


def sample_surface_points(hulls: list[trimesh.Trimesh]) -> np.ndarray:
    """凸包表面采样(按面积 ~5cm 网格,单凸包封顶)→ 净空 KDTree 底座。"""
    out = []
    for m in hulls:
        n = int(np.clip(m.area / SAMPLE_PITCH_M**2, 64, SAMPLE_CAP))
        pts, _ = trimesh.sample.sample_surface(m, n)
        out.append(np.asarray(pts, dtype=np.float64))
    return np.vstack(out)


def analyze(trace: Path, scene_dir: Path, body_radius_m: float = 0.3,
            exclude_phases: tuple[str, ...] = DEFAULT_EXCLUDE_PHASES) -> dict:
    points, phases, times = load_trace(Path(trace), exclude_phases)
    hulls = load_hulls(Path(scene_dir))
    n_convex = sum(1 for m in hulls if m.is_convex)

    # 穿模:逐凸包半空间精判(非凸 chunk 跳过精判,只进表面采样)
    depth = np.zeros(len(points))
    for m in hulls:
        if m.is_convex:
            depth = np.maximum(depth, _inside_depths(points, m))

    # 净空:全凸包表面采样 KDTree
    tree = cKDTree(sample_surface_points(hulls))
    clearance, _ = tree.query(points, workers=-1)

    inside_mask = depth > 0.0
    close_mask = (~inside_mask) & (clearance < body_radius_m)

    per_phase: dict[str, float] = {}
    for ph in sorted(set(phases)):
        idx = [i for i, p in enumerate(phases) if p == ph]
        per_phase[ph] = round(float(clearance[idx].min()), 3)

    penetrations = [
        {"t_s": round(times[i], 2), "phase": phases[i],
         "enu": [round(float(v), 3) for v in points[i]],
         "depth_m": round(float(depth[i]), 3)}
        for i in np.flatnonzero(inside_mask)
    ]

    return {
        "scene": Path(scene_dir).name,
        "trace": str(trace).replace("\\", "/"),
        "body_radius_m": body_radius_m,
        "excluded_phases": list(exclude_phases),
        "points_total": int(len(points)),
        "phases_min_clearance_m": per_phase,
        "penetration_count": int(inside_mask.sum()),
        "penetration_max_depth_m": (round(float(depth.max()), 3) if inside_mask.any() else None),
        "penetrations": penetrations[:50],
        "min_clearance_m": round(float(clearance.min()), 3),
        "close_approach_count": int(close_mask.sum()),
        "hulls": {"count": len(hulls), "convex": n_convex,
                  "surface_samples": int(tree.data.shape[0])},
        "method": "convex half-space inside test + surface-sample(5cm) KDTree clearance",
        "verdict": "penetration" if inside_mask.any() else "no_penetration",
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="trace 全轨迹穿模/净空检测(票据 24)")
    ap.add_argument("--trace", required=True, help="trace.csv(m3_fly_offboard 世界系 NED)")
    ap.add_argument("--scene-dir", required=True, help="assets/scenes/<scene>(scene_import 产物)")
    ap.add_argument("--out", required=True, help="输出 margin.json")
    ap.add_argument("--body-radius", type=float, default=0.3, help="机体半径 m(接近事件阈值)")
    args = ap.parse_args()

    report = analyze(Path(args.trace), Path(args.scene_dir), body_radius_m=args.body_radius)
    Path(args.out).write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in (
        "scene", "points_total", "penetration_count", "penetration_max_depth_m",
        "min_clearance_m", "close_approach_count", "verdict")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
