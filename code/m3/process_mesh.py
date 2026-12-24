"""M3-I1: Replica mesh → Gazebo 资产处理（Windows 侧运行）.

输入: datasets/replica/<scene>/mesh.ply（体检确认 Z-up、米制）
输出:
  - <outdir>/visual.glb        顶点色可视化网格（居中、地板 z=0）
  - <outdir>/collision.stl     四边降面碰撞网格
  - <outdir>/process_report.json  变换、自由空间分析、建议出生点与航点环

坐标系约定：Gazebo Z-up；场景 bbox 中心 xy=原点，地板 z=0。
自由空间分析：以顶点云为占据代理，0.1m 柱状栅格统计飞行高度带的占用，
BFS 找最大连通自由区，内切圆定出生点，建议航点环逐点校验净空。
"""
import argparse
import json
import sys
from collections import deque
from pathlib import Path

import numpy as np
import open3d as o3d

GRID = 0.10  # 自由空间栅格分辨率 m


def bfs_dist(occ: np.ndarray) -> np.ndarray:
    """占用栅格 → 每格到最近占用格的 4 邻接距离（格数）。"""
    dist = np.full(occ.shape, np.inf)
    q = deque()
    for ox, oy in zip(*np.nonzero(occ)):
        dist[ox, oy] = 0.0
        q.append((int(ox), int(oy)))
    while q:
        cx, cy = q.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            ax, ay = cx + dx, cy + dy
            if 0 <= ax < occ.shape[0] and 0 <= ay < occ.shape[1] and dist[ax, ay] > dist[cx, cy] + 1:
                dist[ax, ay] = dist[cx, cy] + 1
                q.append((ax, ay))
    return dist


def free_space_analysis(verts: np.ndarray, floor_z: float, ceiling_z: float, report: dict) -> None:
    """飞行高度带占用栅格 + 出生点（全高净空柱）+ 航点环 + 直连路径校验."""
    band_lo, band_hi = floor_z + 0.5, min(floor_z + 1.7, ceiling_z - 0.3)
    full_lo = floor_z + 0.05

    # 统一栅格：全部顶点的 xy 包围盒（墙体全高存在 → 墙外区域必贴墙，杜绝"房间外净空"伪影）
    x0, y0 = verts[:, :2].min(axis=0)
    nx = int(np.ceil((verts[:, 0].max() - x0) / GRID)) + 1
    ny = int(np.ceil((verts[:, 1].max() - y0) / GRID)) + 1

    def occ_of(mask_z: np.ndarray) -> np.ndarray:
        occ = np.zeros((nx, ny), dtype=bool)
        sub = verts[mask_z]
        occ[((sub[:, 0] - x0) / GRID).astype(int), ((sub[:, 1] - y0) / GRID).astype(int)] = True
        return occ

    occ_all = occ_of(np.ones(len(verts), dtype=bool))
    occ_band = occ_of((verts[:, 2] > band_lo) & (verts[:, 2] < band_hi))
    occ_full = occ_of((verts[:, 2] > full_lo) & (verts[:, 2] < band_hi))
    d_all, d_band, d_full = bfs_dist(occ_all), bfs_dist(occ_band), bfs_dist(occ_full)

    # 分析域：包围盒内缩 0.25m。Replica 网格边界有开口（扫描未覆盖处无墙），
    # "远离几何"不等于"在室内"，必须夹在几何范围内
    xmax, ymax = verts[:, 0].max(), verts[:, 1].max()
    mx0, my0 = int(0.25 / GRID), int(0.25 / GRID)
    mx1, my1 = int((xmax - x0 - 0.25) / GRID), int((ymax - y0 - 0.25) / GRID)
    domain = np.zeros((nx, ny), dtype=bool)
    domain[mx0:mx1 + 1, my0:my1 + 1] = True

    # 出生点：域内地面到中空全高净空最大的格（px4 在世界原点 (0,0,0.1) 地面出生）
    d_spawn = np.minimum(d_all, d_full)
    d_spawn[~domain] = -1
    sbx, sby = np.unravel_index(np.argmax(d_spawn), d_spawn.shape)
    spawn_r = float(d_spawn[sbx, sby] * GRID)
    spawn_xy = [round(float(x0 + sbx * GRID), 3), round(float(y0 + sby * GRID), 3)]

    # 航点环心：域内飞行带净空最大的格（第一轮分析的室内内切圆位置）
    d_ring = d_band.copy()
    d_ring[~domain] = -1
    rbx, rby = np.unravel_index(np.argmax(d_ring), d_ring.shape)
    ring_c = [round(float(x0 + rbx * GRID), 3), round(float(y0 + rby * GRID), 3)]
    ring_c_clear = float(d_band[rbx, rby] * GRID)

    # 航点环：环心为圆心，半径 0.5m，8 点校验带内净空
    ring_r = 0.5
    ring = []
    ring_min_clear = None
    for k in range(8):
        ang = 2 * np.pi * k / 8
        wx, wy = ring_c[0] + ring_r * np.cos(ang), ring_c[1] + ring_r * np.sin(ang)
        gx, gy = int(round((wx - x0) / GRID)), int(round((wy - y0) / GRID))
        clear = d_band[gx, gy] * GRID if (0 <= gx < nx and 0 <= gy < ny) else 0.0
        ring.append({"x": round(float(wx), 3), "y": round(float(wy), 3), "clearance_m": round(float(clear), 2)})
        ring_min_clear = clear if ring_min_clear is None else min(ring_min_clear, clear)

    # 直连路径校验：出生点→环心→环点（飞行高度带），沿线每 0.05m 采样带内净空
    def line_clear(ax_: float, ay_: float, bx_: float, by_: float) -> float:
        n_s = max(2, int(np.hypot(bx_ - ax_, by_ - ay_) / 0.05))
        worst = np.inf
        for t in np.linspace(0, 1, n_s):
            px, py = ax_ + t * (bx_ - ax_), ay_ + t * (by_ - ay_)
            gx, gy = int(round((px - x0) / GRID)), int(round((py - y0) / GRID))
            c = d_band[gx, gy] * GRID if (0 <= gx < nx and 0 <= gy < ny) else 0.0
            worst = min(worst, c)
        return float(worst)

    path_min_clear = min(
        line_clear(spawn_xy[0], spawn_xy[1], ring_c[0], ring_c[1]),
        min(line_clear(ring_c[0], ring_c[1], p["x"], p["y"]) for p in ring),
    )

    report.update({
        "flight_band_m": [round(band_lo, 2), round(band_hi, 2)],
        "spawn_spot": {"x": spawn_xy[0], "y": spawn_xy[1],
                       "clearance_allz_m": round(float(d_all[sbx, sby] * GRID), 2),
                       "clearance_full_column_m": round(spawn_r, 2),
                       "usable": bool(spawn_r >= 0.3)},
        "waypoint_ring": {"center": ring_c, "center_clearance_m": round(ring_c_clear, 2),
                          "radius_m": ring_r, "min_clearance_m": round(float(ring_min_clear), 2),
                          "points": ring},
        "path_min_clearance_m": round(path_min_clear, 2),
        "note": "clearance=栅格距离场估计（0.1m 分辨率，占用点代理），需保守对待；"
                "Replica 网格边界有开口，域=包围盒内缩 0.25m",
    })


def write_stl(tri_pts: np.ndarray, path: Path) -> None:
    """手写二进制 STL（open3d 的 STL writer 在本机返回 ok=False，弃用）。"""
    n = np.cross(tri_pts[:, 1] - tri_pts[:, 0], tri_pts[:, 2] - tri_pts[:, 0])
    norm = np.linalg.norm(n, axis=1, keepdims=True)
    norm[norm == 0] = 1.0
    n = n / norm
    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(np.uint32(len(tri_pts)).tobytes())
        rec = np.zeros(len(tri_pts), dtype=np.dtype([
            ("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")]))
        rec["normal"] = n.astype("<f4")
        rec["v"] = tri_pts.astype("<f4")
        f.write(rec.tobytes())


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mesh", type=Path)
    ap.add_argument("--outdir", type=Path, required=True)
    ap.add_argument("--collision-tris", type=int, default=80000)
    args = ap.parse_args()
    args.outdir.mkdir(parents=True, exist_ok=True)

    mesh = o3d.io.read_triangle_mesh(str(args.mesh))
    verts = np.asarray(mesh.vertices)
    assert len(verts) > 0, "mesh 读取失败"

    # 变换：xy 居中、地板 z=0（地板 = 重力轴(Z)最低 1% 顶点的面积无关估计）
    floor_z = float(np.percentile(verts[:, 2], 1))
    center_xy = (verts[:, :2].min(axis=0) + verts[:, :2].max(axis=0)) / 2
    mesh.translate([-center_xy[0], -center_xy[1], -floor_z])
    verts = np.asarray(mesh.vertices)
    vmin, vmax = verts.min(axis=0), verts.max(axis=0)

    report = {
        "source": str(args.mesh),
        "vertices": len(verts),
        "triangles": len(mesh.triangles),
        "translation_applied": [-center_xy[0], -center_xy[1], -floor_z],
        "bbox_after": {"min": [round(float(x), 3) for x in vmin], "max": [round(float(x), 3) for x in vmax]},
    }
    free_space_analysis(verts, float(vmin[2]), float(vmax[2]), report)

    meshes_dir = args.outdir / "meshes"
    meshes_dir.mkdir(exist_ok=True)

    # 退化面过滤（零面积/微型三角会破坏物理引擎的 trimesh 构建）
    tri_idx = np.asarray(mesh.triangles)
    tri_pts = np.asarray(mesh.vertices)[tri_idx]
    areas = 0.5 * np.linalg.norm(np.cross(tri_pts[:, 1] - tri_pts[:, 0], tri_pts[:, 2] - tri_pts[:, 0]), axis=1)
    keep = areas > 1e-8
    clean = o3d.geometry.TriangleMesh()
    clean.vertices = o3d.utility.Vector3dVector(mesh.vertices)
    clean.triangles = o3d.utility.Vector3iVector(tri_idx[keep])
    if mesh.has_vertex_colors():
        clean.vertex_colors = o3d.utility.Vector3dVector(mesh.vertex_colors)
    clean.remove_unreferenced_vertices()

    # visual：顶点色 GLB。原始 57 万面/37MB 会被 assimp 拒载（票据 13 实测），降至 15 万面
    vis_mesh = clean.simplify_quadric_decimation(150000)
    vis_path = meshes_dir / "visual.glb"
    ok_vis = o3d.io.write_triangle_mesh(str(vis_path), vis_mesh, write_ascii=False, compressed=False)
    # collision：降面到 5 万——ODE trimesh（本机 gz 默认碰撞后端）对 57 万面
    # 构建碰撞数据直接断言崩溃（票据 13 实测），12 三角 cube 正常 → 量级问题
    col_mesh = clean.simplify_quadric_decimation(args.collision_tris)
    orig_tri = np.asarray(col_mesh.vertices)[np.asarray(col_mesh.triangles)]
    col_path = meshes_dir / "collision.stl"
    write_stl(orig_tri, col_path)
    ok_col = col_path.stat().st_size >= 84 + 50 * len(clean.triangles)
    report["collision_filtered_tris"] = {"kept": int(keep.sum()), "dropped": int((~keep).sum())}
    # 体检：碰撞网格 bbox 必须与场景 bbox 一致（曾因索引错配产出乱飞的三角形，机体穿地坠落）
    report["collision_bbox"] = {
        "min": [round(float(x), 2) for x in orig_tri.reshape(-1, 3).min(axis=0)],
        "max": [round(float(x), 2) for x in orig_tri.reshape(-1, 3).max(axis=0)],
        "bbox_match": bool(np.allclose(orig_tri.reshape(-1, 3).min(axis=0), vmin, atol=0.05)
                           and np.allclose(orig_tri.reshape(-1, 3).max(axis=0), vmax, atol=0.05)),
    }
    report["visual_glb"] = {"path": str(vis_path), "ok": bool(ok_vis), "bytes": vis_path.stat().st_size if ok_vis else 0}
    report["collision_stl"] = {"path": str(col_path), "ok": bool(ok_col),
                               "triangles": len(clean.triangles),
                               "bytes": col_path.stat().st_size if ok_col else 0}

    (args.outdir / "process_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if (ok_vis and ok_col) else 1


if __name__ == "__main__":
    sys.exit(main())
