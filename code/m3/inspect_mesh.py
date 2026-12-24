"""M3-I1: Replica mesh.ply 体检——尺度/朝向/颜色量化报告（Windows 侧运行）.

用法: python inspect_mesh.py <mesh.ply> [--out <evidence.json>]
结论落 JSON：bbox、重力轴判定（主水平面聚类）、层高、顶点色统计。
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import open3d as o3d


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mesh", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    mesh = o3d.io.read_triangle_mesh(str(args.mesh))
    verts = np.asarray(mesh.vertices)
    tris = np.asarray(mesh.triangles)
    if len(verts) == 0:
        print("FATAL: 0 vertices —— PLY 读取失败")
        return 1

    vmin, vmax = verts.min(axis=0), verts.max(axis=0)
    extent = vmax - vmin

    # 朝向判定：面法线按主轴聚类。重力轴 = 水平面（法线沿该轴）面积最大的轴
    tri_pts = verts[tris]
    cross = np.cross(tri_pts[:, 1] - tri_pts[:, 0], tri_pts[:, 2] - tri_pts[:, 0])
    areas = 0.5 * np.linalg.norm(cross, axis=1)
    valid = areas > 1e-12
    normals = cross[valid] / (2 * areas[valid, None])
    areas_v = areas[valid]
    axis_area = []
    for ax in range(3):
        mask = np.abs(normals[:, ax]) > 0.9  # 近法线沿该轴 = 该轴法向的面（水平面若 ax 为重力轴）
        axis_area.append(float(areas_v[mask].sum()))
    gravity_axis = int(np.argmax(axis_area))

    # 地板高度：重力轴负方向的极端面。取法线朝 -g 轴的面的面积加权高度分位数
    g = normals[:, gravity_axis]
    tri_pts_v = tri_pts[valid]
    floor_mask = g < -0.9
    ceil_mask = g > 0.9
    floor_h = float(
        np.average(tri_pts_v[floor_mask][:, :, gravity_axis].mean(axis=1), weights=areas_v[floor_mask])
    ) if floor_mask.any() else None
    ceil_h = float(
        np.average(tri_pts_v[ceil_mask][:, :, gravity_axis].mean(axis=1), weights=areas_v[ceil_mask])
    ) if ceil_mask.any() else None

    colors = np.asarray(mesh.vertex_colors)
    report = {
        "mesh": str(args.mesh),
        "vertices": int(len(verts)),
        "triangles": int(len(tris)),
        "bbox_min": [float(x) for x in vmin],
        "bbox_max": [float(x) for x in vmax],
        "extent_m": [float(x) for x in extent],
        "horizontal_plane_area_per_axis": {f"axis{i}": axis_area[i] for i in range(3)},
        "gravity_axis_guess": gravity_axis,
        "floor_height": floor_h,
        "ceiling_height": ceil_h,
        "floor_to_ceiling_m": (ceil_h - floor_h) if (floor_h is not None and ceil_h is not None) else None,
        "has_vertex_colors": bool(len(colors) == len(verts) and len(colors) > 0),
        "vertex_color_mean": [float(x) for x in colors.mean(axis=0)] if len(colors) else None,
        "watertight": bool(mesh.is_watertight()) if len(tris) else False,
    }
    print(json.dumps(report, indent=2, ensure_ascii=False))

    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
