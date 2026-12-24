"""票74 mesh 后处理:删虚假面 + 平面拉平(输入=COLMAP 帧简化 poisson 网格,输出=同帧正则化网格)。

背景(用户 2026-09-29 拍板立项):16k 纹理(票72)后近景三角形感仍明显,两个几何级根因——
①poisson 在采集洞/弱观测区 hallucinate 出的悬空假面(碎片/幕帘);②重建面片本身的波浪起伏
(墙面/屋顶不平,跨面法线抖动 = 光照/纹理逐面跳变的主要来源之一)。

两刀:
1. 删假面:①按面邻接连通片,小于 --min-comp-faces 的碎片整片删;②面重心到稠密重建云
   (fused.ply,同帧)最近距离 > --support-m 的面删——云没观测到而网格凭空补出来的面。
2. 平面拉平:邻接受限区域生长(法线夹角 < --plane-angle 且平面偏移一致),面积
   ≥ --plane-min-aream² 的簇做 PCA 拟合平面,簇内顶点残差 < --plane-snap 投影到平面;
   共享顶点取候选投影均值,单顶点位移钳 --plane-snap。植被等法线混乱区不成簇,天然不动。

输出:同帧 PLY + 摘要 JSON(--out-report)。帧不变,下游(烘焙/align/scene_import)零改动;
碰撞壳不重建(位移 ≤ 0.4m 局部,足印不变,票74 残留注记)。
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mesh", required=True, help="简化 poisson 网格 PLY(COLMAP 帧)")
    ap.add_argument("--cloud", required=True, help="稠密重建点云 fused.ply(同帧,支持性参照)")
    ap.add_argument("--out", required=True, help="正则化后 PLY 输出")
    ap.add_argument("--out-report", default=None, help="摘要 JSON 输出(默认与 --out 同名 .json)")
    ap.add_argument("--support-m", type=float, default=0.4, help="面重心到云最近距离阈值(米)")
    ap.add_argument("--min-comp-faces", type=int, default=30, help="连通片最小面数")
    ap.add_argument("--plane-angle-deg", type=float, default=12.0, help="区域生长法线夹角阈值(度)")
    ap.add_argument("--plane-offset-m", type=float, default=0.15, help="区域生长平面偏移一致性阈值(米)")
    ap.add_argument("--plane-min-area", type=float, default=15.0, help="拉平簇最小面积(m²)")
    ap.add_argument("--plane-snap", type=float, default=0.2, help="顶点投影距离上限(米)")
    ap.add_argument("--cloud-subsample", type=int, default=4, help="稠密云抽稀因子(KDTree 降载)")
    args = ap.parse_args()

    import trimesh
    from scipy.spatial import cKDTree

    mesh = trimesh.load(args.mesh, process=False, force="mesh")
    faces = np.asarray(mesh.faces, dtype=np.int64)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    print(f"mesh: {len(verts)} verts / {len(faces)} faces")

    # —— 刀1a:小连通片 ——
    comp = trimesh.graph.connected_components(mesh.face_adjacency, nodes=np.arange(len(faces)))
    small = [c for c in comp if len(c) < args.min_comp_faces]
    drop = np.zeros(len(faces), dtype=bool)
    for c in small:
        drop[list(c)] = True
    n_small_faces = int(drop.sum())
    print(f"components: {len(comp)} total, {len(small)} small dropped ({n_small_faces} faces)")

    # —— 刀1b:支持性(面重心到稠密云距离) ——
    pcd = trimesh.load(args.cloud, process=False)
    pts = np.asarray(pcd.vertices, dtype=np.float32)[:: args.cloud_subsample]
    tree = cKDTree(pts)
    centroids = verts[faces[~drop]].mean(axis=1)
    dist, _ = tree.query(centroids, k=1, workers=-1)
    unsupported = dist > args.support_m
    keep_idx = np.nonzero(~drop)[0]
    drop[keep_idx[unsupported]] = True
    n_unsupported = int(unsupported.sum())
    print(f"unsupported faces (>{args.support_m}m from cloud): {n_unsupported}")

    # —— 刀2:平面拉平(全局主平面迭代,不要求邻接)——
    # 实测:简化 poisson 邻面法线角中位数 ~25°,邻接受限生长退化成单面簇(11.6 万簇),
    # 拉不到整面。改为:面积加权法线桶取最大簇 → 桶内面积加权 PCA 拟合平面 →
    # 「法线夹角 < angle 且平面偏移一致」的全场面并入精修 → 顶点残差 < snap 投影;
    # 已拉平面从候选集移除,迭代至无足面积簇。法线散乱的植被不成主平面,天然不动。
    alive = ~drop
    face_normals = np.asarray(mesh.face_normals, dtype=np.float64)
    face_areas = np.asarray(mesh.area_faces, dtype=np.float64)
    cand = np.nonzero(alive)[0]
    fn_area = face_areas.copy()
    planes_report = []
    moved = np.zeros(len(verts), dtype=int)
    disp = np.zeros((len(verts), 3), dtype=np.float64)
    n_planes = 0
    cos_plane = float(np.cos(np.deg2rad(args.plane_angle_deg)))
    while True:
        if len(cand) == 0:
            break
        # 面积加权取最大法线桶(桶 = 法线线性量化)
        key = np.round(face_normals[cand] * 2).astype(np.int64)
        order = np.lexsort((key[:, 2], key[:, 1], key[:, 0]))
        ks = key[order]
        bounds = np.r_[0, np.nonzero(np.any(np.diff(ks, axis=0) != 0, axis=1))[0] + 1, len(ks)]
        best_sum, best_slice = -1.0, None
        for i in range(len(bounds) - 1):
            s, e = bounds[i], bounds[i + 1]
            a = fn_area[cand[order[s:e]]].sum()
            if a > best_sum:
                best_sum, best_slice = a, (s, e)
        s, e = best_slice
        seed_faces = cand[order[s:e]]
        n0 = np.average(face_normals[seed_faces], axis=0, weights=face_areas[seed_faces])
        n0 /= np.linalg.norm(n0)
        c0 = verts[faces[seed_faces].ravel()].mean(axis=0)
        d0 = float(n0 @ c0)
        if best_sum < args.plane_min_area:
            break
        # 精修:候选里所有「法线一致 + 偏移一致」的面并进来,重拟合两轮
        sel_faces = seed_faces
        plane = None
        for _ in range(3):
            vidx = np.unique(faces[sel_faces])
            P = verts[vidx]
            cen = P.mean(axis=0)
            Q = P - cen
            _, _, vt = np.linalg.svd(Q * 1.0, full_matrices=False)
            n = vt[-1]
            if float(n @ n0) < 0:
                n = -n
            d = float(n @ cen)
            ok = (face_normals[cand] @ n) > cos_plane
            cent = verts[faces[cand]].mean(axis=1)
            ok &= np.abs((face_normals[cand] * cent).sum(axis=1) - d) < args.plane_offset_m
            sel_faces = cand[ok]
            if len(sel_faces) == 0:
                break
        if len(sel_faces) == 0 or face_areas[sel_faces].sum() < args.plane_min_area:
            # 该桶不足面积:把桶内面剔除候选避免死循环
            cand = np.setdiff1d(cand, seed_faces)
            continue
        area_sum = float(face_areas[sel_faces].sum())
        vidx = np.unique(faces[sel_faces])
        P = verts[vidx]
        cen = P.mean(axis=0)
        Q = P - cen
        _, _, vt = np.linalg.svd(Q, full_matrices=False)
        n = vt[-1]
        if float(n @ n0) < 0:
            n = -n
        resid = np.abs(Q @ n)
        snap_mask = resid < args.plane_snap
        proj = P - np.outer(Q @ n, n)
        disp[vidx[snap_mask]] = proj[snap_mask] - P[snap_mask]
        moved[vidx[snap_mask]] += 1
        n_planes += 1
        planes_report.append(
            {
                "plane": n_planes,
                "faces": int(len(sel_faces)),
                "area_units2": area_sum,
                "normal": [round(float(x), 4) for x in n],
                "offset": round(d, 4),
                "vertices": int(len(vidx)),
                "snapped": int(snap_mask.sum()),
            }
        )
        cand = np.setdiff1d(cand, sel_faces)
        if n_planes >= 24:
            break

    shared = moved > 1
    disp[shared] /= moved[shared, None]
    move_len = np.linalg.norm(disp, axis=1)
    clamp = move_len > args.plane_snap
    disp[clamp] *= args.plane_snap / move_len[clamp, None]
    verts_out = verts + disp
    print(f"vertices snapped: {int((move_len > 1e-9).sum())}, shared averaged: {int(shared.sum())}, clamped: {int(clamp.sum())}")

    # —— 重建网格:删面 + 去退化 ——
    faces_out = faces[~drop]
    v0 = verts_out[faces_out[:, 0]]
    v1 = verts_out[faces_out[:, 1]]
    v2 = verts_out[faces_out[:, 2]]
    deg = np.linalg.norm(np.cross(v1 - v0, v2 - v0), axis=1) < 1e-10
    faces_out = faces_out[~deg]
    out = trimesh.Trimesh(vertices=verts_out, faces=faces_out, process=True)
    print("planes flattened:", n_planes)
    print(f"out: {len(out.vertices)} verts / {len(out.faces)} faces (degenerate dropped: {int(deg.sum())})")

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out.export(out_path)
    report = {
        "faces_in": int(len(faces)),
        "faces_out": int(len(out.faces)),
        "verts_in": int(len(verts)),
        "verts_out": int(len(out.vertices)),
        "dropped_small_components": {"components": len(small), "faces": n_small_faces},
        "dropped_unsupported_faces": n_unsupported,
        "planes_flattened": n_planes,
        "vertices_snapped": int((move_len > 1e-9).sum()),
        "max_displacement_m": float(move_len.max()) if len(move_len) else 0.0,
        "planes": sorted(planes_report, key=lambda p: -p["area_units2"])[:20],
        "params": {
            k: getattr(args, k)
            for k in ("support_m", "min_comp_faces", "plane_angle_deg", "plane_offset_m", "plane_min_area", "plane_snap")
        },
    }
    rp = Path(args.out_report) if args.out_report else out_path.with_suffix(".report.json")
    rp.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items() if k != "planes"}, indent=2))


if __name__ == "__main__":
    main()
