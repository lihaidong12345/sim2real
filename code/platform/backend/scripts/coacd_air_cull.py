"""CoACD 洞腔空气件外科停用(票91 刀2,与 M3 air_filler_filter 同族)。

背景:photogrammetry 场景的凸包分解会把「开放空腔」(隧道廊道/拱洞)和「重建空洞」
搭桥填平——纯细化阈值不解决(0.05→0.01 实测隧道中腔仍被封,堵路件 539/556m³ 且
凸包表面 98% 不贴真实网格=纯洞腔空气件)。本工具按证据停用:
  候选 = 凸包 bbox 与 --corridor 走廊盒相交 且 凸包表面贴面占比(hug,采样点到真实
         网格距离 <0.3m 的比例)低于 --hug 阈值(表面几乎全在岩体内侧=洞腔空气)。
停用 = 改名 airfiller_*.obj(collision_manifest 按 停用=红色可视化 / 不入 model.sdf 物理回填,回填步骤见操作手册「场景碰撞细分解+空气件停用」节)。

用法(干跑缺省,--apply 才改名+写侧车):
  python coacd_air_cull.py --src <collision目录> --mesh <真实网格 ply/obj> \
    --offset -7.1,-3.1,0.53 --corridor 3,57,-16.5,-8.5,0.3,6 --hug 0.1 [--apply]
kannonzaki 实勘例:corridor=隧道廊道盒;命中 part_000/001/012/013/021/041/148 七件
(合计 ~1465m³ 洞腔空气)→ 停用后隧道 x=5..60 轴线 z≥0.5 全通(碰撞探针)。
"""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from trimesh.proximity import closest_point


def hug_fraction(mesh: trimesh.Trimesh, real: trimesh.Trimesh, radius: float = 0.3) -> float:
    """凸包表面贴面占比:顶点+面心采样到真实网格距离 <radius 的比例。"""
    v = np.asarray(mesh.vertices, dtype=np.float64)
    hull = ConvexHull(v)
    pts = np.vstack([v, hull.points[hull.simplices].mean(axis=1)])
    _, dist, _ = closest_point(real, pts)
    return float((dist < radius).mean())


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True, help='凸包块目录(part_*.obj)')
    ap.add_argument('--mesh', required=True, help='真实网格(ply/obj,贴面判定基准)')
    ap.add_argument('--offset', default='0,0,0', help='块→真实网格帧的平移(x,y,z)')
    ap.add_argument('--corridor', required=True, help='飞行走廊盒 x0,x1,y0,y1,z0,z1(候选过滤)')
    ap.add_argument('--hug', type=float, default=0.1, help='贴面占比阈值(低于=空气件)')
    ap.add_argument('--apply', action='store_true', help='改名停用+更新 coacd_report.json')
    args = ap.parse_args()

    off = np.array([float(v) for v in args.offset.split(',')])
    c0 = np.array([float(v) for v in args.corridor.split(',')[:3]])
    c1 = np.array([float(v) for v in args.corridor.split(',')[3:]])
    real = trimesh.load(args.mesh, force='mesh', process=False)
    real.apply_translation(off)

    src = Path(args.src)
    cands = []
    for f in sorted(src.glob('part_*.obj')):
        m = trimesh.load(f, force='mesh', process=False)
        m.apply_translation(off)
        lo, hi = np.asarray(m.vertices).min(axis=0), np.asarray(m.vertices).max(axis=0)
        if np.any(lo > c1) or np.any(hi < c0):
            continue  # bbox 不与走廊盒相交
        hug = hug_fraction(m, real)
        if hug < args.hug:
            cands.append((f, hug))

    print(f'候选(走廊盒内 & hug@0.3m<{args.hug}):{len(cands)} 块')
    for f, hug in cands:
        print(f'  airfiller <- {f.name} hug={hug:.3f}')
    if not args.apply:
        print('(干跑,--apply 落盘)')
        return
    for f, _ in cands:
        f.rename(src / f'airfiller_{f.name}')
    report_p = src / 'coacd_report.json'
    report = json.loads(report_p.read_text(encoding='utf-8')) if report_p.is_file() else {}
    aff = report.get('air_filler_filter') or {}
    names = [f.name for f, _ in cands] + aff.get('dropped_names', [])
    aff.update({
        'criterion': f'走廊盒 {args.corridor} 内 & 贴面@0.3m<{args.hug}(洞腔空气件外科停用,票91 刀2)',
        'kept': len(list(src.glob('part_*.obj'))), 'dropped': len(names), 'dropped_names': names,
    })
    report['air_filler_filter'] = aff
    report_p.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(f'APPLIED:kept={aff["kept"]} airfiller={len(names)};report 已更新')


if __name__ == '__main__':
    main()
