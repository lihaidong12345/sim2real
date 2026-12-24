# 场景视觉地基（票 131）· ground_apron.glb = 由 ground_terrain.npz 的 apron 带（src=3）
# 三角化得到的可视地面，供前端 scene preview / monitor / replay 与视觉 glb 同帧叠加。
#
# 为什么需要：视觉 glb 是摄影测量壳体（有地面纹理、无侧壁/底板），程序化地面平面的
# z=0 与壳体地面（kannonzaki 0.9~6.7m）之间是敞开的——预览里看起来场景「凌空」。
# 物理侧已由 ground_terrain.npz 的 apron 闭合；本脚本把同一 apron 表面做成可视网格，
# 让「看得见的地面」与「踩得到的地面」同源。
#
# 输出：assets/scenes/<scene>/ground_apron.glb（场景帧 z-up，与 visual.glb 同帧）
#       + 前端副本 frontend/public/assets/replica/<scene>_ground.glb（scene_registry 下发）
# under-roof 列测试（票 132 挂账/票 133 刀 0①）：src=3 外推填充里「重建内部洞」
# （隧道/廊道地板）会铺出浅色平片伪影——两段判据：
#   ① overhead 列测试：该节点列内视觉网格最低顶点仍高出填充面 overhead 米以上
#      （头顶被壳体覆盖且网格不落到地面=洞在屋顶下）。列最低顶点守卫把贴墙裙边排除
#      （墙列有墙脚顶点落到近地面，不算顶盖）。
#   ② 局部包围（本棒补充收窄）：①单独用会在「重建截断墙」裙边过火——墙基未观测时
#      墙列最低顶点也在高处，裙边被误判成内部洞，堡垒山坡被剃成筛子（实测 10,030 格
#      过剔、3D 判读图留盘 .scratch/figures/t133_apron_fort_3d.png）。内部洞四周被
#      观测地面包围，截断墙裙边只有内侧一面有观测——故加 4 方向观测包围 ≥min_dirs
#      （方向距离 ≤dir_radius）。实测 kannonzaki：①10,030 → ①+②368（隧道地板盒
#      18 格 + 廊道洞 + 堡垒仅 66），堡垒裙边 9,662 格全保。
# 只动渲染层，npz/狗世界零变化。
# 用法（base 环境，需 trimesh）：
#   python ground_apron_visual.py --scene kannonzaki [--fringe 0.6] [--drop 0.02]
#                                 [--overhead 1.0]   # 0=关（旧口径全铺）
#                                 [--min-dirs 3] [--dir-radius 3.0]
import argparse
import json
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]
SCENES = REPO / "assets" / "scenes"
PUBLIC = REPO / "code" / "platform" / "frontend" / "public" / "assets" / "replica"


def _directional_dist(obs: np.ndarray, axis: int, sign: int, res: float) -> np.ndarray:
    """沿 axis/sign 方向逐格到最近观测格的距离（米；前方无观测=大值）。"""
    a = np.moveaxis(obs, axis, 0)[::sign]
    n = a.shape[0]
    idx = np.arange(n).reshape((n,) + (1,) * (a.ndim - 1))
    last = np.maximum.accumulate(np.where(a, idx, -1), axis=0)
    dist = np.where(last >= 0, idx - last, 10 ** 6)
    return np.moveaxis(dist[::sign], 0, axis) * res


def under_roof_cells(z: np.ndarray, src: np.ndarray, lo, res: float,
                     verts: np.ndarray, overhead: float = 1.0,
                     min_dirs: int = 3, dir_radius: float = 3.0) -> np.ndarray:
    """src=3 候选格的 under-roof 掩码（两段判据）：①列测试——节点列内视觉网格
    **最低**顶点仍高出填充面 overhead 米以上（顶盖下）；②局部包围——4 正交方向中
    ≥min_dirs 个方向在 dir_radius 内有观测格（内部洞四周被观测包围；截断墙裙边
    只有一面，防过剔）。min_dirs=0 退化为纯①。"""
    ny, nx = z.shape
    out = np.zeros((ny, nx), dtype=bool)
    if overhead <= 0 or not len(verts):
        return out
    ix = np.round((verts[:, 0] - lo[0]) / res).astype(np.int64)
    iy = np.round((verts[:, 1] - lo[1]) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    ix, iy, vz = ix[ok], iy[ok], verts[ok, 2]
    col_min = np.full(ny * nx, np.inf)
    np.minimum.at(col_min, iy * nx + ix, vz)
    col_min = col_min.reshape(ny, nx)
    roof = (src == 3) & np.isfinite(col_min) & (col_min >= z + overhead)
    if not roof.any() or min_dirs <= 0:
        return roof
    obs = src == 1
    npass = sum((_directional_dist(obs, ax, sg, res) <= dir_radius)
                for ax in (0, 1) for sg in (1, -1))
    return roof & (npass >= min_dirs)


def build_apron_mesh(z: np.ndarray, src: np.ndarray, lo, res: float, fringe: float = 0.6,
                     drop: float = 0.02, verts: np.ndarray | None = None,
                     overhead: float = 1.0, min_dirs: int = 3,
                     dir_radius: float = 3.0):
    """apron（src=3）+ 观测地面边界内 fringe 米的窄边 → 网格（tris）。

    只铺 apron 与窄边，不覆盖观测地面（保留视觉 glb 的地面纹理）；窄边与壳体地面
    重叠，埋在壳体下方（drop）避免 z-fighting。under_roof_cells（overhead>0）把
    src=3 的重建内部洞剔出不铺（票 132 挂账修法，纯视觉层）。"""
    from scipy import ndimage
    mask = src > 0
    inner = mask & (ndimage.distance_transform_edt(mask) * res <= fringe)
    surf = (src == 3) | inner
    roof = np.zeros_like(surf)
    if overhead > 0 and verts is not None:
        roof = under_roof_cells(z, src, lo, res, verts, overhead,
                                min_dirs=min_dirs, dir_radius=dir_radius)
        surf &= ~roof
    # 2×2 全在 surf 才出四边形（网格中心为顶点）
    ok = surf[:-1, :-1] & surf[1:, :-1] & surf[:-1, 1:] & surf[1:, 1:]
    ii, jj = np.where(ok)
    if not len(ii):
        raise ValueError("apron 网格为空（src=3 缺失？）")
    # 顶点索引按 (i,j) 网格
    ncol = z.shape[1]
    def vid(i, j):
        return i * ncol + j
    v00 = vid(ii, jj)
    v10 = vid(ii + 1, jj)
    v01 = vid(ii, jj + 1)
    v11 = vid(ii + 1, jj + 1)
    faces = np.stack([np.stack([v00, v10, v11], axis=1),
                      np.stack([v00, v11, v01], axis=1)], axis=1).reshape(-1, 3)
    i_idx, j_idx = np.meshgrid(np.arange(z.shape[0]), np.arange(z.shape[1]), indexing="ij")
    verts = np.stack([lo[0] + j_idx.ravel() * res,
                      lo[1] + i_idx.ravel() * res,
                      (z - drop).ravel()], axis=1)
    used = np.unique(faces)
    remap = -np.ones(len(verts), dtype=np.int64)
    remap[used] = np.arange(len(used))
    verts = verts[used]
    faces = remap[faces]
    return verts, faces


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="kannonzaki")
    ap.add_argument("--fringe", type=float, default=0.6)
    ap.add_argument("--drop", type=float, default=0.02)
    ap.add_argument("--overhead", type=float, default=1.0,
                    help="under-roof 列测试高度阈（米，票 132 挂账修法；0=关=旧口径全铺）")
    ap.add_argument("--min-dirs", type=int, default=3,
                    help="局部包围方向数（4 正交方向中观测方向下限；0=纯 overhead 列测试）")
    ap.add_argument("--dir-radius", type=float, default=3.0,
                    help="局部包围观测半径（米）")
    ap.add_argument("--no-public", action="store_true")
    args = ap.parse_args()
    import trimesh

    npz = SCENES / args.scene / "ground_terrain.npz"
    if not npz.is_file():
        raise FileNotFoundError(f"{npz} 缺失：先跑 ground_terrain_build.py --save")
    d = np.load(npz)
    z = d["z"].astype(np.float64)
    src = d["src"]
    lo = d["lo"].astype(np.float64)
    res = float(d["res"])
    if args.overhead > 0:
        import sys
        sdir = Path(__file__).resolve().parent
        if str(sdir) not in sys.path:
            sys.path.insert(0, str(sdir))
        from ground_terrain_build import load_glb_vertices
        shell = load_glb_vertices(SCENES / args.scene / "visual.glb")
        roof_only = under_roof_cells(z, src, lo, res, shell, args.overhead, min_dirs=0)
        roof = under_roof_cells(z, src, lo, res, shell, args.overhead,
                                min_dirs=args.min_dirs, dir_radius=args.dir_radius)
        print(f"[{args.scene}] under-roof 列测试（overhead≥{args.overhead}m）：src3 "
              f"{int((src == 3).sum())} 格中命中 {int(roof_only.sum())}，"
              f"局部包围（≥{args.min_dirs} 方向/≤{args.dir_radius}m）后剔 {int(roof.sum())} "
              f"格不铺（fringe/观测格不测，npz 零变化）")
    else:
        shell = None
        print(f"[{args.scene}] under-roof 列测试关闭（旧口径：src3 全铺）")
    verts, faces = build_apron_mesh(z, src, lo, res, fringe=args.fringe, drop=args.drop,
                                    verts=shell, overhead=args.overhead,
                                    min_dirs=args.min_dirs, dir_radius=args.dir_radius)
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    mesh.visual.face_colors = [112, 118, 92, 255]   # 草/土色，与户外地形观感一致
    out = SCENES / args.scene / "ground_apron.glb"
    mesh.export(out)
    print(f"[{args.scene}] apron 网格 {len(verts)}v/{len(faces)}f → {out} "
          f"({out.stat().st_size / 1e6:.2f}MB)")
    if not args.no_public:
        PUBLIC.mkdir(parents=True, exist_ok=True)
        pub = PUBLIC / f"{args.scene}_ground.glb"
        mesh.export(pub)
        print(f"[{args.scene}] 前端副本 → {pub} ({pub.stat().st_size / 1e6:.2f}MB)")


if __name__ == "__main__":
    main()
