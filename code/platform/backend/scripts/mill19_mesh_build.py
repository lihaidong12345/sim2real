"""票58:Mill19 visual.glb 生成(splat 点云 → 楼体裁剪 → Open3D screened Poisson → 抽稀 → 三档变体 glb)。

两段式(venv 现实决定:open3d 只在 code/.venv,glb 导出/抽稀依赖在 backend venv):
  1. poisson 段  —— code/.venv/Scripts/python.exe mill19_mesh_build.py poisson
     读 regen_mill19_ksplat.py 的中间产物 mill19-crop.ply(INRIA splat, COLMAP 系),
     ×meta.splat.align(行主序 4×4,p=p@A.T+b;与 regen 自检/前端 fromArray+transpose 同链)
     → 平台系(y-up 米制)→ 自算楼体密度 OBB(footprint 同算法,band+4m 格+8 连通,无 scipy)
     → OBB 扩 MARGIN_H 水平裁剪 + 竖向 [Y_MIN, roof+2] → 票65 纯壳过滤(F1 盒外环带
     1.5m + F2 屋面局部基线 ±0.5m + F3 贴地堆物,见 pure_shell_filter) → 体素下采样 →
     估法线+盒外向取向 → 逐档 Poisson → 低密度裁剪 → 楼体 AABB 裁边,中间网格存
     WORK/variant_*.ply(平台系,无色)。
  2. finalize 段 —— backend .venv python mill19_mesh_build.py finalize
     逐档 fast_simplification 抽稀到目标面数 → cKDTree 最近 splat 上色 → 对质报告
     (mesh 楼体 bbox vs 同云密度包络逐轴差) → trimesh.Scene(命名节点 variant_coarse/mid/fine)
     导出 assets/scenes/mill19_building/visual.glb + public 副本 + meta.mesh 合并。

链序纪律(承 meta.generator 既有约定):regen_mill19_ksplat.py → mill19_world_build.py →
本工具。重跑 regen 会整写 meta(抹掉 mesh 域)且 align/裁剪窗可能变化,必须重跑本工具。

帧发现与修复(2026-09-26,票58 对质排查副产物,当日修复):mill19_world_build
platform_points 旧 A=m[:9].reshape(3,3) 与 regen 行主序 4×4 布局不符(平移混入旋转
块),物理域曾整套在剪切帧(与 splat/遥测错位 ~58m,前端碰撞盒不贴楼)。已修复解析
(reshape(4,4)[:3,:3]+行范数/底行自检)并重建四件套:新 obb=(2.35,35.69,yaw 2.4°,
193.67/29.89,roof 27.33),与 splat/遥测/本工具 glb 同帧。对质基准仍用真帧同云密度
包络(footprint 同算法),与 meta.physics.obb 互证(band 口径略异:本工具 12-26 无
余量,world_build 8-28+CELL/2+2m 余量)。

坐标系红线(票56):glb 顶点烘焙成 Gazebo 系 gazebo(x,y,z)=platform(x_p,−z_p,y_p),
前端 meshless-stage 直载(RotX(−90°),不重定心)后回到平台系绝对坐标,与 splat(full=align)/
遥测 enuToScene 四方一致;对质逐轴差>硬阈即拒产出。

用法:
  code/.venv/Scripts/python.exe code/platform/backend/scripts/mill19_mesh_build.py poisson
  code/platform/backend/.venv/Scripts/python.exe code/platform/backend/scripts/mill19_mesh_build.py finalize
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
SCENE_DIR = ROOT / "assets/scenes/mill19_building"
META_PATH = SCENE_DIR / "meta.json"
SRC_PLY = ROOT / "tools/splats/ksplat-conv/mill19-crop.ply"
WORK = ROOT / ".scratch/tmp/t58/poisson"
PUB_GLB = ROOT / "code/platform/frontend/public/assets/replica/mill19_building.glb"

SH_C0 = 0.28209479177387814

# —— 三档变体(collider-forge 基准:深度滑杆 9 档居中;面数帽与票44 150k 口径一致) ——
VARIANTS = [
    {"name": "variant_coarse", "poisson_depth": 8, "target_faces": 30_000},
    {"name": "variant_mid", "poisson_depth": 9, "target_faces": 80_000},
    {"name": "variant_fine", "poisson_depth": 10, "target_faces": 150_000},
]
MESH_DEFAULT = "variant_mid"

# —— 楼体裁剪窗(平台系,米;OBB 自算见 footprint_obb) ——
BAND_Y = (12.0, 26.0)  # OBB 分析带:树冠(~10m)不参与,只有楼体高墙/楼顶(8-28 带树会撑宽短轴)
CELL = 4.0             # 密度格边(wb.footprint 同款)
CELL_MIN = 8           # 格点噪声地板
CELL_PEAK_FRAC = 0.05  # 相对峰值阈值
MARGIN_H = 2.0         # OBB 水平外扩(裁剪窗;对质用去余量密度包络,见 obb_diff_report)
Y_MIN = 0.8            # 地面 splat 平面在 ~0,抬 0.8m 只留楼体(线框不糊地)
Y_MAX_SOLID = 26.5     # 竖向窗顶=census 实心楼顶线 26m+0.5(26m 以上只有孤立 ghost——
                       # Poisson 会把 ghost 插值成楼顶翅尖,2026-09-26 probe58 远景实锤)
VOXEL = 0.25           # 体素下采样
NORMALS_KNN = 40
DENSITY_Q = 0.02       # Poisson 低密度顶点裁剪分位
# —— 票65 纯壳过滤(源点云级,楼体裁剪后;物理/碰撞零波及) ——
# 实测口径(2026-09-28 probe65,裁剪云 54.6k):98.7% 在 OBB 实体内(墙+三段高低跨
# 屋顶 ≈8/14/24m),盒外仅 ~0.7k(贴墙树冠 fringe/堆物);「屋面 ±0.5m」按用户拍板
# = 纯几何壳,但 OBB 是包围盒,壳距离会删光低段屋顶(阈 0.5m 实杀 99%)——故屋面刀口
# 落成「局部屋顶线 ±0.5m」:平面内分格,浮动簇(不着地)只留自身基面 ±band。
SHELL_CELL = 2.0       # 壳过滤格边(2m,同 census 口径)
RING_KEEP_M = 1.5      # F1 主刀口:盒外环带点距 OBB 实体 >1.5m 剔(树冠/堆物 fringe)
ROOF_GROUND_Y = 3.0    # 格「着地」判据:ymin ≤3m(墙/内隔墙,全保)
ROOF_SPAN_FLAT = 1.0   # 浮动格「屋顶面」判据:竖向跨度 ≤1m(屋面噪声 ±0.3m+)
ROOF_BAND_M = 0.5      # 屋面纯几何壳带宽(用户拍板):浮动杂簇只留基面 ±0.5m
LOW_SHELL_MAX = 6.0    # F3 贴地堆物:着地格 ymax ≤6m(够不着任何屋顶线)整格剔
OBB_DIFF_MAX = 2.0     # 对质逐轴差阈值(票58 拍板:外包络差 ≤2m)
OBB_DIFF_HARD = 15.0   # 框架级错位判据(坐标链错了是几十米级,超此必拒)
WIRE_COLOR = "#22d3ee"


def load_meta() -> dict:
    if not META_PATH.is_file():
        raise SystemExit(f"meta.json 不存在:{META_PATH}")
    return json.loads(META_PATH.read_text(encoding="utf-8"))


def read_inria_ply(path: Path):
    """INRIA binary PLY(splat)→ 结构化数组;与 regen_mill19_ksplat 同读法。"""
    with open(path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        lines = header.decode().splitlines()
        nverts = int(next(l for l in lines if l.startswith("element vertex")).split()[-1])
        props = [l.split()[-1] for l in lines if l.startswith("property float")]
    dt = np.dtype([(p, "<f4") for p in props])
    return np.fromfile(path, dtype=dt, count=nverts, offset=len(header))


def align_to_platform(meta: dict) -> tuple[np.ndarray, np.ndarray]:
    """meta.splat.align(行主序 4×4,平移在 index 3/7/11)→ (A, b):p_plat = P @ A.T + b。

    布局自证:正确解析下 A 三行范数一致(=m_unit≈36.4)且 bbox 与 meta.bbox_platform_m
    逐位吻合;world_build 的 m[:9].reshape(3,3) 解析会把平移混入旋转块(票58 帧发现)。"""
    m = np.array(meta["splat"]["align"]["matrix"], dtype=np.float64).reshape(4, 4)
    return m[:3, :3], m[:3, 3]


def _label_main(keep_cells: np.ndarray, cnt: np.ndarray) -> tuple[np.ndarray, np.ndarray, int]:
    """8-连通最大域(格坐标数组上 BFS;无 scipy 依赖,格数 ≤ 数千)。"""
    cell_set = {tuple(c) for c in keep_cells.tolist()}
    seen: set[tuple[int, int]] = set()
    best: list[tuple[int, int]] = []
    for start in cell_set:
        if start in seen:
            continue
        stack, comp = [start], []
        seen.add(start)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    nb = (cur[0] + dx, cur[1] + dy)
                    if nb in cell_set and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        if len(comp) > len(best):
            best = comp
    main = np.array(best, dtype=np.int64)
    idx = {(int(c[0]), int(c[1])): i for i, c in enumerate(keep_cells)}
    rows = np.array([idx[t] for t in best], dtype=np.int64)
    return keep_cells[rows], cnt[rows], len(cell_set) - len(best)


def footprint_obb(P: np.ndarray, opac: np.ndarray | None, band=(12.0, 26.0)) -> dict:
    """真帧楼体密度 OBB(wb.footprint 同算法;band 默认抬高避树冠;无 scipy)。"""
    b = P[(P[:, 1] >= band[0]) & (P[:, 1] <= band[1])]
    if len(b) < 5_000:
        raise SystemExit(f"主体带点过少:{len(b)}(输入/对齐矩阵存疑)")
    ij = np.floor(b[:, [0, 2]] / CELL).astype(np.int64)
    ij_min = ij.min(0)
    ij -= ij_min
    stride = 1 << 21
    key = ij[:, 0] * stride + ij[:, 1]
    uniq, cnt = np.unique(key, return_counts=True)
    peak = int(cnt.max())
    thr = max(CELL_MIN, int(CELL_PEAK_FRAC * peak))
    keep = cnt >= thr
    kx = (uniq[keep] // stride).astype(np.int64)
    ky = (uniq[keep] % stride).astype(np.int64)
    kw = cnt[keep].astype(np.float64)
    kxy, kw, _dropped = _label_main(np.stack([kx, ky], 1), kw)
    kx, ky = kxy[:, 0], kxy[:, 1]

    cx = (kx + ij_min[0] + 0.5).astype(np.float64) * CELL  # 格心=格索引+半格
    cz = (ky + ij_min[1] + 0.5).astype(np.float64) * CELL
    mux, muz = np.average(cx, weights=kw), np.average(cz, weights=kw)
    cov = np.cov(np.stack([cx - mux, cz - muz]), aweights=kw)
    evals, evecs = np.linalg.eigh(cov)
    u_ax = evecs[:, int(np.argmax(evals))]
    if u_ax[0] < 0:
        u_ax = -u_ax
    yaw = float(np.degrees(np.arctan2(u_ax[1], u_ax[0])))
    n_ax = np.array([-u_ax[1], u_ax[0]])
    s_u = (cx - mux) * u_ax[0] + (cz - muz) * u_ax[1]
    s_n = (cx - mux) * n_ax[0] + (cz - muz) * n_ax[1]
    # 密度极值包络(格心 max/min + 半格宽):对质基准=楼体外包络,不含物理余量
    env_u = (float(s_u.max()) - float(s_u.min())) / 2 + CELL / 2
    env_n = (float(s_n.max()) - float(s_n.min())) / 2 + CELL / 2
    c_env = np.array([mux, muz]) + (float(s_u.max()) + float(s_u.min())) / 2 * u_ax + (float(s_n.max()) + float(s_n.min())) / 2 * n_ax
    # 物理口径 OBB(wb 同款:密度包络 + MARGIN 2m,碰撞保守侧)——仅记录,不作对质基准
    # 楼顶高:OBB 内 y>2 的实心点(opac>0.5 有则用)p99.5
    d = P[:, [0, 2]] - c_env
    inside = (np.abs(d @ u_ax) <= env_u) & (np.abs(d @ n_ax) <= env_n) & (P[:, 1] > 2.0)
    if opac is not None:
        inside &= opac > 0.5
    ys = P[inside, 1]
    if len(ys) < 1_000:
        raise SystemExit(f"OBB 内实心点过少:{len(ys)}(footprint 存疑)")
    roof = float(np.percentile(ys, 99.5))
    return {
        "center": [round(float(c_env[0]), 2), round(float(c_env[1]), 2)],
        "yaw_deg": round(yaw, 2),
        "half_u_m": round(env_u, 2),
        "half_n_m": round(env_n, 2),
        "roof_m": round(roof, 2),
        "band": [band[0], band[1]],
        "band_points": int(len(b)),
        "inside_points": int(inside.sum()),
        "cells_main": int(len(kx)),
        "cells_peak": peak,
        "cells_threshold": thr,
    }


def obb_geometry(obb: dict) -> dict:
    """OBB dict → 平台系几何(中心 xz/长短轴/去余量 AABB;roof=楼顶)。"""
    c = np.array(obb["center"], dtype=np.float64)
    a = np.radians(float(obb["yaw_deg"]))
    u_ax = np.array([np.cos(a), np.sin(a)])
    n_ax = np.array([-np.sin(a), np.cos(a)])
    hu, hn, roof = float(obb["half_u_m"]), float(obb["half_n_m"]), float(obb["roof_m"])
    ext_x = abs(u_ax[0]) * hu + abs(n_ax[0]) * hn
    ext_z = abs(u_ax[1]) * hu + abs(n_ax[1]) * hn
    return {
        "c": c, "u_ax": u_ax, "n_ax": n_ax, "half_u": hu, "half_n": hn, "roof": roof,
        "aabb_min": np.array([c[0] - ext_x, 0.0, c[1] - ext_z]),
        "aabb_max": np.array([c[0] + ext_x, roof, c[1] + ext_z]),
    }


def crop_building(P: np.ndarray, geo: dict) -> np.ndarray:
    """OBB 水平外扩 MARGIN_H + 竖向 [Y_MIN, roof+2] 的楼体裁剪掩码(平台系)。"""
    d = P[:, [0, 2]] - geo["c"]
    du, dn = d @ geo["u_ax"], d @ geo["n_ax"]
    return (
        (np.abs(du) <= geo["half_u"] + MARGIN_H)
        & (np.abs(dn) <= geo["half_n"] + MARGIN_H)
        & (P[:, 1] >= Y_MIN)
        & (P[:, 1] <= Y_MAX_SOLID)
    )


def pure_shell_filter(Pb: np.ndarray, geo: dict, ring_keep: float, roof_band: float,
                      low_max: float, keep_low: bool = False) -> tuple[np.ndarray, dict]:
    """票65 纯壳过滤(F1 环带 + F2 屋面 ±band + F3 贴地堆物)→ 掩码 + 统计。

    仅作用于楼体裁剪后的源点云,物理/碰撞零波及(碰撞壳走 world_build OBB 代理)。
    实测依据:OBB 是包围盒,三段高低跨屋顶都在盒「内部」,壳距离判据会删光低段
    屋顶——屋面刀口必须按格基面(局部屋顶线)判,不能按包围盒面判。"""
    d = Pb[:, [0, 2]] - geo["c"]
    du, dn, y = d @ geo["u_ax"], d @ geo["n_ax"], Pb[:, 1]
    hu, hn, roof = geo["half_u"], geo["half_n"], geo["roof"]

    # F1 主刀口:盒外环带(RING 内=挑檐/檐口合法出挑,过近不剔)
    out_u = np.maximum(np.abs(du) - hu, 0.0)
    out_n = np.maximum(np.abs(dn) - hn, 0.0)
    ring_d = np.sqrt(out_u**2 + out_n**2 + np.maximum(y - roof, 0.0) ** 2)
    inside_solid = (np.abs(du) <= hu) & (np.abs(dn) <= hn) & (y <= roof)
    keep = inside_solid | (ring_d <= ring_keep)
    stats = {"ring_inside": int(inside_solid.sum()),
             "ring_out_removed": int((~inside_solid & ~keep).sum()),
             "ring_out_kept": int((~inside_solid & keep).sum())}

    # F3 环带低物:环带保留点中贴地(y ≤ low_max)且离墙 >0.3m → 堆物/矮树丛剔;
    # 高处环带(檐口/天沟出挑,y>low_max)与贴墙面(ring_d ≤0.3)不伤。
    # 注:足印内贴地堆物与屋顶同平面格(p5 污染),平面格判据不可行——实心楼内域
    # 本就不可见,环带才是堆物/树丛可视区。
    ring_low = (~inside_solid) & keep & (y <= low_max) & (ring_d > 0.3)
    if not keep_low:
        keep &= ~ring_low
    stats["ring_low_removed"] = int(ring_low.sum() if not keep_low else 0)

    # F2:盒内点按 SHELL_CELL 平面格分类(着地=墙,浮动=屋顶面/屋面杂簇)。
    # 着地/设备判据用 3×3 邻域池化:单格样本少时 p5=最小值,墙面格「着地」判据会
    # 随机翻车(合成实测 ~40%@10 点/格 → 墙体打洞),池化后方可稳定。
    ii = np.where(keep & inside_solid)[0]
    iu = np.floor(du[ii] / SHELL_CELL).astype(np.int64)
    inn = np.floor(dn[ii] / SHELL_CELL).astype(np.int64)
    key = iu * (1 << 21) + inn
    order = np.lexsort((y[ii], key))
    k_s, y_s = key[order], y[ii][order]
    uniq, start = np.unique(k_s, return_index=True)
    cnt = np.diff(np.append(start, len(k_s)))
    ymin5 = y_s[start + np.floor(0.05 * (cnt - 1)).astype(np.int64)]  # 格内 p5(防单点噪抬基面)
    ymax = y_s[start + cnt - 1]
    pos = lambda k: np.clip(np.searchsorted(uniq, k), 0, len(uniq) - 1)  # 邻格查找
    pool_min = np.full(len(uniq), np.inf)
    for off in ((-1 << 21), 0, (1 << 21)):
        for dc in (-1, 0, 1):
            nb = pos(uniq + off + dc)
            hit = uniq[nb] == uniq + off + dc
            pool_min = np.where(hit, np.minimum(pool_min, ymin5[nb]), pool_min)
    grounded = pool_min <= ROOF_GROUND_Y
    # 平格=屋顶面自证(单格竖向跨度 ≤1m);suspect=浮动厚格(屋面设备/高低跨交界)。
    # 杀 suspicion 只杀「高于 3×3 邻域平格檐线 +roof_band」——交界台阶墙虽浮但不超过
    # 邻格屋檐线,自然存活(第三版口径:按平面参考线杀,不按格基面杀)。
    flat = (ymax - ymin5) <= ROOF_SPAN_FLAT
    suspect = (~grounded) & (~flat)
    ref = np.full(len(uniq), -np.inf)
    for off in ((-1 << 21), 0, (1 << 21)):
        for dc in (-1, 0, 1):
            nb = pos(uniq + off + dc)
            hit = uniq[nb] == uniq + off + dc
            ref = np.where(hit & flat[nb], np.maximum(ref, ymax[nb]), ref)
    roof_flat = flat & ~grounded
    equip = suspect
    # 点级回填:suspect 格只留「≤邻域檐线 +roof_band」(台阶墙/设备基座存活,设备上段剔)
    g_of = np.repeat(np.arange(len(uniq)), cnt)          # 排序序 → 格序
    ref_g = ref[g_of]
    kill_seg = suspect[g_of] & (y_s > ref_g + roof_band)  # ref=-inf(无平格邻证)不杀
    keep[ii[order[kill_seg]]] = False
    stats.update({
        "cells_total": int(len(uniq)),
        "cells_grounded_wall": int(grounded.sum()),
        "cells_roof_flat": int(roof_flat.sum()), "cells_roof_equipment": int(equip.sum()),
        "roof_trim_removed": int(kill_seg.sum()),
    })
    return keep, stats


def orient_normals(P: np.ndarray, N: np.ndarray, geo: dict) -> np.ndarray:
    """确定性盒外向取向:墙面法线水平分量背离 OBB(裁剪点到盒面最近外向),地面/楼顶带朝上。"""
    N = N.copy()
    d = P[:, [0, 2]] - geo["c"]
    du, dn = d @ geo["u_ax"], d @ geo["n_ax"]
    du_c = np.clip(du, -geo["half_u"], geo["half_u"])
    dn_c = np.clip(dn, -geo["half_n"], geo["half_n"])
    e_u, e_n = du - du_c, dn - dn_c
    norm2 = e_u**2 + e_n**2
    inside = norm2 < 1e-6  # 裁剪后都在窗外,理论不触发;兜底用径向
    radial_u = np.where(inside, du, e_u)
    radial_n = np.where(inside, dn, e_n)
    nrm = np.sqrt(radial_u**2 + radial_n**2) + 1e-9
    up_band = (P[:, 1] < Y_MIN + 2.0) | (P[:, 1] > geo["roof"] - 2.0)
    flip_up = N[:, 1] < 0
    N[up_band & flip_up] *= -1
    flip = np.zeros(len(N), dtype=bool)
    dot_h = N[:, 0] * (radial_u / nrm * geo["u_ax"][0] + radial_n / nrm * geo["n_ax"][0]) + \
        N[:, 2] * (radial_u / nrm * geo["u_ax"][1] + radial_n / nrm * geo["n_ax"][1])
    flip[~up_band] = dot_h[~up_band] < 0
    N[flip] *= -1
    return N


# ——————————————————————————————————————————————
# 段1:poisson(需 open3d → code/.venv)
# ——————————————————————————————————————————————
def cmd_poisson(args: argparse.Namespace) -> int:
    import open3d as o3d

    global VOXEL, DENSITY_Q
    VOXEL, DENSITY_Q = args.voxel, args.density_q
    t0 = time.time()
    meta = load_meta()
    if not SRC_PLY.is_file():
        raise SystemExit(f"裁剪 PLY 不存在(先跑 regen_mill19_ksplat.py):{SRC_PLY}")
    A, b = align_to_platform(meta)

    data = read_inria_ply(SRC_PLY)
    P = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    Pp = P @ A.T + b  # 平台系(与 regen L200 逐位同式)
    opac = 1.0 / (1.0 + np.exp(-data["opacity"].astype(np.float64)))

    obb = footprint_obb(Pp, opac, band=BAND_Y)
    geo = obb_geometry(obb)
    print(f"[poisson] 真帧密度 OBB: center={obb['center']} yaw={obb['yaw_deg']}° "
          f"half=({obb['half_u_m']},{obb['half_n_m']})m roof={obb['roof_m']}m "
          f"(meta.physics.obb 为 wb 剪切帧值,不作对质基准——详见模块 docstring)")
    mask = crop_building(Pp, geo)
    Pb = Pp[mask]
    print(f"[poisson] 源 {len(P)} → 楼体裁剪 {len(Pb)}({len(Pb) / len(P) * 100:.1f}%),{time.time() - t0:.1f}s")
    if len(Pb) < 20_000:
        raise SystemExit(f"楼体裁剪点过少({len(Pb)}),裁剪窗/align 存疑,拒产出")

    shell_keep, shell_stats = pure_shell_filter(
        Pb, geo, ring_keep=args.ring_keep, roof_band=args.roof_band,
        low_max=args.low_max, keep_low=args.keep_low)
    Pb = Pb[shell_keep]
    print(f"[poisson] 票65 纯壳过滤 → {len(Pb)} 点 "
          f"(环带剔 {shell_stats['ring_out_removed']},屋面剔 {shell_stats['roof_trim_removed']},"
          f"环带低物剔 {shell_stats['ring_low_removed']};格:着地墙 "
          f"{shell_stats['cells_grounded_wall']}/屋面 {shell_stats['cells_roof_flat']}/"
          f"设备 {shell_stats['cells_roof_equipment']})")
    if len(Pb) < 20_000:
        raise SystemExit(f"纯壳过滤后点过少({len(Pb)}),过滤参数/裁剪窗存疑,拒产出")

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(Pb)
    pcd = pcd.voxel_down_sample(VOXEL)
    print(f"[poisson] 体素 {VOXEL}m 下采样 → {len(pcd.points)} 点")
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(knn=NORMALS_KNN))
    N = np.asarray(pcd.normals)
    Pv = np.asarray(pcd.points)
    pcd.normals = o3d.utility.Vector3dVector(orient_normals(Pv, N, geo))
    print(f"[poisson] 法线估求+取向完成,{time.time() - t0:.1f}s")

    # 楼体 AABB(Poisson 外溢裁边;±1m 余量防削真实边缘)
    lo = Pv.min(0) - 1.0
    hi = Pv.max(0) + 1.0
    bbox_crop = o3d.geometry.AxisAlignedBoundingBox(lo, hi)

    WORK.mkdir(parents=True, exist_ok=True)
    for v in VARIANTS:
        mesh, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
            pcd, depth=v["poisson_depth"], width=0, scale=1.15, linear_fit=True, n_threads=-1
        )
        n0 = len(mesh.vertices)
        dens_a = np.asarray(dens)
        mesh.remove_vertices_by_mask(dens_a < np.quantile(dens_a, DENSITY_Q))
        mesh = mesh.crop(bbox_crop)  # open3d crop 返回新网格(不原地),必须接返回值
        mesh.remove_degenerate_triangles()
        mesh.remove_unreferenced_vertices()
        out = WORK / f"{v['name']}.ply"
        o3d.io.write_triangle_mesh(str(out), mesh, write_vertex_colors=False, write_vertex_normals=True)
        print(f"[poisson] {v['name']} depth={v['poisson_depth']}: {n0} → {len(mesh.vertices)}v/{len(mesh.triangles)}f → {out.name},"
              f" {time.time() - t0:.1f}s")
    (WORK / "crop_stats.json").write_text(json.dumps({
        "points_source": int(len(P)), "points_building": int(len(Pb)),
        "points_voxel": int(len(Pv)), "voxel_m": VOXEL, "density_q": DENSITY_Q,
        "pure_shell": {**shell_stats, "ring_keep_m": args.ring_keep, "roof_band_m": args.roof_band,
                       "low_max_m": args.low_max, "keep_low": bool(args.keep_low), "cell_m": SHELL_CELL},
        "obb_reference": obb,
        "aabb_min_platform": [round(float(x), 3) for x in lo], "aabb_max_platform": [round(float(x), 3) for x in hi],
    }, indent=2))
    print(f"[poisson] 完成 {time.time() - t0:.1f}s")
    return 0


# ——————————————————————————————————————————————
# 段2:finalize(需 trimesh/fast_simplification/scipy → backend venv)
# ——————————————————————————————————————————————
def obb_diff_report(V: np.ndarray, geo: dict, obb_ref: dict) -> dict:
    """mesh 楼体 bbox(平台系) vs 同云密度包络 AABB 逐轴差(min/max 侧;楼底是 Y_MIN 裁剪产物不参与)。"""
    lo, hi = V.min(0), V.max(0)
    amin, amax = geo["aabb_min"], geo["aabb_max"]
    diffs = {
        "x_min": float(lo[0] - amin[0]), "x_max": float(hi[0] - amax[0]),
        "y_max": float(hi[1] - amax[1]),
        "z_min": float(lo[2] - amin[2]), "z_max": float(hi[2] - amax[2]),
    }
    worst = max(abs(v) for v in diffs.values())
    return {
        "threshold_m": OBB_DIFF_MAX,
        "reference": "真帧同云密度 OBB(footprint 同算法;与 meta.physics.obb 同帧互证——票56 解析已修复,band 口径略异)",
        "reference_obb": obb_ref,
        "per_side_diff_m": {k: round(v, 3) for k, v in diffs.items()},
        "worst_abs_m": round(worst, 3),
        "mesh_bbox_platform_m": {"min": [round(float(x), 2) for x in lo], "max": [round(float(x), 2) for x in hi]},
        "obb_aabb_platform_m": {"min": [round(float(x), 2) for x in amin], "max": [round(float(x), 2) for x in amax]},
        "pass": worst <= OBB_DIFF_MAX,
        "frame_error_suspect": worst > OBB_DIFF_HARD,
    }


def cmd_finalize(args: argparse.Namespace) -> int:
    import fast_simplification
    import trimesh
    from scipy.spatial import cKDTree

    t0 = time.time()
    meta = load_meta()
    stats = json.loads((WORK / "crop_stats.json").read_text(encoding="utf-8"))
    obb_ref = stats["obb_reference"]
    geo = obb_geometry(obb_ref)
    A, b = align_to_platform(meta)

    # splat 颜色源(crop.ply 原始 COLMAP 系 → 先换平台系再建 KDTree,与段1 同帧)
    data = read_inria_ply(SRC_PLY)
    P = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    Pp = P @ A.T + b
    rgb = np.clip(0.5 + SH_C0 * np.stack(
        [data["f_dc_0"], data["f_dc_1"], data["f_dc_2"]], 1).astype(np.float64), 0, 1)
    tree = cKDTree(Pp)

    scene = trimesh.Scene()
    variants_out = []
    report: dict | None = None
    union_lo = np.full(3, np.inf)
    union_hi = np.full(3, -np.inf)
    for v in VARIANTS:
        raw = trimesh.load_mesh(WORK / f"{v['name']}.ply")
        pts = np.asarray(raw.vertices, dtype=np.float32)
        faces = np.asarray(raw.faces, dtype=np.int64)
        vp, fp = fast_simplification.simplify(pts, faces, target_count=int(v["target_faces"]))
        mesh = trimesh.Trimesh(vertices=vp, faces=fp, process=True)
        # 上色:最近 splat f_dc(平台系查询)
        _, idx = tree.query(np.asarray(mesh.vertices, dtype=np.float64), workers=-1)
        mesh.visual.vertex_colors = np.column_stack([
            (rgb[idx] * 255).astype(np.uint8), np.full(len(mesh.vertices), 255, np.uint8)])
        V = np.asarray(mesh.vertices, dtype=np.float64)
        union_lo = np.minimum(union_lo, V.min(0))
        union_hi = np.maximum(union_hi, V.max(0))
        if v["name"] == MESH_DEFAULT:  # 对质用默认档;三档同源同帧,细档记录于产物
            report = obb_diff_report(V, geo, obb_ref)
        # 烘焙 Gazebo 系(票56:gazebo(x,y,z)=platform(x_p,−z_p,y_p)=RotX(+90°),正规旋转
        # 面绕向不变;前端 mesh 路径 RotX(−90°) 回平台系绝对坐标)
        mesh.apply_transform(np.array([[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]]))
        scene.add_geometry(mesh, node_name=v["name"], geom_name=v["name"])
        variants_out.append({
            "name": v["name"], "poisson_depth": v["poisson_depth"],
            "target_faces": v["target_faces"], "faces": int(len(fp)), "vertices": int(len(vp)),
        })
        print(f"[finalize] {v['name']}: {len(faces)} → {len(fp)} faces(目标 {v['target_faces']}),{time.time() - t0:.1f}s")

    if report is None:
        raise SystemExit("无变体产物,拒产出")
    if report["frame_error_suspect"]:
        print(json.dumps(report, ensure_ascii=False, indent=2))
        raise SystemExit(f"对质最差轴差 {report['worst_abs_m']}m > {OBB_DIFF_HARD}m —— 疑坐标系错位,拒产出(glb 未写)")
    if not report["pass"]:
        print(f"[finalize] 警告:对质差 {report['worst_abs_m']}m 超阈值 {OBB_DIFF_MAX}m(非框架级),"
              f"继续产出但 meta.obb_check.pass=false,数值留档待用户裁度")

    glb_path = SCENE_DIR / "visual.glb"
    scene.export(glb_path)
    PUB_GLB.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(glb_path, PUB_GLB)

    # 节点名回读自检(前端按 getObjectByName 切档,名坏=三档叠渲)
    rt = trimesh.load(glb_path)
    got = set(rt.geometry.keys()) if hasattr(rt, "geometry") else set()
    missing = {v["name"] for v in VARIANTS} - got
    if missing:
        raise SystemExit(f"glb 节点名缺失:{missing}(实际 {got}),拒写 meta")

    meta["mesh"] = {
        "generator": "code/platform/backend/scripts/mill19_mesh_build.py (票58)",
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "note": "链序 regen→world_build→本工具(重跑 regen 须重跑本工具);glb=Gazebo 系烘焙,前端 meshless-stage "
                "RotX(−90°) 直载不重定心,与 splat(full=align)/遥测同平台系绝对坐标(票56 红线);"
                "对质基准=真帧同云密度 OBB——meta.physics.obb 为 world_build A 解析错帧值(帧发现详见工具 docstring)",
        "present": {"default": "splat", "recenter": False},
        "variants": variants_out,
        "mesh_default": MESH_DEFAULT,
        "wire_color": WIRE_COLOR,
        "bbox_platform_m": {"min": [round(float(x), 2) for x in union_lo], "max": [round(float(x), 2) for x in union_hi]},
        "obb_check": report,
        "crop": {k: v for k, v in stats.items() if k != "obb_reference"},
    }
    META_PATH.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[finalize] glb={glb_path}({glb_path.stat().st_size / 1e6:.1f}MB) + public 副本 + meta.mesh 已合并,"
          f" 对质 pass={report['pass']}(worst {report['worst_abs_m']}m),{time.time() - t0:.1f}s")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p1 = sub.add_parser("poisson", help="段1:楼体裁剪+Poisson 三档(需 open3d/code/.venv)")
    p1.add_argument("--voxel", type=float, default=VOXEL)
    p1.add_argument("--density-q", type=float, default=DENSITY_Q)
    p1.add_argument("--ring-keep", type=float, default=RING_KEEP_M, help="票65 F1:盒外环带保留半径 m")
    p1.add_argument("--roof-band", type=float, default=ROOF_BAND_M, help="票65 F2:屋面基面 ±band m")
    p1.add_argument("--low-max", type=float, default=LOW_SHELL_MAX, help="票65 F3:贴地堆物格高上限 m")
    p1.add_argument("--keep-low", action="store_true", help="票65 F3 逃生口:保留贴地堆物格")
    p1.set_defaults(func=cmd_poisson)
    p2 = sub.add_parser("finalize", help="段2:抽稀+上色+对质+glb/meta 产出(backend venv)")
    p2.set_defaults(func=cmd_finalize)
    args = ap.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
