#!/usr/bin/env python3
"""票56:Mill19 物理世界构建器——数据驱动代理盒 + 解析平面 → Gazebo 四件套 + 航线。

背景:Mill19 场景纯 splat(无 mesh,票51 定案),scene_import 必须吃 mesh → 部署链断,
只能 DemoPilot 演示(票54)。本工具按票56 拍板的「物理世界来源」定案产出四件套:

  足迹分析  训练 PLY(139 万点)× meta.splat.align 矩阵(regen 同链,矩阵有逐位断言
            背书)→ 平台系点云 → 楼体主体带(y∈[8,28],避树冠/车辆)2D 密度直方图
            (4m 格)→ 噪声地板 + 最大连通域(抗远景楼/junk)→ 轴对齐足迹矩形
            (外扩 MARGIN)→ 楼顶高 = 带内 y 的 p99.5(census 楼顶线 26m 对照)
  物理代理  楼体 = 单个轴对齐盒(视觉=灰模 OBJ 带法线——dartsim「法线数≠顶点数即
            submesh ignore」实锤;碰撞=collision/shell_building.obj,kept 类进
            碰撞图层清单);地面 = world 解析 plane(1600m,票53 刀3B「远场 apron
            交真地面」的物理对应)。视觉呈现仍由 splat 接管(混合渲染自洽)。
  航线      spawn = +z 侧 apron 数据驱动选址(足迹边缘外 SPAWN_MARGIN,落地 0.2m
            票24/43 口径);越顶环 r=60/z=35m 8 点(楼顶上方净空 ≥5m 硬闸;r=60 在
            m2b 密化 ≤50 点/体素帽 96M 容量内,r=132 DemoPilot 环爆 50 点上限);
            ring_kind=orbit → m3 EV 自动关、GPS 定位。同环数值写出
            assets/waypoints/mill19-ring.waypoints(# SCENE 声明,单一天真源)。
  坐标系    gazebo(x,y,z) = 平台(x_p, −z_p, y_p)(绕 X −90°)。三处一致:物理世界、
            前端碰撞图层对齐(meshless modelMatrix=RotX(−90°))、遥测轨迹
            enuToScene=(e,u,−n) → splat/轨迹/碰撞盒三方对位。
  meta      合并写(不动 splat/bbox_platform_m 字段;场景根不放 glb——
            scan_platform_scenes 只认根 glb,前端渲染不回退)。
            注意:tools/splats/regen_mill19_ksplat.py 整写 meta.json(splat 域天主),
            重跑 regen 后须重跑本工具恢复 physics/flight 域。

与 scene_import_build.py 的关系:机器不同源(代理盒 vs CoACD 凸包分解),仅对齐
OBJ 带法线、world 零 plugin(C33/票39 红线)、spherical_coordinates 30/114/50 同源
三条纪律。走廊/其他场景零波及。

用法(backend venv):
    python scripts/mill19_world_build.py            # 全量构建 + report
    python scripts/mill19_world_build.py --dry-run  # 只算足迹/航线,不落盘
"""
import argparse
import datetime
import json
import math
import sys
from pathlib import Path

import numpy as np

_BACKEND = Path(__file__).resolve().parents[1]
if str(_BACKEND) not in sys.path:
    sys.path.insert(0, str(_BACKEND))

from app.runners.m3_frames import ring_waypoints  # noqa: E402

ROOT = _BACKEND.parents[2]
SCENE = "mill19_building"
SCENE_DIR = ROOT / "assets" / "scenes" / SCENE
META_PATH = SCENE_DIR / "meta.json"
SRC_PLY = ROOT / ".scratch/evidence/mill19-judge/splats_step29999_colmap_mcmc.ply"
WPS_PATH = ROOT / "assets" / "waypoints" / "mill19-ring.waypoints"
WPS_APRON_PATH = ROOT / "assets" / "waypoints" / "mill19-apron.waypoints"
# —— m2b 航线(ego-planner 尺度收编,票56 实飞定案)——
# 大环(r=60 越顶)在 ego 栈下起飞即「Close to goal」REPLAN 风暴(90s 11822 次 refine
# 全败)且 map 基线 1.45GB;apron 环 = spawn 周围 r=15/alt=10 的 courtyard 级航线,
# m2b 场景语义(世界/出生/# SCENE/代理点云/航线执行)全保留,大环任务归 m2a/m4f(MAVSDK)。
APRON_R = 15.0
APRON_Z = 10.0
APRON_SPEED = 4.0

# —— 足迹分析参数(平台系,米) ——
BAND_Y = (8.0, 28.0)    # 楼体主体带:下限避树冠/车辆(树 ~10m 上限也有,由密度阈值剔),上限=出货窗顶
CELL = 4.0              # 密度直方图格边
CELL_MIN = 8            # 格点 splat 数噪声地板
CELL_PEAK_FRAC = 0.05   # 相对峰值阈值(楼体格 p5≈百级,junk/远景稀疏格个位数)
MARGIN = 2.0            # 足迹外扩(挑檐/装饰/贴面 splat 略内)
ROOF_PCT = 99.5         # 楼顶高分位(census 实心楼顶线 26m,p99.5 抗 ghost)
# —— 航线参数(场景系 ENU z-up,米) ——
RING_R = 60.0           # 越顶环半径:楼顶上方绕质心;splat 覆盖 R_MAX=200 内
RING_Z = 35.0           # 环高:bbox 顶 28m 上方 7m
RING_SPEED = 6.0        # m2a 三档 ×1.4/×0.7=8.4/4.2;m2b SPEED_DEFAULT 6(一圈 63s)
SPAWN_MARGIN = 40.0     # spawn 距足迹边缘(+z 侧大 apron)
SPAWN_Z = 0.2           # 落地出生(票24/43 口径)
GROUND_SIZE = 1600.0    # world 地面 plane 边长(覆盖 splat apron 400m + 环航余量)
MIN_RING_CLEARANCE = 5.0  # 环对代理盒垂直净空硬闸
ORIGIN_LL = (30.0, 114.0, 50.0)  # 与 v1/全部 scene_import 世界同源
# —— 分析窗口 = 出货窗口(regen_mill19_ksplat 同款):物理代理对质出货资产,而非未裁
# 训练云(全量 PLY 含公里级远景 junk,会把连通域/密度分析带偏——2026-09-24 实测) ——
R_MAX_PLATFORM = 200.0
Y_MIN_PLATFORM = -4.0
Y_MAX_PLATFORM = 28.0


def read_ply_positions(path: Path) -> tuple[np.ndarray, np.ndarray | None]:
    """只读 PLY 顶点 xyz(+可选 opacity,步长视图,不物化全部属性;1.39M 点秒级)。

    opacity 原始 logit → sigmoid 后返回(census 实心判据 opac>0.5 同源)。"""
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"PLY 头不完整:{path}")
            text = line.decode("ascii", "ignore").strip()
            header.append(text)
            if text == "end_header":
                break
        if header[1] != "format binary_little_endian 1.0":
            raise ValueError(f"仅支持 binary_little_endian PLY:{path}")
        n_vertex = 0
        props: list[str] = []
        in_vertex = False
        for line in header:
            if line.startswith("element "):
                in_vertex = line.split()[1] == "vertex"
                if in_vertex:
                    n_vertex = int(line.split()[2])
            elif in_vertex and line.startswith("property "):
                props.append(line.split()[-1])
        if len(props) < 3:
            raise ValueError(f"PLY 属性不足 3:{len(props)}")
        names = ["x", "y", "z"]
        offsets = [0, 4, 8]
        formats = ["<f4", "<f4", "<f4"]
        if "opacity" in props:
            names.append("opacity")
            offsets.append(4 * props.index("opacity"))
            formats.append("<f4")
        rec = np.dtype({"names": names, "formats": formats, "offsets": offsets,
                        "itemsize": 4 * len(props)})
        buf = f.read(rec.itemsize * n_vertex)
        if len(buf) < rec.itemsize * n_vertex:
            raise ValueError(f"PLY 数据不足:{path}")
    data = np.frombuffer(buf, dtype=rec, count=n_vertex)
    P = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)
    opac = (1.0 / (1.0 + np.exp(-data["opacity"].astype(np.float64)))
            if "opacity" in rec.names else None)
    return P, opac


def platform_points() -> tuple[np.ndarray, np.ndarray | None, dict]:
    """PLY xyz × meta align 矩阵 → 平台系点云(y-up 米制)+ opacity。

    行主序 4×4(regen 约定,平移在 index 3/7/11):p_plat = p @ A.T + b。
    票56 帧修复(2026-09-26,票58 排查发现):A 必须取 reshape(4,4) 的左上 3×3 块——
    旧 m[:9].reshape(3,3) 把 b1/b2 平移元素混进旋转块(行范数 36.4/34.5/61.0 非相似
    变换),整套物理域(obb/OBJ/waypoints)曾建在剪切帧,与 splat/遥测错位 ~58m。"""
    meta = json.loads(META_PATH.read_text(encoding="utf-8"))
    m = np.asarray(meta["splat"]["align"]["matrix"], dtype=np.float64)
    if m.shape != (16,):
        raise ValueError(f"align.matrix 须为 16 元素,收到 {m.shape}")
    M = m.reshape(4, 4)
    A = M[:3, :3]
    b = M[:3, 3]  # 平移在 index 3/7/11(12:15 是底行 [0,0,0],取错即全云丢平移)
    norms = np.linalg.norm(A, axis=1)
    if float(np.abs(norms - norms[0]).max() / norms[0]) > 1e-6:
        raise ValueError(f"align A 行范数不一致 {norms}——非相似变换,解析/布局存疑,拒算")
    if not np.allclose(M[3], [0, 0, 0, 1], atol=1e-9):
        raise ValueError(f"align 底行异常 {M[3]}——布局非行主序 4×4,拒算")
    P, opac = read_ply_positions(SRC_PLY)
    Pp = P @ A.T + b
    # 出货窗口裁剪(regen 同款):x/y/z 平台系,水平绕质心
    r_c = np.hypot(Pp[:, 0], Pp[:, 2])
    win = ((r_c <= R_MAX_PLATFORM)
           & (Pp[:, 1] >= Y_MIN_PLATFORM) & (Pp[:, 1] <= Y_MAX_PLATFORM))
    if not win.any():
        raise ValueError("窗口内无点——align/窗口参数与出货资产脱节,拒算")
    return Pp[win], (opac[win] if opac is not None else None), meta


def footprint(pts: np.ndarray, opac: np.ndarray | None = None) -> dict:
    """楼体 OBB(平台系)。数据驱动,禁手拍。

    实测(2026-09-24 诊断):楼体在平台系是斜的(≈−61° 对角线)——regen 的 PCA 主轴是
    主体带主导方差方向,并非严格楼长轴(bbox 400×294 即为容纳斜楼)。轴对齐盒会糊住
    整个 apron → 代理=旋转盒(OBB):密度格 8-连通最大域(斜链 4-连不通)→ 格心按计数
    加权 PCA 得偏航 → 投影百分位定长短边。"""
    band = pts[(pts[:, 1] >= BAND_Y[0]) & (pts[:, 1] <= BAND_Y[1])]
    if len(band) < 10_000:
        raise ValueError(f"主体带点过少:{len(band)}(输入/对齐矩阵存疑)")
    ij = np.floor(band[:, [0, 2]] / CELL).astype(np.int64)
    ij_min = ij.min(0)
    ij -= ij_min  # 负坐标不能直接位打包(regen voxel_support 同款平移)
    stride = 1 << 21
    key = ij[:, 0] * stride + ij[:, 1]
    uniq, cnt = np.unique(key, return_counts=True)
    peak = int(cnt.max())
    thr = max(CELL_MIN, int(CELL_PEAK_FRAC * peak))
    keep = cnt >= thr
    kx = (uniq[keep] // stride).astype(np.int64)
    ky = (uniq[keep] % stride).astype(np.int64)
    kw = cnt[keep].astype(np.float64)
    try:
        from scipy import ndimage

        grid = np.zeros((kx.max() + 3, ky.max() + 3), dtype=bool)
        grid[kx + 1, ky + 1] = True
        lab, n = ndimage.label(grid)  # 默认 8-连通:斜向楼链必须连通
        if n > 1:
            sizes = ndimage.sum(grid, lab, index=range(1, n + 1))
            main = int(sizes.argmax()) + 1
            sel = lab[kx + 1, ky + 1] == main
            kx, ky, kw = kx[sel], ky[sel], kw[sel]
        n_components = int(n)
    except ImportError:  # scipy 缺失:单格全保(仅测试环境兜底,构建机必有)
        n_components = 1

    # 加权 PCA:格心按 splat 计数加权 → 楼体自身长轴方位(格心加回平移偏移=平台系坐标)
    cx = (kx + ij_min[0]).astype(np.float64) * CELL
    cz = (ky + ij_min[1]).astype(np.float64) * CELL
    w = kw
    mux, muz = np.average(cx, weights=w), np.average(cz, weights=w)
    cov = np.cov(np.stack([cx - mux, cz - muz]), aweights=w)
    evals, evecs = np.linalg.eigh(cov)
    u_ax = evecs[:, int(np.argmax(evals))]  # 长轴(xz 平面,平台系)
    if u_ax[0] < 0:
        u_ax = -u_ax
    yaw = float(np.degrees(np.arctan2(u_ax[1], u_ax[0])))
    # 投影百分位定长短边(0.5/99.5,抗边缘噪声格)
    n_ax = np.array([-u_ax[1], u_ax[0]])
    s_u = (cx - mux) * u_ax[0] + (cz - muz) * u_ax[1]
    s_n = (cx - mux) * n_ax[0] + (cz - muz) * n_ax[1]
    # 极值口径(格心 max/min + 半格宽 + 余量):百分位口径曾实测长轴端部溢盒 ~5m
    # (格中心不含格宽/端部格)。盒心=投影中点(加权均值不保证居中,单端溢盒曾实锤)。
    c_u = (float(s_u.max()) + float(s_u.min())) / 2
    c_n = (float(s_n.max()) + float(s_n.min())) / 2
    half_u = (float(s_u.max()) - float(s_u.min())) / 2 + CELL / 2 + MARGIN
    half_n = (float(s_n.max()) - float(s_n.min())) / 2 + CELL / 2 + MARGIN
    c = np.array([mux, muz]) + c_u * u_ax + c_n * n_ax  # 投影系→平台系(勿丢基准点)
    # 楼顶高:OBB 内(垂直投影)y>2 的点,垂直密度谱连续段末端。
    # 全量 PLY 楼顶上方有 ghost/浮点(出货窗 y≤28 才干净),p99.5 会读到 45m——
    # 实心带连续、ghost 带与实心带之间有稀疏隙,从底向上取连续达标段末端=census 口径的实心楼顶线。
    d = pts[:, [0, 2]] - c
    inside = (np.abs(d @ u_ax) <= half_u) & (np.abs(d @ n_ax) <= half_n) & (pts[:, 1] > 2.0)
    # 实心判据同 census(opac>0.5;MCMC 低透明拖尾不剔除会把楼顶读到 44m)。
    # 楼顶 = OBB 内实心点 p99.5:分析窗 y≤28(出货窗=楼顶线 26+2m 余量)封顶,结果
    # 略高于实心楼顶线=碰撞保守侧,如实记录。
    if opac is not None:
        inside &= opac > 0.5
    ys = pts[inside, 1]
    if len(ys) < 3_000:  # MCMC 低透明基线(中位 0.155),实心(opac>0.5)窗口内总量 ~1.5 万
        raise ValueError(f"OBB 内实心点过少:{len(ys)}(足迹分析存疑)")
    roof = float(np.percentile(ys, ROOF_PCT))
    return {
        "center": [round(float(c[0]), 2), round(float(c[1]), 2)],
        "yaw_deg": round(yaw, 2),
        "half_u_m": round(half_u, 2),
        "half_n_m": round(half_n, 2),
        "roof_m": round(roof, 2),
                "band_points": int(len(band)),
        "cells_kept": int(len(kx)),
        "cells_peak": peak,
        "cells_threshold": thr,
        "components": n_components,
        "inside_points": int(inside.sum()),
    }


def obb_axes(fp: dict) -> tuple[np.ndarray, np.ndarray]:
    """OBB 长轴/短轴单位向量(平台系 xz)。"""
    a = np.radians(fp["yaw_deg"])
    return np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])


def build_report(pts: np.ndarray, opac: np.ndarray | None) -> dict:
    """足迹 → 航线/代理盒全部派生数(单一计算入口,dry-run 也走这里)。"""
    fp = footprint(pts, opac)
    c = np.array(fp["center"])
    u_ax, n_ax = obb_axes(fp)
    half_u, half_n, roof = fp["half_u_m"], fp["half_n_m"], fp["roof_m"]

    # 硬闸:分析结果必须「像这栋楼」,异常即拒产出(census 实心楼顶线 26m / bbox 400m 对照)
    len_u, len_n = 2 * half_u, 2 * half_n
    if not 100 <= len_u <= 420:
        raise ValueError(f"OBB 长轴 {len_u:.0f}m 出界(预期 100-420m)")
    if not 10 <= len_n <= 160:
        raise ValueError(f"OBB 短轴 {len_n:.0f}m 出界(预期 10-160m)")
    if not 15 <= roof <= 32:
        raise ValueError(f"楼顶高 {roof:.1f}m 出界(预期 15-32m,census 26m)")

    clearance = round(RING_Z - roof, 2)
    if clearance < MIN_RING_CLEARANCE:
        raise ValueError(f"环净空 {clearance}m < {MIN_RING_CLEARANCE}m,拒产出")

    # spawn:选 apron 更宽的一侧(两侧 20m 条带内离地带 0-4m splat 计数,大侧=地面支撑足)
    low = pts[(pts[:, 1] > 0) & (pts[:, 1] < 4.0)]
    d_low = low[:, [0, 2]] - c
    band_u = np.abs(d_low @ u_ax) <= half_u
    s_n_low = d_low @ n_ax
    side_pos = int((band_u & (s_n_low > half_n) & (s_n_low <= half_n + 20)).sum())
    side_neg = int((band_u & (s_n_low < -half_n) & (s_n_low >= -half_n - 20)).sum())
    side = 1 if side_pos >= side_neg else -1
    sp2 = c + n_ax * side * (half_n + SPAWN_MARGIN)  # 平台系 xz
    r_cov = float(np.hypot(*sp2))
    if r_cov > 190:
        raise ValueError(f"spawn 超出 splat 覆盖:r={r_cov:.0f}m > 190m")
    spawn_gz = [round(float(sp2[0]), 3), round(float(-sp2[1]), 3), SPAWN_Z]

    # 环心=楼体 OBB 中心投影(gazebo 系;平台原点≠楼心——楼在平台 z≈+117,环必须套楼)
    rc_gz = (round(float(c[0]), 3), round(float(-c[1]), 3))
    sp_gz = (sp2[0], -sp2[1])  # spawn 平台系 xz → ENU(gazebo xy)
    ring = [tuple(round(v, 3) for v in p) for p in _ring_rotated_to_spawn(rc_gz, sp_gz, RING_R, RING_Z)]
    plan = {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up,地板 z=0,即 Gazebo 世界系)",
        "profile": "outdoor_large",
        "scene": SCENE,
        "spawn_enu": spawn_gz,
        "spawn_clearance_m": round(SPAWN_MARGIN, 2),
        "ring_center_enu": [rc_gz[0], rc_gz[1]],
        "ring_radius_m": RING_R,
        "ring_height_m": RING_Z,
        "ring_kind": "orbit",
        "waypoints_enu": [[a, bb, cc] for a, bb, cc in ring],
        "min_ring_clearance_m": clearance,
        "clearance_method": f"proxy 解析(越顶环 z={RING_Z}m − 代理盒顶 {roof}m=垂直净空;环心=楼心,r={RING_R}m 从楼脊横穿楼顶——竖向 7m 级为约束口径;盒=足迹密度分析 OBB+{MARGIN}m 余量)",
        "speed_mps": RING_SPEED,
        "wall_probe": None,
        "note": "票56:纯 splat 场景物理代理(楼体 OBB 盒+平面地面);环在 m2b 密化/体素帽容量内,DemoPilot r=132 环超出 FSM 50 点上限不采用",
    }
    return {"footprint": fp, "spawn_side": side, "spawn_side_support": [side_pos, side_neg],
            "obb": {"center": fp["center"], "yaw_deg": fp["yaw_deg"],
                    "half_u_m": half_u, "half_n_m": half_n, "roof_m": round(roof, 2)},
            "plan": plan}


def _ring_rotated_to_spawn(rc_gz: tuple[float, float], sp_gz: tuple[float, float],
                           r: float, z: float) -> list[tuple[float, float, float]]:
    """8 点环,起点角旋到朝 spawn 一侧(v1 环形状不变,仅整体绕环心旋转)。

    票56 帧修复后暴露的真几何缺陷:旧起点固定正东(+x),spawn 在楼北 40m 时爬升段
    spawn→WP1 在 z 未达楼顶前已斜穿 OBB 南翼(校验拦截实锤)。起点取环上最朝 spawn
    的点(±22.5° 内)后,爬升段全程在楼侧净空区。"""
    theta = math.atan2(sp_gz[1] - rc_gz[1], sp_gz[0] - rc_gz[0])
    ct, st = math.cos(theta), math.sin(theta)
    out = []
    for i, j in ((1.0, 0.0), (0.7071, -0.7071), (0.0, -1.0), (-0.7071, -0.7071),
                 (-1.0, 0.0), (-0.7071, 0.7071), (0.0, 1.0), (0.7071, 0.7071)):
        x, y = rc_gz[0] + r * i, rc_gz[1] + r * j
        out.append((rc_gz[0] + ct * (x - rc_gz[0]) - st * (y - rc_gz[1]),
                    rc_gz[1] + st * (x - rc_gz[0]) + ct * (y - rc_gz[1]), z))
    return out


def write_obj_obb(path: Path, fp: dict) -> int:
    """OBB 代理盒 OBJ(Gazebo 系):旋转/换系烘焙进顶点——Gazebo 与前端 overlay 都直接吃。

    带法线(dartsim 硬要求:法线数≠顶点数即 submesh ignore,实飞 segfault 实证)。"""
    import trimesh

    c = fp["center"]
    box = trimesh.creation.box(
        extents=[2 * fp["half_u_m"], fp["roof_m"], 2 * fp["half_n_m"]])
    # 显式组合(禁依赖 transformations 的行/列向量约定——yaw 镜像到对错对角线曾实锤):
    # 局部 x→长轴 u、局部 z→短轴 n(平台系 xz),再平移楼心,再平台→gazebo。
    u_ax, n_ax = obb_axes(fp)
    R = np.array([[u_ax[0], 0.0, n_ax[0], c[0]],
                  [0.0, 1.0, 0.0, fp["roof_m"] / 2],
                  [u_ax[1], 0.0, n_ax[1], c[1]],
                  [0.0, 0.0, 0.0, 1.0]], dtype=np.float64)
    # gazebo(x,y,z) = platform(x_p, −z_p, y_p)(与前端碰撞图层 RotX(−90°)/遥测 enuToScene 三方一致)
    T_gz = np.array([[1.0, 0, 0, 0], [0, 0, -1.0, 0], [0, 1.0, 0, 0], [0, 0, 0, 1.0]])
    box.apply_transform(T_gz @ R)
    _ = box.vertex_normals
    path.parent.mkdir(parents=True, exist_ok=True)
    box.export(path)
    return len(box.faces)


def build_model_sdf() -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{SCENE}">
    <static>true</static>
    <link name="scene">
      <!-- 票56:视觉=楼体代理盒灰模(带法线,dartsim 硬要求);呈现由 splat 接管(票53 混合渲染) -->
      <visual name="visual">
        <geometry><mesh><uri>meshes/visual.obj</uri></mesh></geometry>
        <material>
          <ambient>0.6 0.6 0.6 1</ambient>
          <diffuse>0.7 0.7 0.7 1</diffuse>
        </material>
      </visual>
      <!-- 碰撞:单代理盒(shell_ 命名=碰撞图层 kept 类,票50/52);足迹数据驱动非手拍 -->
      <collision name="building_proxy">
        <geometry><mesh><uri>meshes/collision/shell_building.obj</uri></mesh></geometry>
      </collision>
    </link>
  </model>
</sdf>
"""


def build_model_config(fp: dict) -> str:
    return f"""<?xml version="1.0"?>
<model>
  <name>{SCENE}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <author>
    <name>sim2real platform mill19_world_build</name>
    <email>dev@localhost</email>
  </author>
  <description>
    Mill19 实景纯 splat 场景的物理代理(票56):楼体单个 OBB 盒 + 世界解析平面地面。
    足迹由训练点云密度分析得出(格 {CELL}m,阈值 {fp["cells_threshold"]},8-连通最大域,
    yaw {fp["yaw_deg"]}°,半长/半宽 {fp["half_u_m"]}/{fp["half_n_m"]}m,楼顶 {fp["roof_m"]}m)。
    视觉呈现由 splat 接管,本模型只承担碰撞/部署语义。坐标 = 场景系(xy 居中、地面 z=0)。
  </description>
</model>
"""


def build_world_sdf() -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="{SCENE}">
    <!-- 票56:纯 splat 场景物理代理 world(楼体盒 + 大平面地面;dartsim 默认引擎) -->
    <!-- C33/票39 红线同 scene_import:本文件不得声明任何 plugin 系统标签——world 一旦
         显式声明系统,gz-sim 跳过 GZ_SIM_SERVER_CONFIG_PATH(px4 server.config)自动挂载,
         传感器系统全缺。GT 位姿 = SceneBroadcaster /world/<w>/dynamic_pose/info。 -->
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <latitude_deg>{ORIGIN_LL[0]}</latitude_deg>
      <longitude_deg>{ORIGIN_LL[1]}</longitude_deg>
      <elevation>{ORIGIN_LL[2]}</elevation>
    </spherical_coordinates>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.45 0.5 0.55 1</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 -0.2 -0.9</direction>
    </light>

    <!-- 地面:解析平面(票53 刀3B「远场 apron 交真地面」的物理对应;1600m 覆盖 apron+环航) -->
    <model name="ground_plane">
      <static>true</static>
      <pose>0 0 -0.02 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{GROUND_SIZE} {GROUND_SIZE}</size></plane></geometry>
        </collision>
      </link>
    </model>

    <include>
      <uri>{SCENE}</uri>
      <name>{SCENE}</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>
"""


def serialize_waypoints(name: str, comment: str, wps: list, alt: float, speed: float) -> str:
    """航线序列化(.waypoints v1);ring/apron 两个输出共用单一生成器(评审去重)。"""
    lines = [
        f"# 平台航线 · {name}(票56,mill19_world_build 生成)",
        f"# SCENE {SCENE}",
        comment,
        f"ORIGIN {ORIGIN_LL[0]:g} {ORIGIN_LL[1]:g} {ORIGIN_LL[2]:g}",
        f"TAKEOFF_ALT {alt:g}",
        f"SPEED_DEFAULT {speed:g}",
        "ACCEPT_RADIUS 4",
    ]
    for x, y, z in wps:
        lines.append(f"WP {x:.2f} {y:.2f} {z:.2f} 2 {speed:g} 0")
    return "\n".join(lines) + "\n"


def merge_meta(meta: dict, report: dict, plan: dict) -> dict:
    obb = report["obb"]
    meta = dict(meta)
    meta["created"] = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    meta["generator"] = "票56 物理域=code/platform/backend/scripts/mill19_world_build.py;splat 域天主=tools/splats/regen_mill19_ksplat.py(重跑 regen 后须重跑本工具)"
    meta["physics"] = {
        "note": "票56 物理代理:楼体 OBB 盒(旋转烘焙进 OBJ 顶点)+平面地面;视觉仍由 splat 接管(混合渲染自洽)",
        "source_ply": str(SRC_PLY).replace("\\", "/"),
        "ply_points": None,  # 由 build() 回填
        "footprint": {**report["footprint"], "spawn_side": report["spawn_side"],
                      "spawn_side_support": report["spawn_side_support"]},
        "obb": obb,
        "coord_conversion": "gazebo(x,y,z) = platform(x_p, -z_p, y_p)(绕 X -90°;与前端碰撞图层/遥测轨迹三方一致)",
        "ground_plane_size_m": GROUND_SIZE,
        "margin_m": MARGIN,
    }
    meta["flight"] = {
        "spawn_enu": plan["spawn_enu"],
        "ring_radius_m": plan["ring_radius_m"],
        "ring_height_m": plan["ring_height_m"],
        "min_ring_clearance_m": plan["min_ring_clearance_m"],
        "ring_kind": plan["ring_kind"],
        "speed_mps": plan["speed_mps"],
    }
    return meta


def build(dry_run: bool = False) -> dict:
    pts, opac, meta = platform_points()
    report = build_report(pts, opac)
    plan = report["plan"]
    summary = {
        "ply_points": int(len(pts)),
        "footprint": report["footprint"],
        "obb": report["obb"],
        "spawn_enu": plan["spawn_enu"],
        "spawn_side": report["spawn_side"],
        "ring_radius_m": plan["ring_radius_m"],
        "ring_height_m": plan["ring_height_m"],
        "min_ring_clearance_m": plan["min_ring_clearance_m"],
        "dry_run": dry_run,
    }
    if dry_run:
        return summary

    fp = report["footprint"]
    faces = write_obj_obb(SCENE_DIR / "model" / "meshes" / "visual.obj", fp)
    write_obj_obb(SCENE_DIR / "model" / "meshes" / "collision" / "shell_building.obj", fp)
    (SCENE_DIR / "model" / "model.sdf").write_text(build_model_sdf(), encoding="utf-8")
    (SCENE_DIR / "model" / "model.config").write_text(build_model_config(fp), encoding="utf-8")
    (SCENE_DIR / "worlds").mkdir(parents=True, exist_ok=True)
    (SCENE_DIR / "worlds" / f"{SCENE}.sdf").write_text(build_world_sdf(), encoding="utf-8")
    (SCENE_DIR / "flight_plan.json").write_text(
        json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")
    WPS_PATH.parent.mkdir(parents=True, exist_ok=True)
    WPS_PATH.write_text(serialize_waypoints(
        "mill19-ring", "# 越顶环航:r=60m z=35m 8 点,楼顶上方 7m;splat 覆盖 200m 内(m2a/m4f 大环)",
        plan["waypoints_enu"], RING_Z, RING_SPEED), encoding="utf-8")

    # m2b 航线:apron 环(spawn 周围,与 flight_plan 大环同文件天真源;ego-planner 可承载尺度)
    scx, scy = plan["spawn_enu"][0], plan["spawn_enu"][1]
    apron = [tuple(round(v, 3) for v in p)
             for p in ring_waypoints(scx, scy, APRON_R, APRON_Z)]
    WPS_APRON_PATH.write_text(serialize_waypoints(
        "mill19-apron",
        f"# spawn 场 apron 环 r={APRON_R:g}m z={APRON_Z:g}m 8 点(大环见 mill19-ring/m2a)",
        apron, APRON_Z, APRON_SPEED), encoding="utf-8")

    merged = merge_meta(meta, report, plan)
    merged["physics"]["ply_points"] = int(len(pts))
    META_PATH.write_text(json.dumps(merged, ensure_ascii=False, indent=2), encoding="utf-8")
    summary["visual_faces"] = faces
    summary["written"] = [
        "model/meshes/visual.obj", "model/meshes/collision/shell_building.obj",
        "model/model.sdf", "model/model.config", f"worlds/{SCENE}.sdf",
        "flight_plan.json", "assets/waypoints/mill19-ring.waypoints",
        "assets/waypoints/mill19-apron.waypoints", "meta.json(physics+flight 域)",
    ]
    return summary


def main() -> int:
    ap = argparse.ArgumentParser(description="票56:Mill19 物理世界构建(代理盒+平面+航线)")
    ap.add_argument("--dry-run", action="store_true", help="只算足迹/航线不落盘")
    args = ap.parse_args()
    summary = build(dry_run=args.dry_run)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
