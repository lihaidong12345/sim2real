# 场景地面地形资产构建（票 131）· assets/scenes/<scene>/ground_terrain.npz
#
# 口径（v2，票 131 取代 128b 的「σ 平滑 + 走廊选线、不造边界斜坡」）：
#   1) 主源 = visual.glb 顶点 min-z（逐格取最低顶点）。**不再用 visual.obj 三角面采样作
#      边界主源**——三角面跨过壳体边界时会采到壳裙底（比真实地面低 0.5~1.3m），把
#      1.5m 的入口地面读成 0.3m 的假缓坡；顶点口径边界干净（票 131 实测）。
#   2) 内部（距 mask 边界 ≥ band）用 min(顶点 min-z, obj 三角面 min-z)，保留树下地面细节。
#   3) 边界带（mask 内 < band）取最近「可信内部格」高度 → 擦掉壳裙低洼。
#   4) 掩码内归一化中值滤波 + 归一化高斯平滑（不跨边界取 0，边界不再被拖低）。
#   5) 地基裙边 apron（src=3）：mask 外按最近边界高度 h_b、统一带宽 D0（低边界坡比目标
#      slope_deg；D0 受 --apron-max 上限约束，高墙退化为切坡）外推
#      z = h_b·(1-d/D)，D = h_b/tan(slope)+res —— 把重建地面接到程序化平面 z=0。
#      apron 是「重建外推」如实记账，不是观测地形。
#   6) 兜底 src=0（plane 语义 z0）；壳底桥接 src=2 仅用于 mask 内小洞（膨胀 2 格内）。
#
# 数据契约（scene_l0.load_ground_terrain 消费）：
#   res / lo / hi / nrow / ncol / z_max / heights(=z/z_max, [0,1]) / src(0|1|2|3) / z(米制)
#   note = 声明行（视觉真实 / 碰撞近似 / apron 外推）
#
# 用法（base 环境，需 scipy；mujoco 不需要）：
#   python ground_terrain_build.py --scene kannonzaki [--res 0.2] [--slope 20] [--band 1.2] [--save]
import argparse
import json
import time
from collections import deque
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]   # code/platform/backend/scripts → repo 根
SCENES = REPO / "assets" / "scenes"

SRC_FALLBACK, SRC_OBSERVED, SRC_SHELL_BRIDGE, SRC_APRON = 0, 1, 2, 3
LOW_CONNECT_DZ = 0.5   # 低地区域生长步长（m/格）——隔断建筑侧壁垂直跳变（125 口径）
GROUND_HINT_Z = 7.0    # 观测地面高度帽（剥离建筑顶/屋顶）
SHELL_BRIDGE_Z = 3.0   # 壳底桥接高度帽（128b 口径）
APRON_MAX_M = 6.0      # apron 最大带宽（m）——低入口按坡度给缓坡，高墙退化为切坡
APRON_EDGE_MARGIN = 2.0  # apron 外缘留一格余量，保证落到 0


# ---- 几何读取（std拷贝自 .scratch/scripts/t125/probe_blade0，保持不依赖 scratch） ----

def load_obj(path: Path):
    vs, fs = [], []
    with open(path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                vs.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                fs.append([int(p.split("/")[0]) - 1 for p in line.split()[1:4]])
    return np.asarray(vs), np.asarray(fs, dtype=np.int64)


def load_glb_vertices(path: Path) -> np.ndarray:
    """visual.glb 全顶点（应用节点变换，场景帧）。返回 (N,3) float64。"""
    import struct

    raw = path.read_bytes()
    clen, = struct.unpack("<I", raw[12:16])
    gltf = json.loads(raw[20:20 + clen])
    bin_off = 20 + clen + 8
    bufs = [raw[bin_off:]]
    nodes = gltf.get("nodes", [])
    scene_roots = gltf["scenes"][gltf.get("scene", 0)]["nodes"] if gltf.get("scenes") else [0]

    def node_mat(ni):
        n = nodes[ni]
        if "matrix" in n:
            return np.asarray(n["matrix"], dtype=np.float64).reshape(4, 4).T
        m = np.eye(4)
        if n.get("translation"):
            m[:3, 3] = n["translation"]
        if n.get("rotation"):
            x, y, z, w = n["rotation"]
            m[:3, :3] = np.array([
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        if n.get("scale"):
            m[:3, :3] *= n["scale"]
        return m

    world = {}

    def walk(ni, parent):
        world[ni] = parent @ node_mat(ni)
        for ch in nodes[ni].get("children", []):
            walk(ch, world[ni])

    for r in scene_roots:
        walk(r, np.eye(4))
    pts = []
    for ni, n in enumerate(nodes):
        if "mesh" not in n:
            continue
        mesh = gltf["meshes"][n["mesh"]]
        for prim in mesh.get("primitives", []):
            acc = gltf["accessors"][prim["attributes"]["POSITION"]]
            bv = gltf["bufferViews"][acc["bufferView"]]
            start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
            stride = bv.get("byteStride", 12)
            data = bufs[bv.get("buffer", 0)]
            if stride == 12:
                arr = np.frombuffer(data, dtype="<f4", count=acc["count"] * 3,
                                    offset=start).reshape(-1, 3)
            else:
                arr = np.frombuffer(data, dtype=np.uint8, count=acc["count"] * stride,
                                    offset=start).reshape(-1, stride)[:, :12].copy().view("<f4")
            arr = arr.astype(np.float64)
            pts.append(arr @ world[ni][:3, :3].T + world[ni][:3, 3])
    return np.concatenate(pts) if pts else np.zeros((0, 3))


def vertex_minz(v: np.ndarray, lo, hi, res) -> np.ndarray:
    nx = int(np.ceil((hi[0] - lo[0]) / res)) + 1
    ny = int(np.ceil((hi[1] - lo[1]) / res)) + 1
    g = np.full(ny * nx, np.inf)
    if len(v):
        ix = np.clip(((v[:, 0] - lo[0]) / res).astype(np.int64), 0, nx - 1)
        iy = np.clip(((v[:, 1] - lo[1]) / res).astype(np.int64), 0, ny - 1)
        np.minimum.at(g, iy * nx + ix, v[:, 2])
    return g.reshape(ny, nx)


def raster_minz(vs: np.ndarray, fs: np.ndarray, lo, hi, res, samples_per_cell=9) -> np.ndarray:
    """三角形面积均匀采样 → 逐格 min-z（125 口径）。"""
    nx = int(np.ceil((hi[0] - lo[0]) / res)) + 1
    ny = int(np.ceil((hi[1] - lo[1]) / res)) + 1
    tri = vs[fs]
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    s2 = res * res / samples_per_cell
    n_s = np.maximum(np.ceil(area / s2).astype(np.int64), 1)
    r = np.random.default_rng(0)
    rep = np.repeat(np.arange(len(fs)), n_s)
    cum = np.concatenate([[0], np.cumsum(n_s)])
    u = r.random(len(rep))
    v = r.random(len(rep))
    flip = u + v > 1.0
    u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
    w = 1.0 - u - v
    pts = tri[rep, 0] * w[:, None] + tri[rep, 1] * u[:, None] + tri[rep, 2] * v[:, None]
    ix = np.clip(((pts[:, 0] - lo[0]) / res).astype(np.int64), 0, nx - 1)
    iy = np.clip(((pts[:, 1] - lo[1]) / res).astype(np.int64), 0, ny - 1)
    grid = np.full(ny * nx, np.inf)
    np.minimum.at(grid, iy * nx + ix, pts[:, 2])
    return grid.reshape(ny, nx)


def region_grow_lowland(grid: np.ndarray, data: np.ndarray, seed_z: float,
                        max_step: float = LOW_CONNECT_DZ, max_z: float = GROUND_HINT_Z) -> np.ndarray:
    ny, nx = grid.shape
    mask = np.zeros_like(data, dtype=bool)
    starts = np.argwhere(data & (grid <= seed_z + max_step) & (grid <= max_z))
    if not len(starts):
        return mask
    mask[tuple(starts.T)] = True
    dq = deque(map(tuple, starts))
    while dq:
        y, x = dq.popleft()
        z0 = grid[y, x]
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            yy, xx = y + dy, x + dx
            if 0 <= yy < ny and 0 <= xx < nx and data[yy, xx] and not mask[yy, xx]:
                if abs(grid[yy, xx] - z0) <= max_step and grid[yy, xx] <= max_z:
                    mask[yy, xx] = True
                    dq.append((yy, xx))
    return mask


def masked_median(a: np.ndarray, mask: np.ndarray, size: int = 5) -> np.ndarray:
    from scipy import ndimage
    with np.errstate(invalid="ignore"):
        med = ndimage.generic_filter(np.where(mask, a, np.nan), np.nanmedian, size=size,
                                     mode="constant", cval=np.nan)
    return np.where(mask, np.nan_to_num(med, nan=0.0), 0.0)


def masked_smooth(a: np.ndarray, mask: np.ndarray, it: int = 3) -> np.ndarray:
    """归一化平滑（只在 mask 内取均值）——避免边界外侧 0 把边界高度拖低。"""
    from scipy import ndimage
    num, den = a * mask, mask.astype(float)
    for _ in range(it):
        num = ndimage.uniform_filter(num, 3, mode="nearest")
        den = ndimage.uniform_filter(den, 3, mode="nearest")
    return np.where(mask, num / np.maximum(den, 1e-9), 0.0)


def apply_apron(ground: np.ndarray, mask: np.ndarray, res: float, slope_deg: float,
                max_dist: float | None = None) -> tuple[np.ndarray, np.ndarray]:
    """mask 外做坡比受限外推（apron，src=3）：统一带宽 D0 → 外缘连续落到 0。
    统一带宽（而非逐格 D=hb/tan）避免「低边界格 D 短、高边界格 D 长」在 Voronoi 接缝
    处出现 0↔高值的断裂带（票 131 实测踩坑）。max_dist 取活动域留量。"""
    from scipy import ndimage
    dist_cells, idx = ndimage.distance_transform_edt(~mask, return_indices=True)
    dist = dist_cells * res
    hb = ground[idx[0], idx[1]]
    hmax = float(ground[mask].max()) if mask.any() else 0.0
    D0 = hmax / np.tan(np.radians(slope_deg)) + res
    if max_dist is not None:
        D0 = min(D0, max_dist)
    band = (~mask) & (dist > 0) & (dist <= D0)
    out = ground.copy()
    out[band] = hb[band] * np.clip(1.0 - dist[band] / D0, 0.0, 1.0)
    return out, band


# ---- 域与配置 ----

def dog_points(scene: str) -> np.ndarray:
    """场景所有 dog_*.json 的 spawn + 航点（活动域须全覆盖）。"""
    pts = []
    for p in sorted((SCENES / scene).glob("dog*.json")):
        try:
            cfg = json.loads(p.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            continue
        sp = cfg.get("spawn_enu")
        if sp:
            pts.append(sp[:2])
        pts.extend([w[:2] for w in cfg.get("waypoints_enu", [])])
    return np.asarray(pts, dtype=float) if pts else np.zeros((0, 2))


def scene_bbox(scene: str) -> tuple[np.ndarray, np.ndarray]:
    meta = json.loads((SCENES / scene / "meta.json").read_text(encoding="utf-8"))
    b = meta["bbox_local_m"]
    return np.asarray(b["min"], dtype=float), np.asarray(b["max"], dtype=float)


def build(scene: str, res: float = 0.2, slope_deg: float = 20.0, band: float = 1.2,
          margin: float = 3.0, apron_max: float = APRON_MAX_M, save: bool = False,
          use_obj_interior: bool = True) -> dict:
    t0 = time.perf_counter()
    sdir = SCENES / scene
    if not (sdir / "meta.json").is_file():
        raise FileNotFoundError(f"场景 {scene!r} 无 meta.json")
    lo0, hi0 = scene_bbox(scene)
    pts = dog_points(scene)
    if len(pts):
        lo0 = np.array([min(lo0[0], pts[:, 0].min() - margin), min(lo0[1], pts[:, 1].min() - margin),
                        lo0[2]])
        hi0 = np.array([max(hi0[0], pts[:, 0].max() + margin), max(hi0[1], pts[:, 1].max() + margin),
                        hi0[2]])

    gv_path = sdir / "visual.glb"
    if not gv_path.is_file():
        raise FileNotFoundError(f"场景 {scene!r} 无 visual.glb（地面顶点主源缺失）")
    verts = load_glb_vertices(gv_path)
    g_v = vertex_minz(verts, lo0[:2], hi0[:2], res)
    data = np.isfinite(g_v)
    seed_z = float(np.percentile(g_v[data], 2))
    mask = region_grow_lowland(np.where(data, g_v, np.inf), data, seed_z)
    if not mask.any():
        raise ValueError(f"场景 {scene!r} 低地生长为空（visual 地面数据不足）")

    # 域按数据边界 + apron 留量扩展（再与 activity 域取并集）
    r, c = np.where(mask)
    data_lo = np.array([lo0[0] + c.min() * res, lo0[1] + r.min() * res])
    data_hi = np.array([lo0[0] + c.max() * res, lo0[1] + r.max() * res])
    need = apron_max + res + APRON_EDGE_MARGIN
    lo = np.array([min(lo0[0], data_lo[0] - need), min(lo0[1], data_lo[1] - need), lo0[2]])
    hi = np.array([max(hi0[0], data_hi[0] + need), max(hi0[1], data_hi[1] + need), hi0[2]])
    nrow = int(np.ceil((hi[1] - lo[1]) / res)) + 1
    ncol = int(np.ceil((hi[0] - lo[0]) / res)) + 1
    # 重新光栅化到扩展域
    g_v = vertex_minz(verts, lo[:2], hi[:2], res)
    data = np.isfinite(g_v)
    mask = region_grow_lowland(np.where(data, g_v, np.inf), data, float(np.percentile(g_v[data], 2)))
    t_extract = time.perf_counter() - t0
    print(f"[{scene}] 域 x {lo[0]:.2f}~{hi[0]:.2f} y {lo[1]:.2f}~{hi[1]:.2f}  "
          f"{nrow}x{ncol}@{res}m  顶点 {len(verts)} 低地 {mask.sum()} 格 ({mask.mean():.1%})  "
          f"{t_extract:.1f}s")

    # 内部 obj 三角面细节（只在 mask 内、远离边界处）
    from scipy import ndimage
    d_in = ndimage.distance_transform_edt(mask) * res
    trusted = mask & (d_in >= band)
    ground = np.where(mask, g_v, 0.0)
    if use_obj_interior and (sdir / "model" / "meshes" / "visual.obj").is_file():
        ov, of = load_obj(sdir / "model" / "meshes" / "visual.obj")
        if len(of):
            g_o = raster_minz(ov, of, lo, hi, res)
            inter = trusted & np.isfinite(g_o)
            ground[inter] = np.minimum(ground[inter], g_o[inter])
    # 边界带：取最近可信内部格高度（擦壳裙低洼）
    if trusted.any():
        _, idx_t = ndimage.distance_transform_edt(~trusted, return_indices=True)
        edge_band = mask & ~trusted
        ground[edge_band] = ground[idx_t[0], idx_t[1]][edge_band]
    # mask 内破洞填充
    gm = np.where(mask, ground, np.nan)
    it = 0
    while np.isnan(gm[mask]).any() and it < 500:
        it += 1
        zn = np.full_like(gm, np.nan)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            s = np.roll(np.roll(gm, dy, 0), dx, 1)
            zn = np.where(np.isnan(zn) & np.isfinite(s), s, zn)
        newly = np.isnan(gm) & np.isfinite(zn)
        gm[newly] = zn[newly]
    ground = np.nan_to_num(gm, nan=0.0)

    # 中值 + 归一化平滑（边界不被 0 拖低）
    ground = masked_median(ground, mask, size=5)
    ground = masked_smooth(ground, mask, it=3)
    ground = np.maximum(ground, 0.0)

    # 壳底桥接（仅封闭破洞；不向边界外扩——边界外由 apron 接管）
    bridge = np.zeros_like(mask)
    col = sdir / "model" / "meshes" / "collision"
    parts = sorted(col.glob("part_*.obj"))
    if parts:
        vs, fs, off = [], [], 0
        for p in parts:
            v, f = load_obj(p)
            if len(v):
                vs.append(v)
                fs.append(f + off)
                off += len(v)
        if vs:
            shell = raster_minz(np.concatenate(vs), np.concatenate(fs), lo, hi, res)
            # 只补「封闭小洞」（≤50 格 ≈2m²）——大缝隙是地面碎片间的真实空档，用壳底
            # min-z 去填会造出 1.5m 假坑（票 131 实测 (60,−11) 处）。
            enclosed = ndimage.binary_fill_holes(mask) & ~mask
            lbl_h, n_h = ndimage.label(enclosed)
            if n_h:
                area = ndimage.sum(enclosed, lbl_h, index=np.arange(1, n_h + 1))
                keep = np.zeros(n_h + 1, dtype=bool)
                keep[1:] = area <= 50
                enclosed &= keep[lbl_h]
            bridge = enclosed & np.isfinite(shell) & (shell <= SHELL_BRIDGE_Z)
            ground[bridge] = shell[bridge]
            ground = np.maximum(masked_smooth(ground, mask | bridge, it=1), 0.0)

    # apron（max_dist=域留量：保证外缘落到 0，超高边界退化为略陡的切坡）
    ground, apron = apply_apron(ground, mask | bridge, res, slope_deg, max_dist=apron_max)
    # apron 接缝平滑：窄缝两侧碎片高差大时，最近边界高度会跳变（票 131 实测 1.46m 台阶），
    # 在 mask+bridge+apron 内做一次中值+平滑，把缝内过渡抹成连续坡。
    if apron.any():
        surf = mask | bridge | apron
        ground = masked_median(ground, surf, size=5)
        ground = np.maximum(masked_smooth(ground, surf, it=1), 0.0)
    src = np.full(ground.shape, SRC_FALLBACK, dtype=np.uint8)
    src[mask] = SRC_OBSERVED
    src[bridge] = SRC_SHELL_BRIDGE
    src[apron] = SRC_APRON

    z_max = float(max(ground.max(), 1.0))
    heights = np.clip(ground / z_max, 0.0, 1.0).astype(np.float32)

    # 报告
    edge = (mask | bridge) & ~ndimage.binary_erosion(mask | bridge, np.ones((3, 3)))
    step = np.zeros_like(ground)
    for ax, sh in ((0, 1), (0, -1), (1, 1), (1, -1)):
        step = np.maximum(step, np.abs(ground - np.roll(ground, sh, axis=ax)))
    near_edge = ndimage.binary_dilation(edge, np.ones((5, 5)))
    print(f"[{scene}] src 观测 {(src == 1).mean():.1%} 桥接 {(src == 2).mean():.1%} "
          f"apron {(src == 3).mean():.1%} 兜底 {(src == 0).mean():.1%}  "
          f"z p5/p50/p95 = {np.percentile(ground, 5):.2f}/{np.percentile(ground, 50):.2f}/"
          f"{np.percentile(ground, 95):.2f}  z_max={z_max:.2f}")
    print(f"[{scene}] apron 带宽 {apron_max:.1f}m（低边界坡比目标 {slope_deg:.0f}°；高边界受带宽约束退化为切坡）  "
          f"边界带 {band}m  边界邻域 |Δz| p50/p90/max = "
          f"{np.percentile(step[near_edge], 50):.2f}/{np.percentile(step[near_edge], 90):.2f}/"
          f"{step[near_edge].max():.2f}m")

    result = {"res": res, "lo": lo, "hi": hi, "nrow": nrow, "ncol": ncol, "z_max": z_max,
              "heights": heights, "z": ground.astype(np.float32), "src": src,
              "slope_deg": slope_deg, "band_m": band, "seed_z": seed_z,
              "note": (f"131 地面地基: 顶点 min-z 主源(z<={GROUND_HINT_Z}) + 内部 obj 三角面; "
                       f"边界带 {band}m 取可信内部高度(擦壳裙); 归一化中值+平滑; "
                       f"apron src3=按边界高度 {slope_deg:.0f}° 外推接 plane z0; "
                       f"src 0=兜底plane 1=观测 2=壳底桥接 3=apron 外推(近似面)")}
    if save:
        out = sdir / "ground_terrain.npz"
        np.savez_compressed(out, **result)
        print(f"[{scene}] 已存 {out}  ({out.stat().st_size / 1e6:.1f}MB)")
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default="kannonzaki")
    ap.add_argument("--res", type=float, default=0.2)
    ap.add_argument("--slope", type=float, default=20.0,
                    help="低边界 apron 坡比目标（度）；高边界受 --apron-max 约束退化为切坡")
    ap.add_argument("--band", type=float, default=1.2, help="边界带去壳裙带宽（m）")
    ap.add_argument("--apron-max", type=float, default=APRON_MAX_M, help="apron 最大带宽（m）")
    ap.add_argument("--no-obj", action="store_true", help="内部不用 obj 三角面（仅顶点）")
    ap.add_argument("--save", action="store_true")
    args = ap.parse_args()
    build(args.scene, res=args.res, slope_deg=args.slope, band=args.band,
          apron_max=args.apron_max, save=args.save, use_obj_interior=not args.no_obj)


if __name__ == "__main__":
    main()
