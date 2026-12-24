# M4 平台自持训练包 · 场景低障碍 proxy 推导与栅格工具（纯 numpy，零 mujoco/scipy 依赖）
#
# 背景（用户实测 2026-12-02）：hautefort 正面广场的绿篱/花坛/柱座/栏杆，路线越过时机器狗
# 直接穿过。根因 = 「地面型凸包剔除」（cull_ground_hulls）在摄影测量场景上把「坐在铺装上
# 的低障碍」与「铺装本体」合并进同一批 CoACD 凸包块一并剔除——块粒度无法把障碍从地面壳
# 里拆出来（它们在凸包内已合并），物理/扫描/规划三层同盲。
#
# 本模块职责：从「visual 表面 − 双源地形 > 阈值」的地形差分掩码自动推导紧凑障碍复合体的
# OBB proxy（box 路障，走票 218 obstacles 通道：物理碰撞 + group1 雷达可见 + 前端渲染），
# 并提供规划侧 overlay 栅格（旧先验图盲区兜底）。纯 numpy；连通域用 BFS（不引 scipy），
# 与 traversability.py 红线④同口径（网关 code/.venv 与平台 backend/.venv 双 venv 可用）。
from __future__ import annotations

import base64
import collections
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

PROXY_SCHEMA = "dog_obstacle_proxies_v2"
PROXY_SCHEMA_V1 = "dog_obstacle_proxies_v1"  # 旧资产（无 footprint）：overlay 退回 OBB 包络口径
PROXY_FILENAME = "dog_obstacles.json"


@dataclass
class ProxyParams:
    """地形差分障碍 proxy 推导参数（缺省值来自 hautefort 首轮推导实测）。

    v2 追加（用户第二轮实测 2026-12-02）：单 OBB 包络对环形/拐角分量过度覆盖
    （喷泉池环 fill≈0.43、L 形栏杆 fill≈0.5），+0.5m 规划膨胀后把周边路面一并标致死
    （spawn/红线航点误判不可走）——追加了孔洞填充足迹与低填充率拆分。
    """

    res: float = 0.20            # 差分栅格分辨率 m
    delta_th_m: float = 0.30     # visual 表面高出地形的最小高度（低于此=台阶/铺装起伏，不算障碍）
    min_area_m2: float = 0.50    # 复合体最小面积（<此=噪点/碎片，忽略）
    max_side_m: float = 8.0      # 复合体最长边上限（>此=建筑残余/误检，跳过并如实记录）
    height_min_m: float = 0.30   # proxy 箱高下限（obstacles_xml 尺寸下界 0.10 的安全余量）
    height_max_m: float = 1.50   # proxy 箱高上限（高于此的细高结构以足迹挡狗，顶面不近似）
    pad_m: float = 0.05          # OBB 尺寸外扩（覆盖体素/栅格量化边）
    fill_split_th: float = 0.55  # OBB 填充率 <此 → 非中空分量按主轴二分拆紧致箱（环形中空件不拆）
    hole_min_m2: float = 0.40    # 分量内孔面积 ≥此 = 中空结构（环形花坛/喷泉池），保持单箱拦内腔
    split_max_depth: int = 3     # 二分拆分递归深度上限（2^3=8 子箱/分量封顶）

    def __post_init__(self) -> None:
        self.res = float(self.res)
        self.delta_th_m = float(self.delta_th_m)
        self.min_area_m2 = float(self.min_area_m2)
        self.max_side_m = float(self.max_side_m)
        self.height_min_m = float(self.height_min_m)
        self.height_max_m = float(self.height_max_m)
        self.pad_m = float(self.pad_m)
        self.fill_split_th = float(self.fill_split_th)
        self.hole_min_m2 = float(self.hole_min_m2)
        self.split_max_depth = int(self.split_max_depth)
        if not (0.05 <= self.res <= 1.0):
            raise ValueError(f"res 须在 [0.05, 1.0]，收到 {self.res}")
        if not (0.05 <= self.delta_th_m <= 2.0):
            raise ValueError(f"delta_th_m 须在 [0.05, 2.0]，收到 {self.delta_th_m}")
        if not (0.05 <= self.min_area_m2 <= 10.0):
            raise ValueError(f"min_area_m2 须在 [0.05, 10.0]，收到 {self.min_area_m2}")
        if not (0.10 <= self.height_min_m <= self.height_max_m <= 5.0):
            raise ValueError(
                f"箱高须满足 0.10 <= height_min <= height_max <= 5.0，"
                f"收到 [{self.height_min_m}, {self.height_max_m}]"
            )
        if not (0.30 <= self.fill_split_th <= 0.90):
            raise ValueError(f"fill_split_th 须在 [0.30, 0.90]，收到 {self.fill_split_th}")
        if not (0.05 <= self.hole_min_m2 <= 20.0):
            raise ValueError(f"hole_min_m2 须在 [0.05, 20.0]，收到 {self.hole_min_m2}")
        if not (0 <= self.split_max_depth <= 6):
            raise ValueError(f"split_max_depth 须在 [0, 6]，收到 {self.split_max_depth}")

    def canonical_json(self) -> str:
        return __import__("json").dumps(asdict(self), sort_keys=True, separators=(",", ":"))


# ---- 纯 numpy 栅格算子 ----

def raster_vertex_maxz(xyz: np.ndarray, x0: float, y0: float, res: float,
                       ny: int, nx: int) -> np.ndarray:
    """顶点级 max-z 光栅（格 = 最先落格顶点的最大 z；未落格 = -inf）。"""
    xyz = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    grid = np.full((ny, nx), -np.inf, dtype=np.float64)
    ix = np.floor((xyz[:, 0] - x0) / res).astype(np.int64)
    iy = np.floor((xyz[:, 1] - y0) / res).astype(np.int64)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    np.maximum.at(grid, (iy[ok], ix[ok]), xyz[ok, 2])
    return grid


def _fill_triangles_fine(xy: np.ndarray, faces: np.ndarray,
                         x0: float, y0: float, res: float,
                         ny: int, nx: int, ss: int = 4) -> np.ndarray:
    """三角形足迹光栅（barycentric；ss× 亚栅格采样后按块 any 降采样到 (ny,nx) 格粒度）。

    亚栅格薄结构（薄墙/栏杆件，宽 < res）的三角形不覆盖任何格中心——格中心采样会整列
    漏标；亚栅格采样保证「三角形沾到的格」全部入 mask，与顶点散点口径对齐。
    返回 (ny, nx) bool。
    """
    xy = np.asarray(xy, dtype=np.float64)
    faces = np.asarray(faces, dtype=int)
    fres = res / ss
    nfy, nfx = int(ny) * ss, int(nx) * ss
    fine = np.zeros((nfy, nfx), dtype=bool)
    for f in faces:
        p = xy[f]
        c0 = max(int(math.floor((p[:, 0].min() - x0) / fres)), 0)
        c1 = min(int(math.ceil((p[:, 0].max() - x0) / fres)) + 1, nfx)
        r0 = max(int(math.floor((p[:, 1].min() - y0) / fres)), 0)
        r1 = min(int(math.ceil((p[:, 1].max() - y0) / fres)) + 1, nfy)
        if c1 <= c0 or r1 <= r0:
            continue
        cc, rr = np.meshgrid(np.arange(c0, c1), np.arange(r0, r1))
        px = x0 + (cc + 0.5) * fres
        py = y0 + (rr + 0.5) * fres
        ax, ay = p[0]
        bx, by = p[1]
        cx, cy = p[2]
        d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(d) < 1e-12:
            continue
        w1 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / d
        w2 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / d
        w3 = 1.0 - w1 - w2
        fine[r0:r1, c0:c1] |= (w1 >= -1e-9) & (w2 >= -1e-9) & (w3 >= -1e-9)
    return fine.reshape(int(ny), ss, int(nx), ss).any(axis=(1, 3))


def _label_components(mask: np.ndarray) -> np.ndarray:
    """4 邻域连通域标注（BFS，纯 numpy + deque；非障碍格 = 0）。"""
    ny, nx = mask.shape
    lbl = np.zeros((ny, nx), dtype=np.int32)
    ys, xs = np.where(mask)
    cid = 0
    nbrs4 = ((-1, 0), (1, 0), (0, -1), (0, 1))
    for r0, c0 in zip(ys.tolist(), xs.tolist()):
        if lbl[r0, c0]:
            continue
        cid += 1
        lbl[r0, c0] = cid
        q = collections.deque([(r0, c0)])
        while q:
            r, c = q.popleft()
            for dr, dc in nbrs4:
                nr, nc = r + dr, c + dc
                if 0 <= nr < ny and 0 <= nc < nx and mask[nr, nc] and not lbl[nr, nc]:
                    lbl[nr, nc] = cid
                    q.append((nr, nc))
    return lbl


def _fit_obb(cells_xy: np.ndarray) -> tuple[float, float, float, float, float]:
    """点集 OBB（PCA 主轴）：返回 (cx, cy, yaw_rad, sx, sy)。"""
    cx = float(cells_xy[:, 0].mean())
    cy = float(cells_xy[:, 1].mean())
    d = cells_xy - (cx, cy)
    cov = d.T @ d / max(len(d), 1)
    evals, evecs = np.linalg.eigh(cov)
    major = evecs[:, int(np.argmax(evals))]
    yaw = math.atan2(float(major[1]), float(major[0]))
    ca, sa = math.cos(-yaw), math.sin(-yaw)
    u = d[:, 0] * ca - d[:, 1] * sa
    v = d[:, 0] * sa + d[:, 1] * ca
    sx = float(u.max() - u.min())
    sy = float(v.max() - v.min())
    # 主轴统一到 [-90°, 90°)，箱体无方向语义
    if yaw > math.pi / 2:
        yaw -= math.pi
    elif yaw < -math.pi / 2:
        yaw += math.pi
    return cx, cy, yaw, max(sx, 0.0), max(sy, 0.0)


def _fill_component_holes(cells_rc: np.ndarray) -> np.ndarray:
    """分量孔洞填充（BFS 从局部 bbox 边界泛洪背景；未触达背景 = 孔洞 → 纳入足迹）。

    环形障碍（喷泉池/环形花坛）的内腔非可行走区：规划足迹若留内腔为 FREE，
    A* 可能穿「池内腔」抄近道（物理箱仍拦但规划与物理脱节）——足迹连内腔一并致死。
    实心分量背景全被边界泛洪触达 → 原样返回（零变化）。
    """
    iy = cells_rc[:, 0].astype(np.int64)
    ix = cells_rc[:, 1].astype(np.int64)
    r0, r1 = int(iy.min()), int(iy.max()) + 1
    c0, c1 = int(ix.min()), int(ix.max()) + 1
    h, w = r1 - r0, c1 - c0
    local = np.zeros((h, w), dtype=bool)
    local[iy - r0, ix - c0] = True
    bg = ~local
    reach = np.zeros((h, w), dtype=bool)
    dq: collections.deque = collections.deque()
    for c in range(w):
        for r in (0, h - 1):
            if bg[r, c] and not reach[r, c]:
                reach[r, c] = True
                dq.append((r, c))
    for r in range(h):
        for c in (0, w - 1):
            if bg[r, c] and not reach[r, c]:
                reach[r, c] = True
                dq.append((r, c))
    while dq:
        r, c = dq.popleft()
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and bg[nr, nc] and not reach[nr, nc]:
                reach[nr, nc] = True
                dq.append((nr, nc))
    local |= bg & (~reach)
    ys, xs = np.where(local)
    return np.stack([ys + r0, xs + c0], axis=1)


def encode_footprint(cells_rc: np.ndarray) -> dict:
    """分量单元 (iy,ix) → 局部 bbox 位图 JSON 片段（行主序 8bit 打包 b64；与网格量化同源）。"""
    iy = cells_rc[:, 0].astype(np.int64)
    ix = cells_rc[:, 1].astype(np.int64)
    gy, gx = int(iy.min()), int(ix.min())
    w = int(ix.max()) - gx + 1
    h = int(iy.max()) - gy + 1
    bits = np.zeros(h * w, dtype=np.uint8)
    bits[(iy - gy) * w + (ix - gx)] = 1
    packed = np.packbits(bits)
    return {
        "gx": gx, "gy": gy, "w": w, "h": h,
        "bits_b64": base64.b64encode(packed.tobytes()).decode("ascii"),
    }


def decode_footprint_cells(fp: dict) -> np.ndarray:
    """footprint JSON 片段 → 全局网格 (iy,ix) 单元数组。"""
    w, h = int(fp["w"]), int(fp["h"])
    bits = np.unpackbits(
        np.frombuffer(base64.b64decode(fp["bits_b64"]), dtype=np.uint8),
        count=w * h).reshape(h, w).astype(bool)
    ys, xs = np.where(bits)
    return np.stack([ys + int(fp["gy"]), xs + int(fp["gx"])], axis=1)


def footprint_world_rects(fp: dict, grid: dict) -> list[list[float]]:
    """footprint 位图 → 世界系轴对齐矩形列表 [cx, cy, w, h]（行内连续单元游程合并）。

    单元→世界约定与 proxy_footprint_lethal_mask 同源（单元中心 = x0+(ix+0.5)*res）。
    供前端「场景固有障碍」贴地足迹 debug 层渲染（与规划致死区同口径的真实障碍单元，
    非 OBB 包络）。纯 python/numpy，无 mujoco 依赖。
    """
    cells = decode_footprint_cells(fp)
    gres = float(grid["res"])
    gx0, gy0 = float(grid["x0"]), float(grid["y0"])
    rows: dict[int, list[int]] = {}
    for iy, ix in cells:
        rows.setdefault(int(iy), []).append(int(ix))
    out: list[list[float]] = []
    for iy in sorted(rows):
        xs = sorted(rows[iy])
        start = prev = xs[0]
        for ix in xs[1:] + [None]:
            if ix is not None and ix == prev + 1:
                prev = ix
                continue
            w = prev - start + 1
            out.append([round(gx0 + (start + w / 2) * gres, 3),
                        round(gy0 + (iy + 0.5) * gres, 3),
                        round(w * gres, 3), round(gres, 3)])
            if ix is not None:
                start = prev = ix
    return out


def obb_surface_distance(ob: dict, x: float, y: float) -> float:
    """点到单件 proxy OBB 包络表面的最短距离（内点为负距；cylinder 按外接方箱保守）。"""
    cx, cy = float(ob["pos"][0]), float(ob["pos"][1])
    sx, sy = float(ob["size"][0]), float(ob["size"][1])
    yaw = math.radians(float(ob.get("yaw_deg", 0.0)))
    dx, dy = x - cx, y - cy
    lx = dx * math.cos(yaw) + dy * math.sin(yaw)
    ly = -dx * math.sin(yaw) + dy * math.cos(yaw)
    ox = abs(lx) - sx * 0.5
    oy = abs(ly) - sy * 0.5
    if ox > 0 and oy > 0:
        return math.hypot(ox, oy)
    return max(ox, oy)


def min_obb_surface_distance(proxies: list[dict], x: float, y: float) -> float:
    """点到全部 proxy OBB 包络表面的最小距离（空列表 = +inf）。"""
    if not proxies:
        return float("inf")
    return min(obb_surface_distance(ob, float(x), float(y)) for ob in proxies)


# 碰撞箱贴合参数（2026-12-03 用户拍板 Q4 升级：物理箱从单 OBB 包络改为 footprint 贴合
# 多箱）。实勘依据：21/23 件包络凸出真实足迹 >0.30m、环形喷泉池 1.45m——单 OBB 在开放
# 路面上立「假墙」，规划 footprint 口径诚实但雷达/物理看包络面，路线贴角部即 DWA 拦停
# （新 0.65 膨胀口径下南向路线最小包络面距仅 0.174m）。
# 实现：行游程精确矩形（零假墙，箱面=单元 extent）+ 贪心纵向合并（合并后 AABB 对单元
# 中心的最大凸出 ≤ 容差才并；凸出底噪 = 半格量化 ~0.10m）。实盘 hautefort：23 件 →
# 175 箱、最坏凸出 0.100m；箱面即足迹面，路线 0.65m 离足迹 = 0.55m+ 离箱面。
COLLISION_MERGE_TOL_M = 0.15


def _aabb_protrusion(pts: np.ndarray) -> float:
    """单元中心点集 AABB 边界对最近单元中心的最大距离（假墙厚度；含半格量化底噪）。"""
    x0, y0 = pts.min(axis=0)
    x1, y1 = pts.max(axis=0)
    ts = np.linspace(0.0, 1.0, 13)
    bx: list[float] = []
    by: list[float] = []
    for t in ts:
        bx.extend((x0 + (x1 - x0) * t, x0 + (x1 - x0) * t, x0, x1))
        by.extend((y0, y1, y0 + (y1 - y0) * t, y0 + (y1 - y0) * t))
    bx = np.asarray(bx)
    by = np.asarray(by)
    d = np.sqrt((pts[None, :, 0] - bx[:, None]) ** 2 + (pts[None, :, 1] - by[:, None]) ** 2)
    return float(d.min(axis=1).max())


def footprint_collision_boxes(
    fp: dict, grid: dict, size_z: float,
    merge_tol_m: float = COLLISION_MERGE_TOL_M,
) -> list[dict]:
    """footprint 单元 → 贴合碰撞箱组（行游程精确矩形 + 贪心纵向合并）。

    产出与 normalize_obstacles 契约同形的 box dict（yaw=0，pos=[cx,cy] 矩形中心，
    size=[w,h,sz] 全宽/全长/全高）。行游程矩形箱面 = 单元 extent（零假墙）；纵向相邻
    且 x 区间相交的矩形对，合并后凸出 ≤ merge_tol_m 才并入（贪心至不动点）。
    物理/雷达所见 = 规划 footprint 形状，四层单源。纯 numpy。
    """
    cells = decode_footprint_cells(fp)
    gres = float(grid["res"])
    gx0, gy0 = float(grid["x0"]), float(grid["y0"])

    # ① 行游程矩形（世界 extent 区间 [x0,x1]×[y0,y1]）
    rows: dict[int, list[int]] = {}
    for iy, ix in cells:
        rows.setdefault(int(iy), []).append(int(ix))
    rects: list[tuple[float, float, float, float]] = []
    for iy in sorted(rows):
        xs = sorted(rows[iy])
        s = p = xs[0]
        for ix in xs[1:] + [None]:
            if ix is not None and ix == p + 1:
                p = ix
                continue
            rects.append((gx0 + s * gres, gx0 + (p + 1) * gres,
                          gy0 + iy * gres, gy0 + (iy + 1) * gres))
            if ix is not None:
                s = p = ix

    # ② 贪心纵向合并：相邻（共享水平边）且 x 区间相交的对，合并凸出 ≤ 容差才并
    def rect_pts(r: tuple[float, float, float, float]) -> np.ndarray:
        xs = np.arange(r[0] + gres / 2, r[1] - 1e-9, gres)
        ys = np.arange(r[2] + gres / 2, r[3] - 1e-9, gres)
        gx, gy = np.meshgrid(xs, ys)
        return np.stack([gx.ravel(), gy.ravel()], axis=1)

    changed = True
    while changed:
        changed = False
        for i in range(len(rects)):
            if changed:
                break
            for j in range(i + 1, len(rects)):
                a, b = rects[i], rects[j]
                if not (abs(a[3] - b[2]) < 1e-9 or abs(b[3] - a[2]) < 1e-9):
                    continue
                if a[1] <= b[0] + 1e-9 or b[1] <= a[0] + 1e-9:
                    continue
                u = (min(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), max(a[3], b[3]))
                if _aabb_protrusion(np.vstack([rect_pts(a), rect_pts(b)])) <= merge_tol_m:
                    rects[i] = u
                    rects.pop(j)
                    changed = True
                    break

    return [{"type": "box",
             "pos": [round((r[0] + r[1]) / 2, 3), round((r[2] + r[3]) / 2, 3)],
             "size": [round(r[1] - r[0], 3), round(r[3] - r[2], 3), round(float(size_z), 3)],
             "yaw_deg": 0.0}
            for r in rects]


def _split_oversized(cells_rc: np.ndarray, res: float, p: ProxyParams,
                     depth: int = 0) -> list[np.ndarray]:
    """低填充率（非中空）分量沿较长轴的格坐标中位数二分递归 → 各子块紧致 OBB。

    背景（用户第二轮实测）：L 形栏杆/拐角弧线分量的单 OBB 包络覆盖拐角处可通行地面，
    +0.5m 规划膨胀后把 spawn/红线航点一并标致死。轴对齐 kd 式二分（取 OBB 长轴对应
    的 x/y 轴）把 L 形拆成两腿紧致箱，凹角可行走地面从包络中归还；环形/近实心件
    fill 达标不拆。
    """
    if depth >= p.split_max_depth or len(cells_rc) < 8:
        return [cells_rc]
    cells_xy = np.stack([cells_rc[:, 1].astype(np.float64) * res,
                         cells_rc[:, 0].astype(np.float64) * res], axis=1)
    _, _, yaw, sx, sy = _fit_obb(cells_xy)
    area_m2 = len(cells_rc) * res * res
    if area_m2 / max(sx * sy, 1e-9) >= p.fill_split_th:
        return [cells_rc]
    # 轴对齐二分：OBB 长轴对应的坐标轴，格坐标中位数切分（对角 PCA 轴切分会把
    # L 凹角仍包进对角带状子箱——轴对齐才能把腿从凹角侧切开）
    use_x = sx >= sy
    coord = cells_rc[:, 1].astype(np.float64) if use_x else cells_rc[:, 0].astype(np.float64)
    med = float(np.median(coord))
    left = cells_rc[coord <= med]
    right = cells_rc[coord > med]
    if min(len(left), len(right)) * res * res < p.min_area_m2:
        return [cells_rc]
    return _split_oversized(left, res, p, depth + 1) + _split_oversized(right, res, p, depth + 1)


def derive_proxies(visual_xyz: np.ndarray, visual_faces: np.ndarray,
                   keep_xyz: np.ndarray, keep_faces: np.ndarray,
                   terrain_z: np.ndarray, terrain_x0: float, terrain_y0: float,
                   terrain_res: float, terrain_zmax: float,
                   params: ProxyParams | None = None) -> tuple[list[dict], dict]:
    """由 visual 网格与双源地形差分推导障碍 proxy 列表。

    - visual_xyz/faces：visual.obj 全量网格（场景系 ENU z-up）；
    - keep_xyz/faces：保留凸包（未剔除碰撞件，含建筑等高结构）足迹——从差分掩码中整域扣减，
      避免把已在世界中的建筑墙体重复 proxy 化；
    - terrain_*：ground_terrain.npz 口径（heights/z_max/lo/res）。
    返回 (proxies, report)；proxy dict 与 scene_l0.normalize_obstacles 契约同形
    （type/pos/size/yaw_deg/label + 面积/峰值诊断字段）。

    v2 追加：每件 proxy 带 footprint（孔洞填充足迹单元位图，derive 网格坐标）——
    规划侧 overlay 用真实障碍单元（+膨胀）而非 OBB 包络，路面不再被包络过度覆盖；
    物理/XML 通道仍走 OBB 箱（normalize 契约剥诊断字段，行为不变）。
    """
    p = params or ProxyParams()
    nrow, ncol = terrain_z.shape
    terrain = terrain_z.astype(np.float64) * float(terrain_zmax)
    x0, y0, res = float(terrain_x0), float(terrain_y0), float(terrain_res)

    vgrid = raster_vertex_maxz(visual_xyz, x0, y0, res, nrow, ncol)
    keep_mask = np.zeros((nrow, ncol), dtype=bool)
    if len(keep_faces):
        keep_mask |= _fill_triangles_fine(np.asarray(keep_xyz)[:, :2],
                                          np.asarray(keep_faces, dtype=int),
                                          x0, y0, res, nrow, ncol)
    if len(keep_xyz):
        # 顶点级同口径并集：亚栅格薄结构（薄墙/栏杆件）顶点散点口径与 visual 对齐封缝
        kgrid = raster_vertex_maxz(np.asarray(keep_xyz), x0, y0, res, nrow, ncol)
        keep_mask |= np.isfinite(kgrid)

    delta = vgrid - terrain
    mask = np.isfinite(delta) & (delta > p.delta_th_m) & (~keep_mask)

    lbl = _label_components(mask)
    n_lbl = int(lbl.max())
    proxies: list[dict] = []
    skipped: list[dict] = []
    n_split_components = 0
    for cid in range(1, n_lbl + 1):
        ys, xs = np.where(lbl == cid)
        n_cells = int(len(ys))
        area = n_cells * res * res
        if area < p.min_area_m2:
            continue
        cells_rc = np.stack([ys, xs], axis=1)
        cells_xy = np.stack([x0 + (xs + 0.5) * res, y0 + (ys + 0.5) * res], axis=1)

        # ① 孔洞填充足迹：环形件（喷泉池/环形花坛）内腔不可行走，足迹连内腔一并致死
        filled_rc = _fill_component_holes(cells_rc)
        filled_xy = np.stack([x0 + (filled_rc[:, 1] + 0.5) * res,
                              y0 + (filled_rc[:, 0] + 0.5) * res], axis=1)
        filled_area = len(filled_rc) * res * res
        hole_area = filled_area - area

        # ② 单 OBB（孔洞填充口径）+ 拆分判定：非中空且填充率低 = L 形/拐角弧线 sprawling
        #    分量，单包络吞拐角处可通行地面（用户实测 spawn/红线航点被误标致死）→ 主轴
        #    二分拆紧致子箱；中空环形件（hole≥hole_min_m2）保持单箱拦内腔不拆。
        cx, cy, yaw, sx, sy = _fit_obb(filled_xy)
        subs_rc: list[np.ndarray] = [filled_rc]
        if hole_area < p.hole_min_m2:
            fill_ratio = filled_area / max(sx * sy, 1e-9)
            if fill_ratio < p.fill_split_th:
                subs_rc = _split_oversized(filled_rc, res, p)
                if len(subs_rc) > 1:
                    n_split_components += 1

        for sub_rc in subs_rc:
            sub_xy = np.stack([x0 + (sub_rc[:, 1] + 0.5) * res,
                               y0 + (sub_rc[:, 0] + 0.5) * res], axis=1)
            scx, scy, syaw, ssx, ssy = _fit_obb(sub_xy)
            ssx_p = ssx + 2.0 * p.pad_m
            ssy_p = ssy + 2.0 * p.pad_m
            long_side = max(ssx_p, ssy_p)
            sub_delta = delta[sub_rc[:, 0], sub_rc[:, 1]]
            peak = float(sub_delta.max())
            if long_side > p.max_side_m:
                skipped.append({"center": [round(scx, 2), round(scy, 2)],
                                "long_side_m": round(long_side, 2),
                                "area_m2": round(len(sub_rc) * res * res, 1)})
                continue
            height = float(np.clip(float(np.percentile(sub_delta, 95)),
                                   p.height_min_m, p.height_max_m))
            proxies.append({
                "type": "box",
                "pos": [round(scx, 3), round(scy, 3)],
                "size": [round(ssx_p, 3), round(ssy_p, 3), round(height, 3)],
                "yaw_deg": round(math.degrees(syaw), 1),
                "label": f"场景障碍 proxy {len(proxies) + 1}",
                "area_m2": round(len(sub_rc) * res * res, 2),
                "peak_m": round(peak, 2),
                "footprint": encode_footprint(sub_rc),
            })

    report = {
        "params": asdict(p),
        "grid": {"nrow": nrow, "ncol": ncol, "res": res, "x0": x0, "y0": y0},
        "delta_cells": int(mask.sum()),
        "n_components": n_lbl,
        "n_split_components": n_split_components,
        "n_proxies": len(proxies),
        "skipped_large": skipped,
    }
    return proxies, report


# ---- 规划侧 overlay（旧先验图盲区兜底） ----

def _dilate_bool_grid(grid: np.ndarray, res: float, inflate_m: float) -> np.ndarray:
    """布尔栅格欧氏膨胀（有界半径，同 traversability.euclidean_distance_capped 算法形态）。

    纯 numpy；膨胀复用同口径（此处内联实现保持零依赖）。返回 (ny, nx) bool。
    """
    if not grid.any() or inflate_m <= 0:
        return grid.copy()
    ny, nx = grid.shape
    k = int(math.ceil(inflate_m / res))
    dist = np.full((ny, nx), np.inf)
    offsets = []
    for dr in range(-k, k + 1):
        for dc in range(-k, k + 1):
            d = math.hypot(dr, dc) * res
            if d <= inflate_m + 1e-6:
                offsets.append((d, dr, dc))
    offsets.sort(key=lambda t: -t[0])
    for d, dr, dc in offsets:
        r0d, r1d = max(0, -dr), min(ny, ny - dr)
        c0d, c1d = max(0, -dc), min(nx, nx - dc)
        sub = grid[r0d + dr:r1d + dr, c0d + dc:c1d + dc]
        if sub.any():
            dist[r0d:r1d, c0d:c1d][sub] = d
    return np.isfinite(dist)


def proxy_lethal_mask(proxies: list[dict], nx: int, ny: int,
                      x0: float, y0: float, res: float,
                      inflate_m: float = 0.50) -> np.ndarray:
    """proxy 足迹 → 致死栅格（旋转矩形光栅 + 欧氏膨胀 inflate_m）。

    与 TraversabilityParams.r_lethal 同量级： dog 半宽 ~0.25m + 安全余量。
    纯 numpy。返回 (ny, nx) bool。

    注：这是 OBB 包络口径（v1 兼容/无 footprint 资产兜底）。OBB 对环形/拐角分量
    过度覆盖（用户第二轮实测：包络+膨胀吞路面，spawn/红线航点误标致死）——
    v2 资产应走 proxy_footprint_lethal_mask（真实障碍单元口径）。
    """
    grid = np.zeros((ny, nx), dtype=bool)
    for ob in proxies:
        if str(ob.get("type", "box")) != "box":
            continue
        cx, cy = float(ob["pos"][0]), float(ob["pos"][1])
        sx, sy = float(ob["size"][0]), float(ob["size"][1])
        yaw = math.radians(float(ob.get("yaw_deg", 0.0)))
        # 旋转矩形 → AABB 包络（保守：包络 ≥ 旋转足迹，膨胀后再判盒内，避免漏刻对角）
        ex = (abs(sx * math.cos(yaw)) + abs(sy * math.sin(yaw))) * 0.5
        ey = (abs(sx * math.sin(yaw)) + abs(sy * math.cos(yaw))) * 0.5
        c0 = max(int(math.floor((cx - ex - x0) / res)), 0)
        c1 = min(int(math.ceil((cx + ex - x0) / res)) + 1, nx)
        r0 = max(int(math.floor((cy - ey - y0) / res)), 0)
        r1 = min(int(math.ceil((cy + ey - y0) / res)) + 1, ny)
        if c1 <= c0 or r1 <= r0:
            continue
        cc, rr = np.meshgrid(np.arange(c0, c1), np.arange(r0, r1))
        px = x0 + (cc + 0.5) * res - cx
        py = y0 + (rr + 0.5) * res - cy
        ca, sa = math.cos(-yaw), math.sin(-yaw)
        u = px * ca - py * sa
        v = px * sa + py * ca
        grid[r0:r1, c0:c1] |= (np.abs(u) <= sx * 0.5) & (np.abs(v) <= sy * 0.5)
    return _dilate_bool_grid(grid, res, inflate_m)


def proxy_footprint_lethal_mask(footprints: list[dict], grid: dict,
                                nx: int, ny: int, x0: float, y0: float, res: float,
                                inflate_m: float = 0.50) -> np.ndarray:
    """孔洞填充足迹单元 → 目标栅格致死（+ inflate 膨胀）——规划 overlay 主口径（v2）。

    footprint = 地形差分真实障碍单元（derive 网格坐标，内腔已填）；相对 OBB 包络，
    环形/拐角分量不再吞周边路面（用户第二轮实测回归）。源格整块映射目标栅格
    （方块覆盖，细于目标 res 的源格不丢格），再按 dog 半宽+余量膨胀。
    返回 (ny, nx) bool。
    """
    gx0, gy0, gres = float(grid["x0"]), float(grid["y0"]), float(grid["res"])
    out = np.zeros((ny, nx), dtype=bool)
    for fp in footprints:
        cells = decode_footprint_cells(fp)
        wx = gx0 + (cells[:, 1] + 0.5) * gres
        wy = gy0 + (cells[:, 0] + 0.5) * gres
        c0 = np.floor((wx - gres * 0.5 - x0) / res).astype(np.int64)
        c1 = np.ceil((wx + gres * 0.5 - x0) / res).astype(np.int64)
        r0 = np.floor((wy - gres * 0.5 - y0) / res).astype(np.int64)
        r1 = np.ceil((wy + gres * 0.5 - y0) / res).astype(np.int64)
        c0 = np.clip(c0, 0, nx)
        c1 = np.clip(c1, 0, nx)
        r0 = np.clip(r0, 0, ny)
        r1 = np.clip(r1, 0, ny)
        for a, b, cc, dd in zip(r0, r1, c0, c1):
            if b > a and dd > cc:
                out[a:b, cc:dd] = True
    return _dilate_bool_grid(out, res, inflate_m)


def load_proxy_asset(path: Path) -> dict:
    """读取 dog_obstacles.json 资产（schema/帧校验；调用方再做逐条 normalize）。

    v2：每件 obstacle 须带 footprint（规划 overlay 主口径），doc 须带 derive grid；
    v1（旧资产，无 footprint）：合法接受，overlay 调用方退回 OBB 包络兜底口径。
    """
    import json

    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(f"场景障碍 proxy 资产不存在: {path}")
    doc = json.loads(path.read_text(encoding="utf-8"))
    schema = doc.get("schema")
    if schema not in (PROXY_SCHEMA, PROXY_SCHEMA_V1):
        raise ValueError(f"proxy 资产 schema 不符: {schema!r} ∉ {{{PROXY_SCHEMA}, {PROXY_SCHEMA_V1}}}")
    if doc.get("frame") != "scene_local_enu_zup(x=east,y=north,z=up)":
        raise ValueError(f"proxy 资产 frame 不符: {doc.get('frame')!r}")
    if not isinstance(doc.get("obstacles"), list):
        raise ValueError("proxy 资产缺 obstacles 列表")
    if schema == PROXY_SCHEMA:
        if not isinstance(doc.get("grid"), dict):
            raise ValueError("proxy 资产 v2 缺 grid（derive 网格口径）")
        for i, ob in enumerate(doc["obstacles"]):
            fp = ob.get("footprint") if isinstance(ob, dict) else None
            if not isinstance(fp, dict) or not all(
                    k in fp for k in ("gx", "gy", "w", "h", "bits_b64")):
                raise ValueError(f"proxy 资产 v2 obstacles[{i}] 缺 footprint")
    return doc
