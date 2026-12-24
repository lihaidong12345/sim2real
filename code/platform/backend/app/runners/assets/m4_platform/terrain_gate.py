# M4 平台 · 地形符合性闸门（票 133 刀 1b，2026-11-01 拍板正式化）
# 棒十一探针 .scratch/scripts/t133/probe_route_terrain.py 的五层检查收编（numpy-only）：
#   ①on-mesh+src 构成：走廊格 src=0(兜底 plane)占比 >40% FAIL（路线主体不在重建上）；
#     src=3(apron 外推=重建填充)占比 >5% WARN 标注——视觉层可能把填充片误当场景内容（票 132）。
#   ②局部通过性（无基准判据，128a walk_z_max 不参与）：4 邻台阶 ≤0.3m & 坡 ≤40° & 1 格净空
#     & on-mesh → WALK 网；Dijkstra 距离场自路线起点（吸附半径 1.0m）——隔离口袋
#     （走廊内可走但与主网不连通，棒十一实测 L8 楼东便道）如实报「真不可达」。
#   ③双层一致性（|dogZ−renderZ| 分区基准，全局阈值不成立——棒十一实测台地 +0.38/洼地
#     −0.29 方向相反）：分区=dogZ 低地(<0.8)/台地(>2.0)/未注册带；对预注册系统差偏移
#     >容差 WARN；render-z npz 缺失 = SKIP 注记（不阻塞）。
#   ④训练包络对照（informational+越界 WARN）：路线走廊台阶/坡度分布 vs hfield 课程
#     terrain_hf.py 顶档（stairs 0.23m / threshold 0.30m@0.6m(T1/T3 代) / 坡 26°），
#     输出「需求⊆包络？」矩阵——闸门 0.3m 台阶门限=threshold 顶档，stairs 域策略不见。
#   ⑤输出契约：per-segment JSON + PNG（ASCII 图注，matplotlib 无 CJK 字体）+ PASS/WARN/FAIL
#     + 绊点弧长表（失败采样点合并区间+主因）。
#   ⑥凸包净空（票 158 刀 5 正式化，--hull-clearance 显式启用，缺省关）：1~5 层全基于
#     狗世界网格 npz，凸包结构（低悬篷/矮墙/门柱）不在网格=盲区；本层 mujoco 场景射线
#     三查（地面存在/头顶 gz+0.70 下打/前向 gz+0.30 ≥0.5m），任何违例=FAIL——棒十四
#     validate_route_clearance.py（408 采样零违例=盲区补查手段）收编。
# verdict 规则（预注册）：segment FAIL = gate<0.6 或 src0>0.4 或起点吸附失败；
#   WARN = gate<0.95 或 src3>0.05 或包络越界或双层分区偏移超容差；overall = 各段最差
#   （--hull-clearance 时与第六层 worst 合并）。
# eval_coverage --terrain-gate 预检接入：FAIL 不开跑（exit 2，结果落 coverage_eval.json）。
import argparse
import heapq
import json
import sys
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
if str(PKG_DIR) not in sys.path:  # -I 隔离模式下 scene_l0/terrain_hf 同包导入（eval_coverage 同款）
    sys.path.insert(0, str(PKG_DIR))

# ---- 预注册常数（票 133 棒十一实勘口径；改动=口径变更须票面留账） ----
STEP_MAX = 0.30          # 4 邻台阶门限 m（无基准；=训练 threshold kind 顶档 THR_SILL1）
SLOPE_MAX_DEG = 40.0     # 局部坡度门限 deg
CLEAR_CELLS = 1          # 净空：3×3 邻域（Chebyshev ≤1 格）无障碍格（128a 同款）
CORRIDOR_HALF = 0.3      # 路线走廊半宽 m（棒十一同款）
SAMPLE_DS = 0.1          # 弧长采样步长 m
SNAP_RADIUS = 1.0        # 路线起点向 WALK 网吸附半径 m
GATE_FAIL = 0.60         # 段 gate 低于此 FAIL
GATE_WARN = 0.95         # 段 gate 低于此 WARN
SRC0_FAIL = 0.40         # 走廊 src=0 占比 FAIL 线
SRC3_WARN = 0.05         # 走廊 src=3(重建填充)占比 WARN 线
# 双层分区（dogZ 分带）与预注册系统差——票 135 台地重建后重推（2026-11-01）：
# 混合世界地面=npz 视觉主源 ⇒ dogZ−renderZ 归零档（low −0.013 @现役环 585 格；
# terrace +0.002 @红路线 10 段 1541 格，pocket 边缘伪影 −7 档剔除记账）。
# 旧凸包世界偏移 low −0.29 / terrace +0.38（票 133 棒十一）随世界更换退役留档。
ZONE_LOW_Z = 0.8         # dogZ < 此值 = 低地带（广场/圆草坪）
ZONE_TERRACE_Z = 2.0     # dogZ > 此值 = 台地带（前庭/甬道/环街路）
ZONE_OFFSETS = {"low": -0.01, "terrace": 0.00}
ZONE_TOL = 0.25          # 分区中值对预注册偏移容差 m（棒十一 p10~p90 跨度 ~0.27 档）
ZONE_UNREG_WARN = 0.30   # 未注册带样本占比 WARN 线
BILAYER_CELL_TOL = 0.5   # 单格 |Δ−offset| 记账阈值 m（棒十一全场 44.3% 口径同款）
# 第六层 凸包净空（票 158 刀 5 正式化；棒十四 validator
# .scratch/scripts/t135/validate_route_clearance.py 口径收编）——闸门 1~5 层全部
# 基于狗世界 npz/hfield 网格，凸包结构（低悬篷/矮墙/门柱）不在任何网格里 = 盲区；
# 本层用 mujoco 场景射线补查，--hull-clearance 显式启用（缺省关=五层口径零变化）。
HULL_CLEAR_DS = 0.25     # 折线采样步长 m（validator 同款）
HULL_CEIL_BAND = 0.70    # 头顶探针起点高度 = gz + 此值（validator 同款）
HULL_CEIL_TOL = 0.05     # 下打命中高于 gz + 此值 = 头顶违例（validator 同款）
HULL_FWD_Z = 0.30        # 前向探针机体高度 = gz + 此值
HULL_FWD_MIN = 0.50      # 前向净空下限 m（低于 = 违例）
# 训练包络（terrain_hf.py 课程顶档，代码引用常数避免抄写漂移；无该模块时回退字面值）
try:
    import terrain_hf as _thf
    ENV_STAIRS_STEP = _thf.STEP_H1          # 0.23m stairs 课程顶档
    ENV_THRESHOLD_SILL = _thf.THR_SILL1     # 0.30m threshold 顶档（T1/T3 代课程）
    ENV_SLOPE_DEG = round(float(np.degrees(_thf.SLOPE_A1)), 1)  # ≈25.8°
except Exception:  # pragma: no cover - 独立 CLI 场景容错
    ENV_STAIRS_STEP, ENV_THRESHOLD_SILL, ENV_SLOPE_DEG = 0.23, 0.30, 25.8

_VERDICT_ORDER = {"PASS": 0, "WARN": 1, "FAIL": 2}


def worst_verdict(a: str, b: str) -> str:
    return a if _VERDICT_ORDER[a] >= _VERDICT_ORDER[b] else b


# ---- 数据装载 ----

def load_dog_grid(scene: str) -> dict:
    """狗世界 hfield 网格（米制 z，node 对齐）——按 dog cfg 口径装配（票 135）：
    混合世界（l0_ground=terrain）地面=ground_terrain.npz 全域（mesh 装配 info 自带
    hfield 块，纯 numpy）；旧 hfield 模式（凸包采样 cache）路径保持兼容。"""
    import scene_l0
    cfg = scene_l0.load_dog_cfg(scene)
    mode = (cfg or {}).get("l0_mode", "mesh")
    info = scene_l0.build_scene(scene, mode=mode, cfg=cfg)
    hf = info.get("hfield")
    if hf is None:
        raise ValueError(f"场景 {scene!r} dog 世界无 hfield 块（mode={mode}，l0_ground="
                         f"{(cfg or {}).get('l0_ground', '缺省')}）——闸门双层/可走层需 hfield 地形")
    nrow, ncol = int(hf["nrow"]), int(hf["ncol"])
    lo = np.asarray(hf["bbox_min"], float)
    hi = np.asarray(hf["bbox_max"], float)
    z = np.asarray(hf["heights"], float).reshape(nrow, ncol) * float(hf["z_max"])
    resx = (hi[0] - lo[0]) / (ncol - 1)
    resy = (hi[1] - lo[1]) / (nrow - 1)
    return {"z": z, "x0": float(lo[0]), "y0": float(lo[1]),
            "resx": resx, "resy": resy, "bbox": (lo.tolist(), hi.tolist())}


def load_src_grid(scene: str) -> dict:
    """ground_terrain.npz 的 src 构成层（0=兜底plane 1=观测 2=壳底桥接 3=apron 外推）。"""
    import scene_l0
    gt = scene_l0.load_ground_terrain(scene)
    src = np.asarray(gt["src"], np.uint8)
    lo = np.asarray(gt["lo"], float)
    res = float(gt["res"])
    return {"src": src, "lo": lo, "res": res,
            "ny": int(src.shape[0]), "nx": int(src.shape[1])}


def load_render_z(path: str | None) -> dict | None:
    """渲染层 z 网格 npz（z/x0/y0/res/valid；生成器 .scratch/scripts/t133/make_render_z.py）。"""
    if not path:
        return None
    f = Path(path)
    if not f.is_absolute() and not f.exists():
        f = PKG_DIR / path  # CLI 从任意 cwd 跑时先按 cwd、再按包目录解析（--policy 同惯例）
    if not f.exists():
        raise FileNotFoundError(f"render-z npz 不存在: {path}")
    z = np.load(f)
    zgrid = np.asarray(z["z"], float)
    valid = np.asarray(z["valid"], bool) if "valid" in z else np.isfinite(zgrid)
    return {"z": np.where(valid, zgrid, np.nan), "x0": float(z["x0"]), "y0": float(z["y0"]),
            "res": float(z["res"]), "note": str(z["note"]) if "note" in z else ""}


# ---- 网格特征（棒十一探针同款，无基准） ----

def grid_features(g: dict) -> dict:
    z = g["z"]
    resx, resy = g["resx"], g["resy"]
    dz = np.full_like(z, np.inf)
    for shift, axis in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        d = np.abs(z - np.roll(z, shift, axis=axis))
        dz = np.minimum(dz, np.where(np.isfinite(d), d, np.inf))
    gy, gx = np.gradient(z, resy, resx)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    return {"step4": dz, "slope": slope}


def maxf3(a: np.ndarray) -> np.ndarray:
    """3×3 max 滤波（净空；numpy 手写，venv 无 scipy 口径）。"""
    o = a.copy()
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            o = np.maximum(o, np.roll(np.roll(a, dy, 0), dx, 1))
    return o


def dijkstra_dist(walk: np.ndarray, oy: int, ox: int, resx: float, resy: float) -> np.ndarray:
    """WALK 网上 4 邻 Dijkstra 距离场（格中心距，m）；不可达=inf。纯 stdlib heapq。"""
    ny, nx = walk.shape
    dist = np.full((ny, nx), np.inf)
    if not (0 <= oy < ny and 0 <= ox < nx and walk[oy, ox]):
        return dist
    dist[oy, ox] = 0.0
    pq = [(0.0, oy, ox)]
    while pq:
        d, y, x = heapq.heappop(pq)
        if d > dist[y, x]:
            continue
        for dy, dx, w in ((1, 0, resy), (-1, 0, resy), (0, 1, resx), (0, -1, resx)):
            yy, xx = y + dy, x + dx
            if 0 <= yy < ny and 0 <= xx < nx and walk[yy, xx]:
                nd = d + w
                if nd < dist[yy, xx] - 1e-12:
                    dist[yy, xx] = nd
                    heapq.heappush(pq, (nd, yy, xx))
    return dist


# ---- 路线归一化 ----

def normalize_route(route: dict) -> list[dict]:
    """route JSON → [{name, pts}]；嵌套 dict 递归展开，非坐标键（note/gate 等）跳过。"""
    segs: list[dict] = []

    def walk_node(name: str, v):
        if isinstance(v, dict):
            for k, vv in v.items():
                walk_node(f"{name}.{k}" if name else str(k), vv)
        elif isinstance(v, list) and len(v) >= 2 and all(
                isinstance(p, (list, tuple)) and len(p) >= 2
                and all(isinstance(c, (int, float)) for c in p[:2]) for p in v):
            segs.append({"name": name, "pts": [[float(p[0]), float(p[1])] for p in v]})

    walk_node("", route)
    return segs


def route_from_plan(plan: dict, spawn: list[float]) -> list[dict]:
    """coverage plan → 单段「plan_route」（spawn+全部航点；eval_coverage --terrain-gate 用）。"""
    pts = [[float(spawn[0]), float(spawn[1])]] + [[float(p[0]), float(p[1])]
                                                  for p in plan["waypoints_enu"]]
    return [{"name": "plan_route", "pts": pts}]


# ---- 逐段记账 ----

def _arc_tables(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    seg = np.hypot(*np.diff(pts, axis=0).T)
    total = float(seg.sum())
    ts = np.concatenate([[0.0], np.cumsum(seg)])
    ss = np.arange(0.0, max(total, SAMPLE_DS), SAMPLE_DS)
    px = np.interp(ss, ts, pts[:, 0])
    py = np.interp(ss, ts, pts[:, 1])
    return ss, np.stack([px, py], axis=1)


def _corridor_indices(g: dict, px: np.ndarray, py: np.ndarray) -> tuple[np.ndarray, ...]:
    """采样点 → 走廊窗（±CORRIDOR_HALF）格索引矩形（钳制）。"""
    ny, nx = g["z"].shape
    xlo = np.clip(((px - CORRIDOR_HALF - g["x0"]) / g["resx"]).round().astype(int), 0, nx - 1)
    xhi = np.clip(((px + CORRIDOR_HALF - g["x0"]) / g["resx"]).round().astype(int), 0, nx - 1)
    ylo = np.clip(((py - CORRIDOR_HALF - g["y0"]) / g["resy"]).round().astype(int), 0, ny - 1)
    yhi = np.clip(((py + CORRIDOR_HALF - g["y0"]) / g["resy"]).round().astype(int), 0, ny - 1)
    return ylo, yhi, xlo, xhi


def gate_segment(name: str, pts_in: list, g: dict, feat: dict, srcg: dict | None,
                 rz: dict | None, walk: np.ndarray, dist: np.ndarray) -> dict:
    pts = np.asarray(pts_in, float)
    ss, sample = _arc_tables(pts)
    px, py = sample[:, 0], sample[:, 1]
    ylo, yhi, xlo, xhi = _corridor_indices(g, px, py)
    step4, slope = feat["step4"], feat["slope"]

    n = len(ss)
    src0 = np.zeros(n, bool)
    src1 = np.zeros(n, bool)
    src3 = np.zeros(n, bool)
    offmesh = np.zeros(n, bool)
    obst = np.zeros(n, bool)
    unreachable = np.zeros(n, bool)
    corridor_max_step = np.zeros(n)
    corridor_max_slope = np.zeros(n)
    dogz = np.zeros(n)
    renz = np.full(n, np.nan)
    for i in range(n):
        win_w = walk[ylo[i]:yhi[i] + 1, xlo[i]:xhi[i] + 1]
        win_z = g["z"][ylo[i]:yhi[i] + 1, xlo[i]:xhi[i] + 1]
        win_step = step4[ylo[i]:yhi[i] + 1, xlo[i]:xhi[i] + 1]
        win_slope = slope[ylo[i]:yhi[i] + 1, xlo[i]:xhi[i] + 1]
        corridor_max_step[i] = float(win_step.max())
        corridor_max_slope[i] = float(win_slope.max())
        dogz[i] = float(win_z.mean())
        if not bool(win_w.all()):
            obst[i] = True  # 走廊含障碍/台阶/坡超限/离网 格
        if srcg is not None:
            sy0 = np.clip(int((ylo[i] * g["resy"] + g["y0"] - srcg["lo"][1]) / srcg["res"]), 0, srcg["ny"] - 1)
            sy1 = np.clip(int((yhi[i] * g["resy"] + g["y0"] - srcg["lo"][1]) / srcg["res"]), 0, srcg["ny"] - 1)
            sx0 = np.clip(int((xlo[i] * g["resx"] + g["x0"] - srcg["lo"][0]) / srcg["res"]), 0, srcg["nx"] - 1)
            sx1 = np.clip(int((xhi[i] * g["resx"] + g["x0"] - srcg["lo"][0]) / srcg["res"]), 0, srcg["nx"] - 1)
            win_s = srcg["src"][min(sy0, sy1):max(sy0, sy1) + 1, min(sx0, sx1):max(sx0, sx1) + 1]
            src0[i] = bool((win_s == 0).mean() > 0.5)
            src1[i] = bool((win_s == 1).mean() > 0.5)
            src3[i] = bool((win_s == 3).mean() > 0.05)
            offmesh[i] = bool((win_s >= 1).mean() < 0.5)
        wy = slice(ylo[i], yhi[i] + 1)
        wx = slice(xlo[i], xhi[i] + 1)
        dwin = dist[wy, wx]
        # 连通性判据：走廊窗内存在与路线起点连通（Dijkstra 距离有限）的 WALK 格。
        # 空间邻近性已由 ±CORRIDOR_HALF 窗保证——不用网络距离做阈值（否则离起点远的
        # 采样全误判不可达，本棒首跑踩坑：现役环 98% 假 unreachable）。
        if not np.isfinite(dwin).any():
            unreachable[i] = True
        if rz is not None:
            ix = int((px[i] - rz["x0"]) / rz["res"])
            iy = int((py[i] - rz["y0"]) / rz["res"])
            nz_iy, nz_ix = rz["z"].shape
            if 0 <= iy < nz_iy and 0 <= ix < nz_ix and np.isfinite(rz["z"][iy, ix]):
                renz[i] = float(rz["z"][iy, ix])

    gate = ~(obst | offmesh | unreachable)
    gate_pct = float(gate.mean())
    # 绊点弧长表：失败采样点 → 合并区间（间隙 >0.5m 切开）+ 主因
    reasons = []
    for i in range(n):
        if gate[i]:
            reasons.append("")
            continue
        if offmesh[i] and (srcg is not None) and src0[i]:
            reasons.append("src0")
        elif offmesh[i]:
            reasons.append("offmesh")
        elif obst[i]:
            reasons.append("obstacle")  # 主因优先：走廊含障碍格（unreachable 多为它的后果）
        else:
            reasons.append("unreachable")
    intervals = []
    i = 0
    while i < n:
        if reasons[i]:
            j = i
            while j + 1 < n and reasons[j + 1] and ss[j + 1] - ss[j] <= SAMPLE_DS * 6:
                j += 1
            vals, cnts = np.unique([reasons[k] for k in range(i, j + 1)], return_counts=True)
            intervals.append({"s0_m": round(float(ss[i]), 1), "s1_m": round(float(ss[j]), 1),
                              "reason": str(vals[int(np.argmax(cnts))])})
            i = j + 1
        else:
            i += 1

    # 分层 verdict
    verdict = "PASS"
    if gate_pct < GATE_FAIL:
        verdict = "FAIL"
    elif gate_pct < GATE_WARN:
        verdict = "WARN"
    src_comp = None
    if srcg is not None:
        p_src0 = float(src0.mean())
        p_src1 = float(src1.mean())
        p_src3 = float(src3.mean())
        src_comp = {"pct_src0": round(p_src0, 3), "pct_src1": round(p_src1, 3),
                    "pct_src3": round(p_src3, 3), "pct_offmesh": round(float(offmesh.mean()), 3)}
        if p_src0 > SRC0_FAIL:
            verdict = "FAIL"
        elif p_src3 > SRC3_WARN:
            verdict = worst_verdict(verdict, "WARN")

    # 层③ 双层一致性（分区基准）
    bilayer = None
    if rz is not None:
        zones = {}
        ok = np.isfinite(renz)
        for zn, sel in (("low", ok & (dogz < ZONE_LOW_Z)),
                        ("terrace", ok & (dogz > ZONE_TERRACE_Z)),
                        ("unregistered", ok & (dogz >= ZONE_LOW_Z) & (dogz <= ZONE_TERRACE_Z))):
            cnt = int(sel.sum())
            if cnt == 0:
                zones[zn] = {"n": 0}
                continue
            delta = dogz[sel] - renz[sel]
            med = float(np.median(delta))
            entry = {"n": cnt, "median_dz": round(med, 3),
                     "p10": round(float(np.percentile(delta, 10)), 3),
                     "p90": round(float(np.percentile(delta, 90)), 3),
                     "pct_cell_gt_tol": round(float((np.abs(delta - med) > BILAYER_CELL_TOL).mean()), 3)}
            if zn in ZONE_OFFSETS:
                entry["prereg_offset"] = ZONE_OFFSETS[zn]
                entry["offset_dev"] = round(med - ZONE_OFFSETS[zn], 3)
                if abs(entry["offset_dev"]) > ZONE_TOL:
                    entry["verdict"] = "WARN"
                    verdict = worst_verdict(verdict, "WARN")
            zones[zn] = entry
        bilayer = {"zones": zones, "pct_unregistered": round(
            float(zones["unregistered"]["n"]) / max(int(ok.sum()), 1), 3)}
        if bilayer["pct_unregistered"] > ZONE_UNREG_WARN:
            verdict = worst_verdict(verdict, "WARN")

    # 层④ 训练包络矩阵（informational；越 threshold 顶档 WARN）
    step_p95 = round(float(np.percentile(corridor_max_step, 95)), 3)
    slope_p95 = round(float(np.percentile(corridor_max_slope, 95)), 3)
    step_max = round(float(corridor_max_step.max()), 3)
    slope_max = round(float(corridor_max_slope.max()), 3)
    envelope = {
        "stairs_step_cap_m": ENV_STAIRS_STEP, "threshold_sill_cap_m": ENV_THRESHOLD_SILL,
        "slope_cap_deg": ENV_SLOPE_DEG,
        "need_step_subset_stairs": bool(step_p95 <= ENV_STAIRS_STEP),
        "need_step_subset_threshold": bool(step_p95 <= ENV_THRESHOLD_SILL),
        "need_slope_subset": bool(slope_p95 <= ENV_SLOPE_DEG),
        "corridor_step_p95_m": step_p95, "corridor_step_max_m": step_max,
        "corridor_slope_p95_deg": slope_p95, "corridor_slope_max_deg": slope_max,
    }
    if step_p95 > ENV_THRESHOLD_SILL or slope_p95 > ENV_SLOPE_DEG:
        envelope["verdict"] = "WARN"
        verdict = worst_verdict(verdict, "WARN")
    else:
        envelope["verdict"] = "PASS"

    return {"name": name, "length_m": round(float(np.hypot(*np.diff(pts, axis=0).T).sum()), 1),
            "verdict": verdict, "gate": round(gate_pct, 3),
            "n_samples": n,
            "stumble_intervals": intervals,
            "src_composition": src_comp,
            "bilayer": bilayer,
            "envelope": envelope,
            "pct_offmesh": round(float(offmesh.mean()), 3) if srcg is not None else None,
            "pct_unreachable": round(float(unreachable.mean()), 3),
            "pct_corridor_obstacle": round(float(obst.mean()), 3)}


def build_walk(g: dict, feat: dict, srcg: dict | None) -> np.ndarray:
    """无基准可走网：on-mesh(src>=1) & 台阶/坡门限 & 1 格净空（棒十一 WALK3 同款）。"""
    obst = (feat["step4"] > STEP_MAX) | (feat["slope"] > SLOPE_MAX_DEG)
    walk = (~obst) & (maxf3(obst.astype(np.uint8)) == 0)
    if srcg is not None:
        jy = np.clip(((g["y0"] + np.arange(g["z"].shape[0]) * g["resy"] - srcg["lo"][1])
                      / srcg["res"]).round().astype(int), 0, srcg["ny"] - 1)
        jx = np.clip(((g["x0"] + np.arange(g["z"].shape[1]) * g["resx"] - srcg["lo"][0])
                      / srcg["res"]).round().astype(int), 0, srcg["nx"] - 1)
        walk &= (srcg["src"][np.ix_(jy, jx)] >= 1)
    return walk


def _origin_field(walk: np.ndarray, origin: list, g: dict) -> tuple[dict, np.ndarray]:
    """起点吸附（半径 SNAP_RADIUS）+ 该网 Dijkstra 距离场；吸附失败=全 inf 场（真不可达）。"""
    ny, nx = g["z"].shape
    oy = int(round((origin[1] - g["y0"]) / g["resy"]))
    ox = int(round((origin[0] - g["x0"]) / g["resx"]))
    snap_r = int(np.ceil(SNAP_RADIUS / min(g["resx"], g["resy"])))
    snapped = None
    best = np.inf
    for dy in range(-snap_r, snap_r + 1):
        for dx in range(-snap_r, snap_r + 1):
            yy, xx = oy + dy, ox + dx
            if 0 <= yy < ny and 0 <= xx < nx and walk[yy, xx]:
                d = np.hypot(dy * g["resy"], dx * g["resx"])
                if d < best:
                    best = d
                    snapped = (yy, xx)
    snap = {"origin_xy": origin, "snap_ok": snapped is not None,
            "snap_dist_m": round(float(best), 2) if snapped is not None else None}
    dist = dijkstra_dist(walk, *snapped, g["resx"], g["resy"]) if snapped \
        else np.full((ny, nx), np.inf)
    return snap, dist


def _attached_field(origin: list, fields: list[dict], g: dict) -> dict | None:
    """段首点能否吸附（SNAP_RADIUS 空间容差内）到已有网络的可达域。"""
    ny, nx = g["z"].shape
    iy = int(round((origin[1] - g["y0"]) / g["resy"]))
    ix = int(round((origin[0] - g["x0"]) / g["resx"]))
    r = int(np.ceil(SNAP_RADIUS / min(g["resx"], g["resy"])))
    for f in fields:
        y0_, y1_ = max(0, iy - r), min(ny, iy + r + 1)
        x0_, x1_ = max(0, ix - r), min(nx, ix + r + 1)
        if np.isfinite(f["dist"][y0_:y1_, x0_:x1_]).any():
            return f
    return None


def run_gate(segments: list[dict], g: dict, feat: dict, srcg: dict | None,
             rz: dict | None) -> dict:
    """五层全量 + 逐段记账。多网络支持：段首点挂不上已有网络可达域（SNAP_RADIUS 内）
    则自立网（standalone 注记，如独立基准环）；挂接失败=真不可达如实报（隔离口袋）。"""
    walk = build_walk(g, feat, srcg)
    fields: list[dict] = []
    for s in segments:
        o = s["pts"][0]
        f = _attached_field(o, fields, g)
        s["_standalone"] = (f is None) and bool(fields)
        if f is None:
            snap, dist = _origin_field(walk, o, g)
            f = {"dist": dist, "snap": snap}
            fields.append(f)
        s["_field"] = f
    segs = [gate_segment(s["name"], s["pts"], g, feat, srcg, rz, walk, s["_field"]["dist"])
            for s in segments]
    for s, rep in zip(segments, segs):
        rep["origin_xy"] = s["_field"]["snap"]["origin_xy"]
        rep["origin_snap_ok"] = s["_field"]["snap"]["snap_ok"]
        rep["standalone_network"] = bool(s["_standalone"])
        if not s["_field"]["snap"]["snap_ok"]:
            rep["verdict"] = "FAIL"  # 起点吸附失败=段根本不在可走网上
    overall = "PASS"
    for rep in segs:
        overall = worst_verdict(overall, rep["verdict"])
    return {"verdict": overall,
            "snap": dict(fields[0]["snap"], primary_network=True) if fields
            else {"origin_xy": None, "snap_ok": False},
            "n_networks": len(fields),
            "walkable_cells": int(walk.sum()),
            "walkable_pct": round(float(walk.mean()), 3),
            "constants": {"step_max_m": STEP_MAX, "slope_max_deg": SLOPE_MAX_DEG,
                          "clear_cells": CLEAR_CELLS, "corridor_half_m": CORRIDOR_HALF,
                          "snap_radius_m": SNAP_RADIUS,
                          "gate_fail": GATE_FAIL, "gate_warn": GATE_WARN,
                          "zone_offsets_prereg": ZONE_OFFSETS, "zone_tol_m": ZONE_TOL},
            "segments": segs}


# ---- 第六层：凸包净空（票 158 刀 5，mujoco 射线；--hull-clearance 显式启用） ----

def hull_clearance_report(segments: list[dict], scene: str, robot: str = "b2") -> dict:
    """对每段折线 HULL_CLEAR_DS 采样三查（validator 口径）：①地面存在（npz 混合世界
    ground_z）②头顶净空（gz+0.70 下打无 >gz+0.05 命中）③前进净空（gz+0.30 水平向
    路向 ≥0.5m）。任何违例 = 该段 FAIL；overall = 各段最差。violation JSON 上限
    20 条（计数全量保留）。mujoco 惰性导入——缺省路径（五层）零触达。"""
    import mujoco
    from env_scene import RAY_GROUP_SCENE, SceneVelocityEnv
    import scene_l0

    env = SceneVelocityEnv(robot=robot, scene=scene)
    m, d = env.model, env.data
    gid = np.array([-1], dtype=np.int32)
    segs_out = []
    overall = "PASS"
    for seg in segments:
        pts = np.asarray(seg["pts"], float)
        if len(pts) < 2:
            continue
        ss, sample = _arc_tables_pts(pts, HULL_CLEAR_DS)
        seglen = float(np.hypot(*np.diff(pts, axis=0).T).sum())
        cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])
        viols: list[dict] = []
        n_ceil = n_wall = n_ground = 0
        for s_t, (x, y) in zip(ss, sample):
            i = min(max(int(np.searchsorted(cum, s_t, side="right")) - 1, 0), len(pts) - 2)
            gz = env.ground_z(float(x), float(y))
            if gz is None:
                n_ground += 1
                viols.append({"s_m": round(float(s_t), 2), "x": round(float(x), 2),
                              "y": round(float(y), 2), "type": "no-ground"})
                continue
            z1 = scene_l0.ray_down(m, d, float(x), float(y), gz + HULL_CEIL_BAND,
                                   geomgroup=RAY_GROUP_SCENE)
            if z1 is not None and z1 > gz + HULL_CEIL_TOL:
                n_ceil += 1
                viols.append({"s_m": round(float(s_t), 2), "x": round(float(x), 2),
                              "y": round(float(y), 2),
                              "type": f"ceil={z1 - gz:.2f}"})
                continue
            a, b = pts[i], pts[i + 1]
            L = float(np.hypot(*(b - a)))
            if L < 1e-9:
                continue
            vec = np.array([(b[0] - a[0]) / L, (b[1] - a[1]) / L, 0.0])
            dist = mujoco.mj_ray(m, d, np.array([x, y, gz + HULL_FWD_Z]), vec,
                                 RAY_GROUP_SCENE, True, -1, gid)
            if dist is not None and 0 <= dist < HULL_FWD_MIN:
                n_wall += 1
                viols.append({"s_m": round(float(s_t), 2), "x": round(float(x), 2),
                              "y": round(float(y), 2), "type": f"wall@{dist:.2f}"})
        verdict = "FAIL" if viols else "PASS"
        overall = worst_verdict(overall, verdict)
        segs_out.append({"name": seg["name"], "length_m": round(seglen, 1),
                         "n_samples": int(len(ss)), "n_violations": len(viols),
                         "n_no_ground": n_ground, "n_ceil": n_ceil, "n_wall": n_wall,
                         "verdict": verdict,
                         "violations": viols[:20]})
    return {"verdict": overall,
            "constants": {"sample_ds_m": HULL_CLEAR_DS, "ceil_band_m": HULL_CEIL_BAND,
                          "ceil_tol_m": HULL_CEIL_TOL, "fwd_z_m": HULL_FWD_Z,
                          "fwd_min_m": HULL_FWD_MIN},
            "segments": segs_out}


def _arc_tables_pts(pts: np.ndarray, ds: float) -> tuple[np.ndarray, np.ndarray]:
    """折线弧长表（步长 ds 参数化；gate_segment 的 0.1m 固定步长版本之外给第六层用）。"""
    seg = np.hypot(*np.diff(pts, axis=0).T)
    total = float(seg.sum())
    ts = np.concatenate([[0.0], np.cumsum(seg)])
    ss = np.arange(0.0, max(total, ds), ds)
    px = np.interp(ss, ts, pts[:, 0])
    py = np.interp(ss, ts, pts[:, 1])
    return ss, np.stack([px, py], axis=1)


# ---- PNG（ASCII 图注） ----

def gate_png(report: dict, g: dict, feat: dict, walk: np.ndarray, segments: list[dict],
             out_png: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(13, 9))
    ax.imshow(np.where(walk, 1, 0), cmap="Greys", vmin=0, vmax=3, origin="lower", alpha=0.5,
              extent=[g["x0"], g["x0"] + g["z"].shape[1] * g["resx"],
                      g["y0"], g["y0"] + g["z"].shape[0] * g["resy"]])
    colors = {"PASS": "#2e7d32", "WARN": "#ef6c00", "FAIL": "#c62828"}
    for i, (s, seg) in enumerate(zip(segments, report["segments"])):
        p = np.asarray(s["pts"], float)
        # 图例 ASCII 化（matplotlib 无 CJK 字体，棒十一教训）：保留名内 ASCII 段，否则序号
        ascii_name = "".join(c if ord(c) < 128 else "" for c in str(seg["name"])).strip()
        label_name = ascii_name or f"seg{i}"
        ax.plot(p[:, 0], p[:, 1], "-", color=colors[seg["verdict"]], lw=1.6,
                label=f"{label_name} [{'standalone ' if seg.get('standalone_network') else ''}"
                      f"{seg['verdict']}] gate={seg['gate']:.0%}")
        o = seg.get("origin_xy")
        if o:
            ax.plot(o[0], o[1], "g^", ms=9)
    ax.set_title(f"terrain gate verdict={report['verdict']} walkable={report['walkable_pct']:.0%}")
    ax.set_xlabel("x east (m)")
    ax.set_ylabel("y north (m)")
    ax.set_aspect("equal")
    ax.legend(loc="best", fontsize=8)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_png, dpi=110)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description="票 133 刀 1b 地形符合性闸门（五层 numpy-only"
                                             "+第六层凸包净空 opt-in，票 158 刀 5）")
    ap.add_argument("--scene", required=True)
    ap.add_argument("--route", default=None, help="路线 JSON（route_final/route_legs 同构）")
    ap.add_argument("--plan", default=None, help="coverage plan JSON（与 --route 二选一）")
    ap.add_argument("--render-z", dest="render_z", default=None,
                    help="渲染层 z 网格 npz（缺省=层③ SKIP）")
    ap.add_argument("--out", required=True, help="报告 JSON 路径")
    ap.add_argument("--png", default=None, help="可选 PNG 输出路径")
    ap.add_argument("--hull-clearance", dest="hull_clearance", action="store_true",
                    help="启用第六层凸包净空（mujoco 射线三查；缺省关=五层口径零变化）")
    ap.add_argument("--robot", default="b2", choices=("b2", "go2"),
                    help="第六层场景装配机器人（缺省 b2）")
    args = ap.parse_args(argv)

    if bool(args.route) == bool(args.plan):
        ap.error("--route 与 --plan 恰给其一")
    plan_path = Path(args.plan or args.route)
    if not plan_path.is_absolute():
        plan_path = Path.cwd() / plan_path
    data = json.loads(plan_path.read_text(encoding="utf-8"))
    if args.plan:
        import scene_l0
        cfg = scene_l0.load_dog_cfg(args.scene) or {}
        spawn = cfg.get("spawn_enu", data.get("spawn_enu", [0, 0]))
        segments = route_from_plan(data, spawn)
    else:
        segments = normalize_route(data)
    if not segments:
        print("[gate] 路线为空——FAIL", flush=True)
        sys.exit(2)

    g = load_dog_grid(args.scene)
    feat = grid_features(g)
    srcg = load_src_grid(args.scene)
    rz = load_render_z(args.render_z)
    report = run_gate(segments, g, feat, srcg, rz)
    report["scene"] = args.scene
    report["route_source"] = str(plan_path)
    report["render_z"] = rz["note"] if rz else "SKIP(no render-z npz)"
    if args.hull_clearance:
        hc = hull_clearance_report(segments, args.scene, robot=args.robot)
        report["hull_clearance"] = hc
        # 第六层并入总verdict（逐段不回写五层字段——两层账面分开保留）
        report["verdict"] = worst_verdict(report["verdict"], hc["verdict"])

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[gate] verdict={report['verdict']} segments="
          f"{ {s['name']: s['verdict'] for s in report['segments']} }", flush=True)
    print(f"[saved] {out}", flush=True)
    if args.png:
        gate_png(report, g, feat, build_walk(g, feat, srcg), segments, Path(args.png))
        print(f"[saved] {args.png}", flush=True)
    return 0 if report["verdict"] != "FAIL" else 2


if __name__ == "__main__":
    sys.exit(main())
