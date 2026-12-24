# 票 175 · 自定义范围巡检建图规划(纯几何,无 mujoco——后端 pytest 直接单测)。
# 多边形 → 可走栅格裁剪(coverage_walk.npz 同源口径,eval_coverage/coverage_plan
# 同一份) → 蛇形覆盖(复用 m4_platform coverage_plan.serpentine,lane 轴=工作系 x,
# 竖长范围转置规划后分量映射回) → 退化守卫(窄区最小边 < 2×掉头半径/蛇形无 lane/
# 航点落可走域外 → 周界环回退+reason 提示,票 128a 实录蛇形窄区退化先例)。
# 诚实口径:航点全部落在场景可走栅格(验收硬条件,逐点校验+吸附);
# 「建图只累积于该范围」= 路径约束行为达成(狗只在范围内走,雷达不滤点)。
import math
from pathlib import Path

import numpy as np

from app.services.patrol import PatrolError, scenes_root

MAX_VERTS = 24            # 多边形顶点上限(前端画笔同约定)
MIN_VERTS = 3
MIN_RANGE_M2 = 4.0        # 多边形面积下限(误触/单点拒)
MIN_WALK_CELLS = 8        # 范围内可走格下限(与可走域交叠不足拒)
PERIM_STEP_M = 2.0        # 周界环采样步长
PERIM_MIN_SEG_M = 3.5     # 环航点最小间距(对齐 117 已验证环线 ~5m 边长量级;
                          # 2m 密点 E2E 实证拐角指令抖动,狗原地极限环)
PERIM_MAX_WP = 48         # 周界环航点抽稀上限
PERIM_CHAMFER_M = 2.5     # 倒弧切角进深上限(≤邻边 40%)
PERIM_SNAP_M = 2.5        # 周界采样点吸附可走格搜索半径
PERIM_GAP_M = 8.0         # 相邻周界航点最大间隙(超过=周界被不可走区截断,拒)
WP_MAX = 400              # 自定义计划航点上限(start 校验同值)
WP_SNAP_M = 1.0           # 蛇形航点可走性校验吸附半径
# —— 票 179 · 策略运动域可走性(crab 律域冻结;证据=117 八角环 45°/步实证可走,
#    175 E2E 52° 弯入极限环反证上界,|err|>100° 即时切 crab_turning 死锁域) ——
CURV_STEP_MAX_DEG = 45.0     # 单航点转向上限:倒弧按构造保证;审计超此=over_domain
CURV_FILLET_STEP_DEG = 30.0  # 倒弧采样步(arc_waypoints U 掉头 30°/步同款)
CURV_FILLET_MAX_DEG = 150.0  # 超此钝角保顶点(切圆 R=T/tan(θ/2)→0 退化),审计如实标
CURV_DENSE_SEG_M = 1.0       # 倒弧后最小段长低于此=dense(航点密度逼近跟随容差 0.6m)
ENTRY_SHARP_DEG = 45.0       # 接入弯(接近航向→首边)超此=entry_sharp 分级标注


def shoelace_area(poly: list) -> float:
    """多边形面积(鞋带公式,自闭合)。"""
    n = len(poly)
    s = 0.0
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return abs(s) / 2.0


def polygon_mask(poly: list, nx: int, ny: int, res: float, x0: float, y0: float) -> np.ndarray:
    """多边形栅格化(射线法向量化):格中心 ∈ 多边形 → True。返回 (ny,nx) bool。"""
    cx = x0 + (np.arange(nx) + 0.5) * res
    cy = y0 + (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(cx, cy)
    inside = np.zeros((ny, nx), dtype=bool)
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        cond = (y1 > Y) != (y2 > Y)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = (x2 - x1) * (Y - y1) / (y2 - y1 + 0.0) + x1
        inside ^= cond & (X < xint)
    return inside


def _load_coverage_plan():
    """加载 m4_platform/coverage_plan(蛇形纯几何复用)。该包以 m4_platform 目录为
    sys.path 根跑(scene_l0 兄弟导入,网关同语义),顶层无 mujoco(scene_l0 函数内
    惰性导入)——后端进程可直接载, serpentine/arc 几何零仿真依赖。"""
    import sys

    d = Path(__file__).resolve().parents[1] / "runners" / "assets" / "m4_platform"
    if str(d) not in sys.path:
        sys.path.insert(0, str(d))
    import coverage_plan

    return coverage_plan


def _load_walk(scene: str):
    npz = scenes_root() / scene / "coverage_walk.npz"
    if not npz.is_file():
        raise PatrolError(f"场景 {scene!r} 无 coverage_walk.npz(自定义范围建图依赖可走栅格)")
    z = np.load(npz, allow_pickle=False)
    walk = z["walk"].astype(bool)
    meta = {"res": float(z["meta_res"]), "x0": float(z["meta_x0"]), "y0": float(z["meta_y0"]),
            "nx": int(walk.shape[1]), "ny": int(walk.shape[0])}
    return walk, meta


def _snap_walkable(x: float, y: float, walk: np.ndarray, meta: dict, radius: float):
    """最近可走格吸附(半径内逐格搜;返回 (x,y) 或 None)。"""
    res = meta["res"]
    r_cells = int(np.ceil(radius / res))
    ix0 = int((x - meta["x0"]) / res)
    iy0 = int((y - meta["y0"]) / res)
    best = None
    for dy in range(-r_cells, r_cells + 1):
        for dx in range(-r_cells, r_cells + 1):
            ix, iy = ix0 + dx, iy0 + dy
            if 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0] and walk[iy, ix]:
                wx = meta["x0"] + (ix + 0.5) * res
                wy = meta["y0"] + (iy + 0.5) * res
                d = (wx - x) ** 2 + (wy - y) ** 2
                if best is None or d < best[0]:
                    best = (d, wx, wy)
    return None if best is None else (best[1], best[2])


def _perimeter_loop(poly: list, walk: np.ndarray, meta: dict) -> list:
    """周界环回退:多边形边 PERIM_STEP_M 采样 → 逐点吸附可走格 → 去重闭环 →
    均匀抽稀 ≤PERIM_MAX_WP。断裂/过少如实拒(调用方提示重画)。"""
    dense = []
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        d = float(np.hypot(x2 - x1, y2 - y1))
        k = max(int(np.ceil(d / PERIM_STEP_M)), 1)
        for t in range(k):
            dense.append((x1 + (x2 - x1) * t / k, y1 + (y2 - y1) * t / k))
    ring: list = []
    for px, py in dense:
        s = _snap_walkable(px, py, walk, meta, PERIM_SNAP_M)
        if s is None:
            continue
        if ring and float(np.hypot(s[0] - ring[-1][0], s[1] - ring[-1][1])) < 0.5:
            continue
        ring.append([float(s[0]), float(s[1])])
    if len(ring) < 8:
        raise PatrolError("范围周界可走点过少(<8)——范围与可走域交叠不足,请重画")
    gaps = [float(np.hypot(ring[(i + 1) % len(ring)][0] - ring[i][0],
                           ring[(i + 1) % len(ring)][1] - ring[i][1]))
            for i in range(len(ring))]
    if max(gaps) > PERIM_GAP_M:
        raise PatrolError(f"范围周界断裂(最大间隙 {max(gaps):.1f}m)——请避开不可走区重画")
    if len(ring) > PERIM_MAX_WP:
        idx = np.linspace(0, len(ring) - 1, PERIM_MAX_WP).round().astype(int)
        ring = [ring[i] for i in dict.fromkeys(idx.tolist())]
    # 最小间距重采样(贪心保序,首点恒留):2m 密点=拐角指令抖动源(E2E 实证)
    sparse = [ring[0]]
    for p in ring[1:]:
        if float(np.hypot(p[0] - sparse[-1][0], p[1] - sparse[-1][1])) >= PERIM_MIN_SEG_M:
            sparse.append(p)
    if len(sparse) >= 3 and float(np.hypot(sparse[0][0] - sparse[-1][0],
                                           sparse[0][1] - sparse[-1][1])) < PERIM_MIN_SEG_M:
        sparse.pop()  # 尾点过近首点=闭环去密
    ring = sparse if len(sparse) >= 8 else ring
    return _fillet_ring(ring, walk, meta)


def _fillet_ring(ring: list, walk: np.ndarray | None = None,
                 meta: dict | None = None) -> list:
    """票 179 · 曲率连续倒弧(升级票 175 固定 45° 倒角):转角 >CURV_STEP_MAX_DEG
    的顶点替换为「入切点 A + 圆弧采样 + 出切点 B」——弧与前后边相切,切角进深
    T ≤ min(0.4·邻边, PERIM_CHAMFER_M),半径 R=T/tan(θ/2),n=ceil(θ/30°) 段采样,
    单步转向 ≤1.5θ/n ≤45° 按构造(117 八角环实证域)。旧 2 段倒角对 132° 角产生
    2×66° 转向=175 E2E「52° 弯仍入极限环」签名根因,本函数根治;θ>150° 钝角保
    顶点(切圆 R→0 退化),审计如实标。弧点吸附可走格(walk 给定时,失败保原位
    ——周界点本就可走,倒弧内切通常仍在带内),末段近邻去重(<0.35m)。"""
    n = len(ring)
    if n < 3:
        return [list(p) for p in ring]
    out: list = []
    for i in range(n):
        p_prev, p, p_next = ring[(i - 1) % n], ring[i], ring[(i + 1) % n]
        v_in = (p[0] - p_prev[0], p[1] - p_prev[1])
        v_out = (p_next[0] - p[0], p_next[1] - p[1])
        lin = float(math.hypot(*v_in))
        lout = float(math.hypot(*v_out))
        if lin < 1e-6 or lout < 1e-6:
            out.append(list(p))
            continue
        ux, uy = v_in[0] / lin, v_in[1] / lin
        vx, vy = v_out[0] / lout, v_out[1] / lout
        cross = ux * vy - uy * vx
        dot = max(-1.0, min(1.0, ux * vx + uy * vy))
        theta = math.degrees(math.atan2(abs(cross), dot))
        if theta <= CURV_STEP_MAX_DEG or theta > CURV_FILLET_MAX_DEG:
            out.append(list(p))   # 单点可走域内 / 钝角退化,审计口径判
            continue
        T = min(0.4 * min(lin, lout), PERIM_CHAMFER_M)
        R = T / math.tan(math.radians(theta) / 2.0)
        nseg = max(int(math.ceil(math.radians(theta) / math.radians(CURV_FILLET_STEP_DEG))), 2)
        ax, ay = p[0] - ux * T, p[1] - uy * T
        if cross > 0:   # 左转 CCW:圆心在来向左侧,弧角 a0 → a0+θ
            cx_, cy_ = ax - R * uy, ay + R * ux
            a0 = math.atan2(ay - cy_, ax - cx_)
            da = math.radians(theta)
        else:           # 右转 CW:圆心在来向右侧,a0 → a0−θ
            cx_, cy_ = ax + R * uy, ay - R * ux
            a0 = math.atan2(ay - cy_, ax - cx_)
            da = -math.radians(theta)
        out.append([ax, ay])
        for j in range(1, nseg):
            a = a0 + da * j / nseg
            out.append([cx_ + R * math.cos(a), cy_ + R * math.sin(a)])
        out.append([p[0] + vx * T, p[1] + vy * T])
    if walk is not None and meta is not None:
        # 只吸附域外点:域内点保持原位(0.5m 栅格心吸附会把 0.7~0.9m 弦长量化成
        # 90° 台阶=倒弧白做);域外点 1m 吸附拉回,失败保原位如实留给审计
        res = meta["res"]

        def _in_walk(q):
            ix = int((q[0] - meta["x0"]) / res)
            iy = int((q[1] - meta["y0"]) / res)
            return 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0] and bool(walk[iy, ix])

        fixed = []
        for q in out:
            if _in_walk(q):
                fixed.append([round(q[0], 3), round(q[1], 3)])
                continue
            s = _snap_walkable(q[0], q[1], walk, meta, WP_SNAP_M)
            fixed.append([round(s[0], 3), round(s[1], 3)] if s else [round(q[0], 3), round(q[1], 3)])
        out = fixed
    ded = [out[0]]
    for q in out[1:]:
        if math.hypot(q[0] - ded[-1][0], q[1] - ded[-1][1]) >= 0.35:
            ded.append(q)
    return ded if len(ded) >= 3 else out


def _curvature_audit(wps: list, loop: bool) -> dict:
    """票 179 · 全路径曲率审计:逐航点转向角(相邻段方向差,闭环含收口)+最小
    段长+超域计数。「无审计口径的可走声明不算数」——max_turn_deg≤45° 为 crab 律
    实证可走域(117 八角环),45~100°=strafe 弧过冲风险带,>100°=crab_turning
    即时死锁域(waypoint_nav 阈值)。"""
    n = len(wps)
    if n < 2:
        return {"max_turn_deg": 0.0, "min_seg_m": 0.0, "n_over_domain": 0}
    pts = [[float(p[0]), float(p[1])] for p in wps]
    segs: list = []
    dirs: list = []
    m = n if loop else n - 1
    for i in range(m):
        a, b = pts[i], pts[(i + 1) % n]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        segs.append(d)
        if d > 1e-9:
            dirs.append(math.atan2(b[1] - a[1], b[0] - a[0]))
    turns = [abs(_wrap_pi(dirs[i] - dirs[i - 1])) for i in range(1, len(dirs))]
    n_over = sum(1 for t in turns if t > math.radians(CURV_STEP_MAX_DEG) + 1e-9)
    return {"max_turn_deg": round(math.degrees(max(turns)), 1) if turns else 0.0,
            "min_seg_m": round(min(segs), 2) if segs else 0.0,
            "n_over_domain": int(n_over)}


def _orient_ring(ring: list, spawn_xy=None, spawn_yaw: float = 0.0) -> list:
    """环起点+方向选「联合转向误差」最小组合:joint = max(接近航向差(app vs
    spawn yaw——票 179 修:scan 场景 spawn_enu 第三元=轨迹首段航向,旧实现按
    0(东)算=定向偏差源), 接近→首段转折差(app vs 环内首段))。依据:E2E 四轮
    实证——crab 律横移锥 ±70°,接近段结束再折 >70° 即触发 crab_turning(wyaw
    通道符号不稳/转体 ~75° 停摆,v130/v158 实录)→ 原地极限环;全程转向 ≤45°
    (117 八角环实证域)则纯横移可导航。次判据=右转偏好(117 实证环为顺时针),
    再次=距离。"""
    n = len(ring)
    if n < 3:
        return ring
    if spawn_xy is not None:
        sx, sy = float(spawn_xy[0]), float(spawn_xy[1])
    else:
        sx = sy = None
    yaw0 = float(spawn_yaw)
    best = None
    for i in range(n):
        for d in (1, -1):
            nxt = ring[(i + d) % n]
            bx, by = nxt[0] - ring[i][0], nxt[1] - ring[i][1]
            if float(np.hypot(bx, by)) < 1e-6:
                continue
            if sx is not None:
                ax, ay = ring[i][0] - sx, ring[i][1] - sy
                if float(np.hypot(ax, ay)) < 1e-6:
                    continue
                app = math.atan2(ay, ax)             # 接近航向
                app_err = abs(_wrap_pi(app - yaw0))   # vs spawn 实际 yaw(票 179)
                bend = abs(_wrap_pi(math.atan2(by, bx) - app))  # 接近→首段转折
                joint = max(app_err, bend)
                cross_z = ax * by - ay * bx           # 接近向量×出段向量:<0=右转
                turn_pen = 0 if cross_z < 0 else 1
                score = (round(joint, 3), turn_pen, round(float(np.hypot(ax, ay)), 1))
            else:
                score = (round(abs(math.atan2(by, bx)), 3), 0, 0.0)
            if best is None or score < best[0]:
                best = (score, i, d)
    _, i0, d0 = best
    return [ring[(i0 + d0 * k) % n] for k in range(n)]


def _wrap_pi(a: float) -> float:
    return float((a + math.pi) % (2 * math.pi) - math.pi)


def _scene_spawn(scene: str) -> list:
    """场景出生点 [x, y, yaw](yaw=dog_loop 第三元,scan 场景=轨迹首段航向;
    旧场景缺省 0——票 179 接入定向口径)。"""
    import json

    p = scenes_root() / scene / "dog_loop.json"
    try:
        cfg = json.loads(p.read_text(encoding="utf-8"))
        return [float(v) for v in cfg.get("spawn_enu") or [0.0, 0.0, 0.0]]
    except (json.JSONDecodeError, OSError, TypeError, ValueError):
        return [0.0, 0.0, 0.0]


def plan_custom_range(scene: str, polygon: list, spacing: float = 12.0,
                      turn_r: float = 5.0, min_seg_m: float = 4.0) -> dict:
    """自定义范围覆盖规划:返回 plan dict(waypoints_enu/loop/mode/stats)。
    蛇形主案复用 coverage_plan.serpentine(转置适配 lane 轴契约);退化回退周界环。"""
    poly = [[float(a), float(b)] for a, b in polygon]
    if len(poly) < MIN_VERTS:
        raise PatrolError(f"多边形至少 {MIN_VERTS} 个顶点,收到 {len(poly)}")
    if len(poly) > MAX_VERTS:
        raise PatrolError(f"多边形顶点过多(>{MAX_VERTS})——请简化范围")
    area = shoelace_area(poly)
    if area < MIN_RANGE_M2:
        raise PatrolError(f"范围面积过小({area:.1f}m²<{MIN_RANGE_M2}m²)——请扩大范围")
    if not all(math.isfinite(v) for p in poly for v in p):
        raise PatrolError("多边形坐标含非有限值")

    walk, meta = _load_walk(scene)
    res = meta["res"]
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    ix0 = max(int(np.floor((min(xs) - meta["x0"]) / res)) - 1, 0)
    ix1 = min(int(np.ceil((max(xs) - meta["x0"]) / res)) + 1, meta["nx"])
    iy0 = max(int(np.floor((min(ys) - meta["y0"]) / res)) - 1, 0)
    iy1 = min(int(np.ceil((max(ys) - meta["y0"]) / res)) + 1, meta["ny"])
    if ix1 - ix0 < 2 or iy1 - iy0 < 2:
        raise PatrolError("范围超出场景可走栅格覆盖——请检查范围坐标")

    crop = walk[iy0:iy1, ix0:ix1]
    cmeta = {"res": res, "x0": meta["x0"] + ix0 * res, "y0": meta["y0"] + iy0 * res,
             "nx": int(ix1 - ix0), "ny": int(iy1 - iy0)}
    pmask = polygon_mask(poly, cmeta["nx"], cmeta["ny"], res, cmeta["x0"], cmeta["y0"])
    rng = crop & pmask
    walkable_cells = int(rng.sum())
    if walkable_cells < MIN_WALK_CELLS:
        raise PatrolError(
            f"范围内可走格过少({walkable_cells}<{MIN_WALK_CELLS})——范围与可走域交叠不足")

    spawn = _scene_spawn(scene)
    syaw = float(spawn[2]) if len(spawn) > 2 else 0.0   # 票 179:scan 场景 yaw≠0
    # 范围内锚点:距场景 spawn 最近的可走格(狗从场景 spawn 走入范围起扫)
    wy, wx = np.nonzero(rng)
    d2 = (cmeta["x0"] + (wx + 0.5) * res - spawn[0]) ** 2 + \
         (cmeta["y0"] + (wy + 0.5) * res - spawn[1]) ** 2
    k = int(np.argmin(d2))
    anchor = [float(cmeta["x0"] + (wx[k] + 0.5) * res), float(cmeta["y0"] + (wy[k] + 0.5) * res)]

    # 工作系适配:serpentine 契约 lane 轴=x(长轴);竖长范围转置规划后分量映射回
    transpose = cmeta["ny"] > cmeta["nx"]
    if transpose:
        gw = np.ascontiguousarray(rng.T)
        wmeta = {"res": res, "x0": cmeta["y0"], "y0": cmeta["x0"],
                 "nx": cmeta["ny"], "ny": cmeta["nx"],
                 "bbox": [[cmeta["y0"], cmeta["x0"]],
                          [cmeta["y0"] + cmeta["ny"] * res, cmeta["x0"] + cmeta["nx"] * res]]}
        spawn_w = [anchor[1], anchor[0]]
        yaw_w = math.atan2(math.cos(0.0), math.sin(0.0))  # 场景 spawn yaw=0(东)→工作系北
    else:
        gw = rng
        wmeta = {**cmeta, "bbox": [[cmeta["x0"], cmeta["y0"]],
                                   [cmeta["x0"] + cmeta["nx"] * res,
                                    cmeta["y0"] + cmeta["ny"] * res]]}
        spawn_w = anchor
        yaw_w = 0.0

    def _back(p):
        return [round(float(p[1]), 3), round(float(p[0]), 3)] if transpose \
            else [round(float(p[0]), 3), round(float(p[1]), 3)]

    # —— 退化守卫(先于蛇形):跨向放不下一条件距(最小边 < lane 间距,U 掉头
    # 半径=间距/2 随间距缩放) → 周界环回退(票 128a 窄区退化先例) ——
    min_dim = min(cmeta["nx"], cmeta["ny"]) * res
    fallback_reason = ""
    if min_dim < spacing:
        fallback_reason = (f"窄区退化:范围最小边 {min_dim:.1f}m < lane 间距 {spacing:.0f}m"
                           "(蛇形掉头放不下,票 128a 实录)→ 周界环回退")
    serp = None
    if not fallback_reason:
        coverage_plan = _load_coverage_plan()
        wps_w, lanes, uncovered, path_len_w, _transits = coverage_plan.serpentine(
            gw, wmeta, spawn_w, yaw_w, spacing=spacing, turn_r=turn_r,
            min_seg_m=min_seg_m, inset_m=0.5)
        wps = [_back(p) for p in wps_w]
        # 航点可走性硬校验(全场景栅格):逐点在可走域,否则 1m 内吸附,再失败回退
        bad = []
        for p in wps:
            ix = int((p[0] - meta["x0"]) / res)
            iy = int((p[1] - meta["y0"]) / res)
            in_grid = 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0]
            if not (in_grid and walk[iy, ix]):
                bad.append(p)
        for p in bad:
            s = _snap_walkable(p[0], p[1], walk, meta, WP_SNAP_M)
            if s is not None:
                p[0], p[1] = round(s[0], 3), round(s[1], 3)
        bad = [p for p in bad if _snap_walkable(p[0], p[1], walk, meta, WP_SNAP_M) is None]
        if not wps:
            fallback_reason = "蛇形无 lane(范围 fragmented)→ 周界环回退"
        elif bad:
            fallback_reason = f"蛇形航点 {len(bad)} 枚落可走域外(吸附不可达)→ 周界环回退"
        elif len(lanes) <= 1 and path_len_w < 20.0:
            fallback_reason = (f"蛇形退化(仅 {len(lanes)} lane/路径 {path_len_w:.0f}m)"
                               "→ 周界环回退")
        else:
            serp = {"wps": wps, "lanes": lanes, "uncovered": uncovered,
                    "path_len": float(path_len_w)}

    if serp:
        mode, wps, loop = "serpentine", serp["wps"], False
        n_lanes, path_len, uncovered_n = len(serp["lanes"]), serp["path_len"], len(serp["uncovered"])
    else:
        if not fallback_reason:
            fallback_reason = "蛇形未产出可用路径 → 周界环回退"
        wps = _orient_ring(_perimeter_loop(poly, walk, meta), spawn[:2], syaw)
        mode, loop = "perimeter", True
        n_lanes, uncovered_n = 0, 0
        path_len = float(sum(np.hypot(wps[(i + 1) % len(wps)][0] - wps[i][0],
                                      wps[(i + 1) % len(wps)][1] - wps[i][1])
                             for i in range(len(wps))))

    # —— 票 179 · 接入+曲率审计(spawn yaw=场景实际朝向,蛇形/周界同口径;
    #    「无审计口径的可走声明不算数」——分级随 plan 下发,E2E/前端可判) ——
    if wps and math.hypot(wps[0][0] - spawn[0], wps[0][1] - spawn[1]) > 1e-6:
        app = math.atan2(wps[0][1] - spawn[1], wps[0][0] - spawn[0])
        spawn_err = abs(math.degrees(_wrap_pi(app - syaw)))
        if len(wps) >= 2:
            e1 = math.atan2(wps[1][1] - wps[0][1], wps[1][0] - wps[0][0])
            entry_bend = abs(math.degrees(_wrap_pi(e1 - app)))
        else:
            entry_bend = 0.0
    else:
        spawn_err, entry_bend = 0.0, 0.0
    audit = _curvature_audit(wps, loop)
    verdict = ("over_domain" if audit["n_over_domain"] > 0
               else "entry_sharp" if entry_bend > ENTRY_SHARP_DEG
               else "dense" if audit["min_seg_m"] < CURV_DENSE_SEG_M else "ok")
    audit.update({"entry_bend_deg": round(entry_bend, 1),
                  "spawn_err_deg": round(spawn_err, 1),
                  "verdict": verdict})

    walkable_area = walkable_cells * res * res
    # 覆盖核算掩码(行序 y 增):范围∩可走位图随计划下发——前端占据格(射线穿越
    # 全空间,含不可走格)逐格查此掩码,分母=walkable_cells,口径=票面
    # 「命中栅格∩范围/范围可走栅格」精确化(2026-11-05 E2E 实证:无掩码时观测
    # 格越可走格 → 覆盖过早 100%)
    rng_rows = ["".join("1" if v else "0" for v in row) for row in rng]
    return {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up,与 dog_loop/flight_plan 同帧)",
        "profile": "custom_range",
        "mode": mode,
        "fallback_reason": fallback_reason,
        "waypoints_enu": wps,
        "loop": loop,
        "polygon_enu": [[round(a, 2), round(b, 2)] for a, b in poly],
        "polygon_area_m2": round(area, 1),
        "walkable_area_m2": round(walkable_area, 1),
        "range_walkable_cells": walkable_cells,
        "range_mask": {"x0": cmeta["x0"], "y0": cmeta["y0"], "res": res,
                       "nx": cmeta["nx"], "ny": cmeta["ny"], "rows": rng_rows},
        "grid_res_m": res,
        "lane_spacing_m": float(spacing),
        "turn_radius_m": float(turn_r),
        "curvature": audit,   # 票 179:max_turn/min_seg/超域数+接入弯+分级 verdict
        "n_lanes": n_lanes,
        "uncovered_segments": uncovered_n,
        "path_len_m": round(path_len, 1),
        "n_waypoints": len(wps),
        "note": ("票 175 自定义范围建图:航点全部落在场景可走栅格;覆盖%=观测格∩范围"
                 "可走掩码/范围可走格(range_mask 精确口径);"
                 "建图累积=路径约束行为达成(狗只在范围内走),雷达不滤点;"
                 "票 179 曲率审计:单点转向≤45°=crab 律实证可走域(117 八角环),"
                 "verdict 超域/entry_sharp/dense 如实标注不做静默裁剪"),
    }


def validate_custom_plan(plan: dict | None) -> dict | None:
    """start 校验:custom_plan 载荷归一(航点数/有限值/loop bool);None 透传。"""
    if plan is None:
        return None
    wps = plan.get("waypoints") or []
    if not wps:
        raise PatrolError("custom_plan.waypoints 为空")
    if len(wps) > WP_MAX:
        raise PatrolError(f"custom_plan 航点过多({len(wps)}>{WP_MAX})")
    out = []
    for p in wps:
        if len(p) < 2:
            raise PatrolError("custom_plan 航点须为 [x, y]")
        x, y = float(p[0]), float(p[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise PatrolError("custom_plan 航点坐标含非有限值")
        out.append([x, y])
    return {"waypoints": out, "loop": bool(plan.get("loop", False)),
            "meta": {"profile": "custom_range"}}


# —— 票 209 刀 2 · D1 形状约束规划器（additive 门控·prereg_t263_d1 冻结）——
# 根因链（t261/t262 在册）：WaypointFollower 纯跟踪对连续曲线路段（U 弯弧/大环）下发
# bang-bang 侧移振荡=不可执行形状；唯 dog_loop 形状（8 wps 椭圆 rx1.8/ry2.0·段
# 1.401~1.509m·转角 40.9~49.4°·amp 2.0m·center=spawn）可跑（live 3 圈+t262 离线 4 圈）。
# D1=「直线带+枢转 U 弯折线」割草机折返式：U 弯=n 弦多边形半圆折线（弦长∈dog_loop 段长
# 带·转角步 180/n≤49.4°）+环带幅度上限（dog_loop 实测包络提取）+入场纪律。纪律面：
# coverage_plan.py 零触碰（内建覆盖链回归最强保证）·plan_custom_range 本体零触碰
# （golden bitwise 锚=t263 F1~F9 legacy 直调面）·D1_SHAPE_DEFAULT=刀 3 已翻转
# "lawnmower"（用户拍板面 2026-11-29·prereg_t264_e2e 冻结 md5 593355f2=UI 画范围
# 缺省走 D1 折线蛇形；显式 shape="arc"=legacy 档保留·部署行为变更专条 37① 纪律）。
D1_SHAPE_DEFAULT = "lawnmower"  # 票 209 刀 3 翻转（用户拍板·UI 缺省=D1 形状约束档）
SHAPE_LAWNMOWER = "lawnmower"   # 门开档名（计划 shape_mode 同名）
D1_TURN_MAX_DEG = 49.4          # 折弯转角步上限（dog_loop 实测带顶·刀 1 点名材料）
D1_SEG_BAND_FALLBACK = (1.401, 1.509)  # dog_loop 实测段长带（无 dog_loop 族场景回落档）
D1_SEG_BAND_TOL = 1.5e-3        # 包络/弦长 3 位 rounding 容差
D1_ENTRY_ABSORB_M = 0.7         # wp0 容差吸收域（wp 容差 0.6+余量）:wp0≈spawn→首实体目
                                # 标=lane 方向·与 spawn yaw 对齐直行起步（t261 现场机理）
D1_ENTRY_MAX_DEG = 45.0         # 入场航向差门（crab 横移锥 ±70° 内的 dog_loop 实证步角）
D1_FOLD_N_MIN = 4               # 折弯最少弦数（180/n≤49.4° → n≥4）
D1_FOLD_N_MAX = 64
D1_FOLD_RETRY = 8               # 折弯点不可走时端点深缩重试档数
D1_FOLD_RETRY_STEP = 0.25
D1_LANE_MIN_SPAN_M = 1.0        # lane 行走跨度下限（不足=蛇形不可行→周界环回退）


def _d1_envelope(scene: str) -> dict:
    """dog_loop 实测包络提取（刀 1 点名材料三轴：段长带/转角上限/环带幅度上限）。
    场景 dog_loop.json waypoints_enu<3 枚（合成场景）→ 回落常量带+amp None（幅度轴
    skip 如实注）。"""
    import json

    wps = None
    try:
        cfg = json.loads((scenes_root() / scene / "dog_loop.json").read_text(encoding="utf-8"))
        wps = cfg.get("waypoints_enu")
    except (json.JSONDecodeError, OSError, TypeError, ValueError):
        wps = None
    w = [[float(a), float(b)] for a, b in (wps or [])]
    if len(w) >= 3:
        n = len(w)
        segs = [math.hypot(w[(i + 1) % n][0] - w[i][0], w[(i + 1) % n][1] - w[i][1])
                for i in range(n)]
        turns = []
        for i in range(n):
            a, b, c = w[i - 1], w[i], w[(i + 1) % n]
            v1 = (b[0] - a[0], b[1] - a[1])
            v2 = (c[0] - b[0], c[1] - b[1])
            turns.append(abs(math.degrees(math.atan2(v1[0] * v2[1] - v1[1] * v2[0],
                                                     v1[0] * v2[0] + v1[1] * v2[1]))))
        cx = sum(p[0] for p in w) / n
        cy = sum(p[1] for p in w) / n
        amp = max(math.hypot(p[0] - cx, p[1] - cy) for p in w)
        return {"seg_band_m": (round(min(segs), 3), round(max(segs), 3)),
                "turn_max_deg": round(max(turns), 1),
                "amp_cap_m": round(amp, 3), "source": "dog_loop.json"}
    return {"seg_band_m": D1_SEG_BAND_FALLBACK, "turn_max_deg": D1_TURN_MAX_DEG,
            "amp_cap_m": None, "source": "fallback_const"}


def _feasible_fold_n(spacing: float, seg_lo: float, seg_hi: float) -> int | None:
    """最小可行折弯弦数 n：弦长 s·sin(π/2n)∈[seg_lo−tol, seg_hi+tol] 且转角步
    180/n≤D1_TURN_MAX_DEG。弦长随 n 单调降 → 扫到首个入带 n 即最小；出带下界即止。"""
    n_min = max(D1_FOLD_N_MIN, int(math.ceil(180.0 / D1_TURN_MAX_DEG - 1e-9)))
    for n in range(n_min, D1_FOLD_N_MAX + 1):
        c = spacing * math.sin(math.pi / (2.0 * n))
        if c > seg_hi + D1_SEG_BAND_TOL:
            continue
        if c >= seg_lo - D1_SEG_BAND_TOL:
            return n
        return None   # 单调降：后续更小，带内无解
    return None


def _fold_interior_pts(xe: float, y0: float, span: float, n: int, east: bool) -> list:
    """多边形半圆折弯内点：lane 端 (xe,y0)→(xe,y0+span)，圆心 (xe,y0+span/2)·r=span/2，
    外凸沿行进方向（east=+x/西行=−x）。返回 [P1..P_{n-1}]（两端点属 lane 不入列表）。
    弦长=span·sin(π/2n)·内点转角步=180/n·lane 接续转角=90/n。"""
    r = span / 2.0
    cy = y0 + r
    pts = []
    for k in range(1, n):
        a = -math.pi / 2.0 + (math.pi * k / n if east else -math.pi * k / n)
        pts.append([round(xe + r * math.cos(a), 3), round(cy + r * math.sin(a), 3)])
    return pts


def _serpentine_lawnmower(walk: np.ndarray, meta: dict, spawn_xy, spacing: float,
                          min_seg_m: float, inset_m: float, envelope: dict,
                          scene_spawn_xy, scene_yaw: float, to_world) -> tuple:
    """D1 门控蛇形（纯几何，无弧）：lane 直线段 5m 步+lane 对间多边形半圆折弯。
    spawn_xy=范围锚点（legacy 同语义）；to_world=工作系→世界系映射（入场腿检用）。
    返回 (wps, lanes, uncovered, path_len, d1_meta, reason)；蛇形不可行返回
    (None, reason)（调用方回退周界环）；折弯弦数无可行档 → PatrolError「折弯」
    （形状本身不存在于实证包络，回退环亦不可救——诚实拒出）；入场双腿航向差>45° →
    PatrolError「入口」。"""
    cp = _load_coverage_plan()
    seg_lo, seg_hi = envelope["seg_band_m"]
    n = _feasible_fold_n(spacing, seg_lo, seg_hi)
    if n is None:
        n_min = max(D1_FOLD_N_MIN, int(math.ceil(180.0 / D1_TURN_MAX_DEG - 1e-9)))
        bands = "; ".join(
            f"n={k}:[{seg_lo / math.sin(math.pi / (2.0 * k)):.2f},"
            f"{seg_hi / math.sin(math.pi / (2.0 * k)):.2f}]m"
            for k in range(n_min, min(n_min + 12, D1_FOLD_N_MAX + 1)))
        raise PatrolError(
            f"折弯弦长不可行:间距 {spacing:.2f}m 下无弦数 n 使弦长落于段长带 "
            f"[{seg_lo},{seg_hi}]m(dog_loop 实证包络)——可行间距带: {bands}")

    lo, hi = meta["bbox"]
    y_lo, y_hi = lo[1] + spacing / 2, hi[1] - spacing / 2
    y_first = spawn_xy[1] - spacing * np.floor((spawn_xy[1] - y_lo) / spacing)
    ys_all = [y for y in np.arange(y_first, y_hi + 1e-9, spacing)
              if y_lo - 1e-9 <= y <= y_hi + 1e-9]
    if not ys_all:
        ys_all = [(lo[1] + hi[1]) / 2]
    i0 = int(np.argmin([abs(y - spawn_xy[1]) for y in ys_all]))
    order = [i0] + [i for i in range(i0 - 1, -1, -1)] + \
            [i for i in range(len(ys_all) - 1, i0, -1)]
    rows = []   # (y, segs, longest)
    for i in order:
        y = float(ys_all[i])
        segs = cp.lane_segments(walk, meta, y, min_seg_m, inset_m)
        if segs:
            rows.append((y, segs, max(segs, key=lambda s: s[1] - s[0])))
    if not rows:
        return None, "蛇形无 lane(范围 fragmented)"

    sx = float(spawn_xy[0])
    r = spacing / 2.0

    def _lane0_span(d):
        """lane0 行进候选 (x_start, x_far)（d=±1 行进方向）。"""
        y0, segs0, longest0 = rows[0]
        seg = next(((ca, cb) for ca, cb in segs0 if ca - 1.0 <= sx <= cb + 1.0), None)
        if seg is None:
            seg = longest0
        ca, cb = seg
        return (max(sx, ca), cb) if d > 0 else (min(sx, cb), ca)

    def _wdir(p0, p1):
        a, b = to_world(list(p0)), to_world(list(p1))
        return math.atan2(b[1] - a[1], b[0] - a[0])

    # —— 入场纪律（prereg §1.2 附注 2）：双腿航向差≤45°——腿1=spawn→wp0（仅当
    # dist>吸收域=非即时吸收）；腿2=lane0 行进方向（wp0 被容差吸收时=首实体目标）。
    # 双候选 d0 全检，通过且跨度可行者取之；双败=PatrolError（诚实拒出）。——
    d0, entry_mode, entry_notes = None, "", []
    for d in (1, -1):
        x_start, x_far = _lane0_span(d)
        if (x_far - x_start) * d < D1_LANE_MIN_SPAN_M:
            entry_notes.append(f"d0={d:+d} lane0 跨度不足")
            continue
        y0 = rows[0][0]
        w0, w1 = to_world([x_start, y0]), to_world([x_far, y0])
        leg2 = abs(_wrap_pi(_wdir([x_start, y0], [x_far, y0]) - scene_yaw))
        if leg2 > math.radians(D1_ENTRY_MAX_DEG) + 1e-9:
            entry_notes.append(f"d0={d:+d} 首行方向差 {math.degrees(leg2):.0f}°"
                               f">{D1_ENTRY_MAX_DEG:.0f}°")
            continue
        dist0 = math.hypot(w0[0] - scene_spawn_xy[0], w0[1] - scene_spawn_xy[1])
        if dist0 > D1_ENTRY_ABSORB_M:
            leg1 = abs(_wrap_pi(_wdir(scene_spawn_xy, w0) - scene_yaw))
            if leg1 > math.radians(D1_ENTRY_MAX_DEG) + 1e-9:
                entry_notes.append(f"d0={d:+d} 入场航向差 {math.degrees(leg1):.0f}°"
                                   f">{D1_ENTRY_MAX_DEG:.0f}°")
                continue
            entry_mode = "approach_ok"
        else:
            entry_mode = "absorb_align"   # wp0 即时吸收·首行方向与 spawn yaw 对齐
        d0 = d
        break
    if d0 is None:
        raise PatrolError("入口航向超 crab 可走域(入场/首行方向差>"
                          f"{D1_ENTRY_MAX_DEG:.0f}°,横移锥 ±70° 内 dog_loop 实证步角)"
                          "——请把范围画在 spawn 前方或调整 spawn;详情: "
                          + "; ".join(entry_notes))

    wps: list[list[float]] = []

    def _push(p) -> None:
        if wps and float(np.hypot(p[0] - wps[-1][0], p[1] - wps[-1][1])) < 0.3:
            return
        wps.append([round(float(p[0]), 3), round(float(p[1]), 3)])

    def _build_fold(fx_raw, y_base, span, n_k, east, lo_int, hi_int):
        """折弯内点构造+逐点可走校验（域外 WP_SNAP_M 吸附）+失败端深缩重试；
        吸附后弦长/转角重测越包络=失败（诚实回退，不静默出格）。span=本折实际
        行距（访问序跨带跳行时 |Δy|>spacing·弦长带随 span 定 n_k）。"""
        fx = fx_raw
        for _ in range(D1_FOLD_RETRY + 1):
            if fx < lo_int - 1e-9 or fx > hi_int + 1e-9:
                return None, None, None, None
            pts = _fold_interior_pts(fx, y_base, span, n_k, east)
            ok, fixed = True, []
            for q in pts:
                ix = int((q[0] - meta["x0"]) / meta["res"])
                iy = int((q[1] - meta["y0"]) / meta["res"])
                if 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0] and walk[iy, ix]:
                    fixed.append(q)
                    continue
                s = _snap_walkable(q[0], q[1], walk, meta, WP_SNAP_M)
                if s is None:
                    ok = False
                    break
                fixed.append([round(s[0], 3), round(s[1], 3)])
            if ok:
                chain = [[fx, y_base]] + fixed + [[fx, y_base + span]]
                ch = [math.hypot(chain[i + 1][0] - chain[i][0],
                                 chain[i + 1][1] - chain[i][1])
                      for i in range(len(chain) - 1)]
                dirs = [math.atan2(chain[i + 1][1] - chain[i][1],
                                   chain[i + 1][0] - chain[i][0])
                        for i in range(len(chain) - 1)]
                turns = [abs(_wrap_pi(dirs[i] - dirs[i - 1]))
                         for i in range(1, len(dirs))]
                if (min(ch) >= seg_lo - D1_SEG_BAND_TOL
                        and max(ch) <= seg_hi + D1_SEG_BAND_TOL
                        and (not turns or max(turns) <= math.radians(D1_TURN_MAX_DEG) + 5e-3)):
                    return fx, fixed, ch, turns
            fx = fx - D1_FOLD_RETRY_STEP if east else fx + D1_FOLD_RETRY_STEP
        return None, None, None, None

    lanes, uncovered, folds_meta = [], [], []
    ch_all, turn_max = [], 0.0
    direction = -d0
    entry_x = None
    for ki in range(len(rows)):
        y, segs, longest = rows[ki]
        direction = -direction
        east = direction > 0
        if ki == 0:
            x_start, x_far = _lane0_span(d0)
        else:
            if entry_x is None:
                return None, "折弯落点缺失(结构异常)"
            ca, cb = longest
            x_start = entry_x
            x_far = cb if east else ca
        walked = sorted((x_start, x_far))
        fold = (None, None, None, None)
        n_k = n
        if ki + 1 < len(rows):
            y_next, segs_n, longest_n = rows[ki + 1]
            ca_n, cb_n = longest_n
            dy = y_next - y
            span = abs(dy)
            n_k = _feasible_fold_n(span, seg_lo, seg_hi)
            if n_k is None:
                return None, (f"跨带折弯弦长不可行(行距 {span:.2f}m 超出弦长带可行域)"
                              "→ 周界环回退")
            if east:
                fx_raw = min(walked[1], cb_n) - span / 2.0
            else:
                fx_raw = max(walked[0], ca_n) + span / 2.0
            lo_int = max(walked[0], ca_n)
            hi_int = min(walked[1], cb_n)
            fx, fpts, ch, turns = _build_fold(fx_raw, min(y, y_next), span, n_k, east,
                                              lo_int, hi_int)
            if fx is not None and dy < 0:
                fpts = list(reversed(fpts))   # 南行折弯=同弧反向遍历
            fold = (fx, fpts, ch, turns)
            if fx is None:
                return None, "折弯不可置(折弯域不可走/越 lane 跨度·深缩重试尽)"
        x_end = fold[0] if fold[0] is not None else x_far
        if (x_end - x_start) * (1 if east else -1) < D1_LANE_MIN_SPAN_M:
            return None, "lane 行走跨度不足(折弯内缩后)"
        _push([x_start, y])
        for p in cp._steps(x_start, x_end, axis=0, other=[0.0, y], step=5.0):
            _push(p)
        if fold[0] is not None:
            fx, fpts, ch, turns = fold
            y_next = rows[ki + 1][0]
            for p in fpts:
                _push(p)
            _push([fx, round(float(y_next), 3)])
            folds_meta.append({"x": round(fx, 3), "y0": round(min(y, y_next), 2),
                               "y1": round(max(y, y_next), 2), "n": n_k, "east": bool(east)})
            ch_all.extend(ch)
            if turns:
                turn_max = max(turn_max, max(turns))
            cut = walked[1] if east else walked[0]
            if abs(cut - fx) > 0.1:   # 折弯截去段如实记 uncovered
                uncovered.append({"y": round(y, 2),
                                  "seg": [round(min(fx, cut), 2), round(max(fx, cut), 2)]})
            entry_x = fx
        lanes.append({"y": round(y, 2), "seg": [round(x_start, 2), round(x_end, 2)],
                      "direction": "east" if east else "west"})
    pts = np.asarray([[float(spawn_xy[0]), float(spawn_xy[1])]] + wps)
    path_len = float(np.sum(np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1])))) \
        if len(pts) > 1 else 0.0
    d1_meta = {"fold_n": n, "fold_chord_band_m": [seg_lo, seg_hi],
               "turn_max_deg": envelope["turn_max_deg"],
               "amp_cap_m": envelope["amp_cap_m"], "envelope_source": envelope["source"],
               "folds": folds_meta, "entry_mode": entry_mode, "d0": int(d0),
               "fold_chord_realized_m": [round(min(ch_all), 3), round(max(ch_all), 3)]
               if ch_all else None,
               "fold_turn_realized_max_deg": round(math.degrees(turn_max), 1)
               if ch_all else 0.0}
    return (wps, lanes, uncovered, path_len, d1_meta), ""


def plan_custom_range_d1(scene: str, polygon: list, spacing: float = 12.0,
                         turn_r: float = 5.0, min_seg_m: float = 4.0) -> dict:
    """票 209 刀 2 · D1 形状约束规划（门开档 shape="lawnmower"）：直线带+多边形半圆
    折弯 U 弯（弦长∈dog_loop 段长带·转角步≤49.4°）+环带幅度上限+入场纪律。
    plan_custom_range（legacy）本体零触碰；几何复用 coverage_plan.lane_segments/_steps
    （只读）；返回 plan dict=legacy 键全保留+shape_mode/d1 块。"""
    poly = [[float(a), float(b)] for a, b in polygon]
    if len(poly) < MIN_VERTS:
        raise PatrolError(f"多边形至少 {MIN_VERTS} 个顶点,收到 {len(poly)}")
    if len(poly) > MAX_VERTS:
        raise PatrolError(f"多边形顶点过多(>{MAX_VERTS})——请简化范围")
    area = shoelace_area(poly)
    if area < MIN_RANGE_M2:
        raise PatrolError(f"范围面积过小({area:.1f}m²<{MIN_RANGE_M2}m²)——请扩大范围")
    if not all(math.isfinite(v) for p in poly for v in p):
        raise PatrolError("多边形坐标含非有限值")

    walk, meta = _load_walk(scene)
    res = meta["res"]
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    ix0 = max(int(np.floor((min(xs) - meta["x0"]) / res)) - 1, 0)
    ix1 = min(int(np.ceil((max(xs) - meta["x0"]) / res)) + 1, meta["nx"])
    iy0 = max(int(np.floor((min(ys) - meta["y0"]) / res)) - 1, 0)
    iy1 = min(int(np.ceil((max(ys) - meta["y0"]) / res)) + 1, meta["ny"])
    if ix1 - ix0 < 2 or iy1 - iy0 < 2:
        raise PatrolError("范围超出场景可走栅格覆盖——请检查范围坐标")

    crop = walk[iy0:iy1, ix0:ix1]
    cmeta = {"res": res, "x0": meta["x0"] + ix0 * res, "y0": meta["y0"] + iy0 * res,
             "nx": int(ix1 - ix0), "ny": int(iy1 - iy0)}
    pmask = polygon_mask(poly, cmeta["nx"], cmeta["ny"], res, cmeta["x0"], cmeta["y0"])
    rng = crop & pmask
    walkable_cells = int(rng.sum())
    if walkable_cells < MIN_WALK_CELLS:
        raise PatrolError(
            f"范围内可走格过少({walkable_cells}<{MIN_WALK_CELLS})——范围与可走域交叠不足")

    spawn = _scene_spawn(scene)
    syaw = float(spawn[2]) if len(spawn) > 2 else 0.0
    envelope = _d1_envelope(scene)
    wy, wx = np.nonzero(rng)
    d2 = (cmeta["x0"] + (wx + 0.5) * res - spawn[0]) ** 2 + \
         (cmeta["y0"] + (wy + 0.5) * res - spawn[1]) ** 2
    k = int(np.argmin(d2))
    anchor = [float(cmeta["x0"] + (wx[k] + 0.5) * res), float(cmeta["y0"] + (wy[k] + 0.5) * res)]

    transpose = cmeta["ny"] > cmeta["nx"]
    if transpose:
        gw = np.ascontiguousarray(rng.T)
        wmeta = {"res": res, "x0": cmeta["y0"], "y0": cmeta["x0"],
                 "nx": cmeta["ny"], "ny": cmeta["nx"],
                 "bbox": [[cmeta["y0"], cmeta["x0"]],
                          [cmeta["y0"] + cmeta["ny"] * res, cmeta["x0"] + cmeta["nx"] * res]]}
        spawn_w = [anchor[1], anchor[0]]
        to_world = lambda p: [p[1], p[0]]   # noqa: E731  工作系→世界系(x_w=世界 y)
    else:
        gw = rng
        wmeta = {**cmeta, "bbox": [[cmeta["x0"], cmeta["y0"]],
                                   [cmeta["x0"] + cmeta["nx"] * res,
                                    cmeta["y0"] + cmeta["ny"] * res]]}
        spawn_w = anchor
        to_world = lambda p: [p[0], p[1]]   # noqa: E731

    def _back(p):
        return [round(float(p[1]), 3), round(float(p[0]), 3)] if transpose \
            else [round(float(p[0]), 3), round(float(p[1]), 3)]

    min_dim = min(cmeta["nx"], cmeta["ny"]) * res
    fallback_reason = ""
    if min_dim < spacing:
        fallback_reason = (f"窄区退化:范围最小边 {min_dim:.1f}m < lane 间距 {spacing:.0f}m"
                           "(蛇形折弯放不下,票 128a 实录)→ 周界环回退")
    serp = None
    d1_meta = None
    if not fallback_reason:
        ret = _serpentine_lawnmower(gw, wmeta, spawn_w, spacing, min_seg_m, 0.5,
                                    envelope, [float(spawn[0]), float(spawn[1])],
                                    syaw, to_world)
        payload, reason = ret
        if payload is None:
            fallback_reason = f"{reason}→ 周界环回退"
        else:
            wps_w, lanes, uncovered, path_len_w, d1m = payload
            wps = [_back(p) for p in wps_w]
            # 航点可走性硬校验(全场景栅格,legacy 同构):逐点在可走域,否则 1m 内吸附
            bad = []
            for p in wps:
                ix = int((p[0] - meta["x0"]) / res)
                iy = int((p[1] - meta["y0"]) / res)
                in_grid = 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0]
                if not (in_grid and walk[iy, ix]):
                    bad.append(p)
            for p in bad:
                s = _snap_walkable(p[0], p[1], walk, meta, WP_SNAP_M)
                if s is not None:
                    p[0], p[1] = round(s[0], 3), round(s[1], 3)
            bad = [p for p in bad if _snap_walkable(p[0], p[1], walk, meta, WP_SNAP_M) is None]
            if not wps:
                fallback_reason = "蛇形无 lane(范围 fragmented)→ 周界环回退"
            elif bad:
                fallback_reason = f"蛇形航点 {len(bad)} 枚落可走域外(吸附不可达)→ 周界环回退"
            elif len(lanes) <= 1 and path_len_w < 20.0:
                fallback_reason = (f"蛇形退化(仅 {len(lanes)} lane/路径 {path_len_w:.0f}m)"
                                   "→ 周界环回退")
            else:
                serp = {"wps": wps, "lanes": lanes, "uncovered": uncovered,
                        "path_len": float(path_len_w)}
                d1_meta = d1m

    if serp:
        mode, wps, loop = "serpentine", serp["wps"], False
        n_lanes, path_len, uncovered_n = len(serp["lanes"]), serp["path_len"], \
            len(serp["uncovered"])
    else:
        if not fallback_reason:
            fallback_reason = "蛇形未产出可用路径 → 周界环回退"
        wps = _orient_ring(_perimeter_loop(poly, walk, meta), spawn[:2], syaw)
        mode, loop = "perimeter", True
        n_lanes, uncovered_n = 0, 0
        path_len = float(sum(np.hypot(wps[(i + 1) % len(wps)][0] - wps[i][0],
                                      wps[(i + 1) % len(wps)][1] - wps[i][1])
                             for i in range(len(wps))))
        if mode == "perimeter" and envelope["amp_cap_m"] is not None:
            cx = sum(p[0] for p in wps) / len(wps)
            cy = sum(p[1] for p in wps) / len(wps)
            amp = max(math.hypot(p[0] - cx, p[1] - cy) for p in wps)
            cap = float(envelope["amp_cap_m"])
            if amp > cap + 1e-9:
                raise PatrolError(
                    f"环带幅度超平坦口袋上限({amp:.2f}m>{cap:.2f}m,dog_loop 实测包络)——"
                    "环全程须保持平坦口袋内(刀 1 实锚:×2 即非完成位)——请缩小范围")
            d1_meta = {"envelope_source": envelope["source"],
                       "amp_cap_m": cap, "ring_amp_m": round(amp, 3),
                       "entry_mode": "orient_ring", "folds": []}
        elif mode == "perimeter":
            d1_meta = {"envelope_source": envelope["source"], "amp_cap_m": None,
                       "ring_amp_m": None, "entry_mode": "orient_ring", "folds": [],
                       "note": "amp cap skip(场景无 dog_loop 族包络)"}

    # 接入+曲率审计（legacy 同口径 helpers 只读复用）
    if wps and math.hypot(wps[0][0] - spawn[0], wps[0][1] - spawn[1]) > 1e-6:
        app = math.atan2(wps[0][1] - spawn[1], wps[0][0] - spawn[0])
        spawn_err = abs(math.degrees(_wrap_pi(app - syaw)))
        if len(wps) >= 2:
            e1 = math.atan2(wps[1][1] - wps[0][1], wps[1][0] - wps[0][0])
            entry_bend = abs(math.degrees(_wrap_pi(e1 - app)))
        else:
            entry_bend = 0.0
    else:
        spawn_err, entry_bend = 0.0, 0.0
    audit = _curvature_audit(wps, loop)
    verdict = ("over_domain" if audit["n_over_domain"] > 0
               else "entry_sharp" if entry_bend > ENTRY_SHARP_DEG
               else "dense" if audit["min_seg_m"] < CURV_DENSE_SEG_M else "ok")
    audit.update({"entry_bend_deg": round(entry_bend, 1),
                  "spawn_err_deg": round(spawn_err, 1),
                  "verdict": verdict})

    walkable_area = walkable_cells * res * res
    rng_rows = ["".join("1" if v else "0" for v in row) for row in rng]
    return {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up,与 dog_loop/flight_plan 同帧)",
        "profile": "custom_range",
        "mode": mode,
        "shape_mode": SHAPE_LAWNMOWER,       # 票 209 刀 2:D1 门开档标记(legacy 计划无此键)
        "fallback_reason": fallback_reason,
        "waypoints_enu": wps,
        "loop": loop,
        "polygon_enu": [[round(a, 2), round(b, 2)] for a, b in poly],
        "polygon_area_m2": round(area, 1),
        "walkable_area_m2": round(walkable_area, 1),
        "range_walkable_cells": walkable_cells,
        "range_mask": {"x0": cmeta["x0"], "y0": cmeta["y0"], "res": res,
                       "nx": cmeta["nx"], "ny": cmeta["ny"], "rows": rng_rows},
        "grid_res_m": res,
        "lane_spacing_m": float(spacing),
        "turn_radius_m": float(turn_r),      # D1 折弯半径=spacing/2(弦长带耦合)·turn_r 仅
                                             # legacy 弧线档消费·门开档如实记录不消费
        "curvature": audit,
        "n_lanes": n_lanes,
        "uncovered_segments": uncovered_n,
        "path_len_m": round(path_len, 1),
        "n_waypoints": len(wps),
        "d1": d1_meta,                       # 票 209 刀 2:包络/折弯/入场纪律元数据
        "note": ("票 209 刀 2 D1 形状约束规划(门开档):直线带+折线 U 弯——弦长∈dog_loop "
                 "实测段长带·转角步≤49.4°·环带幅度上限·入场双腿航向差≤45°(航点全落可走"
                 "栅格);legacy 弧线档见 plan_custom_range(本体零触碰·golden bitwise 锚)"),
    }


def _scanline_serpentine_waypoints(
    rng: np.ndarray,
    cmeta: dict,
    spacing: float,
    min_seg_m: float = 1.0,
) -> tuple[list[list[float]], int]:
    """在二值可走栅格 rng(ny, nx) 上沿长轴方向生成简洁往复蛇形航点（无 D1 包络/半圆折弯限制）。"""
    res = float(cmeta["res"])
    ny, nx = rng.shape
    transpose = ny > nx
    grid = np.ascontiguousarray(rng.T) if transpose else rng
    x0 = float(cmeta["y0"] if transpose else cmeta["x0"])
    y0 = float(cmeta["x0"] if transpose else cmeta["y0"])
    gy, gx = grid.shape

    ys_idx, xs_idx = np.nonzero(grid)
    if len(ys_idx) == 0:
        return [], 0
    y_min, y_max = int(ys_idx.min()), int(ys_idx.max())
    step_cells = max(1, int(round(max(1.5, float(spacing)) / res)))
    rows = list(range(y_min + step_cells // 2, y_max + 1, step_cells))
    if not rows:
        rows = [(y_min + y_max) // 2]

    raw_pts: list[list[float]] = []
    n_lanes = 0
    rev = False
    for r in rows:
        row_bits = grid[r]
        xs = np.nonzero(row_bits)[0]
        if len(xs) == 0:
            continue
        # 切分连续可走线段
        splits = np.where(np.diff(xs) > 1)[0] + 1
        segs = np.split(xs, splits)
        valid_segs = [s for s in segs if (len(s) * res) >= min_seg_m or len(segs) == 1]
        if not valid_segs:
            valid_segs = [max(segs, key=len)]
        if rev:
            valid_segs = list(reversed(valid_segs))
        lane_added = False
        for seg in valid_segs:
            i0, i1 = int(seg[0]), int(seg[-1])
            p_start = [x0 + (i0 + 0.5) * res, y0 + (r + 0.5) * res]
            p_end = [x0 + (i1 + 0.5) * res, y0 + (r + 0.5) * res]
            if rev:
                p_start, p_end = p_end, p_start
            raw_pts.append(p_start)
            if math.hypot(p_end[0] - p_start[0], p_end[1] - p_start[1]) >= 0.4:
                raw_pts.append(p_end)
            lane_added = True
        if lane_added:
            n_lanes += 1
            rev = not rev

    if not raw_pts:
        # 极端窄区兜底：取可走点重心
        cx = x0 + (float(xs_idx.mean()) + 0.5) * res
        cy = y0 + (float(ys_idx.mean()) + 0.5) * res
        raw_pts = [[cx, cy]]
        n_lanes = 1

    if transpose:
        wps = [[round(p[1], 2), round(p[0], 2)] for p in raw_pts]
    else:
        wps = [[round(p[0], 2), round(p[1], 2)] for p in raw_pts]
    return wps, n_lanes


def plan_custom_range_v4(
    scene: str,
    polygon: list,
    *,
    map_id: str | None = None,
    start_enu: list[float] | None = None,
    spacing: float = 4.0,
) -> dict:
    """v4 范围覆盖规划（M1 pure_pursuit + M3 2.5D 可通行性图）：
    - 去掉旧 D1 平坦口袋包络拒判与半圆折弯限制（M1 枢转可稳健处理任意折返）；
    - 若传入 map_id，直接复用先验 3D 地图 traversability.npz（支持正面广场等高台地）
      并用加权 A* 衔接出生点与跨障碍换行；
    - 无 map_id 时回退到场景 coverage_walk.npz。"""
    poly = [[float(a), float(b)] for a, b in polygon]
    if len(poly) < MIN_VERTS:
        raise PatrolError(f"多边形至少 {MIN_VERTS} 个顶点,收到 {len(poly)}")
    if len(poly) > MAX_VERTS:
        raise PatrolError(f"多边形顶点过多(>{MAX_VERTS})——请简化范围")
    area = shoelace_area(poly)
    if area < 2.0:
        raise PatrolError(f"范围面积过小({area:.1f}m²<2.0m²)——请扩大范围")
    if not all(math.isfinite(v) for p in poly for v in p):
        raise PatrolError("多边形坐标含非有限值")

    tmap = None
    overlay = None
    from app.services.nav_map import proxy_overlay_mask_for_grid

    if map_id:
        from app.services.nav_map import load_or_build_map_traversability, load_traversability_mod

        tr = load_traversability_mod()
        try:
            tmap, _ = load_or_build_map_traversability(scene, map_id)
        except FileNotFoundError as e:
            raise PatrolError(str(e))
        walk = (tmap.state == tr.STATE_FREE)
        meta = {
            "res": float(tmap.res),
            "x0": float(tmap.origin[0]),
            "y0": float(tmap.origin[1]),
            "nx": int(tmap.nx),
            "ny": int(tmap.ny),
        }
        # 场景低障碍 proxy overlay：旧先验图在建图会话里对这些障碍天然盲（cull 剔除历史，
        # 部分格 FREE）——蛇形布点与 A* 衔接都按场景真值规避（新图上冗余无害）。
        overlay = proxy_overlay_mask_for_grid(scene, meta["nx"], meta["ny"],
                                              meta["x0"], meta["y0"], meta["res"])
        if overlay is not None:
            walk = walk & (~overlay)
    else:
        walk, meta = _load_walk(scene)
        overlay = proxy_overlay_mask_for_grid(scene, int(meta["nx"]), int(meta["ny"]),
                                              float(meta["x0"]), float(meta["y0"]),
                                              float(meta["res"]))
        if overlay is not None:
            walk = walk & (~overlay)

    res = float(meta["res"])
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    ix0 = max(int(np.floor((min(xs) - meta["x0"]) / res)) - 1, 0)
    ix1 = min(int(np.ceil((max(xs) - meta["x0"]) / res)) + 1, meta["nx"])
    iy0 = max(int(np.floor((min(ys) - meta["y0"]) / res)) - 1, 0)
    iy1 = min(int(np.ceil((max(ys) - meta["y0"]) / res)) + 1, meta["ny"])
    if ix1 - ix0 < 2 or iy1 - iy0 < 2:
        raise PatrolError("范围超出地图可走栅格覆盖——请检查范围坐标")

    crop = walk[iy0:iy1, ix0:ix1]
    cmeta = {
        "res": res,
        "x0": meta["x0"] + ix0 * res,
        "y0": meta["y0"] + iy0 * res,
        "nx": int(ix1 - ix0),
        "ny": int(iy1 - iy0),
    }
    pmask = polygon_mask(poly, cmeta["nx"], cmeta["ny"], res, cmeta["x0"], cmeta["y0"])
    rng = crop & pmask
    walkable_cells = int(rng.sum())
    if walkable_cells < 8:
        raise PatrolError(f"范围内可走格过少({walkable_cells}<8)——请在可通行区域内画范围")

    wps, n_lanes = _scanline_serpentine_waypoints(rng, cmeta, spacing=spacing)
    if not wps:
        raise PatrolError("范围内未能生成有效航点")

    fallback_reason: str | None = None
    if tmap is not None:
        from app.services.nav_map import load_planner_mod

        gp = load_planner_mod()
        start_xy = (
            [float(start_enu[0]), float(start_enu[1])]
            if start_enu and len(start_enu) >= 2
            else wps[0]
        )
        def _comp_at(px: float, py: float) -> int:
            ix, iy = tmap.world_to_grid(px, py)
            if tmap.in_bounds(ix, iy):
                return int(tmap.components[iy, ix])
            return 0

        # 过滤掉与起点不同连通域的孤立点，再用 A* 衔接成连续可通行路径
        s_comp = _comp_at(start_xy[0], start_xy[1])
        if s_comp > 0:
            same_comp = [p for p in wps if _comp_at(p[0], p[1]) == s_comp]
            if same_comp:
                wps = same_comp
        res_nav = gp.plan_route(tmap, start_xy, wps, loop=False, extra_lethal_mask=overlay)
        if res_nav.get("ok") and res_nav.get("waypoints_enu"):
            wps = [[round(float(a), 2), round(float(b), 2)] for a, b in res_nav["waypoints_enu"]]
        else:
            fallback_reason = f"A* 衔接未全通({res_nav.get('reason', 'unknown')})，已保留蛇形直连航点"

    path_len = sum(
        math.hypot(wps[i + 1][0] - wps[i][0], wps[i + 1][1] - wps[i][1])
        for i in range(len(wps) - 1)
    )
    walkable_area = walkable_cells * res * res
    rng_rows = ["".join("1" if v else "0" for v in row) for row in rng]
    return {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "profile": "custom_range",
        "mode": "serpentine",
        "shape_mode": "v4_traversability" if tmap is not None else "v4_walk",
        "map_id": map_id,
        "fallback_reason": fallback_reason,
        "waypoints_enu": wps,
        "loop": False,
        "polygon_enu": [[round(a, 2), round(b, 2)] for a, b in poly],
        "polygon_area_m2": round(area, 1),
        "walkable_area_m2": round(walkable_area, 1),
        "range_walkable_cells": walkable_cells,
        "range_mask": {
            "x0": cmeta["x0"], "y0": cmeta["y0"], "res": res,
            "nx": cmeta["nx"], "ny": cmeta["ny"], "rows": rng_rows,
        },
        "grid_res_m": res,
        "lane_spacing_m": float(spacing),
        "n_lanes": n_lanes,
        "path_len_m": round(path_len, 1),
        "n_waypoints": len(wps),
        "proxy_overlay": overlay is not None,
        "note": "v4 范围覆盖规划：去掉 D1 平坦口袋包络与半圆折弯限制，支持先验 2.5D 可通行性图与 A* 绕障衔接",
    }

