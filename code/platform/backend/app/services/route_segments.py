"""票61 方案A：长航线自动分段接力（纯几何编排层，零 C++）。

单段双帽（FSM `waypoints_[50]` 密化点数 / grid_map 包络体素 96M）挡长航线，而
ego-planner 本身就是逐段局部规划器——只需编排层把航线在「可落地重生的位置」切开，
每段独立起降接力：段 k 出生=段 k−1 末航点正下方地面（M2B_SPAWN 同款，z=0.2 落地档），
衔接点=段 k−1 末航点=段 k 首航点（到达判据覆盖衔接点；票24 实锤不做空中接力）。

分段点两阶段：先只取**原始用户航点**（语义用户可见可改）；切不开（典型=单腿太长，
从任一衔接点出发都爆包络帽——包络地图以段出生点为中心取 2×半径，腿长 >~180m 即无解）
再把 >120m 的腿按 TARGET_LEG 内插**合成衔接点**重切。合成点躺在已通过穿障校验的
原航线腿上（插值不越线），落地点核查与原始点同一几何。

数学与适配器 `m2b_make_route_params` 单一真相源，两层保证：
- DP 边核查用**闭式廉价复刻**（densify 线性插值不越端点逐轴界 → 密化点数/包络可由
  原始航点 O(1) 直算：计数=进场梯 n+Σ ceil 口径腿数；包络 bbox=[0]∪段内点、
  size=2×max(|min|,|max|)+2×25、顶余 +8，res 循环同序）——test_t61 随机航线与
  materialized 路径（prepend_approach+densify+envelope_params）逐例对质锁等价；
- 最终每段再跑 materialized `segment_fit` 复核（防复刻漂移，违者任务失败而非飞错）。

落地点核查=场景 meta physics OBB 足迹（2D 点不在任一 OBB 外扩足迹内——楼体是棱柱，
足迹外 ⟺ 垂直爬升段无障，与适配器 obstacle_problems 的 spawn 进场段校验同一几何，
且本模块余量更紧一档，适配器是最终硬闸）。meta 缺失/OBB 空 → 退化为全放行（与适配器
obstacle_problems 同一 no-op，分段不会比现实更乐观）。

约束（票61 拍板口径）：走廊模式（出生钉原点）/室内场景（多层爬升穿楼板）不分段，
由调用方把门；不做空中接力。
"""
import math
from dataclasses import dataclass
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

from app.runners.scene_support import GROUND_SPAWN_Z

ADAPTER_REL = Path("runners/assets/m2b_make_route_params.py")  # 相本模块=app/ 目录
MAX_RAW_WP = 300    # 原始航点输入上限（防 DP 爆炸；≈4.5km@15m 密化量级）
MAX_NODES = 1000    # 合成衔接后的节点上限
TARGET_LEG = 120.0  # 合成衔接点间距上限（m）：0.25m 分辨率下段半径 ≤~120m 不降档
GROUND_MARGIN = 1.0  # 落地点额外水平余量（叠加适配器 COLLISION_MARGIN，计 2m 离墙）
TOP_MARGIN_M = 8.0   # envelope_params size_z 顶部余量（字面量，等价测试锁死）
DEFAULT_SPEED_MPS = 8.0  # 航线缺省速度（估时用；与 WaypointsFile.speed_default 缺省一致）
_INF = float("inf")


@dataclass
class RouteSegment:
    index: int  # 1-based
    spawn: tuple[float, float, float]  # 世界系落地出生（段1=flight_plan/操作员覆盖，k≥2=衔接点正下 z=0.2）
    wps: list[tuple[float, float, float]]  # 本段航点（世界系，含段首衔接点；合成点含内）
    lines: list[str]  # 本段 WP 行（原始行逐字节保真，合成点格式化生成）——段文件直接拼接
    densified: int
    res: float
    length_m: float
    est_s: float  # 几何估时（length/speed + 60s 起降余量）；任务时长=max(用户时长, est+60) 截 1800


def load_adapter():
    """适配器模块（容量/密化/包络/障碍数学单一真相源；waypoints 校验同款 importlib 装载）。"""
    path = Path(__file__).resolve().parents[1] / ADAPTER_REL
    spec = spec_from_file_location("m2b_make_route_params", path)
    assert spec is not None and spec.loader is not None
    mod = module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def read_route(path: Path) -> tuple[list[tuple[float, float, float]], list[str], list[str], float]:
    """宽容解析 .waypoints：WP 行走适配器 parse_waypoints（单一真相），头部行原样保留
    （分段文件逐字节回写用），SPEED_DEFAULT 供估时。返回 (wps, wp_lines, header_lines, speed)。"""
    adapter = load_adapter()
    try:
        wps = adapter.parse_waypoints(str(path))
    except SystemExit as exc:
        raise ValueError(str(exc).strip()) from exc
    wp_lines: list[str] = []
    header_lines: list[str] = []
    speed = DEFAULT_SPEED_MPS
    for raw in path.read_text(encoding="utf-8").splitlines():
        stripped = raw.split("#")[0].strip()
        if stripped.split()[:1] == ["WP"]:
            wp_lines.append(raw.rstrip())
            continue
        if not wp_lines:  # 首个 WP 行之前 = 头部
            header_lines.append(raw.rstrip())
            head = stripped.split()
            if len(head) >= 2 and head[0] == "SPEED_DEFAULT":
                try:
                    speed = float(head[1])
                except ValueError:
                    pass
    return wps, wp_lines, header_lines, speed


def _footprint_blocked(x: float, y: float, obbs: list[dict]) -> bool:
    """世界系 (x,y) 是否落在任一 OBB 足迹（hu/hn 已含适配器 COLLISION_MARGIN）外扩内。"""
    for o in obbs:
        ca, sa = math.cos(o["yaw"]), math.sin(o["yaw"])
        dx, dy = x - o["x"], y - o["y"]
        u = ca * dx + sa * dy
        n = -sa * dx + ca * dy
        if abs(u) <= o["hu"] + GROUND_MARGIN and abs(n) <= o["hn"] + GROUND_MARGIN:
            return True
    return False


def _fmt_wp(p: tuple[float, float, float]) -> str:
    return f"WP {p[0]:.3f} {p[1]:.3f} {p[2]:.3f} 0"


def _stair_cells(d3: float, dz: float, adapter) -> int:
    """prepend_approach 的 n（进场梯格数；梯点 n−1 个 + 首航点本身）。"""
    return max(1, int(d3 / adapter.MAX_LEG) + 1, int(dz / adapter.MAX_DZ) + 1)


def _leg_cells(d: float, adapter) -> int:
    """densify 单腿新增点数（含腿终点；逐字复刻 int(d/max_leg)+余数口径）。"""
    return max(1, int(d / adapter.MAX_LEG) + (1 if d % adapter.MAX_LEG > 1e-9 else 0))


def _envelope_res(adapter, hx: float, hy: float, mz: float) -> float | None:
    """envelope_params 第二循环（绑定约束）的闭式复刻：bbox=[0]∪段内点 →
    size=2×(max(|min|,|max|)+25)（spawn 在地图中心，不可平移）、size_z=mz+8。
    第一循环的普通包络 ≤ 本加倍包络，永不先行触发 SystemExit，故可略。"""
    for res in adapter.RES_STEPS:
        voxels = (2 * (hx + adapter.ENVELOPE_MARGIN)) * (2 * (hy + adapter.ENVELOPE_MARGIN)) \
            * (mz + TOP_MARGIN_M) / res ** 3
        if voxels <= adapter.VOXEL_CAP:
            return res
    return None


def segment_fit(adapter, raw_wps: list[tuple[float, float, float]],
                spawn: tuple[float, float, float]) -> tuple[bool, int, float, str]:
    """materialized 单段容量核查（逐字复刻适配器 main() 数学：平移→进场梯→密化→
    点数/z/包络）。返回 (ok, 密化点数, 分辨率, 失败原因)。障碍核查不在此（适配器
    运行时硬闸+保存门全航线校验）。"""
    wps = [(x - spawn[0], y - spawn[1], z - spawn[2]) for x, y, z in raw_wps]
    wps = adapter.prepend_approach(wps, (0.0, 0.0, 0.0))
    wps = adapter.densify(wps)
    if len(wps) > adapter.MAX_WP:
        return False, len(wps), 0.0, f"密化后 {len(wps)} 点超 FSM 上限 {adapter.MAX_WP}"
    if min(w[2] for w in wps) < adapter.Z_FLOOR - 1e-6:
        return False, len(wps), 0.0, f"存在低于地面安全高度 {adapter.Z_FLOOR}m 的航点"
    if any(any(math.isnan(v) or math.isinf(v) for v in w) for w in wps):
        return False, len(wps), 0.0, "航点含非法数值"
    try:
        _, res, _, _, _ = adapter.envelope_params(wps)
    except SystemExit as exc:
        return False, len(wps), 0.0, str(exc).strip()
    return True, len(wps), res, ""


def _augment(wps, lines: list[str] | None):
    """>TARGET_LEG 的腿按 TARGET_LEG 内插合成衔接点（躺在原腿上）。返回 (节点, 节点行)。"""
    nodes = [wps[0]]
    node_lines = [lines[0] if lines else _fmt_wp(wps[0])]
    for i in range(len(wps) - 1):
        a, b = wps[i], wps[i + 1]
        d = math.dist(a, b)
        k = 1
        while k * TARGET_LEG < d - 1e-9:
            t = k * TARGET_LEG / d
            p = tuple(a[j] + (b[j] - a[j]) * t for j in range(3))
            nodes.append(p)
            node_lines.append(_fmt_wp(p))
            k += 1
        nodes.append(b)
        node_lines.append(lines[i + 1] if lines else _fmt_wp(b))
    return nodes, node_lines


def _plan(wps, first_spawn, obbs, node_lines, speed, adapter,
          junction_origins: set[int] | None) -> list[RouteSegment] | None:
    """DP 最少段数切分。junction_origins 限原始点（阶段一）/None=全节点（阶段二）。
    不可达返回 None。"""
    n = len(wps)
    landable = [not _footprint_blocked(x, y, obbs) for x, y, _z in wps]
    junctions = {j for j in range(0, n - 1) if landable[j]
                 and (junction_origins is None or j in junction_origins)}
    target = n - 1
    virtual = -1

    def spawn_of(a: int) -> tuple[float, float, float]:
        if a == virtual:
            return tuple(float(v) for v in first_spawn)
        return (wps[a][0], wps[a][1], GROUND_SPAWN_Z)

    legs = [_leg_cells(math.dist(wps[i], wps[i + 1]), adapter) for i in range(n - 1)]

    edges: dict[tuple[int, int], float] = {}
    for a in [virtual] + sorted(junctions):
        sx, sy, sz0 = spawn_of(a)
        p0 = max(a, 0)
        stair = _stair_cells(math.dist(spawn_of(a), wps[p0]),
                             abs(wps[p0][2] - sz0), adapter)
        stair_minz = (wps[p0][2] - sz0) / stair if stair >= 2 else _INF
        count = stair
        minx = maxx = miny = maxy = 0.0  # spawn 原点入 bbox（envelope_params [0]+wps 口径）
        minz = maxz = wps[p0][2] - sz0
        maxz = max(0.0, maxz)
        if a == virtual and count <= adapter.MAX_WP \
                and (p0 == target or p0 in junctions) \
                and min(minz, stair_minz) >= adapter.Z_FLOOR - 1e-6:
            res = _envelope_res(adapter, max(abs(minx), maxx), max(abs(miny), maxy), maxz)
            if res is not None:
                edges[(a, p0)] = res
        for b in range(p0 + 1, n):
            count += legs[b - 1]
            if count > adapter.MAX_WP:
                break  # 计数对 b 单调，后续全超
            rx, ry, rz = wps[b][0] - sx, wps[b][1] - sy, wps[b][2] - sz0
            minx, maxx = min(minx, rx), max(maxx, rx)
            miny, maxy = min(miny, ry), max(maxy, ry)
            minz, maxz = min(minz, rz), max(maxz, rz)
            if min(minz, stair_minz) < adapter.Z_FLOOR - 1e-6:
                continue
            res = _envelope_res(adapter, max(abs(minx), maxx), max(abs(miny), maxy),
                                max(0.0, maxz))
            if res is not None and (b == target or b in junctions):
                edges[(a, b)] = res

    best: dict[int, float] = {virtual: 0}
    parent: dict[int, int] = {}
    for a, b in sorted(edges, key=lambda e: (e[1], e[0])):  # b 升序松弛（边恒 a<b）
        if best.get(a, _INF) == _INF:
            continue
        if best[a] + 1 < best.get(b, _INF):
            best[b], parent[b] = best[a] + 1, a
    if target not in best:
        return None

    chain: list[tuple[int, int]] = []
    cur = target
    while cur in parent:
        a = parent[cur]
        chain.append((a, cur))
        cur = a
    chain.reverse()

    segments: list[RouteSegment] = []
    for k, (a, b) in enumerate(chain, 1):
        spawn = spawn_of(a)
        i0 = max(a, 0)
        raw = wps[i0:b + 1]
        lines = node_lines[i0:b + 1]
        ok, nden, res, why = segment_fit(adapter, raw, spawn)
        if not ok:  # 廉价复刻漂移防御：任务失败而非飞错
            raise ValueError(f"段 {k} materialized 复核失败（闭式/实算漂移，请报告）：{why}")
        length = math.dist(spawn, raw[0]) + sum(
            math.dist(p, q) for p, q in zip(raw[:-1], raw[1:]))
        segments.append(RouteSegment(
            index=k, spawn=spawn, wps=raw, lines=lines, densified=nden, res=res,
            length_m=round(length, 1), est_s=round(length / max(speed, 0.1) + 60.0, 1)))
    return segments


def segment_route(
    wps_world: list[tuple[float, float, float]],
    first_spawn: tuple[float, float, float],
    meta_path: str | Path | None,
    *,
    wp_lines: list[str] | None = None,
    speed_default: float = DEFAULT_SPEED_MPS,
) -> list[RouteSegment]:
    """把世界系航线切为 ≥1 个单段可飞的分段（DP 最少段数，两阶段衔接点选择）。

    阶段一仅原始航点做衔接点；不可行（典型=长腿）→ 阶段二内插合成衔接点重切；
    仍不可行抛 ValueError 带定位信息。wp_lines 与 wps_world 对齐时逐字节进段文件。"""
    n = len(wps_world)
    if n == 0:
        raise ValueError("航线没有任何航点")
    if n > MAX_RAW_WP:
        raise ValueError(f"原始航点 {n} 超过分段规划上限 {MAX_RAW_WP}，请拆分航线文件")
    if any(not all(math.isfinite(v) for v in p) for p in wps_world):
        raise ValueError("航点含非法数值（NaN/Inf）")
    if wp_lines is not None and len(wp_lines) != n:
        raise ValueError(f"wp_lines 数 {len(wp_lines)} 与航点数 {n} 不一致")
    adapter = load_adapter()
    obbs = adapter.load_obbs(str(meta_path), (0.0, 0.0, 0.0)) if meta_path else []

    if n == 1:
        ok, nden, res, why = segment_fit(adapter, wps_world, tuple(first_spawn))
        if not ok:
            raise ValueError(f"单航点航线单段也不可行:{why}")
        p = wps_world[0]
        return [RouteSegment(index=1, spawn=tuple(first_spawn), wps=wps_world,
                             lines=[wp_lines[0] if wp_lines else _fmt_wp(p)],
                             densified=nden, res=res,
                             length_m=round(math.dist(first_spawn, p), 1),
                             est_s=round(math.dist(first_spawn, p) / max(speed_default, 0.1) + 60.0, 1))]

    orig = set(range(n - 1))
    segs = _plan(wps_world, first_spawn, obbs, wp_lines or [], speed_default, adapter, orig)
    if segs is not None:
        return segs
    nodes, node_lines = _augment(wps_world, wp_lines)
    if len(nodes) > MAX_NODES:
        raise ValueError(f"合成衔接后节点 {len(nodes)} 超上限 {MAX_NODES}，航线过长")
    segs = _plan(nodes, first_spawn, obbs, node_lines, speed_default, adapter, None)
    if segs is None:
        raise ValueError(
            "无法分段接力：合成衔接点（间距 ≤120m）后仍无可行切分。常见原因："
            f"落地点全被楼体足迹（外扩 {1 + GROUND_MARGIN}m）占据、进场段超包络帽——"
            "请调整出生侧或把贴楼段改道/升高后重试")
    return segs
