"""票62：全局路由器——穿大障碍的段自动插入绕障/越顶航点序列（纯后端零 C++）。

用户口径（2026-09-26）：航线可有多个航点；航点间存在大范围障碍的段自动生成
绕障/越顶航点序列，不穿障的段保持直连——路由器的作用对象是「段」，逐段独立，
用户巡检航点语义全部保留。拍板（2026-09-27）：入口=编辑器「自动绕障」按钮，
本模块只算不落盘（预览），保存门 validate_m2b_capacity 语义零改动——生成线
整线自检零穿障（含循环回程弦），「编辑航线=实飞」纪律不动。

搜索空间=2.5D（方案要点定案）：障碍代理=棱柱 OBB（meta.json physics，票60①
同源 load_obbs，含 COLLISION_MARGIN 外扩）+平面地面；候选=绕行（u/n 两轴各
± 侧切角，共 4）+越顶（roof+余量）两档，逐候选用 seg_hits_obb 局部验真、对全
障碍集终验（防绕开 A 撞 B）、按代价最短选（prefer 可强制 detour/over，无验证
候选回退最短并记 notes）；验收②「两解都能生成并可比较代价」由 solutions 承载。
数学与适配器 m2b_make_route_params 单一真相源（直接 import，与保存门同源）。

循环任务回程弦（票66-B 同口径）：末航点→spawn 直弦切楼、且航线非接力（接力
单程交棒不飞回程，保存门豁免同款）时，在末尾补绕航点使「新末点→spawn」全清——
保存门回程弦检查据此放行；接力航线不碰回程（不越权改线）。

spawn 进场段（spawn→WP1，编辑器不绘制）切楼时插「出生点上空衔接点」——
waypoints.py::_entry_hint 同解（z 档同源 ENTRY_Z_CANDIDATES；验证通过中取
added_m 最小=最低全清档）。航点本体落在障碍膨胀层内=插点无解，如实报不可修
（保存门同样会拒，不静默放行）。

运行时局部避障（7.5m 视界）与飞行中对大楼级障碍全局重路由的边界（方案要点 7
★澄清）不变：本模块只在编辑期由用户显式触发，起飞前仍过容量/安全闸。
"""
import json
import math
from dataclasses import dataclass
from pathlib import Path

from app.core.config import get_settings
from app.services.route_segments import load_adapter

DETOUR_PAD = 1.0   # 绕行点离膨胀盒面的额外余量（叠加 COLLISION_MARGIN，计 2m 离墙）
OVER_PAD = 4.0     # 越顶巡航高度在膨胀盒顶 z1（roof+1）之上的余量（计 5m 越顶）
BACKOFF_M = 2.0    # 越顶起止点相对足迹入/出界的水平回退量（m）
MAX_ITER = 12      # 插点重检迭代上限（逐段修复，正常 ≤ 穿障段数+1）
MIN_SEP_COINCIDE = 3.0  # 插入点与既有航点的最小间距（m）——更近=视觉重叠,择优降级+终态去重
DEGEN_PAIR_SEP = 2.0    # 候选双点近合阈值（m）——更近=退化为单点
# 进场衔接点候选档（waypoints._entry_hint 同源，防两处字面量漂移）
ENTRY_Z_CANDIDATES = (30.0, 35.0, 45.0, 60.0)


def scene_flight_context(scene: str | None):
    """场景 → (spawn_enu, meta_path, indoor)；走廊/资产缺失 → (None, meta|None, False)。

    保存门 validate_m2b_capacity 与本模块同一解析（单一真相，防第三份复刻漂移）。"""
    if not scene or "/" in scene or "\\" in scene:
        return None, None, False
    scene_dir = Path(get_settings().project_root_win) / "assets" / "scenes" / scene
    meta = scene_dir / "meta.json"
    meta_path = meta if meta.is_file() else None
    try:
        plan = json.loads((scene_dir / "flight_plan.json").read_text(encoding="utf-8"))
        return (tuple(float(v) for v in plan["spawn_enu"]), meta_path,
                plan.get("ring_kind") == "indoor")
    except (OSError, ValueError, TypeError, KeyError):
        return None, meta_path, False


def resolve_scene_spawn(scene: str | None):
    return scene_flight_context(scene)[0]


def scene_meta_path(scene: str | None):
    return scene_flight_context(scene)[1]


@dataclass
class _Candidate:
    kind: str  # 'detour' | 'over' | 'entry'
    added_m: float
    points: list[tuple[float, float, float]]  # 世界系插入点（按插入序）


_MOD = load_adapter()


def _to_planner(w, spawn):
    """世界系 → planner 帧（ENU−spawn 含 z；与适配器/保存门同一平移）。"""
    return (w[0] - spawn[0], w[1] - spawn[1], w[2] - spawn[2])


def _planner_pts(work, spawn):
    """折线 [spawn]+work 的 planner 帧点列（spawn=帧原点；obstacle_problems 同口径）。"""
    return [(0.0, 0.0, 0.0)] + [_to_planner(w, spawn) for w in work]


def _local(pt, obb):
    ca, sa = math.cos(obb["yaw"]), math.sin(obb["yaw"])
    dx, dy = pt[0] - obb["x"], pt[1] - obb["y"]
    return (ca * dx + sa * dy, -sa * dx + ca * dy)


def _world_from_local(u, n, z_planner, obb, spawn):
    ca, sa = math.cos(obb["yaw"]), math.sin(obb["yaw"])
    return (
        obb["x"] + ca * u - sa * n + spawn[0],
        obb["y"] + sa * u + ca * n + spawn[1],
        z_planner + spawn[2],
    )


def _footprint_interval(a_loc, b_loc, obb):
    """局部 2D（u,n）slab：线段在膨胀足迹内的参数区间 [t0,t1]；不相交=None。"""
    lo_t, hi_t = 0.0, 1.0
    for a, b, lo, hi in ((a_loc[0], b_loc[0], -obb["hu"], obb["hu"]),
                         (a_loc[1], b_loc[1], -obb["hn"], obb["hn"])):
        d = b - a
        if abs(d) < 1e-9:
            if a < lo or a > hi:
                return None
            continue
        ta, tb = (lo - a) / d, (hi - a) / d
        if ta > tb:
            ta, tb = tb, ta
        lo_t, hi_t = max(lo_t, ta), min(hi_t, tb)
        if lo_t > hi_t:
            return None
    return lo_t, hi_t


def _seg_clean(a, b, obbs):
    return not any(_MOD.seg_hits_obb(a, b, o) for o in obbs)


def _scan(work, spawn, obbs, check_return):
    """穿障段扫描（折线 [spawn]+work,planner 帧）。

    check_return=True 时附加循环回程弦（末航点→spawn）为虚段,i=len(work) 标记
    （票66-B 口径：FSM 末点循环重启弦=末航点→spawn）。返回 [(i, 命中OBB列表)]。"""
    pts = _planner_pts(work, spawn)
    hits = []
    for i in range(len(pts) - 1):
        hit = [o for o in obbs if _MOD.seg_hits_obb(pts[i], pts[i + 1], o)]
        if hit:
            hits.append((i, hit))
    if check_return:
        hit = [o for o in obbs if _MOD.seg_hits_obb(pts[-1], (0.0, 0.0, 0.0), o)]
        if hit:
            hits.append((len(work), hit))
    return hits


def _added_m(a, b, mid_pts):
    seq = [a, *mid_pts, b]
    return sum(math.dist(seq[k], seq[k + 1]) for k in range(len(seq) - 1)) - math.dist(a, b)


def _z_ok(z_world, spawn):
    return (z_world - spawn[2]) >= _MOD.Z_FLOOR - 1e-6


def _candidates_entry(wp0, spawn, obbs):
    """spawn→WP1 进场段：出生点上空衔接点（_entry_hint 同解,z 档同源逐级验证）。"""
    out = []
    origin_pl = (0.0, 0.0, 0.0)
    w_pl = _to_planner(wp0, spawn)
    for z in dict.fromkeys([float(wp0[2]), *ENTRY_Z_CANDIDATES]):
        if not _z_ok(z, spawn):
            continue
        entry = (float(spawn[0]), float(spawn[1]), float(z))
        e_pl = (0.0, 0.0, z - spawn[2])
        if _seg_clean(e_pl, w_pl, obbs):  # spawn→entry 竖直爬升在出生点上空,必自由
            out.append(_Candidate("entry", _added_m(origin_pl, w_pl, [e_pl]), [entry]))
    return out


def _candidates_side_over(a_pl, b_pl, hit_obbs, spawn):
    """段穿障候选：4 个绕行侧切 + 每障碍 1 个越顶。

    这里只做构造性单障碍验真（能生成的都给出来,供 solutions 代价比较）;
    对全障碍集的终验在 plan_route 里统一 _poly_clean（防绕开 A 撞 B）。"""
    out = []
    for obb in hit_obbs:
        a_loc, b_loc = _local(a_pl, obb), _local(b_pl, obb)
        # 绕行：u/n 两轴各 ± 侧——在面外 (半宽+PAD) 处放两个切角点,z 继承端点
        for axis, half in (("u", obb["hu"]), ("n", obb["hn"])):
            k = 0 if axis == "u" else 1
            for sign in (1.0, -1.0):
                off = sign * (half + DETOUR_PAD)
                p1_loc, p2_loc = list(a_loc[:2]), list(b_loc[:2])
                p1_loc[k] = off
                p2_loc[k] = off
                p1 = _world_from_local(p1_loc[0], p1_loc[1], a_pl[2], obb, spawn)
                p2 = _world_from_local(p2_loc[0], p2_loc[1], b_pl[2], obb, spawn)
                if not (_z_ok(p1[2], spawn) and _z_ok(p2[2], spawn)):
                    continue
                p1_pl, p2_pl = _to_planner(p1, spawn), _to_planner(p2, spawn)
                if (_seg_clean(a_pl, p1_pl, [obb]) and _seg_clean(p1_pl, p2_pl, [obb])
                        and _seg_clean(p2_pl, b_pl, [obb])):
                    pts, mids = [p1, p2], [p1_pl, p2_pl]
                elif _seg_clean(a_pl, p2_pl, [obb]) and _seg_clean(p2_pl, b_pl, [obb]):
                    pts, mids = [p2], [p2_pl]  # a→p2→b 全清:只需 b 侧角(端点已在面外)
                elif _seg_clean(a_pl, p1_pl, [obb]) and _seg_clean(p1_pl, b_pl, [obb]):
                    pts, mids = [p1], [p1_pl]  # a→p1→b 全清:只需 a 侧角
                else:
                    continue
                out.append(_Candidate("detour", _added_m(a_pl, b_pl, mids), pts))
        # 越顶：足迹入/出界外退 BACKOFF_M 处爬到 z1+OVER_PAD 巡航
        fp = _footprint_interval(a_loc, b_loc, obb)
        if fp is None:
            continue
        t0, t1 = fp
        seg_len = math.dist(a_pl, b_pl)
        dt = min(BACKOFF_M / max(seg_len, 1e-9), 0.25)
        ta, tb = max(0.0, t0 - dt), min(1.0, t1 + dt)
        z_over = obb["z1"] + OVER_PAD
        c1_loc = (a_loc[0] + (b_loc[0] - a_loc[0]) * ta,
                  a_loc[1] + (b_loc[1] - a_loc[1]) * ta)
        c2_loc = (a_loc[0] + (b_loc[0] - a_loc[0]) * tb,
                  a_loc[1] + (b_loc[1] - a_loc[1]) * tb)
        c1 = _world_from_local(c1_loc[0], c1_loc[1], z_over, obb, spawn)
        c2 = _world_from_local(c2_loc[0], c2_loc[1], z_over, obb, spawn)
        c1_pl, c2_pl = _to_planner(c1, spawn), _to_planner(c2, spawn)
        if (_seg_clean(a_pl, c1_pl, [obb]) and _seg_clean(c1_pl, c2_pl, [obb])
                and _seg_clean(c2_pl, b_pl, [obb])):
            out.append(_Candidate("over", _added_m(a_pl, b_pl, [c1_pl, c2_pl]), [c1, c2]))
        elif math.dist(c1_pl, c2_pl) < DEGEN_PAIR_SEP:
            # 起止近合(短切角):收敛为单顶点
            if _seg_clean(a_pl, c1_pl, [obb]) and _seg_clean(c1_pl, b_pl, [obb]):
                out.append(_Candidate("over", _added_m(a_pl, b_pl, [c1_pl]), [c1]))
    return out


def _poly_clean(a_pl, b_pl, cand, spawn, obbs):
    pts = [a_pl] + [_to_planner(p, spawn) for p in cand.points] + [b_pl]
    return all(_seg_clean(pts[k], pts[k + 1], obbs) for k in range(len(pts) - 1))


def plan_route(raw_wps, spawn_enu, meta_path, prefer="short"):
    """航线×障碍自动补段。入参：原始航点（世界系）、spawn_enu（世界系）、场景
    meta.json 路径（None=无障碍代理,原样返回）。返回报告 dict：

    ok / wps_out（用户点逐字节保真+插入点只增不改）/ inserted（最终输出序号+
    kind+原始段号+段名）/ problems_before / problems_after / solutions（每段全部
    验证候选,含未选,代价可比较）/ chosen（最后一次落位;全程记录见 solutions）/
    reasons（不可修原因）/ notes（prefer 回退等非致命提示）。"""
    empty = {
        "ok": True, "wps_out": [tuple(w) for w in raw_wps], "inserted": [],
        "problems_before": [], "problems_after": [], "solutions": [], "chosen": None,
        "reasons": [], "notes": [],
    }
    if meta_path is None or not Path(meta_path).is_file() or not raw_wps:
        return empty
    spawn = tuple(float(v) for v in spawn_enu)
    obbs = _MOD.load_obbs(str(meta_path), spawn)
    if not obbs:
        # 票98 修复③ 排查(2026-10-05):摄影测量地形场景(kannonzaki)无建筑障碍代理,
        # 旧「静默 ok」让前端兜底成「无需绕障（零穿障）」——谎报。如实声明校验盲区:
        # 本模块只见 meta.json 建筑代理,地形/隧道碰撞(SDF 凸包)不在其内(票98 纪要)。
        return {**empty, "wps_out": [tuple(w) for w in raw_wps],
                "notes": ["场景无建筑障碍代理（meta.json 无 physics.obstacles，地形/摄影测量"
                          "场景常态）：本检查只覆盖建筑代理，隧道/地形碰撞网格不在校验范围内，"
                          "请以实飞与 3D 预览碰撞层为准"]}

    work = [tuple(float(v) for v in w) for w in raw_wps]
    # 循环回程弦是否要查（票66-B 同口径：接力单程交棒不飞回程,豁免）
    check_return = True
    try:
        from app.services.route_segments import segment_route
        check_return = len(segment_route(work, spawn, str(meta_path))) <= 1
    except ValueError:
        check_return = True  # 分段不可行=非接力口径,回程弦照查（与保存门一致）
    problems_before = _MOD.obstacle_problems(work, spawn, str(meta_path))
    # problems_before 只覆盖画出的段;循环回程弦由 _scan 虚段承载——两者皆空才无需补段
    if not problems_before and not _scan(work, spawn, obbs, check_return):
        return {**empty, "wps_out": work, "problems_before": []}

    # 航点本体在膨胀层内=插点无解（保存门同样会拒）,先查先报
    reasons = []
    for idx, w in enumerate(work):
        w_pl = _to_planner(w, spawn)
        if any(_MOD.seg_hits_obb(w_pl, w_pl, o) for o in obbs):
            reasons.append(f"WP{idx + 1} 位于障碍膨胀层内（外扩 {_MOD.COLLISION_MARGIN}m），"
                           "插点无解，请手动移动该航点")
    if reasons:
        return {**empty, "wps_out": work, "ok": False, "reasons": reasons,
                "problems_before": problems_before}

    solutions: list[dict] = []
    chosen_last = None
    notes: list[str] = []
    marks: list[dict | None] = [None] * len(work)  # 与 work 严格平行;用户点=None
    # 与 work 平行的原始序号（用户点=原下标,插入点=None）——段号/点名按用户原始航线计
    orig: list[int | None] = list(range(len(work)))

    def _wp_name(j: int) -> str:
        if j < 0:
            return "spawn"
        o = orig[j]
        return f"WP{o + 1}" if o is not None else "插入点"

    def _seg_label(i: int, is_return: bool) -> str:
        if is_return:
            return f"{_wp_name(len(work) - 1)}→spawn（回程弦）"
        return f"{_wp_name(i - 1)}→{_wp_name(i)}"

    def _orig_seg_no(i: int, is_return: bool) -> int:
        # 原始航线段号（1-based,含 spawn 进场段）;端点为插入点时退化为当前段号
        if is_return:
            return sum(1 for o in orig if o is not None) + 1
        a_orig = orig[i - 1] if i >= 1 else None
        return (a_orig + 2) if a_orig is not None else i + 1

    for _ in range(MAX_ITER):
        hits = _scan(work, spawn, obbs, check_return)
        if not hits:
            break
        seg_i, hit_obbs = hits[0]
        is_return = seg_i == len(work)  # 虚段：末航点→spawn
        pts_pl = _planner_pts(work, spawn)
        a_pl = pts_pl[seg_i]
        b_pl = (0.0, 0.0, 0.0) if is_return else pts_pl[seg_i + 1]
        cands = (_candidates_entry(work[0], spawn, obbs)
                 if seg_i == 0 and not is_return
                 else _candidates_side_over(a_pl, b_pl, hit_obbs, spawn))
        # 全障碍集终验（候选构造只对命中障碍验真;防绕开 A 撞 B/撞其他段）
        verified = [c for c in cands if _poly_clean(a_pl, b_pl, c, spawn, obbs)]
        if not verified:
            reasons.append(f"{_seg_label(seg_i, is_return)}段无法自动绕障：所有候选"
                           "（绕行×4/越顶）验证仍穿障或低于安全高度，请手动改道/加角点")
            break
        pool = verified
        if prefer in ("detour", "over"):
            forced = [c for c in verified if c.kind == prefer]
            if forced:
                pool = forced
            else:
                notes.append(f"{_seg_label(seg_i, is_return)}：prefer={prefer} 无验证候选，"
                             "回退最短解")
        def _rank(c):
            # 重叠优先降级(插入点与既有航点 <MIN_SEP_COINCIDE=视觉重叠,用户实测反馈);
            # 其次代价最短;同代价取最少点(方案要点「插入最少必要航点」)
            coinc = any(math.dist(pt, w) < MIN_SEP_COINCIDE for pt in c.points for w in work)
            return (1 if coinc else 0, c.added_m, len(c.points),
                    0 if c.kind != "over" else 1)

        best = min(pool, key=_rank)
        seg_no = _orig_seg_no(seg_i, is_return)
        seg_name = _seg_label(seg_i, is_return)
        for c in sorted(verified, key=_rank):
            solutions.append({"seg": seg_no, "seg_name": seg_name, "kind": c.kind,
                              "added_m": round(c.added_m, 1), "chosen": c is best})
        # 落位：段0=插在 WP1 前；回程虚段=接在末尾；普通段 i=插在 work[i-1]/work[i] 间。
        # marks/orig 与 work 平行记录,插入点元数据带原始段号（防早插序号漂移）。
        if seg_i == 0 and not is_return:
            work.insert(0, best.points[0])
            marks.insert(0, {"kind": "entry", "seg": 1, "seg_name": "spawn→WP1"})
            orig.insert(0, None)
        elif is_return:
            work.extend(best.points)
            marks.extend({"kind": best.kind, "seg": seg_no, "seg_name": seg_name}
                         for _ in best.points)
            orig.extend([None] * len(best.points))
        else:
            work[seg_i:seg_i] = best.points
            marks[seg_i:seg_i] = [{"kind": best.kind, "seg": seg_no, "seg_name": seg_name}
                                  for _ in best.points]
            orig[seg_i:seg_i] = [None] * len(best.points)
        chosen_last = {"seg": seg_no, "seg_name": seg_name, "kind": best.kind,
                       "added_m": round(best.added_m, 1)}
    residual = _scan(work, spawn, obbs, check_return)
    # 终态去重：插入点与任意航点近合(<MIN_SEP_COINCIDE)时尝试删除,删后全量重扫
    # (含回程弦)仍零命中才落删——视觉重叠的多余航点(用户实测反馈)在此收敛;
    # 删不得的(如往返航线回程必须再次穿越同一闸口)如实保留。
    dedup_removed = 0
    i = 0
    while i < len(work):
        if marks[i] is None or not any(
                j != i and math.dist(work[i], work[j]) < MIN_SEP_COINCIDE
                for j in range(len(work))):
            i += 1
            continue
        cand = work[:i] + work[i + 1:]
        if not _scan(cand, spawn, obbs, check_return):
            work.pop(i)
            marks.pop(i)
            dedup_removed += 1
        else:
            i += 1
    if dedup_removed:
        notes.append(f"去重移除 {dedup_removed} 个近合插入点（删后整线重扫仍零穿障）")
    problems_after = _MOD.obstacle_problems(work, spawn, str(meta_path))
    inserted = [{"index": i, **m} for i, m in enumerate(marks) if m]
    if problems_after:
        reasons.append(f"仍有穿障段：{';'.join(problems_after)}")
    if residual:
        reasons.append("仍有未消除的穿障/回程弦命中（迭代上限），请手动改道")
    return {
        "ok": not problems_after and not reasons,
        "wps_out": work,
        "inserted": inserted,
        "problems_before": problems_before,
        "problems_after": problems_after,
        "solutions": solutions,
        "chosen": chosen_last,
        "reasons": reasons,
        "notes": notes,
    }
