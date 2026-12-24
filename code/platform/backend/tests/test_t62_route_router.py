"""票62：全局路由器——穿大障碍的段自动插入绕障/越顶航点序列（纯后端零 C++）。

用户问题（2026-09-26）：「航点间存在大范围障碍的段,自动生成绕障/越顶航点序列,
不穿障的段保持直连」。作用对象=段,逐段独立;用户巡检航点语义全部保留。
拍板（2026-09-27）：入口=编辑器「自动绕障」按钮,后端预览接口只算不落盘,
保存门语义零改动。数学与适配器 m2b_make_route_params 单一真相源
（load_obbs/seg_hits_obb/obstacle_problems/COLLISION_MARGIN 直接复用）,
生成整线重跑 obstacle_problems=零穿障保证。
"""
import importlib.util
import json
import math
from pathlib import Path

import pytest

from app.services.route_router import plan_route, resolve_scene_spawn
from app.services.waypoints import Waypoint, WaypointsFile, validate_m2b_capacity

ROOT = Path(__file__).resolve().parents[4]  # repo 根（tests 在 code/platform/backend/tests）
ASSETS = ROOT / "assets"
ADAPTER = ROOT / "code/platform/backend/app/runners/assets/m2b_make_route_params.py"
SCENE = "mill19_building"
META = ASSETS / "scenes" / SCENE / "meta.json"
SPAWN = tuple(resolve_scene_spawn(SCENE))


def _load_adapter():
    spec = importlib.util.spec_from_file_location("m2b_make_route_params", ADAPTER)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


MOD = _load_adapter()
OBB = MOD.load_obbs(str(META), SPAWN)[0]  # planner 帧（已含 COLLISION_MARGIN 外扩）


def _to_world(u, n, z):
    """OBB 局部系 (u,n,z) → 世界系 ENU（load_obbs 变换的逆；yaw 镜像同源）。"""
    ca, sa = math.cos(OBB["yaw"]), math.sin(OBB["yaw"])
    return (
        OBB["x"] + ca * u - sa * n + SPAWN[0],
        OBB["y"] + sa * u + ca * n + SPAWN[1],
        float(z),
    )


def _wf(scene, wps, name="t"):
    wf = WaypointsFile(name=name, scene=scene)
    wf.wps = [Waypoint(x=x, y=y, z=z, hold=0) for x, y, z in wps]
    return wf


def _seg_crosses(a, b):
    return any(MOD.seg_hits_obb(a, b, obb) for obb in [OBB])


# ---------- 候选几何 sanity（测试几何本身与适配器同一数学对质） ----------

def test_test_geometry_long_axis_crossing_hits():
    """z=20 横穿楼体中段（u 轴向）必命中——构造合法性的 sanity。"""
    a, b = _to_world(-250, 0, 20), _to_world(250, 0, 20)
    assert _seg_crosses(
        (a[0] - SPAWN[0], a[1] - SPAWN[1], a[2] - SPAWN[2]),
        (b[0] - SPAWN[0], b[1] - SPAWN[1], b[2] - SPAWN[2]),
    )


def test_test_geometry_short_axis_face_crossing_hits():
    """贴近 n 面的短轴向穿越（|u|<hu 内、n 从面外到面外）必命中。"""
    a, b = _to_world(0, 40, 20), _to_world(0, -40, 20)
    assert _seg_crosses(
        (a[0] - SPAWN[0], a[1] - SPAWN[1], a[2] - SPAWN[2]),
        (b[0] - SPAWN[0], b[1] - SPAWN[1], b[2] - SPAWN[2]),
    )


# ---------- 核心：plan_route ----------

def test_no_meta_noop():
    """无障碍代理（走廊/meta 缺失）→ 原样返回,零插入。"""
    wps = [(0.0, 10.0, 30.0), (50.0, 10.0, 30.0)]
    r = plan_route(wps, SPAWN, None)
    assert r["ok"] and r["inserted"] == [] and r["wps_out"] == wps


def test_clean_route_unchanged():
    """零穿障航线 → 逐字节不变（用户语义不动）。"""
    wps = [
        _to_world(0, 120, 40),
        _to_world(100, 120, 40),
        _to_world(200, 120, 40),
    ]
    r = plan_route(wps, SPAWN, str(META))
    assert r["ok"] and r["inserted"] == []
    assert r["wps_out"] == wps  # 用户点逐字节保真（全精度原样）
    assert r["problems_before"] == [] and r["problems_after"] == []


def test_long_axis_crossing_fixed_zero_crossing():
    """z=20 横穿楼体中段 → 插点后整线零穿障,用户航点保序保值。"""
    a, b = _to_world(-250, 0, 20), _to_world(250, 0, 20)
    wps = [a, b]
    r = plan_route(wps, SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    assert len(r["inserted"]) >= 2
    assert r["problems_after"] == []
    # 用户原航点仍在输出里、保序保值（插入点只增不改）
    kept = [p for i, p in enumerate(r["wps_out"]) if i not in {d["index"] for d in r["inserted"]}]
    assert kept == wps  # 用户点保序保值（全精度）


def test_detour_and_over_comparable_short_axis():
    """贴楼端的短轴穿越：绕行/越顶两解都能生成且代价可比较（验收②）;近端小绕行更省。

    几何：u=190（贴 hu=194.67 内侧）纵穿 n 带——u 面侧切只需探出 5.7m（代价 ≈11m）,
    越顶要爬 12.3m×2（≈25m）,中段绕行则要绕 390m（另见 test_prefer_over_long_axis）。
    末点在楼南侧 → 回程弦也切楼（票66-B）,一并被路由器修复（segregated 断言）。"""
    a, b = _to_world(190, 40, 20), _to_world(190, -40, 20)
    r = plan_route([a, b], SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    seg2 = [s for s in r["solutions"] if s["seg"] == 2]  # 画出的穿越段(WP1→WP2)
    kinds = {s["kind"] for s in seg2}
    assert {"detour", "over"} <= kinds, r["solutions"]
    by_kind: dict = {}
    for sol in seg2:
        by_kind[sol["kind"]] = min(by_kind.get(sol["kind"], float("inf")), sol["added_m"])
    assert by_kind["detour"] < by_kind["over"]
    # 回程弦（末点南侧→spawn）也被修复,且是最后一次落位
    ret = [d for d in r["inserted"] if "回程" in d.get("seg_name", "")]
    assert ret and r["chosen"]["seg_name"].endswith("回程弦）")
    # prefer=over 强制走越顶档,仍然零穿障
    r_over = plan_route([a, b], SPAWN, str(META), prefer="over")
    assert r_over["ok"] and r_over["chosen"]["kind"] == "over"
    assert r_over["problems_after"] == []


def test_return_chord_only_crossing_fixed():
    """画出的段（除进场）全清、仅回程弦切楼 → 末尾补绕航点,problems_before 可为空。"""
    w1, w2 = _to_world(0, -80, 20), _to_world(0, -50, 20)
    r = plan_route([w1, w2], SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    assert r["problems_after"] == []
    ret = [d for d in r["inserted"] if "回程" in d.get("seg_name", "")]
    assert ret, r["inserted"]
    # 回程修复点占据输出末尾（新末点→spawn 全清）
    assert ret[0]["index"] + len(ret) == len(r["wps_out"])
    wf = _wf(SCENE, r["wps_out"])
    validate_m2b_capacity(wf)  # 不抛=保存门（含回程弦检查）放行


def test_prefer_over_long_axis():
    """中段横穿（绕行≈400m）→ 缺省取最短=越顶。"""
    a, b = _to_world(-250, 0, 20), _to_world(250, 0, 20)
    r = plan_route([a, b], SPAWN, str(META))
    assert r["ok"] and r["chosen"]["kind"] == "over"
    assert r["problems_after"] == []


def test_entry_segment_crossing_fixed():
    """spawn→WP1 进场段切楼（编辑器不绘制段）→ 插出生点上空衔接点（_entry_hint 同解）。"""
    wp1 = _to_world(0, -80, 25)
    r = plan_route([wp1], SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    assert r["inserted"][0]["kind"] == "entry"
    assert r["inserted"][0]["index"] == 0
    # 衔接点在出生点正上（xy 同 spawn）,z 取自验证通过的候选
    ins = r["wps_out"][0]
    assert abs(ins[0] - SPAWN[0]) < 1e-6 and abs(ins[1] - SPAWN[1]) < 1e-6
    assert ins[2] >= MOD.Z_FLOOR
    assert r["problems_after"] == []


def test_endpoint_inside_obstacle_unfixable():
    """航点本体在膨胀层内 → 插点无解,如实报不可修（保存门同样会拒）。"""
    inside = _to_world(0, 0, 20)
    r = plan_route([_to_world(0, 120, 40), inside], SPAWN, str(META))
    assert not r["ok"]
    assert any("膨胀层" in s or "障碍内" in s for s in r["reasons"])


def test_idempotent():
    """对已清航线再跑路由 → 零插入（幂等）。"""
    a, b = _to_world(-250, 0, 20), _to_world(250, 0, 20)
    once = plan_route([a, b], SPAWN, str(META))
    assert once["ok"]
    twice = plan_route(once["wps_out"], SPAWN, str(META))
    assert twice["ok"] and twice["inserted"] == []
    assert twice["wps_out"] == once["wps_out"]


def test_multi_segment_crossing_all_fixed():
    """两段各自穿障（进场段+W1→W2）→ 逐段独立补点,整线零穿障。"""
    w1 = _to_world(0, -80, 20)
    w2 = _to_world(0, 80, 20)
    r = plan_route([w1, w2], SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    assert r["problems_after"] == []
    kinds = {d["kind"] for d in r["inserted"]}
    assert "entry" in kinds  # 进场段被补
    assert len(r["inserted"]) >= 3


def test_routed_roundtrip_passes_capacity_gate():
    """路由结果过保存门（validate_m2b_capacity）——出生侧往返航线（回程弦干净）。"""
    # W1 楼南侧低空、W2 楼北侧同侧返回点：spawn→W1 进场切楼由路由治愈;
    # W1→W2 中段横穿由路由治愈;末点→spawn 回程弦在北侧外部,不切楼。
    w1 = _to_world(0, -80, 20)
    w2 = _to_world(0, 80, 30)
    r = plan_route([w1, w2], SPAWN, str(META))
    assert r["ok"], r.get("reasons")
    wf = _wf(SCENE, r["wps_out"])
    validate_m2b_capacity(wf)  # 不抛=过闸


# ---------- API（catalog 端点,直调 async 函数,与 test_agent 同风格） ----------

def _route_text(wps, scene=SCENE):
    lines = ["# 平台航线编辑器 · t62"]
    if scene is not None:
        lines.append(f"# SCENE {scene}")
    lines += ["ORIGIN 30.0 114.0 50.0", "TAKEOFF_ALT 27", "SPEED_DEFAULT 8"]
    for x, y, z in wps:
        lines.append(f"WP {x:.2f} {y:.2f} {z:.2f} 0 8 1")
    return "\n".join(lines) + "\n"


async def test_api_auto_detour_applies():
    from app.api.waypoints import AutoDetourBody, auto_detour_waypoints

    a, b = _to_world(-250, 0, 20), _to_world(250, 0, 20)
    res = await auto_detour_waypoints(AutoDetourBody(text=_route_text([a, b])))
    assert res["ok"] and res["applied"]
    assert len(res["inserted"]) >= 2 and res["problems_after"] == []
    assert res["capacity"]["ok"], res["capacity"]
    # 结果文本可被解析器接受且 WP 行数=原始+插入
    n_wp = sum(1 for ln in res["text"].splitlines() if ln.split()[:1] == ["WP"])
    assert n_wp == 2 + len(res["inserted"])


async def test_api_auto_detour_noop_corridor():
    from app.api.waypoints import AutoDetourBody, auto_detour_waypoints

    text = _route_text([(0.0, 10.0, 30.0), (50.0, 10.0, 30.0)], scene=None)
    res = await auto_detour_waypoints(AutoDetourBody(text=text))
    assert res["ok"] and not res["applied"] and "走廊" in res["note"]


async def test_api_auto_detour_bad_text_422():
    from app.api.waypoints import AutoDetourBody, auto_detour_waypoints
    from fastapi import HTTPException

    with pytest.raises(HTTPException) as ei:
        await auto_detour_waypoints(AutoDetourBody(text="WP 1 2"))
    assert ei.value.status_code == 422


# ---------- 前端接线（源一致性,无前端测试框架;票66/68 同款） ----------

def test_t62_wiring():
    fe = ROOT / "code/platform/frontend/src"
    # 项6/S4 分域后 auto-detour 接线实态在 domains/waypoints.ts(client.ts 只剩聚合出口)
    client = (fe / "api" / "domains" / "waypoints.ts").read_text(encoding="utf-8")
    assert "autoDetourRoute" in client and "/api/waypoints/auto-detour" in client
    view = (fe / "views" / "RouteEditorView.vue").read_text(encoding="utf-8")
    assert "自动绕障" in view, "编辑器工具栏缺「自动绕障」按钮"
    assert "autoDetourRoute" in view, "按钮未接 api.autoDetourRoute"
    assert "auto" in view and "WP_COLOR_AUTO" in view, "插入点 auto 标记/高亮色缺失"
    assert "restoreAuto" in view, "缺「还原」入口（插入点可撤销）"
