"""票60：航线×障碍前置校验（线段×OBB）+ failsafe trace 冻结标记解析。

背景实锤（mill19-test-circle 事故）：spawn→wp1 段横穿楼体代理，编辑器/适配器均无
航线×障碍校验 → 撞墙→罗盘失效→failsafe 盲降→EKF 发散，链路不感知任务误标 done。
校验数学单一真相源 = m2b_make_route_params（后端 validate_m2b_capacity 直接 import）。
"""
import importlib.util
import json
import math
import sys
from pathlib import Path

import pytest

from app.services.waypoints import Waypoint, WaypointsFile, validate_m2b_capacity

ROOT = Path(__file__).resolve().parents[4]  # repo 根（tests 在 code/platform/backend/tests）
ASSETS = ROOT / "assets"
ADAPTER = ROOT / "code/platform/backend/app/runners/assets/m2b_make_route_params.py"
# mill19 flight_plan/meta 现读(与 runner M2B_SPAWN 同源;票56 帧修复后动态取,防 OBB/帧再漂时测试僵死)
_M19_META = json.loads((ASSETS / "scenes" / "mill19_building" / "meta.json").read_text(encoding="utf-8"))
_M19_OBB = _M19_META["physics"]["obb"]  # 真帧 OBB(票56 解析修复后)
SPAWN = tuple(
    json.loads((ASSETS / "scenes" / "mill19_building" / "flight_plan.json").read_text(encoding="utf-8"))["spawn_enu"]
)


def _load_adapter():
    spec = importlib.util.spec_from_file_location("m2b_make_route_params", ADAPTER)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_mavsdk_io():
    p = ROOT / "code/m2b/mavsdk_io.py"
    # 票71:mavsdk_io 新增同目录 attitude_watchdog 兄弟导入,加载器补脚本目录
    sys.path.insert(0, str(ROOT / "code/m2b"))
    try:
        spec = importlib.util.spec_from_file_location("mavsdk_io_t60", p)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.path.pop(0)
    return mod


def _wf(scene, wps, name="t"):
    wf = WaypointsFile(name=name, scene=scene)
    wf.wps = [Waypoint(x=x, y=y, z=z, hold=0) for x, y, z in wps]
    return wf


def _parse_route(name):
    wps = []
    for ln in (ASSETS / "waypoints" / f"{name}.waypoints").read_text(encoding="utf-8").splitlines():
        ln = ln.strip()
        if ln and not ln.startswith("#") and ln.split()[0] == "WP":
            p = ln.split()
            wps.append((float(p[1]), float(p[2]), float(p[3])))
    return wps


# ---------- 几何：三维线段×OBB slab ----------

def test_seg_obb_geometry_axis_aligned():
    mod = _load_adapter()
    obb = {"x": 0.0, "y": 0.0, "yaw": 0.0, "hu": 10.0, "hn": 5.0,
           "z0": -1.0, "z1": 27.0}
    assert mod.seg_hits_obb((0.0, 0.0, 10.0), (0.0, 0.0, 10.0), obb)  # 端点在盒内
    assert mod.seg_hits_obb((-20.0, 0.0, 10.0), (20.0, 0.0, 10.0), obb)  # 横穿
    assert not mod.seg_hits_obb((-20.0, 0.0, 40.0), (20.0, 0.0, 40.0), obb)  # 越顶放行
    assert not mod.seg_hits_obb((-20.0, 6.0, 10.0), (20.0, 6.0, 10.0), obb)  # 侧向近距擦过（n=6>5）
    assert mod.seg_hits_obb((-20.0, 4.0, 10.0), (20.0, 4.0, 10.0), obb)  # n=4<5 穿窄边
    assert not mod.seg_hits_obb((12.0, 0.0, 10.0), (20.0, 0.0, 10.0), obb)  # 盒外不触及


def test_load_obbs_enu_yaw_mirrored():
    """meta yaw 是平台系角；ENU=(x_p,−z_p) 镜像 → 旋转角取反（票56 定案映射）。"""
    mod = _load_adapter()
    meta = ASSETS / "scenes" / "mill19_building" / "meta.json"
    obbs = mod.load_obbs(str(meta), SPAWN)
    assert len(obbs) == 1
    obb = obbs[0]
    # 期望值从 meta.physics.obb 现算(ENU=(x_p,−z_p) 镜像,yaw 取反)
    assert obb["x"] == pytest.approx(_M19_OBB["center"][0] - SPAWN[0], abs=0.01)
    assert obb["y"] == pytest.approx(-_M19_OBB["center"][1] - SPAWN[1], abs=0.01)
    assert obb["yaw"] == pytest.approx(math.radians(-_M19_OBB["yaw_deg"]), abs=0.001)
    assert obb["z1"] == pytest.approx(_M19_OBB["roof_m"] - SPAWN[2] + mod.COLLISION_MARGIN, abs=0.01)


# ---------- 真实航线：事故段必拒、官方航线不误杀 ----------

def test_accident_route_crossing_segments_flagged():
    """合成穿楼段( spawn→OBB 中心,楼内 10m):事故检测与「第N段(spawn→WP1)」文案。

    票58 修订:不再耦合 assets/waypoints/mill19-test-circle.waypoints 活文件——
    用户票63 实飞已将其改为越顶版(WP1 z=70.6>楼顶),原始穿楼几何由合成数据锁死。"""
    mod = _load_adapter()
    meta = str(ASSETS / "scenes" / "mill19_building" / "meta.json")
    obb_center_enu = (_M19_OBB["center"][0], -_M19_OBB["center"][1])  # 中心 (x_p,−z_p) ENU 口径
    accident = [(*obb_center_enu, 10.0)]  # spawn→楼内 10m 点,首段必穿
    probs = mod.obstacle_problems(accident, SPAWN, meta)
    assert probs, "穿楼航线必须被拒"
    assert any("spawn→WP1" in p for p in probs), f"事故段 spawn→WP1 应在列: {probs}"
    assert all(p.startswith("第") for p in probs)  # 文案含段号
    # 用户票63 越顶修订版(现 live 文件)必须正确放行——校验链不能误杀合法改线。
    # 该文件是 gitignore 本地天真源,用户可改名/删除(2026-09-27 实锤),不在则跳过此半段。
    if (ASSETS / "waypoints" / "mill19-test-circle.waypoints").is_file():
        assert mod.obstacle_problems(_parse_route("mill19-test-circle"), SPAWN, meta) == []


def test_official_routes_pass():
    mod = _load_adapter()
    meta = str(ASSETS / "scenes" / "mill19_building" / "meta.json")
    for name in ("mill19-ring", "mill19-apron"):
        assert mod.obstacle_problems(_parse_route(name), SPAWN, meta) == [], f"{name} 不应误杀"


def test_scene_without_physics_proxy_skips():
    mod = _load_adapter()
    meta = str(ASSETS / "scenes" / "courtyard_recon" / "meta.json")
    assert mod.obstacle_problems(_parse_route("t43-courtyard-ring"), (0.0, 0.0, 0.2), meta) == []


# ---------- 编辑器层（后端 422）与适配器硬闸 ----------

def test_validate_capacity_rejects_crossing_with_segment_label():
    """合成穿楼段过 validate_m2b_capacity(票58 修订:去活文件耦合,同上)。"""
    meta_msg = "航线穿障碍"
    wps = [(_M19_OBB["center"][0], -_M19_OBB["center"][1], 10.0)]  # spawn→OBB 中心(楼内 10m)
    with pytest.raises(ValueError) as ei:
        validate_m2b_capacity(_wf("mill19_building", wps))
    assert meta_msg in str(ei.value)
    assert "spawn→WP1" in str(ei.value)


def test_validate_capacity_official_ring_still_passes():
    validate_m2b_capacity(_wf("mill19_building", _parse_route("mill19-ring")))


def test_adapter_hard_gate_exits_nonzero(tmp_path, monkeypatch):
    mod = _load_adapter()
    wps = tmp_path / "cross.waypoints"
    wps.write_text(
        "# SCENE mill19_building\nWP -70.1 -82.9 10.5 0\nWP 1.9 -80.4 8.5 0\n",
        encoding="utf-8")
    monkeypatch.setenv("M2B_SCENE_SRC", str(ASSETS / "scenes" / "mill19_building"))
    monkeypatch.setenv("M2B_SPAWN", ",".join(str(v) for v in SPAWN))
    monkeypatch.setattr(sys, "argv", ["m2b_make_route_params.py", str(wps), str(tmp_path)])
    with pytest.raises(SystemExit, match="航线穿障碍"):
        mod.main()


def test_adapter_corridor_mode_untouched(tmp_path, monkeypatch):
    mod = _load_adapter()
    wps = tmp_path / "plain.waypoints"
    wps.write_text("WP 5 5 4\nWP 15 5 4\n", encoding="utf-8")
    monkeypatch.delenv("M2B_SCENE_SRC", raising=False)
    monkeypatch.delenv("M2B_SPAWN", raising=False)
    monkeypatch.setattr(sys, "argv", ["m2b_make_route_params.py", str(wps), str(tmp_path)])
    mod.main()  # 走廊模式不校验障碍，行为与票42 一致
    assert (tmp_path / "wp_params.yaml").is_file()


# ---------- failsafe：trace 冻结标记与 statustext 判定口径 ----------

def test_parse_odom_line_failsafe_marker():
    from app.runners.trace_bridge import parse_odom_line
    plain = parse_odom_line("100.500,1.0,2.0,3.0")
    assert plain["pos"] == {"e": 1.0, "n": 2.0, "u": 3.0}
    marker = parse_odom_line("F,101.200,Preflight Fail: Compass 0 fault")
    assert marker is not None and marker["failsafe"]
    assert marker["phase"].startswith("failsafe:")
    assert "Compass" in marker["phase"]
    assert marker["pos"] is None  # 冻结语义：消费方钉在最后已知位置
    assert parse_odom_line("t,x,y,z") is None  # 表头
    assert parse_odom_line("junk") is None


def test_failsafe_statustext_signatures():
    io = _load_mavsdk_io()
    hits = [
        ("ERROR", "Preflight Fail: Compass 0 fault"),
        ("CRITICAL", "Compass needs calibration - Land now!"),
        ("CRITICAL", "Failsafe activated"),
        ("EMERGENCY", "Flight termination: failsafe"),
    ]
    for sev, text in hits:
        assert sev in io._FAILSAFE_SEV and io._FAILSAFE_RE.search(text), f"{sev} {text} 应命中"
    benign = [
        ("INFO", "Failsafe deactivated"),  # severity 闸:INFO 不触发
        ("WARNING", "EKF reset"),  # severity 闸:WARNING 不触发
        ("ERROR", "Attitude estimate error too high"),  # 无 failsafe 签名
    ]
    for sev, text in benign:
        assert not (sev in io._FAILSAFE_SEV and io._FAILSAFE_RE.search(text)), f"{sev} {text} 不应命中"
