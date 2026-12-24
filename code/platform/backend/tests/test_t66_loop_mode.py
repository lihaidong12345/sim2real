"""票66（循环×接力交互三层修复）+ 票67（场景轨迹显示偏移 spawn 补偿）测试。

票66-A：接力段单程交棒——适配器 M2B_LOOP_MODE=0 产出 fsm/loop_mode:false + 末点
侦测契约 route_meta.json，脚本侦测末航点到达提前收尾；FSM overlay 末点循环门+
弦钳制到达闭环（源码一致性断言，不跑 SITL）。缺省/走廊逐字节不变。
票66-B：保存门回程弦校验——循环任务（非接力）末航点→出生点弦切楼 422 指路；
接力任务单程交棒不飞回程，豁免（mill19-test-m2b 实飞航线回归）。
票67：回放端点 replay_spawn_enu 取数序（seg1 spawn.json → 单段场景 flight_plan
复算 → 走廊/其他 kind None）。
"""
import contextlib
import importlib.util
import io
import json
import sys
from pathlib import Path

import pytest

from app.services.waypoints import Waypoint, WaypointsFile, validate_m2b_capacity

BACKEND = Path(__file__).resolve().parents[1]
ROOT = BACKEND.parents[2]  # repo 根
ASSETS = ROOT / "assets"
ADAPTER = ROOT / "code/platform/backend/app/runners/assets/m2b_make_route_params.py"
DONE_CHECK = ROOT / "code/platform/backend/app/runners/assets/m2b_route_done_check.py"
M19_SCENE = "mill19_building"
M19_SPAWN = tuple(json.loads(
    (ASSETS / "scenes" / M19_SCENE / "flight_plan.json").read_text(encoding="utf-8")
)["spawn_enu"])


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _load_adapter():
    return _load("m2b_make_route_params_t66", ADAPTER)


def _write_route(path: Path, wps) -> None:
    lines = ["# SCENE mill19_building"]
    lines += [f"WP {x} {y} {z} 0" for x, y, z in wps]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _run_adapter(tmp_path: Path, wps, env: dict) -> Path:
    src = tmp_path / "route.waypoints"
    _write_route(src, wps)
    out = tmp_path / "out"
    import os

    old = {k: os.environ.get(k) for k in env}
    old_argv = sys.argv
    os.environ.update(env)
    try:
        mod = _load_adapter()
        sys.argv = [str(ADAPTER), str(src), str(out)]
        mod.main()
    finally:
        sys.argv = old_argv
        for k, v in old.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
    return out


_SIMPLE_WPS = [(20.0, 30.0, 25.0), (60.0, 30.0, 25.0), (60.0, -30.0, 25.0)]


# ---------- 票66-A：适配器单程模式产物 ----------

def test_adapter_one_way_emits_loop_mode_and_meta(tmp_path: Path):
    out = _run_adapter(tmp_path, _SIMPLE_WPS, {"M2B_LOOP_MODE": "0"})
    wp = (out / "wp_params.yaml").read_text(encoding="utf-8")
    assert "fsm/loop_mode: false" in wp
    meta = json.loads((out / "route_meta.json").read_text(encoding="utf-8"))
    assert meta["loop_mode"] is False
    assert meta["arrival_radius"] == 2.0
    # 末航点=最后原始航点（planner 帧；走廊无平移时=原始坐标）
    assert meta["final_wp"] == [60.0, -30.0, 25.0]


def test_adapter_one_way_final_wp_in_planner_frame(tmp_path: Path):
    out = _run_adapter(tmp_path, _SIMPLE_WPS,
                       {"M2B_LOOP_MODE": "0", "M2B_SPAWN": "10.0,20.0,0.2"})
    meta = json.loads((out / "route_meta.json").read_text(encoding="utf-8"))
    # planner 帧=世界−spawn（与 trace 同帧，末点侦测直接算距离）
    assert meta["final_wp"] == [50.0, -50.0, 24.8]


def test_adapter_default_no_loop_mode_line_and_no_meta(tmp_path: Path):
    out = _run_adapter(tmp_path, _SIMPLE_WPS, {})
    wp = (out / "wp_params.yaml").read_text(encoding="utf-8")
    assert "loop_mode" not in wp
    assert not (out / "route_meta.json").exists()
    assert wp.startswith("/**:\n  ros__parameters:\n    fsm/flight_type: 2\n")


# ---------- 票66-A：末点侦测助手 ----------

def _run_done_check(trace: Path, meta: Path) -> str:
    mod = _load("m2b_route_done_check", DONE_CHECK)
    old = sys.argv
    buf = io.StringIO()
    try:
        sys.argv = [str(mod.__file__), str(trace), str(meta)]
        with contextlib.redirect_stdout(buf):
            rc = mod.main()
    finally:
        sys.argv = old
    assert rc == 0
    return buf.getvalue().strip()


def _write_meta(path: Path, **over) -> None:
    meta = {"loop_mode": False, "final_wp": [60.0, -30.0, 25.0], "arrival_radius": 2.0}
    meta.update(over)
    path.write_text(json.dumps(meta), encoding="utf-8")


def test_done_check_detects_arrival(tmp_path: Path):
    trace = tmp_path / "trace.csv"
    trace.write_text("t,x,y,z\n0.0,0.0,0.0,0.0\n1.0,59.5,-29.8,25.1\n", encoding="utf-8")
    meta = tmp_path / "route_meta.json"
    _write_meta(meta)
    out = _run_done_check(trace, meta)
    assert "末航点到达" in out and "票66-A" in out


def test_done_check_silent_outside_radius_or_loop(tmp_path: Path):
    trace = tmp_path / "trace.csv"
    trace.write_text("t,x,y,z\n0.0,0.0,0.0,0.0\n", encoding="utf-8")  # 距末点远
    meta = tmp_path / "route_meta.json"
    _write_meta(meta)
    assert _run_done_check(trace, meta) == ""
    # loop_mode=true 契约（理论不产出）→ 静默
    _write_meta(meta, loop_mode=True)
    near = tmp_path / "near.csv"
    near.write_text("t,x,y,z\n0.0,60.0,-30.0,25.0\n", encoding="utf-8")
    assert _run_done_check(near, meta) == ""
    # 文件缺失/契约残缺 → 静默 rc0（宁可交给停滞看门狗）
    assert _run_done_check(tmp_path / "missing.csv", meta) == ""
    _write_meta(meta, final_wp="bad")
    assert _run_done_check(near, meta) == ""


# ---------- 票66-A：链路接线（脚本/runner/overlay 源一致性） ----------

def test_t66_wiring():
    sh = (ROOT / "code/platform/backend/app/runners/assets/m2b_route_flight.sh"
          ).read_text(encoding="utf-8")
    for frag in ("route_meta.json", "m2b_route_done_check.py", "ROUTE_DONE",
                 "DONE_HITS"):
        assert frag in sh, f"m2b_route_flight.sh 缺 {frag}"
    m2b_py = (BACKEND / "app" / "runners" / "m2b.py").read_text(encoding="utf-8")
    assert "M2B_LOOP_MODE=0" in m2b_py, "接力段必须下发单程交棒"
    cpp = (ROOT / "code/platform/backend/app/runners/assets/m2b_overlay/src/ego_planner"
           / "src/ego_replan_fsm.cpp").read_text(encoding="utf-8")
    for frag in ('declare_parameter("fsm/loop_mode", true)', "loop_mode_",
                 "chord_clamped_"):
        assert frag in cpp, f"ego_replan_fsm.cpp 缺 {frag}"
    h = (ROOT / "code/platform/backend/app/runners/assets/m2b_overlay/src/ego_planner"
         / "include/ego_planner/ego_replan_fsm.h").read_text(encoding="utf-8")
    assert "loop_mode_" in h and "chord_clamped_" in h
    bridge = (BACKEND / "app" / "runners" / "trace_bridge.py").read_text(encoding="utf-8")
    assert "spawn_enu" in bridge  # 票67 实时桥随样本下发


# ---------- 票66-B：保存门回程弦校验 ----------

def _wf(wps, scene=M19_SCENE, name="t"):
    wf = WaypointsFile(name=name, scene=scene)
    wf.wps = [Waypoint(x=x, y=y, z=z, hold=0) for x, y, z in wps]
    return wf


def _antipodal_two_wp_route():
    """去程全在越顶高度（z=35>屋顶 28.1 外扩）全清、回程下降弦切楼的 2 点航线。

    几何按当前 meta.json OBB 现算（票60 同款现读纪律）：spawn 在楼长轴侧面
    （局部 n≈+70m），WP1/WP2 在楼面 n=±33 上空 z=35；回程 WP2→spawn 下降穿过
    z∈[-1.2,28.1] 带且水平投影仍在楼足迹内 → 命中。前置断言自校验，帧再漂时
    本测试先于功能失效（不让错误静默通过）。"""
    mod = _load_adapter()
    meta_path = ASSETS / "scenes" / M19_SCENE / "meta.json"
    obb = mod.load_obbs(str(meta_path), M19_SPAWN)[0]
    ca, sa = mod.math.cos(obb["yaw"]), mod.math.sin(obb["yaw"])

    def to_world(u: float, n: float, z: float):
        px = obb["x"] + u * ca + n * (-sa)
        py = obb["y"] + u * sa + n * ca
        return (px + M19_SPAWN[0], py + M19_SPAWN[1], z + M19_SPAWN[2])

    wps = [to_world(0.0, 33.0, 35.0), to_world(0.0, -33.0, 35.0)]
    # 前置自校验：去程全清 + 回程弦命中（若场景几何变化，这里先炸）
    assert mod.obstacle_problems(wps, M19_SPAWN, str(meta_path)) == []
    tail = (wps[-1][0] - M19_SPAWN[0], wps[-1][1] - M19_SPAWN[1],
            wps[-1][2] - M19_SPAWN[2])
    assert mod.seg_hits_obb(tail, (0.0, 0.0, 0.0), obb)
    return wps


def test_save_gate_rejects_return_chord_crossing():
    wps = _antipodal_two_wp_route()
    with pytest.raises(ValueError) as ei:
        validate_m2b_capacity(_wf(wps))
    msg = str(ei.value)
    assert "回程穿越障碍" in msg
    assert "接力" in msg  # 指路：分段接力单程交棒可豁免


def test_save_gate_relay_route_return_chord_exempt():
    """实飞航线 mill19-test-m2b（接力 5 段）：回程弦切楼但单程交棒不飞回程 → 放行。"""
    wps = []
    for ln in (ASSETS / "waypoints" / "mill19-test-m2b.waypoints"
               ).read_text(encoding="utf-8").splitlines():
        ln = ln.strip()
        if ln and not ln.startswith("#") and ln.split()[0] == "WP":
            p = ln.split()
            wps.append((float(p[1]), float(p[2]), float(p[3])))
    assert len(wps) == 8
    mod = _load_adapter()
    obb = mod.load_obbs(str(ASSETS / "scenes" / M19_SCENE / "meta.json"), M19_SPAWN)[0]
    tail = (wps[-1][0] - M19_SPAWN[0], wps[-1][1] - M19_SPAWN[1],
            wps[-1][2] - M19_SPAWN[2])
    assert mod.seg_hits_obb(tail, (0.0, 0.0, 0.0), obb)  # 回程弦确实切楼
    validate_m2b_capacity(_wf(wps))  # 接力豁免 → 不抛


def test_save_gate_corridor_route_unaffected():
    """走廊（无场景声明）不校验回程弦——旧行为零回退。"""
    wf = WaypointsFile(name="corridor_t")
    wf.wps = [Waypoint(x=30, y=0, z=27, hold=0), Waypoint(x=90, y=0, z=27, hold=0)]
    validate_m2b_capacity(wf)


# ---------- 票67：回放 spawn_enu 取数序 ----------

def test_replay_spawn_enu_from_seg1_spawn_json(tmp_path: Path):
    from app.api.tasks import replay_spawn_enu

    seg2 = tmp_path / "base" / "seg2"
    seg2.mkdir(parents=True)
    (seg2 / "spawn.json").write_text(
        json.dumps({"spawn_enu": [30.0, 40.0, 0.2]}), encoding="utf-8")
    # 产物路径按生产口径存正斜杠（index_dir_artifacts 统一 replace）
    rel = str(seg2 / "trace.csv").replace("\\", "/")
    got = replay_spawn_enu("m2b", {}, [rel], root=tmp_path)
    assert got == [30.0, 40.0, 0.2]


def test_replay_spawn_enu_single_scene_recomputed(tmp_path: Path):
    from app.api.tasks import replay_spawn_enu

    scene_dir = tmp_path / "assets" / "scenes" / "fake19"
    (scene_dir / "model" / "meshes").mkdir(parents=True)
    (scene_dir / "worlds").mkdir()
    (scene_dir / "flight_plan.json").write_text(
        json.dumps({"spawn_enu": [7.0, 8.0, 0.2], "waypoints_enu":
                    [[0, 0, 20], [1, 0, 20], [1, 1, 20], [0, 1, 20]]}),
        encoding="utf-8")
    for rel in ("model/model.sdf", "worlds/fake19.sdf", "model/meshes/visual.obj"):
        (scene_dir / rel).write_text("", encoding="utf-8")
    got = replay_spawn_enu("m2b", {"scene": "fake19"}, ["ev/trace.csv"], root=tmp_path)
    assert got == [7.0, 8.0, 0.2]


def test_replay_spawn_enu_none_for_other_kinds_and_corridor(tmp_path: Path):
    from app.api.tasks import replay_spawn_enu

    # m2a=世界系 trace 不补偿；m2b 走廊（无 scene）不补偿；m3 解析失败不补偿
    assert replay_spawn_enu("m2a", {}, ["x/trace.csv"], root=tmp_path) is None
    assert replay_spawn_enu("m2b", {}, ["x/trace.csv"], root=tmp_path) is None
    assert replay_spawn_enu("m3", {"scene": "whatever"}, ["x/trace.csv"],
                            root=tmp_path) is None


def test_replay_spawn_enu_m3_scene_plan_spawn(tmp_path: Path):
    """m3 与 m3_scene_flight.sh SPAWN 同式：gz_spawn 覆盖 > gazebo_spawn_enu > spawn_enu。"""
    from app.api.tasks import replay_spawn_enu

    scene_dir = tmp_path / "assets" / "scenes" / "fakeindoor"
    (scene_dir / "model" / "meshes").mkdir(parents=True)
    (scene_dir / "worlds").mkdir()
    (scene_dir / "flight_plan.json").write_text(json.dumps({
        "spawn_enu": [1.0, 2.0, 0.2], "gazebo_spawn_enu": [3.0, 4.0, 0.35],
        "waypoints_enu": [[0, 0, 2], [1, 0, 2], [1, 1, 2], [0, 1, 2]]}),
        encoding="utf-8")
    for rel in ("model/model.sdf", "worlds/fakeindoor.sdf", "model/meshes/visual.obj"):
        (scene_dir / rel).write_text("", encoding="utf-8")
    assert replay_spawn_enu("m3", {"scene": "fakeindoor"}, ["t/trace.csv"],
                            root=tmp_path) == [3.0, 4.0, 0.35]
    assert replay_spawn_enu("m3", {"scene": "fakeindoor", "gz_spawn": [9.0, 9.0, 0.2]},
                            ["t/trace.csv"], root=tmp_path) == [9.0, 9.0, 0.2]


def test_replay_spawn_enu_seg_origin_missing_means_none(tmp_path: Path):
    """帧锚选择器与 seg_spawn_offsets 同源：段序第一段缺 spawn.json → 拼接帧无锚
    → spawn_enu=None（不得跳段取 seg2 的 spawn 造出错误平移）。"""
    from app.api.tasks import replay_spawn_enu, seg_spawn_offsets

    seg1 = tmp_path / "base" / "seg1"
    seg2 = tmp_path / "base" / "seg2"
    seg2.mkdir(parents=True)
    (seg2 / "spawn.json").write_text(
        json.dumps({"spawn_enu": [30.0, 40.0, 0.2]}), encoding="utf-8")
    p1 = str(seg1 / "trace.csv").replace("\\", "/")
    p2 = str(seg2 / "trace.csv").replace("\\", "/")
    assert replay_spawn_enu("m2b", {}, [p1, p2], root=tmp_path) is None
    # 平移量同样全零（同一条「第一段缺锚即不接」纪律）
    assert seg_spawn_offsets([p1, p2], tmp_path) == {p1: (0.0, 0.0, 0.0),
                                                     p2: (0.0, 0.0, 0.0)}


# ---------- 票68：段间交接显示（seg_break 断线）接线 ----------

def test_t68_wiring():
    """段边界标记后端打点 + 前端断线/snap 全链路接线（源一致性，无前端测试框架）。"""
    tasks_py = (BACKEND / "app" / "api" / "tasks.py").read_text(encoding="utf-8")
    assert "seg_break" in tasks_py, "回放端必须给每份 trace 首样本打段边界标记"
    bridge = (BACKEND / "app" / "runners" / "trace_bridge.py").read_text(encoding="utf-8")
    assert "seg_break" in bridge, "实时桥必须给本实例首样本打段边界标记"
    fe = ROOT / "code/platform/frontend/src"
    trail = (fe / "three" / "scenes" / "platform.ts").read_text(encoding="utf-8")
    for frag in ("pendingBreak", "break()"):
        assert frag in trail, f"createTrail 缺 {frag}"
    minimap = (fe / "three" / "minimap.ts").read_text(encoding="utf-8")
    assert "null" in minimap and "started = false" in minimap  # 哨兵断笔
    for rel in ("views/MonitorView.vue", "views/ReplayView.vue",
                "three/composables/useDroneScene.ts", "three/telemetry.ts",
                "api/domains/tasks.ts"):  # 项6/S4:TelemetryReplay DTO(seg_break)实态在 tasks 域
        assert "seg_break" in (fe / rel).read_text(encoding="utf-8") or \
            "segBreak" in (fe / rel).read_text(encoding="utf-8"), f"{rel} 缺 seg_break 接线"


def test_seg_break_survives_downsampling():
    """票68:抽稀丢标记样本时,标记传到保留流中该实例的首个保留样本。"""
    from app.api.tasks import _propagate_seg_break

    raw = [{"t": float(i), "pos": {"e": 0.0, "n": 0.0, "u": 0.0}, "phase": "fly"}
           for i in range(10)]
    for i in (0, 3, 7):  # 实例首样本落在奇偶混合位置
        raw[i]["seg_break"] = True
    out = _propagate_seg_break(raw, 2)
    got = [i for i, s in enumerate(out) if s.get("seg_break")]
    assert got == [0, 2, 4]  # 3→(2 保留), 7→(4 保留);0 本就保留
    assert len(out) == 5
    # stride=1 原样
    out1 = _propagate_seg_break(raw, 1)
    assert [i for i, s in enumerate(out1) if s.get("seg_break")] == [0, 3, 7]
