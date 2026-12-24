"""票43 链路场景泛化测试——只测校验/纯逻辑/脚本一致性，不跑真实 SITL。

覆盖：_scene 助手（场景资产校验/落地出生/航线场景声明/帧一致性）、
m2b_make_route_params 的 M2B_SPAWN 场景帧平移（走廊缺省不变）、m2b_scene_cloud
网格采样（世界→planner 平移）、m2a_scene_optimize 候选生成与档位修正状态机、
三个 runner 的 scene 参数链路（env 组装/证据目录/防误飞拦截）。
"""
import importlib.util
import json
import re
import sys
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
ASSETS = BACKEND / "app" / "runners" / "assets"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ---------- _scene 助手 ----------


def _mk_scene(root: Path, name: str = "test_scene") -> Path:
    d = root / "assets" / "scenes" / name
    (d / "worlds").mkdir(parents=True)
    (d / "model" / "meshes").mkdir(parents=True)
    (d / "model" / "model.sdf").write_text("sdf", encoding="utf-8")
    (d / "worlds" / f"{name}.sdf").write_text("world", encoding="utf-8")
    (d / "flight_plan.json").write_text(
        json.dumps({"spawn_enu": [1.5, -2.0, 1.5], "waypoints_enu": [[0, 0, 2]] * 4}),
        encoding="utf-8")
    (d / "model" / "meshes" / "visual.obj").write_text("obj", encoding="utf-8")
    return d


def test_scene_validate_dir_missing_asset():
    from app.runners.scene_support import validate_scene_dir

    root = Path("/tmp") / "nonexistent-root-t43"
    with pytest.raises(ValueError, match="场景资产缺失"):
        validate_scene_dir("nope_scene", root)


def test_scene_validate_dir_bad_name():
    from app.runners.scene_support import validate_scene_dir

    with pytest.raises(ValueError, match="scene 参数非法"):
        validate_scene_dir("Bad_Name!", Path("/tmp"))


def test_scene_ground_spawn_and_override():
    from app.runners.scene_support import GROUND_SPAWN_Z, ground_spawn

    plan = {"spawn_enu": [1.5, -2.0, 1.5]}
    assert ground_spawn(plan) == [1.5, -2.0, GROUND_SPAWN_Z]  # 落地出生：选址 xy + 地面 z
    assert ground_spawn(plan, gz_spawn=[9.0, 8.0, 0.3]) == [9.0, 8.0, 0.3]  # 操作员覆盖
    with pytest.raises(ValueError, match="spawn_enu"):
        ground_spawn({"spawn_enu": [1.0, 2.0]})


def test_scene_parse_route_scene(tmp_path: Path):
    from app.runners.scene_support import parse_route_scene

    p = tmp_path / "a.waypoints"
    p.write_text("# SCENE courtyard_recon\nORIGIN 30 114 50\nWP 1 2 3 0\n", encoding="utf-8")
    assert parse_route_scene(p) == "courtyard_recon"
    q = tmp_path / "b.waypoints"
    q.write_text("ORIGIN 30 114 50\nWP 1 2 3 0\n", encoding="utf-8")
    assert parse_route_scene(q) is None  # v1 文件无声明 = 走廊


def test_scene_check_route_scene_frames():
    from app.runners.scene_support import check_route_scene

    check_route_scene(None, None)  # 走廊 ↔ 走廊
    check_route_scene("courtyard_recon", "courtyard_recon")  # 场景 ↔ 同场景
    with pytest.raises(ValueError, match="不一致"):
        check_route_scene("courtyard_recon", None)
    with pytest.raises(ValueError, match="不一致"):
        check_route_scene("courtyard_recon", "south_building_recon")


# ---------- m2b_make_route_params：M2B_SPAWN 场景帧平移 ----------


def _route_params(tmp_path: Path, spawn_env: str | None):
    mod = _load("m2b_make_route_params", ASSETS / "m2b_make_route_params.py")
    src = tmp_path / "r.waypoints"
    src.write_text("WP 6.0 0.0 2.5 0\nWP -6.0 0.0 2.5 0\n", encoding="utf-8")
    argv = [mod.__file__, str(src), str(tmp_path)]
    old = sys.argv
    old_env = mod.os.environ.get("M2B_SPAWN")
    try:
        sys.argv = argv
        if spawn_env is None:
            mod.os.environ.pop("M2B_SPAWN", None)
        else:
            mod.os.environ["M2B_SPAWN"] = spawn_env
        mod.main()
    finally:
        sys.argv = old
        if old_env is None:
            mod.os.environ.pop("M2B_SPAWN", None)
        else:
            mod.os.environ["M2B_SPAWN"] = old_env
    return (tmp_path / "wp_params.yaml").read_text(encoding="utf-8")


def test_route_params_scene_spawn_translation(tmp_path: Path):
    yaml = _route_params(tmp_path, "1.0,-2.0,0.2")
    # 世界系 (6,0,2.5) − spawn(1,-2,0.2) = planner (5,2,2.3)
    assert "fsm/waypoint0_x: 5.00" in yaml
    assert "fsm/waypoint0_y: 2.00" in yaml
    assert "fsm/waypoint0_z: 2.30" in yaml


def test_route_params_corridor_default_unchanged(tmp_path: Path):
    yaml = _route_params(tmp_path, None)
    assert "fsm/waypoint0_x: 6.00" in yaml and "fsm/waypoint0_z: 2.50" in yaml  # 无平移


# ---------- m2b_scene_cloud：OBJ 采样 + spawn 平移 ----------


def test_scene_cloud_samples_and_translates(tmp_path: Path):
    numpy = pytest.importorskip("numpy")
    mod = _load("m2b_scene_cloud", ASSETS / "m2b_scene_cloud.py")
    obj = tmp_path / "tiny.obj"
    # 单位正方形（两三角，z=10 平面），世界系
    obj.write_text(
        "v 0 0 10\nv 1 0 10\nv 1 1 10\nv 0 1 10\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    mod.MIN_PTS = mod.MAX_PTS = 500  # 小夹具钳点数
    out = tmp_path / "cloud.csv"
    argv = [mod.__file__, str(obj), str(out), "0.5,0.5,0.2"]
    old = sys.argv
    try:
        sys.argv = argv
        mod.main()
    finally:
        sys.argv = old
    lines = out.read_text(encoding="utf-8").strip().splitlines()
    assert lines[0] == "x,y,z"
    assert len(lines) == 501
    pts = numpy.array([[float(v) for v in ln.split(",")] for ln in lines[1:]])
    assert numpy.all(pts[:, :2] >= -0.5 - 1e-9) and numpy.all(pts[:, :2] <= 0.5 + 1e-9)
    # 票99 壳层云:朝上面(z=10,nz=1)向下加厚两层 → z=10−0.2 与 9.55/9.3 三层,无向上的
    assert set(numpy.unique(pts[:, 2]).round(3)) == {9.8, 9.55, 9.3}
    assert numpy.all(pts[:, 2] <= 9.8 + 1e-9)


# ---------- m2a_scene_optimize：候选/目标/修正状态机 ----------


def _plan(tmp_path: Path):
    plan = {"scene": "test_scene", "speed_mps": 2.0,
            "spawn_enu": [0, 0, 1.5],
            "waypoints_enu": [[i * 1.0, 0.0, 2.5] for i in range(8)]}
    p = tmp_path / "flight_plan.json"
    p.write_text(json.dumps(plan), encoding="utf-8")
    world = tmp_path / "test_scene.sdf"
    world.write_text(
        "<sdf><world><spherical_coordinates><latitude_deg>30.0</latitude_deg>"
        "<longitude_deg>114.0</longitude_deg><elevation>50</elevation>"
        "</spherical_coordinates></world></sdf>", encoding="utf-8")
    return p, world


def test_m2a_optimize_candidate_policies(tmp_path: Path):
    mod = _load("m2a_scene_optimize", ASSETS / "m2a_scene_optimize.py")
    plan, world = _plan(tmp_path)
    out = tmp_path / "r.waypoints"
    mod.gen_candidate(str(plan), str(world), "fast", str(out))
    rows = out.read_text(encoding="utf-8").splitlines()
    origin = next(r for r in rows if r.startswith("ORIGIN"))
    assert origin == "ORIGIN 30.0 114.0 50.0"  # world spherical 解析
    speed = float(next(r for r in rows if r.startswith("SPEED_DEFAULT")).split()[1])
    assert abs(speed - 2.8) < 1e-6  # fast = plan 2.0 × 1.4
    assert sum(1 for r in rows if r.startswith("WP")) == 9  # 8 点闭环 + 首点
    mod.gen_targets(str(plan), str(out.with_name("t.csv")))
    n = sum(1 for r in out.with_name("t.csv").read_text(encoding="utf-8").splitlines()
            if r and not r.startswith("#"))
    assert n == 8


def test_m2a_optimize_correct_state_machine(tmp_path: Path):
    mod = _load("m2a_scene_optimize", ASSETS / "m2a_scene_optimize.py")
    hist = tmp_path / "h.json"
    nxt = tmp_path / "n.json"

    def metrics(policy, cov5, t):
        m = tmp_path / f"m_{policy}.json"
        m.write_text(json.dumps({
            "policy": policy,
            "time": {"mission_s": t},
            "coverage": {"targets_total": 8, "by_radius_m": {"5": cov5, "3": cov5}}}),
            encoding="utf-8")
        return str(m)

    assert mod.correct(metrics("baseline", 8, 40.0), str(hist), str(nxt)) == 0
    assert json.loads(nxt.read_text(encoding="utf-8"))["policy"] == "fast"
    assert mod.correct(metrics("fast", 8, 30.0), str(hist), str(nxt)) == 0
    assert json.loads(nxt.read_text(encoding="utf-8"))["policy"] == "slow"
    assert mod.correct(metrics("slow", 6, 55.0), str(hist), str(nxt)) == 2  # 全档试毕停止
    best = json.loads(hist.read_text(encoding="utf-8"))["best"]
    assert best["policy"] == "fast"  # 字典序：同覆盖下耗时最优


# ---------- 脚本一致性（票43 分支要素在位）----------


def test_t43_script_consistency():
    m2b = (ASSETS / "m2b_route_flight.sh").read_text(encoding="utf-8")
    for frag in ("M2B_SCENE", "M2B_SCENE_SRC", "M2B_SPAWN", "m2b_scene_cloud.py",
                 "PX4_GZ_MODEL_POSE", "powerline_inspection"):
        assert frag in m2b, f"m2b_route_flight.sh 缺 {frag}"
    m2a = (ASSETS / "m2a_scene_flight.sh").read_text(encoding="utf-8")
    for frag in ("M2A_SCENE", "m2a_scene_optimize.py", "run_mission.py", "metrics.py",
                 "PX4_GZ_MODEL_POSE", "code/m2a"):
        assert frag in m2a, f"m2a_scene_flight.sh 缺 {frag}"
    m4f = (ASSETS / "m4f_ext" / "run_m4f_ext.sh").read_text(encoding="utf-8")
    for frag in ("M4F_SCENE", "M4F_EV_PREFIX", "FLY_TIMEOUT", "PLAN_ARG", "PX4_GZ_MODEL_POSE"):
        assert frag in m4f, f"run_m4f_ext.sh 缺 {frag}"
    fly = (ASSETS / "m4f_ext" / "fly_fault_case_ext.py").read_text(encoding="utf-8")
    assert "--plan" in fly and "waypoints_enu" in fly  # 场景环航剖面


# ---------- runner 参数链路（env 组装，不跑真链路）----------


class _Ctx:
    def __init__(self, params, tokens):
        self.params = params
        self.resource_tokens = tokens
        self.task_id = "t43-test"
        self.lines = []

    async def log(self, message, level="info"):
        self.lines.append(message)

    async def progress(self, pct, stage=""):
        pass

    @property
    def cancelled(self):
        return False


async def test_m2a_scene_env_and_v1_default(monkeypatch):
    from app.runners import m2a

    captured = {}

    async def fake_streaming(ctx, cmd, args, **kw):
        captured["cmd"] = cmd

    monkeypatch.setattr(m2a.wsl, "run_streaming", fake_streaming)
    await m2a.run_m2a(_Ctx({"iterations": 2, "scene": "courtyard_recon"}, ["gz-14540"]))
    assert "M2A_SCENE=courtyard_recon" in captured["cmd"]
    # 票45:默认证据目录=基名+时间戳(每跑唯一),基名前缀保留
    ev = next(f for f in captured["cmd"].split() if f.startswith("M2A_EV_NAME="))
    assert re.match(r"M2A_EV_NAME=m2a_scene-\d{4}-\d{6}$", ev)
    assert "m2a_scene_flight.sh" in captured["cmd"] and captured["cmd"].rstrip().endswith(" 2")


async def test_m2a_scene_bad_name_rejected():
    from app.runners.m2a import run_m2a

    with pytest.raises(ValueError, match="场景资产缺失"):
        await run_m2a(_Ctx({"iterations": 1, "scene": "missing_scene_xx"}, ["gz-14540"]))


async def test_m2b_scene_env_and_frame_check(monkeypatch, tmp_path: Path):
    from app.runners import m2b

    route = tmp_path / "r.waypoints"
    route.write_text("# SCENE courtyard_recon\nWP 1 2 3 0\n", encoding="utf-8")
    monkeypatch.setattr(m2b, "resolve_waypoints_win", lambda name: route)
    captured = {}

    async def fake_chain(ctx, **kw):
        captured.update(kw)

    monkeypatch.setattr(m2b, "run_wsl_trace_chain", fake_chain)
    ctx = _Ctx({"waypoints": "r", "duration_s": 240, "scene": "courtyard_recon"}, ["gz-14540"])
    await m2b.run_m2b(ctx)
    env = captured["env_assignments"]
    assert "M2B_SCENE=courtyard_recon" in env
    spawn = next(e for e in env if e.startswith("M2B_SPAWN="))
    assert spawn.endswith(",0.2")  # 落地出生 z 档
    # 票45:默认证据目录=基名+时间戳(每跑唯一防覆盖)
    assert re.match(r"m2b_loop-\d{4}-\d{6}$", captured["evidence_subdir"])

    # 帧一致性拦截：航线声明场景 ≠ 执行场景
    route.write_text("# SCENE replica_hotel_0\nWP 1 2 3 0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="不一致"):
        await m2b.run_m2b(_Ctx({"waypoints": "r", "scene": "courtyard_recon"}, ["gz-14540"]))


async def test_m2b_corridor_rejects_gz_spawn(monkeypatch, tmp_path: Path):
    from app.runners import m2b

    route = tmp_path / "r.waypoints"
    route.write_text("WP 1 2 3 0\n", encoding="utf-8")
    monkeypatch.setattr(m2b, "resolve_waypoints_win", lambda name: route)
    with pytest.raises(ValueError, match="gz_spawn"):
        await m2b.run_m2b(_Ctx({"waypoints": "r", "gz_spawn": [0, 0, 0.2]}, ["gz-14540"]))


async def test_m4f_scene_env_and_prefix(monkeypatch):
    from app.runners import m4f

    captured = {}

    async def fake_streaming(ctx, cmd, args, **kw):
        captured["cmd"] = cmd

    monkeypatch.setattr(m4f.wsl, "run_streaming", fake_streaming)
    await m4f.run_m4f(_Ctx({"case": "gps", "scene": "courtyard_recon"}, ["gz-14540"]))
    assert "M4F_SCENE=courtyard_recon" in captured["cmd"]
    # 票45:证据前缀=基名+时间戳(每跑唯一),用例目录 <prefix>_gps 等
    assert re.search(r"M4F_EV_PREFIX=m4f_scene-\d{4}-\d{6}", captured["cmd"])
