"""票61：长航线分段接力——route_segments 分段数学、保存门分段感知、runner 接力编排、回放多段合并。

单一真相源两层锁：
- 廉价闭式（DP 边核查：_stair_cells/_leg_cells/_envelope_res）与 materialized 路径
  （适配器 prepend_approach+densify+envelope_params）随机点集逐例对质；
- segment_route 最终段 materialized 复核内置（漂移即抛，任务失败而非飞错）。
"""
import importlib.util
import json
import math
import random
import shutil
from pathlib import Path

import pytest

from app.services.route_segments import (
    _envelope_res,
    _leg_cells,
    _stair_cells,
    load_adapter,
    read_route,
    segment_fit,
    segment_route,
)
from app.services.waypoints import Waypoint, WaypointsFile, validate_m2b_capacity

BACKEND = Path(__file__).resolve().parents[1]
PROJECT = BACKEND.parents[2]
META = PROJECT / "assets" / "scenes" / "mill19_building" / "meta.json"
FP = PROJECT / "assets" / "scenes" / "mill19_building" / "flight_plan.json"

# mill19 楼体 ENU 中心（physics.obb center (x_p, z_p)=(2.35,35.69) → (x,−z_p)）与外扩足迹
# 环绕半径（half 对角 √(193.67²+29.89²)≈196 + 适配器 margin 1 + 落地余量 1）
CX, CY = 2.35, -35.69
CLEAR_RADIUS = 240.0  # 260m 圈对角距 240（弦最低点）> 198m 足迹外扩半径


def _wf(scene: str | None, wps, name="t"):
    wf = WaypointsFile(name=name, scene=scene)
    wf.wps = [Waypoint(x=x, y=y, z=z, hold=0) for x, y, z in wps]
    return wf


def _spawn() -> tuple[float, float, float]:
    import json

    return tuple(json.loads(FP.read_text(encoding="utf-8"))["spawn_enu"])


def _ring(radius: float = 260.0, n: int = 8, start_deg: float = 45.0, z: float = 27.0):
    """绕楼大圈（起点默认朝 spawn 侧正北出发，进场段不切楼体东北角）。"""
    return [
        (CX + radius * math.cos(math.radians(start_deg + 360.0 * k / n)),
         CY + radius * math.sin(math.radians(start_deg + 360.0 * k / n)), z)
        for k in range(n)
    ]


# ---------- 廉价闭式 × materialized 等价锁 ----------


def test_leg_and_stair_cells_match_densify():
    """_stair_cells/_leg_cells 闭式 == prepend_approach+densify 实算长度（随机 300 例）。"""
    adapter = load_adapter()
    rng = random.Random(61)
    for _ in range(300):
        a = tuple(rng.uniform(-200, 200) for _ in range(3))
        b = tuple(rng.uniform(-200, 200) for _ in range(3))
        d3 = math.dist(a, b)
        n = _stair_cells(d3, abs(b[2] - a[2]), adapter)
        staircase = [tuple(a[j] + (b[j] - a[j]) * k / n for j in range(3)) for k in range(1, n)]
        assert len(staircase) == n - 1  # 梯点 n−1 个
        # 梯腿 d3/n<15m 不增点：densify(staircase+[b]) 恒 n 点；裸腿按格数公式
        assert len(adapter.densify(staircase + [b])) == n
        assert len(adapter.densify([a, b])) == 1 + _leg_cells(d3, adapter)


def test_envelope_res_matches_envelope_params():
    adapter = load_adapter()
    rng = random.Random(62)
    for _ in range(300):
        wps = [tuple(rng.uniform(-300, 300) for _ in range(3)) for _ in range(rng.randint(1, 12))]
        # envelope_params 口径：xs/ys/zs = [0]+wps（spawn 原点在场）
        xs = [0.0] + [w[0] for w in wps]
        ys = [0.0] + [w[1] for w in wps]
        zs = [0.0] + [w[2] for w in wps]
        hx = max(abs(min(xs)), abs(max(xs)))
        hy = max(abs(min(ys)), abs(max(ys)))
        mz = max(zs)
        cheap = _envelope_res(adapter, hx, hy, mz)
        densified = adapter.densify(adapter.prepend_approach(wps, (0.0, 0.0, 0.0)))
        try:
            _, res, _, _, _ = adapter.envelope_params(densified)
            materialized = res
        except SystemExit:
            materialized = None
        assert cheap == materialized, (wps, cheap, materialized)


def test_segment_fit_equivalence_on_random_routes():
    """segment_route 的最终段全部 materialized 可飞（廉价 DP 若误放行，内置复核必抛）。"""
    adapter = load_adapter()
    rng = random.Random(63)
    spawn = _spawn()
    for _ in range(20):
        # 随机域取楼体以北无障带（北墙面最北 y≈2.3 + 余量），衔接点/合成点全部可落地；
        # z≥8 保证进场梯爬升斜率 ≥ Z_FLOOR（d3≤260m → 阈值 z0 ≥ d3/50 ≈ 5.2，今日数学即拒缓爬）
        wps = [(rng.uniform(-250, 250), rng.uniform(20.0, 150.0), rng.uniform(8.0, 30.0))
               for _ in range(rng.randint(2, 8))]
        segs = segment_route(wps, spawn, META)
        for seg in segs:
            ok, nden, res, why = segment_fit(adapter, seg.wps, seg.spawn)
            assert ok, why
            assert nden == seg.densified and res == seg.res


# ---------- segment_route 行为 ----------


def test_long_ring_segments_at_original_waypoints():
    """>50 密化点大圈 → 多段接力；衔接点全=原始航点、几何连续、k≥2 出生=衔接点正下 0.2。"""
    ring = _ring()
    segs = segment_route(ring, _spawn(), META)
    assert len(segs) >= 2
    originals = {tuple(p) for p in ring}
    for prev, seg in zip(segs[:-1], segs[1:]):
        assert prev.wps[-1] == seg.wps[0]  # 衔接点=上段末=下段首
        assert seg.spawn[:2] == seg.wps[0][:2] and seg.spawn[2] == pytest.approx(0.2)
    for seg in segs:
        assert tuple(seg.wps[0]) in originals or seg.index == 1
        assert seg.res <= 0.40 + 1e-9 and seg.densified <= 50


def test_small_route_single_segment_lines_verbatim(tmp_path: Path):
    """单段可行 → 1 段且 WP 行逐字节保真。"""
    ring = _ring(radius=60.0, n=8, start_deg=45.0, z=10.0)
    src = tmp_path / "r.waypoints"
    src.write_text("# SCENE mill19_building\nSPEED_DEFAULT 6.0\n"
                   + "\n".join(f"WP {x:.3f} {y:.3f} {z:.3f} 0" for x, y, z in ring) + "\n",
                   encoding="utf-8")
    wps, wp_lines, header, speed = read_route(src)
    assert speed == 6.0 and len(wp_lines) == 8
    segs = segment_route(wps, _spawn(), META, wp_lines=wp_lines)
    assert len(segs) == 1
    assert segs[0].lines == wp_lines


def test_long_single_leg_synthetic_junction_fallback():
    """800m 单腿（仅 2 原始点）→ 阶段二合成衔接点（≤120m 间距）切分，几何连续。"""
    wps = [(-380.0, 20.0, 20.0), (420.0, 20.0, 20.0)]
    segs = segment_route(wps, _spawn(), META)
    assert len(segs) >= 2
    for prev, seg in zip(segs[:-1], segs[1:]):
        assert prev.wps[-1] == seg.wps[0]
        assert seg.spawn[:2] == seg.wps[0][:2] and seg.spawn[2] == pytest.approx(0.2)
    # 相邻衔接点间距 ≤ 120m + 段内腿长约束
    for seg in segs:
        for a, b in zip(seg.wps[:-1], seg.wps[1:]):
            assert math.dist(a, b) <= 120.0 + 1e-6


def test_unsegmentable_when_approach_alone_over_cap():
    """首航点距出生 2.5km：进场梯一格（prepend_approach 不吃合成衔接点）即超 FSM 帽，
    任何切分都救不了 → 明确报错（与今日适配器 SystemExit 同判，只是失败前移到编排层）。"""
    wps = [(-2500.0, 34.0, 27.0), (-2600.0, 34.0, 27.0)]
    with pytest.raises(ValueError, match="无法分段接力"):
        segment_route(wps, _spawn(), META)


def test_raw_wp_cap():
    wps = [(float(i), 0.0, 5.0) for i in range(301)]
    with pytest.raises(ValueError, match="分段规划上限"):
        segment_route(wps, _spawn(), META)


# ---------- 保存门分段感知（票61 对票33 v2 的修订）----------


def test_validate_capacity_long_ring_now_passes():
    """票61 核心：密化 >50 的大圈（无障、落地点可生）保存放行（原 422）。"""
    validate_m2b_capacity(_wf("mill19_building", _ring()))


def test_validate_capacity_corridor_long_still_rejected():
    """走廊模式出生钉原点、不分段 → 长航线仍 422。"""
    with pytest.raises(ValueError, match="M2b 容量校验未通过"):
        validate_m2b_capacity(_wf(None, _ring()))


def test_validate_capacity_obstacle_not_rescued_by_segments():
    """进场段切楼（票60 事故段同族）→ 分段不可治愈，仍拒且含穿障文案。"""
    ring = _ring(start_deg=0.0)  # 0° 起点=正东，spawn 进场直线切楼东北角
    with pytest.raises(ValueError, match="穿障碍"):
        validate_m2b_capacity(_wf("mill19_building", ring))


def test_validate_capacity_low_wp_not_rescued():
    """z 越限与分段正交 → 不尝试分段，直拒。"""
    ring = _ring()
    ring[0] = (ring[0][0], ring[0][1], 0.1)
    with pytest.raises(ValueError, match="地面安全高度"):
        validate_m2b_capacity(_wf("mill19_building", ring))


# ---------- runner 接力编排（env/证据/段文件，不跑真链路）----------


class _Ctx:
    def __init__(self, params, tokens):
        self.params = params
        self.resource_tokens = tokens
        self.task_id = "t61-test"
        self.lines: list[str] = []
        self.progress_calls: list[tuple[float, str]] = []

    async def log(self, message, level="info"):
        self.lines.append(message)

    async def progress(self, pct, stage=None):
        self.progress_calls.append((pct, stage or ""))

    @property
    def cancelled(self):
        return False


def _write_route(tmp_path: Path, wps, scene="mill19_building", name="long.waypoints") -> Path:
    p = tmp_path / name
    p.write_text(f"# SCENE {scene}\nSPEED_DEFAULT 8.0\n"
                 + "\n".join(f"WP {x:.3f} {y:.3f} {z:.3f} 0" for x, y, z in wps) + "\n",
                 encoding="utf-8")
    return p


def _win_path(wsl_path: str) -> Path:
    """/mnt/c/.../sim2real/<rel> → 项目内 Windows 路径（win_to_wsl_path 的测试逆变换）。"""
    return PROJECT / wsl_path.replace("\\", "/").split("/sim2real/", 1)[-1]


async def test_m2b_relay_segments_env_and_files(monkeypatch, tmp_path):
    from app.runners import m2b

    route = _write_route(tmp_path, _ring())
    monkeypatch.setattr(m2b, "resolve_waypoints_win", lambda name: route)
    calls: list[dict] = []

    async def fake_chain(ctx, **kw):
        calls.append(kw)

    monkeypatch.setattr(m2b, "run_wsl_trace_chain", fake_chain)
    ctx = _Ctx({"waypoints": "long", "duration_s": 240, "scene": "mill19_building",
                "evidence_name": "m2b_loop-t61x"}, ["gz-14540"])
    ev_base = PROJECT / ".scratch" / "evidence" / "m2b_loop-t61x"
    try:
        await m2b.run_m2b(ctx)
        assert len(calls) >= 2
        assert any("分段接力" in ln for ln in ctx.lines)
        for k, call in enumerate(calls, 1):
            assert call["evidence_subdir"] == f"m2b_loop-t61x/seg{k}"
            seg_file = _win_path(call["script_args"][0])
            assert seg_file.is_file()
            text = seg_file.read_text(encoding="utf-8")
            assert "# SCENE mill19_building" in text  # 场景声明随段文件（防误飞链路不破）
            # spawn.json 落证据（回放拼接平移的取数源）
            spawn_json = json.loads((ev_base / f"seg{k}" / "spawn.json").read_text(encoding="utf-8"))
            assert "spawn_enu" in spawn_json
            env_spawn = next(e.split("=", 1)[1] for e in call["env_assignments"]
                             if e.startswith("M2B_SPAWN="))
            assert [float(v) for v in env_spawn.split(",")] == spawn_json["spawn_enu"]
        # 段1 出生=flight_plan spawn；段 k≥2 出生=上段末航点正下 0.2（落地接力）
        first = next(e for e in calls[0]["env_assignments"] if e.startswith("M2B_SPAWN="))
        assert first == f"M2B_SPAWN={','.join(str(v) for v in _spawn())}"
        for prev, call in zip(calls[:-1], calls[1:]):
            env = dict(e.split("=", 1) for e in call["env_assignments"])
            x, y, z = (float(v) for v in env["M2B_SPAWN"].split(","))
            prev_tail = _win_path(prev["script_args"][0])
            last = [ln.split() for ln in prev_tail.read_text(encoding="utf-8").splitlines()
                    if ln.split()[:1] == ["WP"]][-1]
            assert x == pytest.approx(float(last[1]), abs=1e-6)
            assert y == pytest.approx(float(last[2]), abs=1e-6)
            assert z == pytest.approx(0.2)
        # 段时长夹 [60,1800] 且 ≥ 用户时长
        for call in calls:
            assert 240 <= int(call["script_args"][1]) <= 1800
    finally:
        shutil.rmtree(ev_base, ignore_errors=True)


async def test_m2b_single_route_unchanged(monkeypatch, tmp_path):
    """单段可行路由走原路径：1 次链调用、原航线文件直传、证据无 seg 子目录。"""
    from app.runners import m2b

    route = _write_route(tmp_path, _ring(radius=60.0, n=8, z=10.0), name="r.waypoints")
    monkeypatch.setattr(m2b, "resolve_waypoints_win", lambda name: route)
    calls: list[dict] = []

    async def fake_chain(ctx, **kw):
        calls.append(kw)

    monkeypatch.setattr(m2b, "run_wsl_trace_chain", fake_chain)
    ctx = _Ctx({"waypoints": "r", "duration_s": 240, "scene": "mill19_building",
                "evidence_name": "m2b_loop-t61s"}, ["gz-14540"])
    await m2b.run_m2b(ctx)
    assert len(calls) == 1
    assert calls[0]["evidence_subdir"] == "m2b_loop-t61s"
    assert calls[0]["script_args"][0].endswith("r.waypoints")  # 原航线文件直传，非段文件


async def test_m2b_indoor_scene_no_relay(monkeypatch, tmp_path):
    """室内场景（爬升穿楼板）不分段：超容量航线仍单段原路径（适配器运行时硬闸兜底）。"""
    from app.runners import m2b

    route = _write_route(tmp_path, _ring(), scene="replica_hotel_0")
    monkeypatch.setattr(m2b, "resolve_waypoints_win", lambda name: route)
    calls: list[dict] = []

    async def fake_chain(ctx, **kw):
        calls.append(kw)

    monkeypatch.setattr(m2b, "run_wsl_trace_chain", fake_chain)
    ctx = _Ctx({"waypoints": "long", "duration_s": 240, "scene": "replica_hotel_0"},
               ["gz-14540"])
    await m2b.run_m2b(ctx)
    assert len(calls) == 1


# ---------- 回放多段合并（票61 分段拼接呈现）----------


def test_select_replay_traces_segments_merged_in_order():
    from app.api.tasks import select_replay_traces

    paths = [
        ".scratch/evidence/m2b_loop-x/seg2/trace.csv",
        ".scratch/evidence/m2b_loop-x/seg2/env.yaml",
        ".scratch/evidence/m2b_loop-x/seg1/trace.csv",
    ]
    assert select_replay_traces(paths) == [
        ".scratch/evidence/m2b_loop-x/seg1/trace.csv",
        ".scratch/evidence/m2b_loop-x/seg2/trace.csv",
    ]


def test_select_replay_traces_single_and_m4f_unchanged():
    from app.api.tasks import select_replay_traces

    single = [".scratch/evidence/m2b_loop-x/trace.csv"]
    assert select_replay_traces(single) == single
    # m4f all 用例目录命名非 seg<k>：维持「最新一份」原口径（输入按产物 id 降序=最新在前）
    m4f = [".scratch/evidence/m4f_scene-x_battery/trace.csv",
           ".scratch/evidence/m4f_scene-x_gps/trace.csv"]
    assert select_replay_traces(m4f) == [m4f[0]]


def test_seg_spawn_offsets_rebase_to_first_segment(tmp_path: Path):
    """拼接平移 = spawn_k − spawn_1（PX4 本地系重锚实证：trace 首行恒 ≈(0,0,0)）。"""
    from app.api.tasks import seg_spawn_offsets

    base = tmp_path / ".scratch" / "evidence" / "m2b_loop-x"
    for k, (e, n) in enumerate([(5.0, 34.0), (186.0, 148.0), (-181.0, 148.0)], 1):
        d = base / f"seg{k}"
        d.mkdir(parents=True)
        (d / "spawn.json").write_text(
            json.dumps({"spawn_enu": [e, n, 0.2]}), encoding="utf-8")
    paths = [(base / f"seg{k}" / "trace.csv").relative_to(tmp_path).as_posix()
             for k in (1, 2, 3)]
    offs = seg_spawn_offsets(paths, tmp_path)
    assert offs[paths[0]] == (0.0, 0.0, 0.0)
    assert offs[paths[1]] == (181.0, 114.0, 0.0)
    assert offs[paths[2]] == (-186.0, 114.0, 0.0)
    # 缺 spawn.json（旧证据）→ 不平移（产物路径惯例=正斜杠，index_dir_artifacts 统一转换）
    lone = (tmp_path / "nope" / "seg1" / "trace.csv").as_posix()
    assert seg_spawn_offsets([lone], tmp_path)[lone] == (0.0, 0.0, 0.0)


def test_validate_capacity_indoor_long_route_still_rejected():
    """室内场景 runner 不分段（爬升穿楼板），保存门同口径：不因分段而放行。"""
    with pytest.raises(ValueError, match="M2b 容量校验未通过"):
        validate_m2b_capacity(_wf("replica_hotel_0", _ring()))


# ---------- spawn 进场段指路（票61 用户实测两轮卡此；第1段=编辑器不绘制的直线爬升段）----------


def test_entry_hint_suggests_climb_top_when_approach_blocked():
    """spawn→WP1 斜穿楼（WP1 在楼对侧高空）：422 给出可插入的出生点上空衔接点坐标。"""
    wps = [(-230.0, -180.0, 35.0), (-240.0, -170.0, 35.0)]  # 本体腿 35m 全清,仅进场段切楼
    with pytest.raises(ValueError) as exc:
        validate_m2b_capacity(_wf("mill19_building", wps))
    msg = str(exc.value)
    assert "第1段(spawn→WP1)" in msg
    assert "建议在 WP1 前插入出生点上空衔接航点" in msg
    assert "x=5.3, y=34.1, z=35" in msg  # 衔接点=spawn 原地爬升顶,z=WP1 高度即清


def test_entry_hint_falls_back_when_wp1_too_low():
    """WP1 自身在楼体上空低高度：任何衔接点都救不了（下降段仍切楼）→ 指引改 WP1。"""
    wps = [(-50.0, -35.7, 20.0), (-60.0, -30.0, 20.0)]
    with pytest.raises(ValueError) as exc:
        validate_m2b_capacity(_wf("mill19_building", wps))
    msg = str(exc.value)
    assert "第1段(spawn→WP1)" in msg
    assert "把 WP1 移到出生侧/抬到 ≥30m" in msg
    assert "建议在 WP1 前插入" not in msg
