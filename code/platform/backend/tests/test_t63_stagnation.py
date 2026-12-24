"""票63 轨迹停滞看门狗 + FSM 连败升级/弦钳制 一致性测试——纯逻辑与脚本断言，不跑 SITL。

两锤实锤（0926/0927 实飞）：规划器连败 869/4205 次、机体悬停冻结 100s/130s，
链路全盲任务烧完时长。本票补三层：脚本侧停滞看门狗（本文件主体）、runner exit 43
映射、C++ overlay 弦钳制+连败升级标记（源码一致性断言）。
"""
import contextlib
import importlib.util
import io
import sys
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
ASSETS = BACKEND / "app" / "runners" / "assets"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_trace(path: Path, rows: list[tuple[float, float, float, float]]) -> None:
    lines = ["t,x,y,z"]
    lines += [f"{t:.3f},{x:.3f},{y:.3f},{z:.3f}" for t, x, y, z in rows]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _fly_then_freeze(path: Path, *, fly_s: float, freeze_s: float, hz: float = 30.0,
                     start_t: float = 1000.0, freeze_at: tuple = (78.85, -71.62, 20.44)):
    """起飞爬升→巡航移动→(可选)冻结：mimic seg2 实锤形态。"""
    rows = []
    t = start_t
    for i in range(int(fly_s * hz)):
        # 前 10s 垂直爬升，之后巡航平移
        z = min(20.0, 2.0 * (i / hz)) if i / hz < 10 else 20.0
        x = 0.0 if i / hz < 10 else 8.0 * (i / hz - 10)
        rows.append((t, x, 0.0, z))
        t += 1.0 / hz
    for _ in range(int(freeze_s * hz)):
        rows.append((t, *freeze_at))
        t += 1.0 / hz
    _write_trace(path, rows)
    return rows


def _run_stag(trace: Path, dur: float) -> str:
    mod = _load("m2b_stag_check", ASSETS / "m2b_stag_check.py")
    old = sys.argv
    buf = io.StringIO()
    try:
        sys.argv = [str(mod.__file__), str(trace), str(dur)]
        with contextlib.redirect_stdout(buf):
            rc = mod.main()
    finally:
        sys.argv = old
    assert rc == 0
    return buf.getvalue().strip()


def test_stag_detects_mid_mission_freeze(tmp_path: Path):
    # 巡航 80s 后冻结 30s（elapsed~110s，DUR 240 → 窗口在 60~195 判定区间内）
    trace = tmp_path / "trace.csv"
    _fly_then_freeze(trace, fly_s=80.0, freeze_s=30.0)
    out = _run_stag(trace, 240)
    assert "无移动" in out and "票63" in out
    assert "78.8" in out  # 冻结位置进原因行


def test_stag_silent_on_normal_flight(tmp_path: Path):
    trace = tmp_path / "trace.csv"
    _fly_then_freeze(trace, fly_s=110.0, freeze_s=0.0)
    assert _run_stag(trace, 240) == ""


def test_stag_grace_windows_and_short_files(tmp_path: Path):
    # 起飞前地面静置（elapsed≤60s grace 内冻结不判）
    trace = tmp_path / "a.csv"
    _fly_then_freeze(trace, fly_s=0.0, freeze_s=45.0, freeze_at=(0.0, 0.0, 0.05))
    assert _run_stag(trace, 240) == ""
    # 收尾降落保持（elapsed>DUR−45 不判）：DUR 120，飞 80 冻 30 → elapsed 110>75
    trace = tmp_path / "b.csv"
    _fly_then_freeze(trace, fly_s=80.0, freeze_s=30.0)
    assert _run_stag(trace, 120) == ""
    # 样本不足不判
    trace = tmp_path / "c.csv"
    _write_trace(trace, [(1000.0 + i / 30.0, 1.0, 2.0, 3.0) for i in range(20)])
    assert _run_stag(trace, 240) == ""
    # F, 冻结标记行不参与判定（票60 形态另有人管）
    trace = tmp_path / "d.csv"
    _fly_then_freeze(trace, fly_s=80.0, freeze_s=30.0)
    with open(trace, "a", encoding="utf-8") as fh:
        fh.write("F,1000.0,PX4 failsafe\n")
    assert "无移动" in _run_stag(trace, 240)


def test_t63_script_and_runner_wiring():
    """脚本看门狗接线 + runner exit 43 映射 + overlay 升级/钳制标记一致。"""
    sh = (ASSETS / "m2b_route_flight.sh").read_text(encoding="utf-8")
    for frag in ("m2b_stag_check.py", "STAGNATION_ABORT", "FAILSAFE_RC=43"):
        assert frag in sh, f"m2b_route_flight.sh 缺 {frag}"
    m2b_py = (BACKEND / "app" / "runners" / "m2b.py").read_text(encoding="utf-8")
    assert "退出码 43" in m2b_py and "轨迹停滞中止" in m2b_py
    cpp = (ASSETS / "m2b_overlay" / "src" / "ego_planner" / "src" / "ego_replan_fsm.cpp"
           ).read_text(encoding="utf-8")
    for frag in ("global chord blocked, local target clamped",  # 弦钳制（票63 根治）
                 "replan fail streak",                          # 连败 odom 重锚
                 "FSM_STUCK",                                   # 静默死锁诊断标记
                 "consecutive_replan_fails_"):
        assert frag in cpp, f"ego_replan_fsm.cpp 缺 {frag}"
    h = (ASSETS / "m2b_overlay" / "src" / "ego_planner" / "include" / "ego_planner"
         / "ego_replan_fsm.h").read_text(encoding="utf-8")
    assert "consecutive_replan_fails_" in h
