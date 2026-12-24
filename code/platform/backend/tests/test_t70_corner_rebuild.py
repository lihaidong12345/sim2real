"""票70 贴楼转角参考弦改锚 一致性测试——源断言 + 事件几何回归 + 看门狗时长口径，不跑 SITL。

事件实锤（0927 实飞 point-2-point seg2，证据 .scratch/evidence/t70-corner-clamp/）：
推进门在 end_pt 2.0m 内触发时机体正处磨坊东南角墙缝瞬态位，planNextWaypoint 从瞬时
odom 重建的两点参考弦整段贴墙（距墙面 0.2~0.5m，膨胀带内）→ 票63 弦钳制把局部目标
拉到墙面 0.59m 处 → 机体跟飞 → rebound「轨迹终点在障内」连败 → 票66 钳制到达门
自停，距可达航点 3.5m 冻结。修复=推进时参考弦改锚被推进离开的航点（保存门逐段
验真过的航段）；wp_id_=0 保持 odom 锚定上游语义。同票修看门狗文案：旧输出把 trace
总时长 elapsed 冒充"无移动"时长（实飞打了 151s，真实静止 ~25s）。
"""
import contextlib
import importlib.util
import io
import math
import sys
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
ASSETS = BACKEND / "app" / "runners" / "assets"
CPP_FSM = ASSETS / "m2b_overlay" / "src" / "ego_planner" / "src" / "ego_replan_fsm.cpp"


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
    rows = []
    t = start_t
    for i in range(int(fly_s * hz)):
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
    mod = _load("m2b_stag_check_t70", ASSETS / "m2b_stag_check.py")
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


# ---------------------------------------------------------------------------
# 事件几何常量（seg2 出生点相对帧=odom 帧；来源见 .scratch/evidence/t70-corner-clamp/
# README：墙面采样=obstacles.csv x∈[386,400] 按 y 2m 档 xmax（z 带 0.3~27.1m 全覆盖
# 飞行高度）；航点=seg2/route.waypoints 与 wp_params.yaml waypoint27/28；事件位置=
# trace.csv t+124s 与 planner.log clamp 行）。
_FACE_EAST = [  # 磨坊东墙面 (x, y) 采样，自南向北
    (388.67, -15.0), (388.75, -13.5), (388.84, -11.5), (388.92, -9.5),
    (389.01, -7.5), (389.09, -5.5),
]
_WP27 = (390.45, -16.37)          # 用户航点（推进前 end_pt）
_WP28 = (390.92, -5.12)           # 推进后 end_pt（wp_params waypoint28）
_ADVANCE_ODOM = (388.60, -16.35)  # 推进门触发瞬间的机体位置（trace t+123.3s）
_CLAMP_PT = (389.30, -13.08)      # 票63 弦钳制落点（planner.log t=0.890625 行）


def _pt_seg_dist(p, a, b) -> float:
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _min_face_dist(a, b) -> float:
    return min(_pt_seg_dist(f, a, b) for f in _FACE_EAST)


def test_t70_incident_geometry_old_chord_grazes_new_chord_clears():
    """事件几何回归：旧锚（瞬时 odom）参考弦贴墙 ≤0.55m；新锚（航点）参考弦 ≥1.5m。"""
    old_min = _min_face_dist(_ADVANCE_ODOM, _WP28)
    new_min = _min_face_dist(_WP27, _WP28)
    assert old_min <= 0.55, f"事件参考弦应贴墙(实测 {old_min:.2f}m)"
    assert new_min >= 1.5, f"航点锚参考弦应净宽(实测 {new_min:.2f}m)"
    # 钳制落点贴墙（机体被引离已达航点后冻结处的邻域特征）
    assert _pt_seg_dist(_CLAMP_PT, _FACE_EAST[0], _FACE_EAST[1]) <= 0.7


def test_t70_fsm_rebuild_anchors_completed_waypoint():
    """FSM 源断言：planNextWaypoint 推进时参考弦锚定被推进离开的航点，非瞬时 odom。"""
    cpp = CPP_FSM.read_text(encoding="utf-8")
    assert "票70" in cpp
    for frag in (
        "has_prev_wp",                     # 锚定守卫
        "wps_[wp_id_ - 1]",                # 参考弦起点=被推进离开的航点
        "planGlobalTraj(ref_start",        # 重建走锚定起点
        "Eigen::Vector3d::Zero() : odom_vel_",  # 锚定时起步速度取零
    ):
        assert frag in cpp, f"ego_replan_fsm.cpp 缺 {frag}"
    # 上游语义保留：wp_id_=0（首航点/循环重启/手动目标）仍 odom 锚定
    assert ": odom_pos_;" in cpp


def test_t70_stag_reports_true_stationary_duration(tmp_path: Path):
    """看门狗文案回归：报真实静止时长，不再拿 trace 总时长（elapsed）冒充。"""
    trace = tmp_path / "trace.csv"
    _fly_then_freeze(trace, fly_s=80.0, freeze_s=30.0)
    out = _run_stag(trace, 240)
    assert "已 30s 无移动" in out, out          # 真实静止 30s（旧码打 elapsed=110s）
    assert "已 110s" not in out
    assert "78.8" in out and "票63" in out      # 位置与票标保留（既有口径不回退）
    # 长冻结同样如实：冻 100s → 报 100s（elapsed=180s）
    trace2 = tmp_path / "trace2.csv"
    _fly_then_freeze(trace2, fly_s=80.0, freeze_s=100.0)
    out2 = _run_stag(trace2, 240)
    assert "已 100s 无移动" in out2, out2
    assert "已 180s" not in out2


def test_t70_runner_label_neutral():
    """runner 失败文案中性化：不再断言唯一成因「规划器连败」（0927 实锤还有
    贴障钳制到达自停同形态）；判定细节以任务流 STAGNATION_ABORT 行为准。"""
    m2b_py = (BACKEND / "app" / "runners" / "m2b.py").read_text(encoding="utf-8")
    assert "轨迹停滞中止" in m2b_py            # 票63 既有断言口径保留
    assert "悬停停滞看门狗" in m2b_py
    assert "规划器连败悬停特征" not in m2b_py
    stag = (ASSETS / "m2b_stag_check.py").read_text(encoding="utf-8")
    assert "_stationary_duration_s" in stag
    assert "规划器连败悬停特征" not in stag
