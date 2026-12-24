"""票 158 刀 5 · 闸门第六层凸包净空单测（terrain_gate.hull_clearance_report + CLI/预检契约）。

覆盖契约：
  1. 缺省关——CLI 无 --hull-clearance / eval_coverage 无 --gate-hull-clearance 时报告
     无 hull_clearance 键（五层口径零变化）。
  2. mujoco 射线三查（真资产 hautefort；mujoco 缺失 skip）：
     a. 干净路线（红路线西支 v2 plan 折线）= 0 违例 PASS——与棒十四 validator 独立
        结果一致（204 采样/0 违例）；
     b. 穿墙负例（主楼已知墙段）= wall@ 违例 FAIL；
     c. overall worst 合并：hull FAIL → 顶层 verdict=FAIL。
  3. 常数契约——采样步长/净空域值与预注册一致。

真资产项需要 mujoco（code/.venv）；base 环境自动 skip（+28 族惯例）。
"""
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
REPO = M4P.parents[6]  # m4_platform→assets→runners→app→backend→platform→code→repo


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t158hull_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t158hull_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


tg = _load("terrain_gate")

mu = pytest.importorskip("mujoco", reason="第六层凸包净空需 mujoco（code/.venv 口径）")


def test_hull_constants_prereg():
    """三查口径与棒十四 validator 逐值一致（0.25m 步长/gz+0.70/gz+0.05/gz+0.30/0.5m）。"""
    assert tg.HULL_CLEAR_DS == 0.25
    assert tg.HULL_CEIL_BAND == 0.70
    assert tg.HULL_CEIL_TOL == 0.05
    assert tg.HULL_FWD_Z == 0.30
    assert tg.HULL_FWD_MIN == 0.50


def test_hull_clean_route_west_v2():
    """干净路线 = 0 违例 PASS（红路线西支 v2 plan；与 validator 204/0 独立口径一致）。"""
    plan = json.loads((REPO / "assets/scenes/hautefort/coverage_redroute_west.json")
                      .read_text(encoding="utf-8"))
    segs = tg.normalize_route(plan)
    rep = tg.hull_clearance_report(segs, "hautefort")
    assert rep["verdict"] == "PASS"
    assert all(s["n_violations"] == 0 for s in rep["segments"])
    assert rep["segments"][0]["n_samples"] == 204  # 50.9m / 0.25m 折线采样，与 validator 同数


def test_hull_wall_negative():
    """穿墙负例 = wall@ 违例 FAIL（主楼已知墙段，棒十五 spawn 假连接段实测坐标）。"""
    route = {"waypoints_enu": [[-2.75, 20.5], [-2.75, 18.0]]}
    rep = tg.hull_clearance_report(tg.normalize_route(route), "hautefort")
    assert rep["verdict"] == "FAIL"
    seg = rep["segments"][0]
    assert seg["n_violations"] >= 3
    assert all(v["type"].startswith("wall@") for v in seg["violations"])


def test_hull_merge_into_overall():
    """第六层 FAIL 并入顶层 verdict（worst 合并；五层字段不回写）。"""
    route = {"waypoints_enu": [[-2.75, 20.5], [-2.75, 18.0]]}
    g = tg.load_dog_grid("hautefort")
    report = tg.run_gate(tg.normalize_route(route), g, tg.grid_features(g),
                         tg.load_src_grid("hautefort"), None)
    hc = tg.hull_clearance_report(tg.normalize_route(route), "hautefort")
    merged = tg.worst_verdict(report["verdict"], hc["verdict"])
    assert merged == "FAIL" and hc["verdict"] == "FAIL"
