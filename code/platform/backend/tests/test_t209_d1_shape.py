"""票 209 刀 2 · D1 形状约束规划器单测(纯逻辑:折弯弦数/折弯几何/lawnmower 蛇形/
弦长带拒绝/环带幅度上限/入场纪律;不拉仿真,合成可走栅格 monkeypatch scenes_root)。
纪律:plan_custom_range(legacy)本体零触碰=golden bitwise 锚(test_t175 覆盖);本文件
只测门开档 plan_custom_range_d1 与 D1 几何件。"""
import json
import math

import numpy as np
import pytest

from app.services import patrol_plan as pp
from app.services.patrol import PatrolError


@pytest.fixture()
def scene_root(tmp_path, monkeypatch):
    """合成场景库:big=30×40m 全可走(spawn 5,5);env8=同 big+8 点椭圆 dog_loop
    (rx1.8/ry2.0 c=(5,5)·amp 2.0=包络提取用)。"""
    root = tmp_path / "scenes"

    def mk(name, dog_loop_wps):
        d = root / name
        d.mkdir(parents=True)
        np.savez(d / "coverage_walk.npz", walk=np.ones((61, 81), dtype=bool),
                 meta_res=np.float64(0.5), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
        (d / "dog_loop.json").write_text(json.dumps(
            {"spawn_enu": [5.0, 5.0, 0.0], "waypoints_enu": dog_loop_wps, "loop": True}),
            encoding="utf-8")

    mk("big", [[5, 5]])
    oct8 = [[round(5 + 1.8 * math.cos(math.pi * 2 * k / 8), 3),
             round(5 + 2.0 * math.sin(math.pi * 2 * k / 8), 3)] for k in range(8)]
    mk("env8", oct8)
    monkeypatch.setattr(pp, "scenes_root", lambda: root)
    return root


def test_d1_gate_default():
    """门控缺省=lawnmower(票 209 刀 3 已翻转=用户拍板面·prereg_t264_e2e 冻结
    593355f2;legacy 直调面 golden 锚=t263 F1~F9 与显式 shape="arc" 档均零触)。"""
    assert pp.D1_SHAPE_DEFAULT == "lawnmower"
    assert pp.SHAPE_LAWNMOWER == "lawnmower"


def test_d1_fold_n_table():
    """弦长带可行 n 表(prereg §1.3 冻结值):4.6→5/3.8→4/12→13·2.0/6.0→无可行。"""
    lo, hi = pp.D1_SEG_BAND_FALLBACK
    assert pp._feasible_fold_n(4.6, lo, hi) == 5
    assert pp._feasible_fold_n(3.8, lo, hi) == 4
    assert pp._feasible_fold_n(12.0, lo, hi) == 13
    assert pp._feasible_fold_n(2.0, lo, hi) is None
    assert pp._feasible_fold_n(6.0, lo, hi) is None   # n=6 弦 1.553>n=7 弦 1.335 带隙


def test_d1_fold_geometry():
    """折弯几何:n=5/span4.6 → 弦 1.4215∈带·内点转角步 36°·lane 接续 18°(含 lane 来向)。"""
    pts = pp._fold_interior_pts(0.0, 0.0, 4.6, 5, east=True)
    assert len(pts) == 4
    chain = [[0.0, 0.0]] + pts + [[0.0, 4.6]]
    ch = [math.dist(chain[i], chain[i + 1]) for i in range(len(chain) - 1)]
    for c in ch:
        assert c == pytest.approx(4.6 * math.sin(math.pi / 10), abs=1e-3)
    dirs = [math.atan2(chain[i + 1][1] - chain[i][1], chain[i + 1][0] - chain[i][0])
            for i in range(len(chain) - 1)]
    turns = [abs(math.degrees(dirs[i] - dirs[i - 1])) for i in range(1, len(dirs))]
    assert max(turns) == pytest.approx(36.0, abs=0.1)   # 内点转角步=180/n
    junction = abs(math.degrees(dirs[0]))               # lane 来向(东=0°)→首弦
    assert junction == pytest.approx(18.0, abs=0.1)     # 接续=半步 90/n
    west = pp._fold_interior_pts(0.0, 0.0, 4.6, 5, east=False)
    assert all(p[0] < 0 for p in west)                # 西行折弯外凸 −x


def test_d1_lawnmower_serpentine(scene_root):
    """宽大范围门开档:直线带+折弯(弦∈带/转角≤45°·audit n_over=0)·航点全可走。
    注:legacy 访问序 lane0→顶行跨带跳(span 13.8m)→该折 n=15(弦 1.442∈带)=per-fold
    span 定 n 设计行为;相邻折(span 4.6)n=5。"""
    poly = [[4.0, 2.0], [30.0, 2.0], [30.0, 22.0], [4.0, 22.0]]
    plan = pp.plan_custom_range_d1("big", poly, spacing=4.6)
    assert plan["mode"] == "serpentine" and plan["shape_mode"] == "lawnmower"
    assert plan["n_lanes"] == 4 and plan["d1"]["folds"]
    assert plan["d1"]["entry_mode"] == "absorb_align" and plan["d1"]["d0"] == 1
    assert plan["curvature"]["n_over_domain"] == 0
    assert plan["curvature"]["max_turn_deg"] <= 45.0
    lo, hi = pp.D1_SEG_BAND_FALLBACK
    assert {f["n"] for f in plan["d1"]["folds"]} == {5, 15}   # 相邻 span/跨带跳 span
    assert lo - pp.D1_SEG_BAND_TOL <= plan["d1"]["fold_chord_realized_m"][0] \
        and plan["d1"]["fold_chord_realized_m"][1] <= hi + pp.D1_SEG_BAND_TOL
    walk = np.load(scene_root / "big" / "coverage_walk.npz")["walk"]
    for x, y in plan["waypoints_enu"]:                # 验收硬条件:航点全落可走栅格
        assert walk[int(y / 0.5), int(x / 0.5)]
    # 全路径相邻段转角重测(独立于 audit·R3 形态)
    wps = plan["waypoints_enu"]
    dirs = [math.atan2(wps[i + 1][1] - wps[i][1], wps[i + 1][0] - wps[i][0])
            for i in range(len(wps) - 1)]
    turns = [abs(math.degrees(math.atan2(math.sin(d2 - d1), math.cos(d2 - d1))))
             for d1, d2 in zip(dirs, dirs[1:])]
    assert max(turns) <= 45.0 + 1e-6


def test_d1_spacing_infeasible_reject(scene_root):
    """间距 2.0m:无弦数 n 使弦长入带 → PatrolError「折弯」+可行带列表(诚实拒出)。"""
    with pytest.raises(PatrolError) as e:
        pp.plan_custom_range_d1("big", [[4, 2], [30, 2], [30, 22], [4, 22]], spacing=2.0)
    assert "折弯" in str(e.value)


def test_d1_ring_amp_cap(scene_root):
    """环带幅度上限(dog_loop 包络 amp 2.0):大范围回退环 7.2m>2.0 → 拒;
    口袋内 2.8m 环 1.98≤2.0 → PASS+amp 记录。"""
    with pytest.raises(PatrolError) as e:
        pp.plan_custom_range_d1("env8", [[0, 1], [12, 1], [12, 9], [0, 9]], spacing=9.0)
    assert "环带幅度" in str(e.value)
    plan = pp.plan_custom_range_d1("env8", [[3.6, 3.6], [6.4, 3.6], [6.4, 6.4], [3.6, 6.4]],
                                   spacing=9.0)
    assert plan["mode"] == "perimeter" and plan["shape_mode"] == "lawnmower"
    assert plan["d1"]["ring_amp_m"] <= plan["d1"]["amp_cap_m"] + 1e-9


def test_d1_entry_reject(scene_root):
    """入场纪律:范围整体在 spawn 北 10m(入场航向差 ≈91°>45°)→ PatrolError「入口」。
    ( crab 横移锥外=纯侧移原地踏步域·t261 在册根因)"""
    with pytest.raises(PatrolError) as e:
        pp.plan_custom_range_d1("big", [[4, 10], [30, 10], [30, 20], [4, 20]], spacing=4.6)
    assert "入口" in str(e.value)
