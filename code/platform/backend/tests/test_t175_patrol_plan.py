"""票 175 · 自定义范围巡检建图规划单测(纯逻辑:多边形栅格化/蛇形主案/窄区周界环
回退/转置适配/start 载荷校验;不拉仿真,合成可走栅格 monkeypatch scenes_root)。"""
import json
from pathlib import Path

import numpy as np
import pytest

from app.services import patrol_plan as pp
from app.services.patrol import PatrolError


@pytest.fixture()
def scene_root(tmp_path, monkeypatch):
    """合成场景库:big=30×40m 全可走;narrow=4m 可走带(窄区回退)。"""
    root = tmp_path / "scenes"
    big = root / "big"
    big.mkdir(parents=True)
    np.savez(big / "coverage_walk.npz", walk=np.ones((61, 81), dtype=bool),
             meta_res=np.float64(0.5), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
    (big / "dog_loop.json").write_text(json.dumps(
        {"spawn_enu": [5.0, 5.0, 0.0], "waypoints_enu": [[5, 5]], "loop": True}), encoding="utf-8")
    narrow = root / "narrow"
    narrow.mkdir(parents=True)
    walk2 = np.zeros((13, 81), dtype=bool)
    walk2[2:10, :] = True  # 4m 可走带
    np.savez(narrow / "coverage_walk.npz", walk=walk2,
             meta_res=np.float64(0.5), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
    (narrow / "dog_loop.json").write_text(json.dumps(
        {"spawn_enu": [5.0, 2.0, 0.0], "waypoints_enu": [[5, 2]], "loop": True}), encoding="utf-8")
    monkeypatch.setattr(pp, "scenes_root", lambda: root)
    return root


def test_polygon_mask_square():
    """射线法栅格化:方形范围格中心命中数 ≈ 面积/格面积。"""
    m = pp.polygon_mask([[2.0, 2.0], [10.0, 2.0], [10.0, 8.0], [2.0, 8.0]],
                        nx=30, ny=25, res=0.5, x0=0.0, y0=0.0)
    expect = 16 * 12  # 8m×6m / 0.25m²
    assert abs(int(m.sum()) - expect) <= 8  # 边缘格中心半开区间容差
    assert m[0, 0] is np.False_ or not m[0, 0]  # 范围外为假


def test_shoelace_area():
    assert pp.shoelace_area([[0, 0], [4, 0], [4, 3], [0, 3]]) == pytest.approx(12.0)


def test_plan_serpentine_main(scene_root):
    """宽大范围:蛇形主案,航点全落可走域,统计面积=范围∩可走。"""
    poly = [[4.0, 4.0], [30.0, 4.0], [30.0, 22.0], [4.0, 22.0]]
    plan = pp.plan_custom_range("big", poly, spacing=6.0)
    assert plan["mode"] == "serpentine" and plan["loop"] is False
    assert plan["n_waypoints"] >= 2 and plan["n_lanes"] >= 2
    assert plan["polygon_area_m2"] == pytest.approx(468.0, abs=1.0)
    assert plan["walkable_area_m2"] == pytest.approx(468.0, abs=8.0)
    assert plan["fallback_reason"] == ""
    for x, y in plan["waypoints_enu"]:  # 验收硬条件:航点全部落可走栅格
        ix, iy = int((x - 0.0) / 0.5), int((y - 0.0) / 0.5)
        assert np.load(scene_root / "big" / "coverage_walk.npz")["walk"][iy, ix]


def test_plan_tall_range_transpose(scene_root):
    """竖长范围(转置规划):lane 轴映射回原系后航点仍在范围内。"""
    poly = [[4.0, 4.0], [12.0, 4.0], [12.0, 28.0], [4.0, 28.0]]
    plan = pp.plan_custom_range("big", poly, spacing=6.0)
    assert plan["mode"] == "serpentine"
    assert all(3.5 <= x <= 12.5 and 3.5 <= y <= 28.5 for x, y in plan["waypoints_enu"])


def test_plan_narrow_falls_back_perimeter(scene_root):
    """窄区退化守卫:最小边 < lane 间距 → 周界环回退(loop=True+reason 提示)。"""
    poly = [[4.0, 0.5], [30.0, 0.5], [30.0, 5.0], [4.0, 5.0]]
    plan = pp.plan_custom_range("narrow", poly)  # 默认 spacing=12 > 4m 带
    assert plan["mode"] == "perimeter" and plan["loop"] is True
    assert "窄区退化" in plan["fallback_reason"] and "128a" in plan["fallback_reason"]
    assert plan["n_waypoints"] >= 8
    walk = np.load(scene_root / "narrow" / "coverage_walk.npz")["walk"]
    for x, y in plan["waypoints_enu"]:  # 周界环航点同样全落可走域
        ix, iy = int(x / 0.5), int(y / 0.5)
        assert walk[iy, ix]


def test_plan_range_mask(scene_root):
    """range_mask 位图:范围∩可走,行序 y 增;格数=range_walkable_cells(覆盖核算分母同源)。"""
    poly = [[4.0, 4.0], [30.0, 4.0], [30.0, 22.0], [4.0, 22.0]]
    plan = pp.plan_custom_range("big", poly, spacing=6.0)
    m = plan["range_mask"]
    assert m["nx"] * m["ny"] == sum(r.count("1") for r in m["rows"]) + \
        sum(r.count("0") for r in m["rows"])
    assert sum(r.count("1") for r in m["rows"]) == plan["range_walkable_cells"]
    assert m["res"] == plan["grid_res_m"]
    # 掩码内任一 '1' 格中心应落在多边形 bbox 内(裁剪窗语义)
    ys, xs = np.where(np.array([[c == "1" for c in row] for row in m["rows"]]))
    assert len(xs) == plan["range_walkable_cells"]
    wx = m["x0"] + (xs + 0.5) * m["res"]
    wy = m["y0"] + (ys + 0.5) * m["res"]
    assert wx.min() >= 3.5 and wx.max() <= 30.5 and wy.min() >= 3.5 and wy.max() <= 22.5


def test_plan_rejects_bad_ranges(scene_root):
    """错误路径:顶点不足/超栅格/无 npz/可走交叠不足,全数拒绝。"""
    with pytest.raises(PatrolError, match="至少"):
        pp.plan_custom_range("big", [[1, 1], [2, 2]])
    with pytest.raises(PatrolError, match="超出"):
        pp.plan_custom_range("big", [[100, 100], [110, 100], [110, 110], [100, 110]])
    with pytest.raises(PatrolError, match="coverage_walk"):
        pp.plan_custom_range("nope", [[1, 1], [5, 1], [5, 5], [1, 5]])
    tiny = [[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]]  # 面积 1m² < 下限
    with pytest.raises(PatrolError, match="过小"):
        pp.plan_custom_range("big", tiny)
    # 全不可走范围(栅格外多边形贴边):可走格不足
    with pytest.raises(PatrolError):
        pp.plan_custom_range("narrow", [[0.5, 10.5], [3, 10.5], [3, 12], [0.5, 12]])


def test_validate_custom_plan():
    vp = pp.validate_custom_plan({"waypoints": [[1, 2], [3, 4]], "loop": True})
    assert vp["loop"] is True and len(vp["waypoints"]) == 2
    assert vp["meta"]["profile"] == "custom_range"
    assert pp.validate_custom_plan(None) is None
    with pytest.raises(PatrolError, match="为空"):
        pp.validate_custom_plan({"waypoints": []})
    with pytest.raises(PatrolError, match="非有限"):
        pp.validate_custom_plan({"waypoints": [[1, float("nan")]]})
    with pytest.raises(PatrolError, match="过多"):
        pp.validate_custom_plan({"waypoints": [[0, 0]] * (pp.WP_MAX + 1)})
