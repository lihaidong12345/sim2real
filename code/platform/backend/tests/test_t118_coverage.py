"""票 118 · 覆盖巡检规划纯几何单测(蛇形/弧/S 过渡/无拐角构造——无 mujoco,base 直跑)。"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from coverage_plan import (arc_waypoints, lane_segments, quarter_arc,  # noqa: E402
                           serpentine, s_transit)


def _meta(x0=-50.0, y0=-30.0, nx=101, ny=61, res=1.0):
    return {"res": res, "x0": x0, "y0": y0, "nx": nx, "ny": ny,
            "bbox": ([x0, y0, 0.0], [x0 + (nx - 1) * res, y0 + (ny - 1) * res, 0.0])}


def _open_walk(meta):
    return np.ones((meta["ny"], meta["nx"]), dtype=bool)


def test_lane_segments_runs_and_filter():
    meta = _meta()
    walk = _open_walk(meta)
    # y=0 行(row 30)从格 40-59 开洞 → 两段 [0..39] / [60..100]
    walk[30, 40:60] = False
    segs = lane_segments(walk, meta, y=0.0, min_seg_m=5.0, inset_m=0.5)
    assert len(segs) == 2
    # 世界系:x0 + (ix+0.5)*res ± inset
    assert segs[0] == (-49.0, -11.0)
    assert segs[1] == (11.0, 50.0)
    # min_seg 过滤:两段均 38m,阈值 45 → 全滤除
    segs2 = lane_segments(walk, meta, y=0.0, min_seg_m=45.0, inset_m=0.5)
    assert segs2 == []


def test_arc_waypoints_half_circle_geometry():
    pts = arc_waypoints(0.0, 0.0, 0.0, 10.0, r=5.0)  # 半径 5,直距 10 = 标准半圆
    arr = np.asarray(pts)
    # 终点 = (0,10);中段点距圆心 (0,5) 恒 5
    assert abs(arr[-1][0]) < 1e-6 and abs(arr[-1][1] - 10.0) < 1e-6
    mid = arr[len(arr) // 2]
    assert abs(np.hypot(mid[0] - 0.0, mid[1] - 5.0) - 5.0) < 0.05
    # 连续性:相邻航点距 ≤ 弧步长(30° × 5m ≈ 2.62m)
    steps = np.hypot(np.diff(arr[:, 0]), np.diff(arr[:, 1]))
    assert float(steps.max()) < 3.0


def test_quarter_arc_radius_and_heading():
    pts, h = quarter_arc([0.0, 0.0], 0.0, +1.0, r=5.0)  # 东行 CCW → 北
    arr = np.asarray(pts)
    assert abs(h - np.pi / 2) < 1e-9
    assert abs(arr[-1][0] - 5.0) < 1e-6 and abs(arr[-1][1] - 5.0) < 1e-6  # 圆心 (0,5)
    # 西行 CW → 北:落点 (-5, +5)
    pts2, h2 = quarter_arc([0.0, 0.0], np.pi, -1.0, r=5.0)
    arr2 = np.asarray(pts2)
    assert abs(h2 - np.pi / 2) < 1e-9 and abs(arr2[-1][0] + 5.0) < 1e-6


def test_s_transit_smooth_no_corner():
    """S 过渡:航向 90° 渐变,相邻航点夹角小(无拐角);终段落在目标 lane。"""
    pts, pend = s_transit([80.0, -20.0], 0.0, y_to=20.0, h_to=np.pi, r=5.0)
    arr = np.asarray(pts, dtype=float)
    allp = np.vstack([[[80.0, -20.0]], arr])
    d = np.hypot(*(allp[1:] - allp[:-1]).T)
    assert float(d.max()) < 5.5  # 直行段 5m 步长,弧段更短
    headings = np.mod(np.arctan2(allp[1:, 1] - allp[:-1, 1], allp[1:, 0] - allp[:-1, 0]), 2 * np.pi)
    last_h = np.mod(np.pi, 2 * np.pi)
    turn = np.abs(np.diff(np.append(headings, last_h))) % (2 * np.pi)
    turn = np.minimum(turn, 2 * np.pi - turn)
    # 「无拐角」口径:相邻段航向变化 ≤ 弧步长对应角(22.5° 步 → 25° 裕度;直行段 0)
    assert float(turn.max()) < np.deg2rad(25.0), f"max turn {np.rad2deg(turn.max()):.1f}°"
    assert abs(pend[1] - 20.0) < 1e-6  # 落在目标 lane


def test_serpentine_spawn_lane_first_and_align():
    """访问序=spawn lane 起;lane0 方向=spawn 航向符号;首航点在 spawn 段内。"""
    meta = _meta()
    walk = _open_walk(meta)
    wps, lanes, unc, plen, transits = serpentine(
        walk, meta, [0.0, 0.0], 0.0, spacing=10.0, turn_r=5.0)
    assert lanes[0]["y"] == 0.0 and lanes[0]["direction"] == "east"
    assert wps[0] == [0.0, 0.0]  # 从 spawn 直入
    # 全部 lane y 是 spacing 格点且含 spawn y
    ys = [l["y"] for l in lanes]
    assert 0.0 in ys
    assert all(abs((y - 0.0) % 10.0) < 1e-6 for y in ys)
    # 方向交替
    dirs = [l["direction"] for l in lanes]
    assert all(d != dirs[i + 1] for i, d in enumerate(dirs[:-1]))
    # spawn 航向朝西 → lane0 west
    wps2, lanes2, *_ = serpentine(walk, meta, [0.0, 0.0], np.pi, spacing=10.0, turn_r=5.0)
    assert lanes2[0]["direction"] == "west"


def test_serpentine_arc_radius_floor():
    """相邻 lane 掉头弧:逐段航向变化 ≤ 弧步长角(30°+裕度)= 曲率受限无拐角。"""
    meta = _meta()
    walk = _open_walk(meta)
    wps, lanes, unc, plen, _t = serpentine(walk, meta, [0.0, 0.0], 0.0,
                                           spacing=10.0, turn_r=5.0)
    arr = np.asarray([[0.0, 0.0]] + wps, dtype=float)
    seg = arr[1:] - arr[:-1]
    h = np.arctan2(seg[:, 1], seg[:, 0])
    turn = np.abs(np.diff(h)) % (2 * np.pi)
    turn = np.minimum(turn, 2 * np.pi - turn)
    assert float(turn.max()) < np.deg2rad(31.0), f"max turn {np.rad2deg(turn.max()):.1f}°"


def test_serpentine_blocked_lanes_noted():
    """整行被堵的 lane 跳过;断头段入 uncovered(诚实标注)。"""
    meta = _meta()
    walk = _open_walk(meta)
    walk[40, :] = False  # y=+10 整行堵死 → 该 lane 跳过
    walk[30, 50:70] = False  # y=0 打洞 → 断头段
    wps, lanes, unc, plen, _t = serpentine(walk, meta, [0.0, 0.0], 0.0,
                                           spacing=10.0, turn_r=5.0)
    assert all(l["y"] != 10.0 for l in lanes)
    assert any(u["y"] == 0.0 for u in unc)
