"""票 118 · grid_map 纯逻辑单测（三态积分/Bresenham/快照统计——无 mujoco，base 直跑）。"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from grid_map import FREE, GridMap, OCCUPIED, UNKNOWN, _bresenham  # noqa: E402


def test_bbox_grid_dims():
    g = GridMap.from_bbox(res=0.5, bbox=(0.0, 0.0, 10.0, 5.0))
    assert (g.nx, g.ny) == (21, 11)
    assert g.hits.shape == (11, 21)
    assert g.snapshot().sum() == 0  # 全 unknown


def test_hit_and_miss_integration():
    g = GridMap.from_bbox(res=1.0, bbox=(0.0, 0.0, 10.0, 10.0))
    # 原点 (5.5,5.5) → +x 方向:5m 命中(墙),-x 方向:10m miss(量程端点)
    endpoints = np.array([[10.5, 5.5], [-4.5, 5.5]], dtype=float)
    hit_mask = np.array([True, False])
    g.integrate(5.5, 5.5, endpoints, hit_mask)
    snap = g.snapshot()
    ix_hit, iy = g.cell(10.5, 5.5)
    assert snap[iy, ix_hit] == OCCUPIED
    ix_miss, _ = g.cell(-4.5, 5.5)
    assert snap[5, ix_miss] == FREE          # miss 端点格观察到的是 free
    for ix in range(6, 10):                   # 墙前沿途 = free
        assert snap[5, ix] == FREE
    assert snap[5, 5] == FREE                 # 原点格被穿越
    st = g.stats()
    assert st["occupied"] == 1 and st["free"] > 5 and st["unknown"] > 0
    assert st["observed_frac"] > 0


def test_wall_interior_occupied_majority():
    """墙内格只被命中不被穿越——重复扫描后保持 occupied(静态场景口径)。"""
    g = GridMap.from_bbox(res=0.25, bbox=(0.0, 0.0, 8.0, 8.0))
    # 模拟三向打墙:原点在 (1,1), 墙在 x=6 平面
    for yaw_src in [(1.0, 1.0), (1.0, 7.0), (7.0, 4.0)]:
        ox, oy = yaw_src
        ang = float(np.arctan2(4.0 - oy, 6.0 - ox))
        d = float(np.hypot(6.0 - ox, 4.0 - oy))
        ep = np.array([[ox + d * np.cos(ang), oy + d * np.sin(ang)]])
        g.integrate(ox, oy, ep, np.array([True]))
    snap = g.snapshot()
    ix, iy = g.cell(6.0, 4.0)
    assert snap[iy, ix] == OCCUPIED


def test_out_of_bounds_rays_clipped():
    """端点越界的 ray:沿途界内格仍被积分,不抛错。"""
    g = GridMap.from_bbox(res=0.5, bbox=(0.0, 0.0, 5.0, 5.0))
    g.integrate(2.5, 2.5, np.array([[100.0, 2.5]]), np.array([False]))
    snap = g.snapshot()
    assert snap[5, 5] == FREE
    assert snap[5, 10] == FREE  # x=5.25 → ix=10 界内最后格
    assert g.stats()["free"] > 0


def test_cell_world_roundtrip():
    g = GridMap.from_bbox(res=0.25, bbox=(-72.94, -32.52, 85.7, 32.52))
    for (x, y) in [(0.0, 0.0), (77.7, -20.6), (-70.0, 30.0)]:
        wx, wy = g.world(*g.cell(x, y))
        assert abs(wx - x) <= g.res and abs(wy - y) <= g.res


def test_bresenham_path():
    pts = list(_bresenham(0, 0, 3, 0))
    assert pts == [(0, 0), (1, 0), (2, 0), (3, 0)]
    pts = list(_bresenham(0, 0, 0, 3))
    assert pts == [(0, 0), (0, 1), (0, 2), (0, 3)]
    diag = list(_bresenham(0, 0, 2, 2))
    assert diag[0] == (0, 0) and diag[-1] == (2, 2)
    assert all(abs(dx - dy) <= 1 for (dx, dy) in diag)  # 对角不离散跳格
