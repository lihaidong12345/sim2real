"""票 126 刀 1 · S 过渡落点段内校验单测(纯几何,无 mujoco,base 直跑)。
回归锚 = kannonzaki 顶 lane 西侧建筑区:自然落点在段外孤立可走岛,v1 落点+沿 lane
直行穿建筑;刀 1 后落点硬约束在目标 lane 可走段内(阶梯平移/北绕行择优)。"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from coverage_plan import _transit_candidates, s_transit, serpentine  # noqa: E402


def _meta(x0=-60.0, y0=-40.0, nx=141, ny=81, res=1.0):
    return {"res": res, "x0": x0, "y0": y0, "nx": nx, "ny": ny,
            "bbox": ([x0, y0, 0.0], [x0 + (nx - 1) * res, y0 + (ny - 1) * res, 0.0])}


def _open(meta):
    return np.ones((meta["ny"], meta["nx"]), dtype=bool)


def _block(walk, meta, xa, xb, ya, yb):
    """世界系矩形内置不可走(格心落界内)。"""
    res = meta["res"]
    for iy in range(meta["ny"]):
        Y = meta["y0"] + (iy + 0.5) * res
        if not (ya <= Y <= yb):
            continue
        for ix in range(meta["nx"]):
            X = meta["x0"] + (ix + 0.5) * res
            if xa <= X <= xb:
                walk[iy, ix] = False


def _max_turn_deg(pts):
    arr = np.asarray(pts, dtype=float)
    seg = arr[1:] - arr[:-1]
    h = np.arctan2(seg[:, 1], seg[:, 0])
    t = np.abs(np.diff(h)) % (2 * np.pi)
    return float(np.degrees(np.minimum(t, 2 * np.pi - t).max()))


def test_s_transit_x_land_staircase_geometry():
    """阶梯构造:落点=(x_land,y_to);无拐角(≤25°);y_jog 处存在水平直行段。"""
    pts, pend = s_transit([0.0, -20.0], 0.0, y_to=20.0, h_to=0.0, r=5.0, x_land=30.0, y_jog=0.0)
    assert abs(pend[0] - 30.0) < 1e-9 and abs(pend[1] - 20.0) < 1e-9
    assert _max_turn_deg([[0.0, -20.0]] + pts) < 25.0
    jog_row = [p for p in pts if abs(p[1] - 0.0) < 1e-9]
    assert len(jog_row) >= 2  # 平移直行 ≥2 枚航点(30m 平移)


def test_s_transit_plain_when_x_land_near_natural():
    """x_land ≈ 自然落点(<0.5m)→ 与不给 x_land 的三段构造逐点一致(v1 兼容)。"""
    a = s_transit([0.0, -20.0], 0.0, y_to=20.0, h_to=0.0, r=5.0, x_land=10.3)
    b = s_transit([0.0, -20.0], 0.0, y_to=20.0, h_to=0.0, r=5.0)
    assert a[0] == b[0] and a[1] == b[1]


def test_s_transit_staircase_short_gap_returns_none():
    """|Δy| < 4r 放不下阶梯(两对弧嵌套)→ None,调用方换候选/回退。"""
    assert s_transit([0.0, -10.0], 0.0, y_to=10.0, h_to=np.pi, r=5.0, x_land=30.0) is None


def test_s_transit_landing_exact_for_nondiv5_radius():
    """v1 固定 5m 步长余数 bug:(Δy−2r)%5≠0 时落点偏离 y_to——turn_r=3/4 必现,
    刀 2 复测前置;刀 1 改末步吸收余数,r∈{3,4,5} 落点均精确且步长 ≤5m。"""
    for r in (3.0, 4.0, 5.0):
        pts, pend = s_transit([80.0, -20.0], 0.0, y_to=20.0, h_to=np.pi, r=r)
        assert abs(pend[1] - 20.0) < 1e-9, f"r={r} 落点 y 偏离"
        arr = np.asarray(pts, dtype=float)
        full = np.vstack([[[80.0, -20.0]], arr])
        d = np.hypot(*(full[1:] - full[:-1]).T)
        assert float(d.max()) <= 5.0 + 1e-9


def test_transit_candidates_exclude_out_of_seg_landing():
    """自然落点在段外 → A(自然 S)不合法;入口端重选=距自然落点更近的段端。"""
    meta = _meta()
    walk = _open(meta)
    cur = [80.0, -30.0]
    cands, d_dir, ent = _transit_candidates(cur, 0.0, 30.0, (10.0, 50.0), 5.0, walk, meta)
    assert ent == 50.0 and d_dir == -1.0  # 东端更近 → 西行入段
    assert all(c["kind"] != "s_transit" for c in cands)  # A 非法(落点 80 在段外)
    assert cands, "应有平移/北绕行候选"
    for c in cands:
        assert 10.0 <= c["x_land"] <= 50.0


def test_transit_candidates_north_when_columns_blocked():
    """kannonzaki 式顶 lane 西侧建筑+中带封锁:南阶梯各下降列被堵,
    北绕行(绕建筑北侧入段)唯一全通 → 择优必出 s_transit_north 且 frac=1.0。"""
    meta = _meta()
    walk = _open(meta)
    _block(walk, meta, -44, -38, 28, 32)   # 建筑:跨顶 lane 西端(窄条)
    _block(walk, meta, -37, -14, -8, 24)   # 中带:封死南阶梯各候选下降列
    cur = [-59.0, -30.0]
    cands, d_dir, ent = _transit_candidates(cur, np.pi, 30.0, (-35.5, 79.5), 5.0, walk, meta)
    best = cands[0]
    assert best["kind"] == "s_transit_north"
    assert best["frac"] == 1.0
    assert -35.5 <= best["x_land"] <= 79.5  # 落点在段内(硬约束)
    assert _max_turn_deg([cur] + [list(p) for p in best["pts"]]) < 25.0


def test_serpentine_landing_in_segment_regression():
    """整蛇形回归(kannonzaki 案例同构):过渡落点必在目标 lane 可走段内,
    lane 遍历起点=落点,跳头如实记录,v1 落点段外(∈建筑区)不再出现。"""
    meta = _meta()
    walk = _open(meta)
    _block(walk, meta, -44, -38, 28, 32)
    _block(walk, meta, -37, -14, -8, 24)
    wps, lanes, unc, plen, transits = serpentine(
        walk, meta, [0.0, 0.0], 0.0, spacing=10.0, turn_r=5.0)
    assert transits and transits[0]["landing_in_seg"] is True
    assert transits[0]["path_walk_frac"] == 1.0
    top = max(lanes, key=lambda l: l["y"])
    assert top["y"] == 30.0
    # 落点=顶 lane 遍历起点,且该格可走
    xl = transits[0]["x_land"]
    assert top["seg"][0] == xl
    ix = int(np.floor((xl - meta["x0"]) / meta["res"]))
    iy = int(np.floor((30.0 - meta["y0"]) / meta["res"]))
    assert walk[iy, ix]
    assert transits[0]["skipped_head_m"] == 5.0  # ent+r 档(建筑压 dip 内侧档)


def test_serpentine_open_grid_transit_unchanged():
    """开阔图:自然落点已在段内 → A(自然 S)获胜,v1 路径语义不变、零跳头。"""
    meta = _meta()
    walk = _open(meta)
    wps, lanes, unc, plen, transits = serpentine(
        walk, meta, [0.0, 0.0], 0.0, spacing=10.0, turn_r=5.0)
    assert transits and transits[0]["kind"] == "s_transit"
    assert transits[0]["landing_in_seg"] is True
    assert transits[0]["skipped_head_m"] == 0.0


def test_serpentine_entrance_reselect_flips_direction():
    """入口端重选可翻转过渡 lane 方向(距自然落点更近的段端为入口),
    翻转后续 lane 交替跟进(运行方向替代奇偶公式)。"""
    meta = _meta(x0=-90.0, nx=171)
    walk = _open(meta)
    # 底 lane(y=-30)只留中西段(西行出口 x≈-64);顶 lane(y=30)只留西缘段
    # [−79,−66](东端距自然落点(−74)8m < 西端距(−64)15m → 西行入段,翻转奇偶东行)
    _block(walk, meta, -90, -65, -31, -29)
    _block(walk, meta, -50, 90, -31, -29)
    _block(walk, meta, -90, -80, 29, 31)
    _block(walk, meta, -65, 90, 29, 31)
    wps, lanes, unc, plen, transits = serpentine(
        walk, meta, [0.0, 0.0], 0.0, spacing=10.0, turn_r=5.0)
    top = max(lanes, key=lambda l: l["y"])
    assert top["y"] == 30.0 and top["direction"] == "west"  # 奇偶公式会给 east
    dirs = [l["direction"] for l in sorted(lanes, key=lambda l: -l["y"])]
    assert all(d != dirs[i + 1] for i, d in enumerate(dirs[:-1]))  # 翻转后续交替
    assert transits[0]["landing_in_seg"] is True
