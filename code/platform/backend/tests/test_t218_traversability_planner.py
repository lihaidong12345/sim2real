"""票 218 · 切片①单测：2.5D 可通行性代价图（traversability.py）与全局加权 A*（global_planner.py）。

覆盖票 217 定案 1/2/5 与工程红线①②⑤：
- 红线①：max_slope_deg >= 18° 结构性拒绝；20° 人工 apron 假坡 100% 标记 lethal；10° 缓坡可通行且带软代价；
- 红线②：未知即不可通行（unknown 代价 INF，与 lethal 同级做 r_lethal=0.50m 硬膨胀）；
- 机身障碍带 [+0.18, +1.10]m 拦截墙体/路障，>+1.10m 屋檐/树冠悬空自动剔除；
- 相邻格台阶落差 >0.20m 拦截；
- traversability.npz 边车读写、layers=1 契约、params_hash 参数/源点云变更自失效；
- 加权 A* + 安全走廊 LOS 剪枝 + 圆角平滑 + 绕障居中 + 多目标单程/闭环；
- 诚实拒判：未知区目标、障碍区目标、不连通高程台地（disconnected_plateau + suggested_spawn）；
- 实盘验证：hautefort 真实 ground_terrain.npz 20° apron 隔离 + 北广场↔正面广场 0 连通；
  以及真实先验地图（存在时）端到端构建与规划。
纯 numpy，双 venv（backend/.venv 与 code/.venv）零 mujoco 直跑。
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

PKG_DIR = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from global_planner import PlannerConfig, plan_route, plan_segment, segment_is_safe  # noqa: E402
from lidar3d import save_prior_map  # noqa: E402
from traversability import (  # noqa: E402
    MAX_SLOPE_HARD_CAP_DEG,
    SIDECAR_FILENAME,
    STATE_FREE,
    STATE_LETHAL,
    STATE_UNKNOWN,
    TraversabilityParams,
    build_traversability,
    load_or_build_traversability,
    load_traversability,
    save_traversability,
)


def _make_flat_cloud(x_lo: float, x_hi: float, y_lo: float, y_hi: float,
                     z: float = 0.0, step: float = 0.15) -> np.ndarray:
    xs = np.arange(x_lo, x_hi + 1e-6, step, dtype=np.float32)
    ys = np.arange(y_lo, y_hi + 1e-6, step, dtype=np.float32)
    xx, yy = np.meshgrid(xs, ys)
    zz = np.full_like(xx, z, dtype=np.float32)
    return np.stack([xx.ravel(), yy.ravel(), zz.ravel()], axis=-1)


# ---- 红线①：参数校验与 20° apron vs 10° 缓坡 ----

def test_params_redline_slope_hard_cap():
    p = TraversabilityParams()
    assert p.res == 0.20 and p.max_slope_deg == 15.0 < MAX_SLOPE_HARD_CAP_DEG
    assert p.r_lethal == 0.50 and p.r_soft == 1.00 and p.max_step_dz == 0.20
    # 红线①：>= 18° 必须结构性拒绝
    with pytest.raises(ValueError, match="红线①"):
        TraversabilityParams(max_slope_deg=18.0)
    with pytest.raises(ValueError, match="红线①"):
        TraversabilityParams(max_slope_deg=20.0)
    with pytest.raises(ValueError):
        TraversabilityParams(soft_slope_deg=15.0, max_slope_deg=15.0)
    with pytest.raises(ValueError):
        TraversabilityParams(r_lethal=1.2, r_soft=1.0)


def test_slope_20deg_apron_blocked_vs_10deg_ramp_walkable():
    # x ∈ [0, 6]: 平地 z=0; x ∈ [6, 12]: 10° 缓坡; x ∈ [-6, 0]: 20° 假坡 apron
    xs = np.arange(-6.0, 12.01, 0.15, dtype=np.float32)
    ys = np.arange(-4.0, 4.01, 0.15, dtype=np.float32)
    xx, yy = np.meshgrid(xs, ys)
    zz = np.zeros_like(xx)
    m_apron = xx < 0.0
    m_ramp = xx > 6.0
    zz[m_apron] = xx[m_apron] * math.tan(math.radians(20.0))  # 向下 20° 人工假坡
    zz[m_ramp] = (xx[m_ramp] - 6.0) * math.tan(math.radians(10.0))  # 10° 可走缓坡
    pts = np.stack([xx.ravel(), yy.ravel(), zz.ravel()], axis=-1)
    traj = np.array([[0.0, 3.0, 0.0, 0.55], [1.0, 4.0, 0.0, 0.55]], dtype=np.float64)

    tmap = build_traversability(pts, trajectory=traj)
    # 1) 平地中心 (3, 0) 必可走且代价接近 1.0
    ix_f, iy_f = tmap.world_to_grid(3.0, 0.0)
    assert tmap.state[iy_f, ix_f] == STATE_FREE
    assert tmap.cost[iy_f, ix_f] < 1.2
    # 2) 10° 缓坡中段 (9, 0) 必可走且软代价 > 1.0（>8° 线性起升）
    ix_r, iy_r = tmap.world_to_grid(9.0, 0.0)
    assert tmap.state[iy_r, ix_r] == STATE_FREE
    assert 8.5 <= tmap.slope_deg[iy_r, ix_r] <= 11.5
    assert tmap.cost[iy_r, ix_r] > tmap.cost[iy_f, ix_f] + 0.3
    # 3) 20° apron 假坡 (-3, 0) 必须被 100% 判为 lethal
    ix_a, iy_a = tmap.world_to_grid(-3.0, 0.0)
    assert tmap.state[iy_a, ix_a] == STATE_LETHAL
    assert math.isinf(float(tmap.cost[iy_a, ix_a]))
    assert tmap.slope_deg[iy_a, ix_a] > 17.0


# ---- 机身带障碍、悬空屋檐剔除、台阶落差与未知膨胀 ----

def test_body_band_wall_blocked_and_overhang_ignored():
    ground = _make_flat_cloud(0.0, 12.0, 0.0, 8.0, z=1.0, step=0.15)
    # 墙体在 x=4.0, y ∈ [2.0, 6.0], z ∈ [1.25, 2.0]（机身带 [+0.18, +1.10] 内）
    wy = np.arange(2.0, 6.01, 0.15, dtype=np.float32)
    wz = np.arange(1.25, 2.01, 0.15, dtype=np.float32)
    wyy, wzz = np.meshgrid(wy, wz)
    wall = np.stack([np.full_like(wyy, 4.0).ravel(), wyy.ravel(), wzz.ravel()], axis=-1)
    # 屋檐/门廊顶在 x ∈ [7.0, 9.0], y ∈ [2.0, 6.0], z = 2.6（高于 z_ground + 1.10 = 2.10）
    overhang = _make_flat_cloud(7.0, 9.0, 2.0, 6.0, z=2.6, step=0.15)
    pts = np.concatenate([ground, wall, overhang], axis=0)
    traj = np.array([[0.0, 2.0, 4.0, 1.55], [1.0, 8.0, 4.0, 1.55]], dtype=np.float64)

    tmap = build_traversability(pts, trajectory=traj)
    # 墙体格及其 0.50m 硬膨胀带必须 lethal
    ix_w, iy_w = tmap.world_to_grid(4.0, 4.0)
    assert tmap.state[iy_w, ix_w] == STATE_LETHAL
    ix_w_near, iy_w_near = tmap.world_to_grid(4.35, 4.0)
    assert tmap.state[iy_w_near, ix_w_near] == STATE_LETHAL
    # 屋檐/树冠悬空下方必须保持 free（悬空自动剔除）
    ix_ov, iy_ov = tmap.world_to_grid(8.0, 4.0)
    assert tmap.state[iy_ov, ix_ov] == STATE_FREE
    assert abs(float(tmap.z_ground[iy_ov, ix_ov]) - 1.0) < 0.1


def test_unknown_inflated_equally_to_lethal_and_step_drop_blocked():
    # 10×10m 平台，中心挖 2×2m 未建图空洞 x,y ∈ [4, 6]
    ground = _make_flat_cloud(0.0, 10.0, 0.0, 10.0, z=2.0, step=0.15)
    keep = ~((ground[:, 0] >= 4.0) & (ground[:, 0] <= 6.0)
             & (ground[:, 1] >= 4.0) & (ground[:, 1] <= 6.0))
    pts = ground[keep]
    traj = np.array([[0.0, 2.0, 2.0, 2.55]], dtype=np.float64)

    tmap = build_traversability(pts, trajectory=traj)
    # 空洞中心 = unknown，代价 INF
    ix_u, iy_u = tmap.world_to_grid(5.0, 5.0)
    assert tmap.state[iy_u, ix_u] == STATE_UNKNOWN
    assert math.isinf(float(tmap.cost[iy_u, ix_u]))
    # 空洞外 0.30m（< r_lethal=0.50m）虽有地面回波，仍必须被 unknown 同级硬膨胀为 lethal
    ix_edge, iy_edge = tmap.world_to_grid(3.75, 5.0)
    assert tmap.raw_state[iy_edge, ix_edge] == STATE_FREE
    assert tmap.state[iy_edge, ix_edge] == STATE_LETHAL
    # 平台外缘 0.25m 内同样因外圈 unknown 被硬膨胀为 lethal（防跌落悬崖）
    ix_rim, iy_rim = tmap.world_to_grid(0.25, 5.0)
    assert tmap.state[iy_rim, ix_rim] == STATE_LETHAL
    # 距空洞 0.75m（r_lethal < d < r_soft）为 free 且有软代价 > 1.0
    ix_soft, iy_soft = tmap.world_to_grid(3.25, 5.0)
    assert tmap.state[iy_soft, ix_soft] == STATE_FREE
    assert tmap.cost[iy_soft, ix_soft] > 1.3

    # 台阶落差 > 0.20m 检查：x > 5 突然升高 0.35m（台阶）
    pts_step = _make_flat_cloud(0.0, 10.0, 0.0, 6.0, z=0.0, step=0.15)
    pts_step[pts_step[:, 0] >= 5.0, 2] = 0.35
    # 用双侧种子确保两侧地面都被提取，检验交界处被 max_step_dz 拦截
    seeds = np.array([[2.0, 3.0, 0.0], [8.0, 3.0, 0.35]], dtype=np.float64)
    tmap_step = build_traversability(pts_step, seed_points=seeds)
    ix_st, iy_st = tmap_step.world_to_grid(5.0, 3.0)
    assert tmap_step.state[iy_st, ix_st] == STATE_LETHAL
    # 且两侧不可跨台阶连通
    r = plan_segment(tmap_step, (2.0, 3.0), (8.0, 3.0))
    assert not r["ok"]


# ---- 边车缓存读写与 params_hash 自失效 ----

def test_sidecar_cache_roundtrip_and_auto_invalidation(tmp_path):
    pts = _make_flat_cloud(0.0, 10.0, 0.0, 10.0, z=2.75, step=0.15)
    traj = [[0.0, 5.0, 5.0, 3.30], [1.0, 6.0, 5.0, 3.30]]
    saved = save_prior_map(pts, 0.15, tmp_path, "test_scene",
                           extra_meta={"trajectory": traj}, map_id="v_test_vox150")
    map_dir = Path(saved["path"])

    tmap1, hit1 = load_or_build_traversability(map_dir)
    assert not hit1
    assert (map_dir / SIDECAR_FILENAME).is_file()
    assert tmap1.layers == 1
    assert tmap1.recommended_spawn is not None

    # 再次读取命中缓存且数组逐位一致
    tmap2, hit2 = load_or_build_traversability(map_dir)
    assert hit2
    assert tmap2.params_hash == tmap1.params_hash
    assert np.array_equal(tmap2.state, tmap1.state)
    assert np.allclose(tmap2.cost[tmap2.state == STATE_FREE], tmap1.cost[tmap1.state == STATE_FREE])

    # 参数变更 → params_hash 变化自动失效重算
    p_new = TraversabilityParams(max_slope_deg=12.0)
    tmap3, hit3 = load_or_build_traversability(map_dir, params=p_new)
    assert not hit3
    assert tmap3.params_hash != tmap1.params_hash
    # 单纯 save/load 也一致
    p_tmp = tmp_path / "manual_trav.npz"
    save_traversability(tmap3, p_tmp)
    tmap3b = load_traversability(p_tmp)
    assert tmap3b.params_hash == tmap3.params_hash and tmap3b.layers == 1


# ---- 加权 A*、LOS 剪枝平滑与诚实拒判 ----

def test_global_planner_detour_smoothing_and_multi_goal():
    # 20×12m 广场，中间竖墙 x=10, y ∈ [0, 8.5]（留北侧 3.5m 通道 y ∈ [8.5, 12]）
    ground = _make_flat_cloud(0.0, 20.0, 0.0, 12.0, z=2.75, step=0.15)
    wy = np.arange(0.0, 8.51, 0.15, dtype=np.float32)
    wz = np.arange(3.0, 3.8, 0.15, dtype=np.float32)
    wyy, wzz = np.meshgrid(wy, wz)
    wall = np.stack([np.full_like(wyy, 10.0).ravel(), wyy.ravel(), wzz.ravel()], axis=-1)
    pts = np.concatenate([ground, wall], axis=0)
    traj = np.array([[0.0, 3.0, 3.0, 3.30], [1.0, 10.0, 10.2, 3.30], [2.0, 17.0, 3.0, 3.30]])

    tmap = build_traversability(pts, trajectory=traj)
    res = plan_route(tmap, (3.0, 3.0), [(17.0, 3.0), (17.0, 9.5)], loop=False)
    assert res["ok"], res
    assert res["elapsed_ms"] < 200.0
    # 直线必撞墙，规划路径必须绕行北侧通道（max y > 9.0）
    path = np.asarray(res["path_enu"])
    assert path[:, 1].max() > 9.0
    # 路径每段全部严格落在 STATE_FREE
    free_mask = tmap.state == STATE_FREE
    for i in range(len(path) - 1):
        assert segment_is_safe(tuple(path[i]), tuple(path[i + 1]), tmap, free_mask, tmap.cost)
    # 闭环规划多一段回到起点
    res_loop = plan_route(tmap, (3.0, 3.0), [(17.0, 3.0)], loop=True)
    assert res_loop["ok"] and len(res_loop["legs"]) == 2
    assert math.hypot(res_loop["waypoints_enu"][-1][0] - 3.0,
                      res_loop["waypoints_enu"][-1][1] - 3.0) < 0.05


def test_global_planner_honest_refusal_unknown_obstacle_and_disconnected_plateau():
    # 构造两个独立高程台地：北广场 z=0.35 (x∈[0,8], y∈[12,20])，正面广场 z=2.75 (x∈[0,16], y∈[0,8])
    # 中间夹一条 20° 假坡（验证绝不跨 20° 假坡连通！）
    north = _make_flat_cloud(0.0, 8.0, 12.0, 20.0, z=0.35, step=0.15)
    front = _make_flat_cloud(0.0, 16.0, 0.0, 8.0, z=2.75, step=0.15)
    # 在 y ∈ [8, 12] 放一段斜率 > 20° 的坡连接 z=2.75 → 0.35（dz=2.4m / 4m = 31°）
    xs_s = np.arange(2.0, 6.01, 0.15, dtype=np.float32)
    ys_s = np.arange(8.15, 11.86, 0.15, dtype=np.float32)
    sxx, syy = np.meshgrid(xs_s, ys_s)
    szz = 2.75 - (syy - 8.0) * (2.40 / 4.0)
    slope_bridge = np.stack([sxx.ravel(), syy.ravel(), szz.ravel()], axis=-1)
    # 在正面广场放一根柱子障碍 (8, 4)
    pz = np.arange(3.0, 3.7, 0.15, dtype=np.float32)
    pillar = np.stack([np.full_like(pz, 8.0), np.full_like(pz, 4.0), pz], axis=-1)
    pts = np.concatenate([north, front, slope_bridge, pillar], axis=0)
    seeds = np.array([[4.0, 16.0, 0.35], [4.0, 4.0, 2.75]], dtype=np.float64)

    tmap = build_traversability(pts, seed_points=seeds)
    # 1) 跨台地（北广场 → 正面广场）必须诚实拒绝为 disconnected_plateau 并给出正面广场建议出生点
    r_cross = plan_route(tmap, (4.0, 16.0), [(12.0, 4.0)])
    assert not r_cross["ok"]
    assert r_cross["reason_code"] == "disconnected_plateau"
    assert r_cross["suggested_spawn"] is not None
    assert abs(r_cross["suggested_spawn"][2] - 2.75) < 0.3
    # 2) 目标落在未建图未知区 → goal_in_unknown
    r_unk = plan_route(tmap, (4.0, 4.0), [(13.0, 16.0)])
    assert not r_unk["ok"] and r_unk["reason_code"] == "goal_in_unknown"
    # 3) 目标落在柱子障碍区 → goal_in_obstacle
    r_obs = plan_route(tmap, (4.0, 4.0), [(8.0, 4.0)])
    assert not r_obs["ok"] and r_obs["reason_code"] == "goal_in_obstacle"


# ---- hautefort 实盘地形 20° apron 隔离 + 真实先验地图验证 ----

def test_hautefort_real_terrain_20deg_apron_isolated():
    """用 hautefort 真实 ground_terrain.npz（含 20° 兜底 apron）验证红线①天然隔离假坡且双台地 0 连通。"""
    repo_root = Path(__file__).resolve().parents[4]
    gt_path = repo_root / "assets" / "scenes" / "hautefort" / "ground_terrain.npz"
    if not gt_path.is_file():
        pytest.skip("hautefort ground_terrain.npz 缺席")
    gt = np.load(gt_path, allow_pickle=False)
    h = gt["heights"] * float(gt["z_max"])
    res = float(gt["res"])
    x0, y0 = float(gt["lo"][0]), float(gt["lo"][1])
    nrow, ncol = int(gt["nrow"]), int(gt["ncol"])
    xs = x0 + np.arange(ncol, dtype=np.float32) * res
    ys = y0 + np.arange(nrow, dtype=np.float32) * res
    xx, yy = np.meshgrid(xs, ys)
    # 将整个 hfield（含北广场 + 正面广场 + 20° apron 人工假坡）转为 3D 点云
    pts = np.stack([xx.ravel(), yy.ravel(), h.astype(np.float32).ravel()], axis=-1)
    seeds = np.array([[-2.0, 23.8, 0.35], [-4.0, -16.0, 2.75]], dtype=np.float64)

    tmap = build_traversability(pts, seed_points=seeds)
    # 北广场 (-2, 23.8) 与正面广场 (-4, -16) 各自可走，但必须完全不连通（20° apron 全被封死）
    assert tmap.is_free_xy(-2.0, 23.8)
    assert tmap.is_free_xy(-4.0, -16.0)
    r_cross = plan_route(tmap, (-2.0, 23.8), [(-4.0, -16.0)])
    assert not r_cross["ok"]
    assert r_cross["reason_code"] == "disconnected_plateau"
    # 正面广场内部远距长路面规划必畅通（覆盖 L3 南路→L6 东路，且拒绝穿入建筑凸角 (14,-6)）
    r_wall = plan_route(tmap, (-4.0, -16.0), [(14.0, -6.0)])
    assert not r_wall["ok"] and r_wall["reason_code"] == "goal_in_obstacle"
    r_front = plan_route(tmap, (-4.0, -16.0), [(15.5, -17.5), (23.5, -4.0)])
    assert r_front["ok"] and r_front["length_m"] > 30.0


def test_hautefort_existing_prior_map_end_to_end(tmp_path):
    """若盘上有 M2 实采的 hautefort 先验图，验证真实 3D 雷达点云可直接产出干净代价图并出路。"""
    repo_root = Path(__file__).resolve().parents[4]
    maps_dir = repo_root / "assets" / "maps" / "hautefort"
    if not maps_dir.is_dir():
        pytest.skip("assets/maps/hautefort 缺席")
    cands = sorted(d for d in maps_dir.iterdir() if (d / "voxels.npz").is_file())
    if not cands:
        pytest.skip("无先验地图样本")
    # 拷贝 voxels.npz + meta.json 到 tmp_path 测试，不污染真盘缓存
    src = cands[0]
    dst = tmp_path / src.name
    dst.mkdir()
    (dst / "voxels.npz").write_bytes((src / "voxels.npz").read_bytes())
    if (src / "meta.json").is_file():
        (dst / "meta.json").write_bytes((src / "meta.json").read_bytes())

    tmap, hit = load_or_build_traversability(dst)
    assert not hit
    st = tmap.stats()
    assert st["free_area_m2"] > 30.0
    assert st["recommended_spawn"] is not None
    # 北广场缺省出生点 (-2, 23.8) 应在自由域内并可规划到广场内另一点 (-5, 25)
    if tmap.is_free_xy(-2.0, 23.8) and tmap.is_free_xy(-5.0, 25.0):
        r = plan_route(tmap, (-2.0, 23.8), [(-5.0, 25.0)])
        assert r["ok"] and r["length_m"] >= 2.5
