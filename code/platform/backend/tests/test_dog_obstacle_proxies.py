"""场景低障碍 proxy（dog_obstacles.json）推导/注入/规划 overlay 单测。

背景（用户实测 2026-12-02）：cull_ground_hulls 在摄影测量场景把「坐在铺装上的低障碍
（绿篱/花坛/柱座/栏杆）」与铺装本体合并进同批 CoACD 凸包一并剔除——块粒度不可拆，
物理/扫描/规划三层同盲，狗直接穿过。修复 = 地形差分自动推导 OBB proxy（obstacle_proxies.py），
经票 218 obstacles 通道注入世界（scene_l0 数据键 "obstacle_proxies": true 显式启用），
规划侧 overlay 兜底旧先验图盲区（nav_map.proxy_overlay_mask_for_grid）。

v2（用户第二轮实测回归修复）：单 OBB 包络对环形/拐角分量过度覆盖（喷泉池环 fill≈0.43、
L 形栏杆 fill≈0.5），+0.5m 规划膨胀后把 spawn/红线航点周边路面一并标致死——
推导改「孔洞填充足迹 + 低填充率拆分」，overlay 主口径改 footprint（真实障碍单元），
票 218 预置出生点 ±0.30m 豁免；OBB 口径保留为 v1 兜底。
纯 numpy，双 venv（backend/.venv 与 code/.venv）零 mujoco 直跑。
"""
import base64
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

PKG_DIR = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
BACKEND_DIR = Path(__file__).resolve().parents[1]
ROOT = BACKEND_DIR.parents[2]  # 仓根（assets/ 场景库所在）
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

import obstacle_proxies as op  # noqa: E402
import scene_l0  # noqa: E402
from obstacle_proxies import (  # noqa: E402
    PROXY_SCHEMA,
    PROXY_SCHEMA_V1,
    ProxyParams,
    derive_proxies,
    load_proxy_asset,
    proxy_footprint_lethal_mask,
    proxy_lethal_mask,
)


def _flat_world(res=0.2, n=40, zmax=1.0):
    """平坦地形（z=0）+ 对应地 plane 顶点网格（visual 差分主源；顶点级光栅需密顶点）。"""
    lo = 0.0
    ny = nx = n
    terrain = np.zeros((ny, nx), dtype=np.float32)
    xs = np.arange(0, n * res, res * 0.5)
    gx, gy = np.meshgrid(xs, xs)
    plane = np.stack([gx.ravel() + lo, gy.ravel() + lo, np.zeros(gx.size)], axis=1)
    return terrain, lo, lo, res, zmax, plane


def _lattice_top(x0, y0, x1, y1, z, step=0.1):
    """盒顶/板面密顶点格（模拟摄影测量网格顶点密度）。"""
    gx, gy = np.meshgrid(np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step))
    return np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)], axis=1)


def test_derive_single_box_on_flat_ground():
    """平地上的 0.8×0.6×0.5m 方块 → 恰 1 个 OBB proxy（中心/尺寸/高度近似复原）。"""
    terrain, x0, y0, res, zmax, plane = _flat_world()
    box = np.vstack([
        _lattice_top(1.6, 1.7, 2.4, 2.3, 0.5),
        np.array([[1.6, 1.7, 0.0], [2.4, 1.7, 0.0], [2.4, 2.3, 0.0], [1.6, 2.3, 0.0]]),
    ])
    xyz = np.vstack([plane, box])
    proxies, report = derive_proxies(xyz, np.zeros((0, 3), dtype=int),
                                     np.zeros((0, 3)), np.zeros((0, 3), dtype=int),
                                     terrain, x0, y0, res, zmax, params=ProxyParams())
    assert report["n_proxies"] == 1
    ob = proxies[0]
    assert ob["type"] == "box"
    assert abs(ob["pos"][0] - 2.0) <= 0.2 and abs(ob["pos"][1] - 2.0) <= 0.2
    sx, sy, sz = ob["size"]
    assert 0.78 <= sx <= 1.0 and 0.58 <= sy <= 0.8
    assert 0.45 <= sz <= 0.55  # p95 高度 = 方块顶面高
    assert ob["area_m2"] >= 0.5


def test_derive_filters_speck_and_skips_large_slab():
    """亚面积碎片过滤 + 超长边建筑残余如实跳过（不产出 proxy）。"""
    terrain, x0, y0, res, zmax, plane = _flat_world(n=200)  # 40m×40m 域（容纳远处物体）
    speck = np.array([[10.05, 10.05, 0.6], [10.15, 10.05, 0.6]])
    # 步长 ≤ res（顶点级光栅需格格有顶点才连通，真实摄影测量网格同密度）
    slab = _lattice_top(20.0, 20.0, 30.0, 30.0, 0.5, step=0.2)  # 10×10m 大板（>max_side_m=8）
    xyz = np.vstack([plane, speck, slab])
    proxies, report = derive_proxies(xyz, np.zeros((0, 3), dtype=int),
                                     np.zeros((0, 3)), np.zeros((0, 3), dtype=int),
                                     terrain, x0, y0, res, zmax, params=ProxyParams())
    assert not any(9.5 < p["pos"][0] < 10.5 and 9.5 < p["pos"][1] < 10.5 for p in proxies)
    assert all(not (19.0 <= p["pos"][0] <= 31.0) for p in proxies)
    assert len(report["skipped_large"]) == 1
    assert report["skipped_large"][0]["long_side_m"] > 8.0


def test_keep_subtraction_excludes_retained_structure():
    """保留凸包足迹整域扣减：墙下方的差分不再产出 proxy（防建筑重复 proxy 化）。"""
    terrain, x0, y0, res, zmax, plane = _flat_world()
    # 1.2×1.2m 方块，中央被墙竖切：左右两半各 0.55m²；扣墙后左半仍达面积阈、右半不足被过滤
    box = np.vstack([
        _lattice_top(1.2, 1.4, 2.4, 2.6, 0.5),
    ])
    # 高墙（保留结构，顶 z=3）横跨 x∈[2.0, 2.05]（把方块切成左右两半）
    wall = np.array([
        [2.0, 1.0, 3.0], [2.05, 1.0, 3.0], [2.05, 3.0, 3.0], [2.0, 3.0, 3.0],
        [2.0, 1.0, 0.0], [2.05, 1.0, 0.0], [2.05, 3.0, 0.0], [2.0, 3.0, 0.0],
    ])
    wall_faces = np.array([[4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4],
                           [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6],
                           [3, 0, 4], [3, 4, 7]], dtype=int)
    xyz = np.vstack([plane, box, wall])
    proxies, _ = derive_proxies(xyz, np.zeros((0, 3), dtype=int),
                                wall, wall_faces,
                                terrain, x0, y0, res, zmax, params=ProxyParams())
    assert len(proxies) == 2  # 墙左右两半各自成复合体（墙列格已被扣减隔断）
    assert all(ob["pos"][0] < 1.95 or ob["pos"][0] > 2.1 for ob in proxies)
    # 关键不变量：墙体自身（z=3，peak 3.0）不得漏进任何复合体——薄 keep 结构泄漏会使
    # proxy 覆盖保留建筑足迹（本测试的回归锚点）
    assert all(ob["peak_m"] <= 0.6 for ob in proxies), \
        f"保留墙体差分漏进 proxy 组件: {proxies}"


def test_proxy_lethal_mask_raster_and_inflate():
    """旋转矩形光栅 + 0.5m 膨胀：盒内致死、贴边膨胀带致死、远端保持 FREE。"""
    res, nx, ny = 0.5, 40, 40
    x0 = y0 = 0.0
    ob = {"type": "box", "pos": [10.0, 10.0], "size": [2.0, 2.0, 0.5], "yaw_deg": 0.0}
    mask0 = proxy_lethal_mask([ob], nx, ny, x0, y0, res, inflate_m=0.0)
    iy, ix = np.where(mask0)
    xs = x0 + (ix + 0.5) * res
    ys = y0 + (iy + 0.5) * res
    assert np.all((xs >= 9.0) & (xs <= 11.0) & (ys >= 9.0) & (ys <= 11.0))
    mask1 = proxy_lethal_mask([ob], nx, ny, x0, y0, res, inflate_m=0.5)
    assert mask1[20, 20]  # (10,10) 盒中心
    assert mask1[19, 19]  # 0.5m 膨胀带内
    assert not mask1[16, 16]  # 远端（距盒边 ~2m）
    assert not mask1[0, 0]


def _v2_footprint(gx=0, gy=0, w=2, h=2, bits="1111"):
    """v2 最小 footprint 片段（2×2 全 1 位图）。"""
    n = w * h
    arr = np.zeros(n, dtype=np.uint8)
    arr[: len(bits)] = [int(c) for c in bits.ljust(n, "0")]
    packed = np.packbits(arr)
    return {"gx": gx, "gy": gy, "w": w, "h": h,
            "bits_b64": base64.b64encode(packed.tobytes()).decode("ascii")}


def test_load_proxy_asset_validates_schema_and_frame(tmp_path):
    """schema/帧校验：v1（无 footprint）合法接受；v2 须带 grid+逐件 footprint。"""
    v1 = {
        "schema": PROXY_SCHEMA_V1,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "obstacles": [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "yaw_deg": 0.0,
                       "label": "x"}],
    }
    p = tmp_path / "dog_obstacles.json"
    p.write_text(json.dumps(v1, ensure_ascii=False), encoding="utf-8")
    doc = load_proxy_asset(p)
    assert len(doc["obstacles"]) == 1

    v2 = {
        "schema": PROXY_SCHEMA,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "grid": {"nrow": 4, "ncol": 4, "res": 0.2, "x0": 0.0, "y0": 0.0},
        "obstacles": [{"type": "box", "pos": [0.2, 0.2], "size": [1, 1, 0.5], "yaw_deg": 0.0,
                       "label": "x", "footprint": _v2_footprint()}],
    }
    p2 = tmp_path / "v2.json"
    p2.write_text(json.dumps(v2, ensure_ascii=False), encoding="utf-8")
    assert len(load_proxy_asset(p2)["obstacles"][0]["footprint"]["bits_b64"]) > 0

    # v2 缺 footprint / 缺 grid → 拒
    bad_v2 = {**v2, "obstacles": [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5]}]}
    q = tmp_path / "v2_nofp.json"
    q.write_text(json.dumps(bad_v2), encoding="utf-8")
    with pytest.raises(ValueError, match="footprint"):
        load_proxy_asset(q)
    bad_v2b = {k: v for k, v in v2.items() if k != "grid"}
    q2 = tmp_path / "v2_nogrid.json"
    q2.write_text(json.dumps(bad_v2b), encoding="utf-8")
    with pytest.raises(ValueError, match="grid"):
        load_proxy_asset(q2)

    bad = dict(v1, schema="other_v9")
    q3 = tmp_path / "bad_schema.json"
    q3.write_text(json.dumps(bad), encoding="utf-8")
    with pytest.raises(ValueError, match="schema"):
        load_proxy_asset(q3)

    bad2 = dict(v1, frame="gazebo_xyz")
    q4 = tmp_path / "bad_frame.json"
    q4.write_text(json.dumps(bad2), encoding="utf-8")
    with pytest.raises(ValueError, match="frame"):
        load_proxy_asset(q4)

    with pytest.raises(FileNotFoundError):
        load_proxy_asset(tmp_path / "missing.json")


def test_scene_l0_loader_gate_and_normalize(tmp_path, monkeypatch):
    """数据键闸门：cfg 未启用 = 空列表（零变化）；启用后逐条走 normalize 契约。

    fixture 用 v1 schema（normalize 契约剥离诊断/footprint 字段，物理/XML 通道行为不变）。
    """
    scene_dir = tmp_path / "tiny"
    scene_dir.mkdir()
    asset = {
        "schema": PROXY_SCHEMA_V1,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "obstacles": [
            {"type": "box", "pos": [1.0, 2.0], "size": [2.0, 1.0, 0.45],
             "yaw_deg": 30.0, "label": "场景障碍 proxy 1"},
            {"type": "box", "pos": [5.0, 2.0], "size": [0.05, 1.0, 0.45],
             "yaw_deg": 0.0},  # 尺寸越界（<0.10）→ normalize 拒
        ],
    }
    (scene_dir / "dog_obstacles.json").write_text(json.dumps(asset, ensure_ascii=False), encoding="utf-8")
    (scene_dir / "dog_loop.json").write_text(json.dumps({"obstacle_proxies": True}), encoding="utf-8")
    monkeypatch.setattr(scene_l0, "scenes_root", lambda: tmp_path)

    assert scene_l0._scene_proxies_if_enabled("tiny", None) == []
    assert scene_l0._scene_proxies_if_enabled("tiny", {}) == []
    assert scene_l0._scene_proxies_if_enabled("tiny", {"obstacle_proxies": False}) == []
    with pytest.raises(ValueError, match="越界"):
        scene_l0._scene_proxies_if_enabled("tiny", {"obstacle_proxies": True})

    (scene_dir / "dog_obstacles.json").write_text(
        json.dumps({**asset, "obstacles": asset["obstacles"][:1]}, ensure_ascii=False),
        encoding="utf-8")
    proxies = scene_l0._scene_proxies_if_enabled("tiny", {"obstacle_proxies": True})
    assert len(proxies) == 1
    assert proxies[0]["type"] == "box"
    assert proxies[0]["size"] == [2.0, 1.0, 0.45]
    assert proxies[0]["yaw_deg"] == pytest.approx(30.0)


def test_normalize_cap_split_user_and_scene():
    """上限分账（2026-12-03 Q4 升级）：用户路障 64 不变；场景贴合箱单独 256 护栏。"""
    obs = [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5]} for _ in range(64)]
    assert len(scene_l0.normalize_obstacles(obs)) == 64
    with pytest.raises(ValueError, match="用户路障数量上限"):
        scene_l0.normalize_obstacles(
            obs + [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5]}])
    # 64 用户 + 大量场景箱 → 合法（分账后互不挤占）
    mixed = obs + [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "source": "scene"}
                   for _ in range(256)]
    assert len(scene_l0.normalize_obstacles(mixed)) == 320
    with pytest.raises(ValueError, match="场景固有障碍箱数上限"):
        scene_l0.normalize_obstacles(
            [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "source": "scene"}
             for _ in range(257)])


def test_nav_map_overlay_gate(tmp_path, monkeypatch):
    """proxy_overlay_mask_for_grid：未启用/无资产 = None；v1 资产走 OBB 兜底口径。"""
    sys.path.insert(0, str(BACKEND_DIR))
    try:
        from app.services.nav_map import proxy_overlay_mask_for_grid
    except Exception as exc:  # 平台 app 包依赖缺席（code/.venv 无 sqlalchemy/httpx 等）
        pytest.skip(f"app.services.nav_map 不可用: {exc}")

    scene_dir = tmp_path / "tiny"
    scene_dir.mkdir()
    # 闸门序①：cfg 未启用（无 dog_loop.json 数据键）→ None
    (scene_dir / "dog_loop.json").write_text(json.dumps({}), encoding="utf-8")
    (scene_dir / "dog_obstacles.json").write_text(json.dumps({
        "schema": PROXY_SCHEMA_V1,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "obstacles": [{"type": "box", "pos": [2.0, 2.0], "size": [2.0, 2.0, 0.5],
                       "yaw_deg": 0.0, "label": "场景障碍 proxy 1"}],
    }, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setattr(scene_l0, "scenes_root", lambda: tmp_path)

    assert proxy_overlay_mask_for_grid("tiny", 20, 20, 0.0, 0.0, 0.5) is None
    # 闸门序②：数据键启用 + v1 资产（无 footprint）→ OBB 兜底口径（盒足迹 0.5m 膨胀带内致死）
    (scene_dir / "dog_loop.json").write_text(json.dumps({"obstacle_proxies": True}), encoding="utf-8")
    mask = proxy_overlay_mask_for_grid("tiny", 20, 20, 0.0, 0.0, 0.5)
    assert mask is not None and mask.dtype == bool and mask.any()
    iy, ix = np.where(mask)
    xs = (ix + 0.5) * 0.5
    ys = (iy + 0.5) * 0.5
    assert np.all((xs >= 0.5) & (xs <= 3.5) & (ys >= 0.5) & (ys <= 3.5))
    assert not mask[0, 0]

    # 闸门序③：v2 资产（带 footprint）→ footprint 口径（同盒足迹，结果与 OBB 口径一致）
    cells_rc = np.array([[2, 2], [2, 3], [3, 2], [3, 3],
                         [4, 2], [4, 3], [5, 2], [5, 3],
                         [6, 2], [6, 3], [7, 2], [7, 3],
                         [2, 4], [2, 5], [2, 6], [2, 7],
                         [3, 4], [3, 5], [3, 6], [3, 7],
                         [4, 4], [4, 5], [4, 6], [4, 7],
                         [5, 4], [5, 5], [5, 6], [5, 7],
                         [6, 4], [6, 5], [6, 6], [6, 7],
                         [7, 4], [7, 5], [7, 6], [7, 7]], dtype=np.int64)
    fp = op.encode_footprint(cells_rc)
    (scene_dir / "dog_obstacles.json").write_text(json.dumps({
        "schema": PROXY_SCHEMA,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "grid": {"nrow": 20, "ncol": 20, "res": 0.2, "x0": 0.0, "y0": 0.0},
        "obstacles": [{"type": "box", "pos": [0.8, 0.8], "size": [1.3, 1.3, 0.5],
                       "yaw_deg": 0.0, "label": "场景障碍 proxy 1", "footprint": fp}],
    }, ensure_ascii=False), encoding="utf-8")
    mask2 = proxy_overlay_mask_for_grid("tiny", 20, 20, 0.0, 0.0, 0.5)
    assert mask2 is not None and mask2.any()
    # footprint 覆盖格 [0.4,1.6)² → 目标格 0..3（方块整格覆盖）+ 4 邻域 0.5m 膨胀 → 格 0..4
    iy2, ix2 = np.where(mask2)
    xs2 = (ix2 + 0.5) * 0.5
    ys2 = (iy2 + 0.5) * 0.5
    assert np.all((xs2 >= 0.0) & (xs2 <= 2.6) & (ys2 >= 0.0) & (ys2 <= 2.6))
    assert mask2[1, 1]   # 盒内格 (1.0,1.0) 致死
    assert not mask2[10, 10]  # 远端 FREE


def test_plan_route_extra_lethal_blocks_proxy_cells():
    """A* 侧衔接：proxy overlay 作 extra_lethal_mask 传入后，路径不再穿越盒区。"""
    from global_planner import PlannerConfig, plan_route

    ny = nx = 60
    z_gnd = np.zeros((ny, nx), dtype=np.float32)
    state = np.ones((ny, nx), dtype=np.uint8)  # 全 FREE
    cost = np.ones((ny, nx), dtype=np.float32)
    from traversability import TraversabilityMap, TraversabilityParams

    tmap = TraversabilityMap(
        z_ground=z_gnd, cost=cost, state=state, raw_state=state.copy(),
        slope_deg=np.zeros((ny, nx), dtype=np.float32),
        components=np.ones((ny, nx), dtype=np.int32),
        origin=np.array([0.0, 0.0]), res=0.2,
        params_hash="test", params=TraversabilityParams(), layers=1)
    overlay = proxy_lethal_mask(
        [{"type": "box", "pos": [5.0, 6.0], "size": [4.0, 2.0, 0.5], "yaw_deg": 0.0}],
        nx, ny, 0.0, 0.0, 0.2, inflate_m=0.5)
    res = plan_route(tmap, (2.0, 6.0), [(10.0, 6.0)], loop=False,
                     cfg=PlannerConfig(), extra_lethal_mask=overlay)
    assert res["ok"]
    for px, py in res["path_enu"]:
        ix = int((px - 0.0) / 0.2)
        iy = int((py - 0.0) / 0.2)
        if 0 <= ix < nx and 0 <= iy < ny:
            assert not overlay[iy, ix], f"路径格 ({px:.2f},{py:.2f}) 落入 proxy 致死区"


def test_derive_ring_hollow_single_box_filled_footprint():
    """环形低障碍（喷泉池/环形花坛）：中空 → 不拆分单箱；footprint 孔洞已填（内腔致死）。"""
    terrain, x0, y0, res, zmax, plane = _flat_world(n=50)
    # 环：r∈[0.85,1.15] 绕 (3.0,3.0)，逐差分格补方块顶面（顶 z=0.5）
    cx0, cy0, r_in, r_out = 3.0, 3.0, 0.85, 1.15
    tops = []
    for iy in range(50):
        for ix in range(50):
            wx = x0 + (ix + 0.5) * res
            wy = y0 + (iy + 0.5) * res
            d = math.hypot(wx - cx0, wy - cy0)
            if r_in <= d <= r_out:
                tops.append(_lattice_top(wx - res * 0.5, wy - res * 0.5,
                                         wx + res * 0.5, wy + res * 0.5, 0.5))
    xyz = np.vstack([plane] + tops)
    proxies, _ = derive_proxies(xyz, np.zeros((0, 3), dtype=int),
                                np.zeros((0, 3)), np.zeros((0, 3), dtype=int),
                                terrain, x0, y0, res, zmax, params=ProxyParams())
    assert len(proxies) == 1, f"环形件应保持单箱（拦内腔），实得 {len(proxies)}"
    ob = proxies[0]
    assert abs(ob["pos"][0] - cx0) < 0.3 and abs(ob["pos"][1] - cy0) < 0.3
    # footprint：环带在册（顶点级光栅 8 邻域渗出 ≤1.5 格）、无越界外格、内腔已填
    cells = op.decode_footprint_cells(ob["footprint"])
    wx = x0 + (cells[:, 1] + 0.5) * res
    wy = y0 + (cells[:, 0] + 0.5) * res
    d_center = np.hypot(wx - cx0, wy - cy0)
    assert np.all(d_center <= r_out + 1.5 * res)                     # 无越界外格
    band = (d_center >= r_in - res) & (d_center <= r_out + 1.5 * res)
    assert band.any()                                                 # 环带在册
    assert np.any(d_center < r_in - 1.5 * res)                        # 内腔已填


def test_derive_l_shape_splits_into_tight_boxes():
    """L 形栏杆分量：单 OBB 填充率低 → 拆成两腿紧致箱；拐角可行走格不再被包络吞掉。"""
    terrain, x0, y0, res, zmax, plane = _flat_world(n=40)
    # L：竖腿 x∈[1.0,1.4] y∈[1.0,3.2]；横腿 y∈[2.8,3.2] x∈[1.0,3.2]（角部相连），顶 z=0.5
    legs = np.vstack([
        _lattice_top(1.0, 1.0, 1.4, 3.2, 0.5),
        _lattice_top(1.0, 2.8, 3.2, 3.2, 0.5),
    ])
    xyz = np.vstack([plane, legs])
    proxies, _ = derive_proxies(xyz, np.zeros((0, 3), dtype=int),
                                np.zeros((0, 3)), np.zeros((0, 3), dtype=int),
                                terrain, x0, y0, res, zmax, params=ProxyParams())
    assert len(proxies) >= 2, f"L 形应拆分为两腿紧致箱，实得 {len(proxies)}"
    # 每子箱贴合自身腿段（长边 ≤ 腿长 + pad；短边 ≤ 腿宽 + 对角中位拆分的角部重叠 + 量化）
    for ob in proxies:
        long_side = max(ob["size"][0], ob["size"][1])
        short_side = min(ob["size"][0], ob["size"][1])
        assert long_side <= 2.4 + 0.1
        assert short_side <= 0.4 + 0.5  # 0.4m 腿宽 + pad + 对角拆分角部重叠/量化余量
    # 关键回归锚：凹角可行走格 (2.3,2.1)（格中心）距两腿渗出边 ≥0.6m——footprint
    # overlay 必须 FREE（旧单 OBB 包络口径下该格被对角包络吞掉标致死）。注：顶点级
    # 光栅把腿/臂各渗出 1 格（量化），0.5m 膨胀带内侧仍致死=诚实边距。
    fp = [ob["footprint"] for ob in proxies]
    grid = {"nrow": 40, "ncol": 40, "res": res, "x0": x0, "y0": y0}
    tnx = tny = 40
    tres = 0.2
    mask = proxy_footprint_lethal_mask(fp, grid, tnx, tny, x0, y0, tres, inflate_m=0.50)
    iy = int((2.1 - y0) / tres)
    ix = int((2.3 - x0) / tres)
    assert not mask[iy, ix], "凹角可行走格被 footprint 标致死（拆分失效）"


def test_footprint_overlay_margin_honest():
    """footprint overlay 边距口径：真实障碍单元 ±0.5m 膨胀带内致死，>0.6m 保持 FREE。"""
    fp = [op.encode_footprint(np.array([[10, 10], [10, 11], [11, 10], [11, 11],
                                        [12, 10], [12, 11]], dtype=np.int64))]
    grid = {"nrow": 30, "ncol": 30, "res": 0.2, "x0": 0.0, "y0": 0.0}
    mask = proxy_footprint_lethal_mask(fp, grid, 30, 30, 0.0, 0.0, 0.2, inflate_m=0.50)
    # 足迹中心 (2.3,2.3) 致死；足迹外 0.3m 致死（膨胀带）；0.7m 外 FREE
    def cell(x, y):
        return int(y / 0.2), int(x / 0.2)
    assert mask[cell(2.3, 2.3)]
    assert mask[cell(2.7, 2.3)]   # 东缘 0.3m 外 → 膨胀带
    assert not mask[cell(3.3, 2.3)]  # 东缘 0.7m 外 → FREE（路面归还）


def test_hautefort_asset_present_and_regenerable():
    """实盘资产契约（v2）：schema/grid/逐件 footprint/规模/关键覆盖。"""
    p = ROOT / "assets" / "scenes" / "hautefort" / "dog_obstacles.json"
    if not p.is_file():
        pytest.skip("hautefort proxy 资产未生成（scripts/dog_obstacle_proxies_build.py）")
    doc = load_proxy_asset(p)
    assert doc["schema"] == PROXY_SCHEMA
    assert isinstance(doc.get("grid"), dict) and doc["grid"].get("res", 0) > 0
    n = len(doc["obstacles"])
    assert 5 <= n <= 64  # MAX_OBSTACLES（拆分后箱数可超 21，护栏 64）
    # 环形花坛/喷泉池（用户红框核心 ≈(-1.7,-9.3)）必须有 proxy 覆盖且带 footprint
    west = [ob for ob in doc["obstacles"]
            if abs(ob["pos"][0] + 1.7) < 1.5 and abs(ob["pos"][1] + 9.3) < 1.5]
    assert west, "环形花坛/喷泉池（≈(-1.7,-9.3)）缺 proxy 覆盖"
    for ob in doc["obstacles"]:
        assert ob["type"] == "box"
        assert 0.10 <= ob["size"][0] <= 30.0 and 0.10 <= ob["size"][1] <= 30.0
        assert 0.10 <= ob["size"][2] <= 10.0
        fp = ob["footprint"]
        assert {"gx", "gy", "w", "h", "bits_b64"} <= set(fp)
        cells = op.decode_footprint_cells(fp)
        assert len(cells) >= 1


def test_hautefort_spawn_and_route_overlay_regression():
    """实盘回归锚（用户第二轮实测红框）：预置出生点可行走、红线致死仅限贴障碍航点。

    需要 assets/maps/hautefort/v20261201_front_plaza_vox150（gitignore 场景数据，
    缺失即跳过）；traversability 边车缺席时按需现算（纯 numpy）。
    """
    mdir = ROOT / "assets" / "maps" / "hautefort" / "v20261201_front_plaza_vox150"
    if not (mdir / "voxels.npz").is_file():
        pytest.skip("hautefort front_plaza 先验地图不在盘（gitignore 场景数据）")
    sys.path.insert(0, str(BACKEND_DIR))
    try:
        from app.services.nav_map import proxy_overlay_mask_for_grid
    except Exception as exc:  # 平台 app 包依赖缺席（如 code/.venv 无 httpx）
        pytest.skip(f"app.services.nav_map 不可用: {exc}")
    import traversability as tr

    tmap, _ = tr.load_or_build_traversability(mdir, force_rebuild=False)
    ox, oy, res = float(tmap.origin[0]), float(tmap.origin[1]), float(tmap.res)
    overlay = proxy_overlay_mask_for_grid("hautefort", tmap.nx, tmap.ny, ox, oy, res)
    assert overlay is not None
    leth = tmap.state == tr.STATE_LETHAL

    def overlay_only_lethal(x, y):
        ix, iy = tmap.world_to_grid(x, y)
        return tmap.in_bounds(ix, iy) and bool(overlay[iy, ix]) and not bool(leth[iy, ix])

    # ① 票 218 预置出生点（在图内者）必须可行走——狗实际站立位置不得被标致死。
    #    坐标单源取自 services SCENE_SPAWN_PRESETS（2026-12-02 front_plaza 迁位随源更新）
    try:
        from app.services.patrol import SCENE_SPAWN_PRESETS
    except Exception as exc:
        pytest.skip(f"app.services.patrol 不可用: {exc}")
    for pr in SCENE_SPAWN_PRESETS.get("hautefort", []):
        x, y = float(pr["spawn_enu"][0]), float(pr["spawn_enu"][1])
        if not (tmap.in_bounds(*tmap.world_to_grid(x, y))):
            continue
        assert not overlay_only_lethal(x, y), \
            f"出生点 {pr['id']} ({x:.2f},{y:.2f}) 被overlay标致死"

    # ② redroute_main 航点：overlay-only 致死航点必须落在执行层净空带内（距真实障碍
    #    单元 ≤ PROXY_INFLATE_M=0.65，= 前瞻拦停带 r_local_replan_inflate 同口径——
    #    2026-12-02 会话 20261202_224536 实证 0.63m 走廊在旧 0.50 口径下规划合法、
    #    执行即拦，膨胀对齐后规划所见即执行所见）；带外路面航点不得被标致死。
    from app.services.nav_map import PROXY_INFLATE_M as INFL

    doc = load_proxy_asset(ROOT / "assets" / "scenes" / "hautefort" / "dog_obstacles.json")
    gres = float(doc["grid"]["res"])
    all_cells = np.concatenate([op.decode_footprint_cells(ob["footprint"])
                                for ob in doc["obstacles"]])
    wx = float(doc["grid"]["x0"]) + (all_cells[:, 1] + 0.5) * gres
    wy = float(doc["grid"]["y0"]) + (all_cells[:, 0] + 0.5) * gres
    redroute = json.loads((ROOT / "assets" / "scenes" / "hautefort" / "dog_redroute_main.json")
                          .read_text(encoding="utf-8"))
    for w in redroute["waypoints_enu"]:
        x, y = float(w[0]), float(w[1])
        if not overlay_only_lethal(x, y):
            continue
        d = float(np.min(np.hypot(wx - x, wy - y)))
        # 膨胀在目标栅格上按格判（格半对角量化可外扩 ≤1 格），余量放宽一个 res
        assert d <= INFL + res, \
            f"红线航点 ({x:.2f},{y:.2f}) 距最近真实障碍单元 {d:.2f}m 超出膨胀带 {INFL}+量化 仍被标致死"


# ---- 通道语义拆分 + spawn 净空闸门（2026-12-02 用户拍板 Q1/Q5A） ----

def test_normalize_source_channel_and_footprint_rects():
    """normalize 契约：source 缺省 user / scene 白名单透传 / 非法拒；footprint_rects 校验。"""
    out = scene_l0.normalize_obstacles([{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5]}])
    assert out[0]["source"] == "user"  # 缺省=巡检注入（票 217 语义）
    out2 = scene_l0.normalize_obstacles(
        [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "source": "scene",
          "footprint_rects": [[1.0, 2.0, 0.4, 0.2]]}])
    assert out2[0]["source"] == "scene"
    assert out2[0]["footprint_rects"] == [[1.0, 2.0, 0.4, 0.2]]
    with pytest.raises(ValueError, match="source"):
        scene_l0.normalize_obstacles(
            [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "source": "ghost"}])
    with pytest.raises(ValueError, match="footprint_rects"):
        scene_l0.normalize_obstacles(
            [{"type": "box", "pos": [0, 0], "size": [1, 1, 0.5], "footprint_rects": [[1, 2]]}])


def test_footprint_world_rects_roundtrip():
    """footprint 位图 → 世界矩形：行游程合并覆盖全部单元（与 decode 单元同源同口径）。"""
    cells_rc = np.array([[5, 3], [5, 4], [5, 5], [6, 3], [6, 5], [7, 3], [7, 4], [7, 5]],
                        dtype=np.int64)
    fp = op.encode_footprint(cells_rc)
    grid = {"x0": 10.0, "y0": 20.0, "res": 0.2}
    rects = op.footprint_world_rects(fp, grid)
    # 行 5: [3..5] 合并为单矩形；行 6: [3,5] 两格 → 两矩形；行 7: [3..5] 单矩形
    assert len(rects) == 4
    assert rects[0] == pytest.approx([10.9, 21.1, 0.6, 0.2])
    assert rects[1] == pytest.approx([10.7, 21.3, 0.2, 0.2])
    assert rects[2] == pytest.approx([11.1, 21.3, 0.2, 0.2])
    assert rects[3] == pytest.approx([10.9, 21.5, 0.6, 0.2])
    # 精确校验：矩形并集恰覆盖全部单元（逐单元中心落位）
    covered = np.zeros((12, 12), dtype=bool)
    for cx, cy, w, h in rects:
        iy = int(round((cy - 20.0) / 0.2 - 0.5))
        assert h == pytest.approx(0.2)
        ix0 = int(round((cx - w / 2 - 10.0) / 0.2))
        for k in range(int(round(w / 0.2))):
            covered[iy, ix0 + k] = True
    expect = np.zeros((12, 12), dtype=bool)
    for iy, ix in cells_rc:
        expect[iy, ix] = True
    assert np.array_equal(covered, expect)


def test_obb_surface_distance_and_spawn_clearance(tmp_path, monkeypatch):
    """OBB 表面距离几何 + spawn_proxy_clearance 闸门（未启用= None；启用= 距离+label）。"""
    ob_axis = {"type": "box", "pos": [0.0, 0.0], "size": [2.0, 1.0, 0.5], "yaw_deg": 0.0}
    assert op.obb_surface_distance(ob_axis, 1.5, 0.0) == pytest.approx(0.5)   # 东侧面外距
    assert op.obb_surface_distance(ob_axis, 0.0, 0.0) == pytest.approx(-0.5)  # 内点负距
    assert op.obb_surface_distance(ob_axis, 1.5, 1.0) == pytest.approx(math.hypot(0.5, 0.5))  # 角部
    ob_rot = {**ob_axis, "yaw_deg": 90.0}
    assert op.obb_surface_distance(ob_rot, 0.0, 1.5) == pytest.approx(0.5)    # 旋转后长轴转北
    assert op.min_obb_surface_distance([], 0.0, 0.0) == float("inf")

    scene_dir = tmp_path / "tiny"
    scene_dir.mkdir()
    (scene_dir / "dog_loop.json").write_text(json.dumps({}), encoding="utf-8")
    (scene_dir / "dog_obstacles.json").write_text(json.dumps({
        "schema": PROXY_SCHEMA_V1,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "obstacles": [{"type": "box", "pos": [5.0, 5.0], "size": [2.0, 2.0, 0.5],
                       "yaw_deg": 0.0, "label": "场景障碍 proxy 1"}],
    }, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setattr(scene_l0, "scenes_root", lambda: tmp_path)
    assert scene_l0.spawn_proxy_clearance("tiny", 0.0, 0.0) is None  # cfg 未启用
    (scene_dir / "dog_loop.json").write_text(json.dumps({"obstacle_proxies": True}), encoding="utf-8")
    res = scene_l0.spawn_proxy_clearance("tiny", 6.5, 5.0)  # 东侧面外 0.5m
    assert res is not None
    d, label = res
    assert d == pytest.approx(0.5)
    assert label == "场景障碍 proxy 1"


def test_loader_attaches_scene_source_and_rects(tmp_path, monkeypatch):
    """load_dog_obstacle_proxies：v2 资产展开为贴合箱组——2×2 实心块并成单箱，
    source=scene、footprint_rects 随首箱下发、label 继承。"""
    cells_rc = np.array([[4, 4], [4, 5], [5, 4], [5, 5]], dtype=np.int64)
    fp = op.encode_footprint(cells_rc)
    scene_dir = tmp_path / "tiny"
    scene_dir.mkdir()
    (scene_dir / "dog_loop.json").write_text(json.dumps({"obstacle_proxies": True}), encoding="utf-8")
    (scene_dir / "dog_obstacles.json").write_text(json.dumps({
        "schema": PROXY_SCHEMA,
        "scene": "tiny",
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "grid": {"nrow": 10, "ncol": 10, "res": 0.2, "x0": 0.0, "y0": 0.0},
        "obstacles": [{"type": "box", "pos": [1.0, 1.0], "size": [0.6, 0.6, 0.4],
                       "yaw_deg": 0.0, "label": "场景障碍 proxy 1", "footprint": fp}],
    }, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setattr(scene_l0, "scenes_root", lambda: tmp_path)
    proxies = scene_l0.load_dog_obstacle_proxies("tiny")
    assert len(proxies) == 1  # 2×2 实心块：行游程两行矩形贪心合并为单箱（凸出 0.14 ≤ 0.15）
    bx = proxies[0]
    assert bx["source"] == "scene"
    assert bx["label"] == "场景障碍 proxy 1"
    assert bx["pos"] == pytest.approx([1.0, 1.0])
    assert bx["size"] == pytest.approx([0.4, 0.4, 0.4])
    # footprint_rects（贴地足迹 debug 层源）随首箱下发：单元 (4,4),(4,5),(5,4),(5,5)
    # 世界中心 x=1.0、y∈{0.9,1.1} → 行游程合并得两行矩形
    rects = bx["footprint_rects"]
    assert len(rects) == 2
    assert rects[0] == pytest.approx([1.0, 0.9, 0.4, 0.2])
    assert rects[1] == pytest.approx([1.0, 1.1, 0.4, 0.2])


def test_footprint_collision_boxes_hug_cells():
    """贴合箱组几何（2026-12-03 Q4 升级）：覆盖全部单元、箱面=单元 extent（零假墙）、
    环形填充盘拆多箱（合并受凸出护栏约束）。"""
    # ① 竖直 1×6 条带：单箱（列游程逐行同 span → 贪心纵向合并至一块）
    fp = op.encode_footprint(np.array([[i, 3] for i in range(4, 10)], dtype=np.int64))
    grid = {"x0": 0.0, "y0": 0.0, "res": 0.2}
    boxes = op.footprint_collision_boxes(fp, grid, 0.5)
    assert len(boxes) == 1
    assert boxes[0]["pos"] == pytest.approx([0.7, 1.4])
    assert boxes[0]["size"] == pytest.approx([0.2, 1.2, 0.5])
    assert boxes[0]["yaw_deg"] == 0.0

    # ② 环形填充盘（r≈1.0m 绕 (5,5)，内腔已填）：多箱且每箱凸出 ≤ 容差+量化
    tops = []
    for iy in range(60):
        for ix in range(60):
            wx = (ix + 0.5) * 0.2
            wy = (iy + 0.5) * 0.2
            if math.hypot(wx - 5.0, wy - 5.0) <= 1.0:
                tops.append((iy, ix))
    fp_ring = op.encode_footprint(np.array(tops, dtype=np.int64))
    boxes = op.footprint_collision_boxes(fp_ring, grid, 0.5)
    assert len(boxes) >= 4, "环形盘合并受凸出护栏约束应拆多箱"
    # 覆盖：每个单元中心恰好落在某箱内；箱并集不越单元 extent 半格量化
    all_cells = np.array(tops, dtype=np.int64)
    wx = (all_cells[:, 1] + 0.5) * 0.2
    wy = (all_cells[:, 0] + 0.5) * 0.2
    inside = np.zeros(len(all_cells), dtype=bool)
    for b in boxes:
        cx, cy = b["pos"]
        sx, sy = b["size"][:2]
        m = (np.abs(wx - cx) <= sx / 2 + 1e-6) & (np.abs(wy - cy) <= sy / 2 + 1e-6)
        inside |= m
        assert sx <= 0.2 * 60 and sy <= 0.2 * 60
    assert bool(inside.all()), "贴合箱未覆盖全部足迹单元"
    # 最坏凸出 ≤ 容差（用实现同款判据复检）
    pts = np.stack([wx, wy], axis=1)
    for b in boxes:
        cx, cy = b["pos"]
        sx, sy = b["size"][:2]
        m = (np.abs(pts[:, 0] - cx) <= sx / 2 + 1e-6) & (np.abs(pts[:, 1] - cy) <= sy / 2 + 1e-6)
        assert op._aabb_protrusion(pts[m]) <= op.COLLISION_MERGE_TOL_M + 1e-6


def test_spawn_clearance_gate_services_real_asset():
    """services 起巡闸门（实盘 hautefort 资产）：旧 front_plaza 点 0.465m 拒绝；迁位点放行。"""
    sys.path.insert(0, str(BACKEND_DIR))
    try:
        from app.services.patrol import (
            PatrolError,
            SCENE_SPAWN_PRESETS,
            validate_spawn_scene_clearance,
        )
    except Exception as exc:
        pytest.skip(f"app.services.patrol 不可用: {exc}")
    p = ROOT / "assets" / "scenes" / "hautefort" / "dog_obstacles.json"
    if not p.is_file():
        pytest.skip("hautefort proxy 资产未生成")
    with pytest.raises(PatrolError, match="场景固有障碍"):
        validate_spawn_scene_clearance("hautefort", [-3.803, -5.871])  # 旧点（实证死锁）
    new = next(pr for pr in SCENE_SPAWN_PRESETS["hautefort"] if pr["id"] == "front_plaza")
    validate_spawn_scene_clearance("hautefort", new["spawn_enu"])  # 迁位点 ≥0.81m 放行
