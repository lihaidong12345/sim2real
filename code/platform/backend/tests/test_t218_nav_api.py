"""票 218 · 切片③单测：平台 M3 API 与服务层（TestClient，无网关子进程、零 mujoco 导入）。

覆盖：
- GET /api/maps/{scene}/{map_id}/traversability（按需构建、边车缓存命中、rebuild、解码校验、404/400）；
- POST /api/patrol/plan_nav（多目标规划、闭环、未知/障碍/不连通台地诚实拒判 + suggested_spawn）；
- POST /api/patrol/start navigate 模式与 obstacles 校验（先于进程拉起拒绝）；
- GET /api/patrol/scenes & /api/mapping/scenes 预置出生点（hautefort 北广场 + 正面广场）；
- mapping._resolve_mapping_route 正面广场路线自动匹配；
- 红线⑤：确认 backend 进程全程未 import mujoco。
"""
import base64
import sys
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

PKG_DIR = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from lidar3d import save_prior_map  # noqa: E402


@pytest.fixture(scope="module")
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


def _make_dual_plateau_map(tmp_path: Path) -> str:
    """在 tmp_path 创建含正面广场(z=2.75)+中间竖墙+北广场(z=0.35)的测试先验地图。"""
    xs_f = np.arange(0.0, 16.01, 0.15, dtype=np.float32)
    ys_f = np.arange(0.0, 10.01, 0.15, dtype=np.float32)
    xx, yy = np.meshgrid(xs_f, ys_f)
    front = np.stack([xx.ravel(), yy.ravel(), np.full_like(xx, 2.75).ravel()], axis=-1)
    # 竖墙 x=8, y∈[0, 6.5]（留北侧 3.5m 通道）
    wy = np.arange(0.0, 6.51, 0.15, dtype=np.float32)
    wz = np.arange(3.0, 3.7, 0.15, dtype=np.float32)
    wyy, wzz = np.meshgrid(wy, wz)
    wall = np.stack([np.full_like(wyy, 8.0).ravel(), wyy.ravel(), wzz.ravel()], axis=-1)
    pts = np.concatenate([front, wall], axis=0)
    traj = [[0.0, 3.0, 3.0, 3.30], [1.0, 8.0, 8.2, 3.30], [2.0, 13.0, 3.0, 3.30]]
    r = save_prior_map(pts, 0.15, tmp_path, "hautefort",
                       extra_meta={"trajectory": traj, "n_scans": 3},
                       map_id="v_m3_front_vox150")
    return r["map_id"]


def test_traversability_endpoint_build_cache_and_decode(client, tmp_path, monkeypatch):
    from app.services import nav_map

    monkeypatch.setattr(nav_map, "maps_root", lambda: tmp_path)
    mid = _make_dual_plateau_map(tmp_path)

    # 首次访问按需构建并落盘边车
    r1 = client.get(f"/api/maps/hautefort/{mid}/traversability")
    assert r1.status_code == 200
    b1 = r1.json()
    assert b1["cache_hit"] is False
    assert b1["layers"] == 1
    assert b1["res"] == 0.20
    assert b1["free_area_m2"] > 60.0
    assert b1["recommended_spawn"] is not None
    assert (tmp_path / "hautefort" / mid / "traversability.npz").is_file()

    # 解码 b64 数组维度校验
    nx, ny = b1["nx"], b1["ny"]
    st = np.frombuffer(base64.b64decode(b1["state_b64"]), dtype=np.uint8)
    co = np.frombuffer(base64.b64decode(b1["cost_u8_b64"]), dtype=np.uint8)
    zg = np.frombuffer(base64.b64decode(b1["z_ground_cm_b64"]), dtype=np.int16)
    assert st.size == nx * ny and co.size == nx * ny and zg.size == nx * ny
    assert (st == 1).sum() == b1["free_cells"]

    # 第二次命中缓存
    r2 = client.get(f"/api/maps/hautefort/{mid}/traversability")
    assert r2.status_code == 200 and r2.json()["cache_hit"] is True

    # rebuild=true 强制重算
    r3 = client.get(f"/api/maps/hautefort/{mid}/traversability", params={"rebuild": "true"})
    assert r3.status_code == 200 and r3.json()["cache_hit"] is False

    # 不存在地图 → 404
    r404 = client.get("/api/maps/hautefort/v_missing_map/traversability")
    assert r404.status_code == 404


def test_plan_nav_endpoint_success_and_honest_refusal(client, tmp_path, monkeypatch):
    from app.services import nav_map

    monkeypatch.setattr(nav_map, "maps_root", lambda: tmp_path)
    mid = _make_dual_plateau_map(tmp_path)

    # 1) 多目标成功绕墙规划
    r = client.post("/api/patrol/plan_nav", json={
        "scene": "hautefort", "map_id": mid,
        "start_enu": [3.0, 3.0],
        "goals_enu": [[13.0, 3.0], [13.0, 8.0]],
        "loop": False,
    })
    assert r.status_code == 200
    body = r.json()
    assert body["ok"] is True
    assert body["length_m"] > 18.0
    assert len(body["legs"]) == 2
    assert len(body["waypoints_enu"]) >= 4

    # 2) 出生点在先验图域外（模拟北广场出生 → 正面广场先验图目标）→ 诚实拒判 + 建议出生点
    r_disc = client.post("/api/patrol/plan_nav", json={
        "scene": "hautefort", "map_id": mid,
        "start_enu": [-2.0, 23.8],
        "goals_enu": [[13.0, 3.0]],
    })
    assert r_disc.status_code == 200
    bd = r_disc.json()
    assert bd["ok"] is False
    assert bd["reason_code"] == "disconnected_plateau"
    assert bd["suggested_spawn"] is not None

    # 3) 目标在障碍墙上 → goal_in_obstacle
    r_obs = client.post("/api/patrol/plan_nav", json={
        "scene": "hautefort", "map_id": mid,
        "start_enu": [3.0, 3.0],
        "goals_enu": [[8.0, 3.0]],
    })
    assert r_obs.status_code == 200
    assert r_obs.json()["ok"] is False and r_obs.json()["reason_code"] == "goal_in_obstacle"

    # 4) 目标在未建图外区 → goal_in_unknown
    r_unk = client.post("/api/patrol/plan_nav", json={
        "scene": "hautefort", "map_id": mid,
        "start_enu": [3.0, 3.0],
        "goals_enu": [[50.0, 50.0]],
    })
    assert r_unk.status_code == 200
    assert r_unk.json()["ok"] is False and r_unk.json()["reason_code"] == "goal_in_unknown"


def test_patrol_start_navigate_and_obstacles_validation(client, tmp_path, monkeypatch):
    from app.services import nav_map

    monkeypatch.setattr(nav_map, "maps_root", lambda: tmp_path)
    mid = _make_dual_plateau_map(tmp_path)

    # navigate 缺 map_id → 409（不拉进程）
    r1 = client.post("/api/patrol/start", json={"scene": "hautefort", "mode": "navigate"})
    assert r1.status_code == 409 and "map_id" in r1.json()["detail"]

    # navigate 非法 obstacles → 409
    r2 = client.post("/api/patrol/start", json={
        "scene": "hautefort", "mode": "navigate", "map_id": mid,
        "goals_enu": [[13.0, 3.0]],
        "obstacles": [{"type": "pyramid", "pos": [5, 5], "size": [1, 1, 1]}],
    })
    assert r2.status_code == 409 and "obstacles" in r2.json()["detail"]

    # navigate 缺失目标 → 409
    r3 = client.post("/api/patrol/start", json={
        "scene": "hautefort", "mode": "navigate", "map_id": mid,
    })
    assert r3.status_code == 409


def test_scenes_spawn_presets_and_mapping_front_plaza_route(client):
    r_p = client.get("/api/patrol/scenes").json()
    hf = next(s for s in r_p["scenes"] if s["scene"] == "hautefort")
    preset_ids = {p["id"] for p in hf.get("spawn_presets", [])}
    assert "north_plaza" in preset_ids and "front_plaza" in preset_ids

    r_m = client.get("/api/mapping/scenes").json()
    hf_m = next(s for s in r_m["scenes"] if s["scene"] == "hautefort")
    assert any(p["id"] == "front_plaza" for p in hf_m.get("spawn_presets", []))

    from app.services.mapping import _resolve_mapping_route

    wp_fp, sp_fp = _resolve_mapping_route("hautefort", "front_plaza", None)
    assert len(wp_fp["waypoints"]) >= 50 and sp_fp is not None and sp_fp[1] < 0.0
    # 传入正面广场自选坐标自动选正面广场路线
    wp_auto, sp_auto = _resolve_mapping_route("hautefort", None, [-4.0, -16.0, 0.0])
    assert len(wp_auto["waypoints"]) >= 50 and sp_auto == [-4.0, -16.0, 0.0]


def test_redline_five_backend_never_imports_mujoco():
    assert "mujoco" not in sys.modules
