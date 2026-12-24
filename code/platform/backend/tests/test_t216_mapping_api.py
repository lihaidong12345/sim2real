"""票 216 · 建图会话/先验地图平台 API 单测(TestClient,无网关子进程——生命周期面独立)。

覆盖:三档预设/场景清单端点、MappingManager 参数校验(通道/tier/缺 dog_loop 场景)、
/api/maps 列表-读取-删除闭环(tmp 根注入,不触真 assets/maps)、读取降采样与
pose_source 透出。mujoco 缺席照常跑(全链路无 mujoco 依赖)。
"""
import asyncio
import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from fastapi.testclient import TestClient  # noqa: E402

from lidar3d import save_prior_map  # noqa: E402


@pytest.fixture(scope="module")
def client():
    from app.main import app

    with TestClient(app) as c:  # with=lifespan 启用(mapping manager 就位)
        yield c


def test_mapping_scenes_and_presets(client):
    r = client.get("/api/mapping/scenes")
    assert r.status_code == 200
    body = r.json()
    scenes = {s["scene"] for s in body["scenes"]}
    assert "hautefort" in scenes
    presets = body["lidar3d_presets"]
    assert {v["tier"] for v in presets.values()} == {"mapping_std", "mapping_fine", "patrol_light"}
    std = next(v for v in presets.values() if v["tier"] == "mapping_std")
    assert std["width"] == 96 and std["range_m"] == 20.0 and std["rate_hz"] == 5.0


def test_mapping_start_validation(client):
    # 非法通道(先于任何网关拉起拒绝)
    r = client.post("/api/mapping/start", json={"scene": "hautefort", "channel": "fly"})
    assert r.status_code == 409
    # route 通道 + 无 dog_loop 场景 → MappingError 409(不出进程)
    r = client.post("/api/mapping/start", json={"scene": "no_such_scene_xyz", "channel": "route"})
    assert r.status_code == 409
    assert "dog_loop" in r.json()["detail"] or "无" in r.json()["detail"]
    # teleop 通道未知 tier 且无显式参数 → 409
    r = client.post("/api/mapping/start",
                    json={"scene": "hautefort", "channel": "teleop",
                          "lidar3d": {"tier": "secret_tier"}})
    assert r.status_code == 409


def test_mapping_status_idle_and_profiles(client):
    st = client.get("/api/mapping/status").json()
    assert st["status"] in ("idle", "running", "ended")
    assert st["port"] == 8425  # 建图网关独占端口(与 8420/8424 分离)
    pr = client.get("/api/mapping/profiles").json()
    assert pr["default"] == "b2_rl_sar"  # 建图恒走档案路径(票 214 基线)
    assert any(p["name"] == "b2_rl_sar" for p in pr["profiles"])


def test_maps_list_get_delete_roundtrip(client, tmp_path, monkeypatch):
    from app.api import maps as maps_api

    monkeypatch.setattr(maps_api, "maps_root", lambda: tmp_path)
    rng = np.random.default_rng(2)
    pts = rng.uniform(0, 8, (600, 3)).astype(np.float32)
    r = save_prior_map(pts, 0.15, tmp_path, "hautefort", extra_meta={"n_scans": 5},
                       ts=1764561600)
    mid = r["map_id"]
    # 列表(meta 摘要)
    lst = client.get("/api/maps", params={"scene": "hautefort"}).json()["maps"]
    assert len(lst) == 1 and lst[0]["map_id"] == mid and lst[0]["n_scans"] == 5
    assert lst[0]["pose_source"] == "sim_truth"
    # 全量读取(b64 int16 cm;还原点=体素中心格点,点数=工件体素数)
    det = client.get(f"/api/maps/hautefort/{mid}").json()
    assert det["unit"] == "cm_int16" and det["n"] == r["n_points"]
    import base64

    i16 = np.frombuffer(base64.b64decode(det["points_b64"]), dtype=np.int16).reshape(-1, 3)
    pts_back = i16.astype(np.float64) / 100.0
    origin = np.floor(pts.min(axis=0).astype(np.float64))
    frac = (pts_back - origin[None, :]) / 0.15 - 0.5
    # 全部落在体素中心(cm 传输量化 ±0.005m = ±1/30 体素容差)
    assert np.abs(frac - np.round(frac)).max() < 0.04
    assert det["pose_source"] == "sim_truth"
    # 降采样读取(0.20m 巡检先验层档)
    det2 = client.get(f"/api/maps/hautefort/{mid}", params={"res": 0.20}).json()
    assert det2["downsample_res"] == 0.20 and 0 < det2["n"] < det["n"]
    # 名字防呆(路径注入;直调 handler——SPA 兜底路由会吞掉路由层未匹配的 GET)
    from fastapi import HTTPException

    from app.api.maps import get_map as get_map_handler

    with pytest.raises(HTTPException) as ei:
        asyncio.run(get_map_handler(scene="hautefort", map_id="../escape"))
    assert ei.value.status_code == 400
    # 删除后 404
    assert client.delete(f"/api/maps/hautefort/{mid}").json()["ok"] is True
    assert client.get(f"/api/maps/hautefort/{mid}").status_code == 404
    assert client.delete(f"/api/maps/hautefort/{mid}").status_code == 404
    assert client.get("/api/maps").json()["maps"] == []


def test_patrol_defects_endpoint(client):
    r = client.get("/api/patrol/defects/hautefort")
    assert r.status_code == 200
    body = r.json()
    assert body["scene"] == "hautefort"
    assert isinstance(body["instances"], list)
    for it in body["instances"]:
        assert "pos" in it  # 世界系 ENU(170B 锚框同源;3D 锚定层直接消费)
