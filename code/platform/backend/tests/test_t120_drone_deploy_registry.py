"""票 120 · 无人机侧下发登记（纯元数据：waypoints sidecar + flight_plan meta.deploys）。

覆盖票面验收：追加与持久化（重启后可读）、未知对象 404、非法 target/名 422、
sha256 正确性、GET /api/waypoints additive 不破坏既有字段、场景同步不抹 deploys。
"""
import hashlib
import json
import uuid

import pytest
from fastapi.testclient import TestClient
from sqlalchemy import delete, select

from app.models import SceneAsset

SCENE = f"t120-fp-{uuid.uuid4().hex[:8]}"  # SCENE_NAME_RE：^[a-z][a-z0-9_-]*$
WP_TEXT = "# SCENE mill19_building\nTAKEOFF_ALT 30\nWP 0 0 30 0\n"


@pytest.fixture
def wp_dir(tmp_path, monkeypatch):
    """航线目录指到 tmp（sidecar 一并落 tmp，不动真实 assets/waypoints）。"""
    from app.services import waypoints as wp_svc

    d = tmp_path / "waypoints"
    d.mkdir()
    monkeypatch.setattr(wp_svc, "waypoints_dir", lambda: d)
    return d


@pytest.fixture
def client():
    # with 形式跑 lifespan（装配 app_state.session_factory；场景域路由走 DB 依赖）
    from app.main import app

    with TestClient(app) as c:
        yield c


@pytest.fixture(autouse=True)
def _fake_downlink(monkeypatch):
    """票123 起 deploy 端点含真下发（Mock 伴飞机网关）——本文件只测登记语义，stub 之，
    不真拉网关/不污染真实 mock_gateway 落盘。真下发链路归 test_t123_drone_downlink。"""
    import hashlib

    from app.services import drone_downlink

    async def _ok(name, kind, data):
        return {"ok": True, "name": name, "kind": kind, "items": 1,
                "sha256": hashlib.sha256(data).hexdigest(), "at": "2026-10-24 00:00:00",
                "reconciled": True, "loaded_at": "x", "gateway_port": 8422,
                "gateway_variant": "platform-drone-mock"}

    monkeypatch.setattr(drone_downlink, "deploy_mission_bytes", _ok)


# ---------- 航线 sidecar 登记 ----------


def _mk_wp(d, name="t120-wp", text=WP_TEXT):
    p = d / f"{name}.waypoints"
    p.write_text(text, encoding="utf-8")
    return p


def test_waypoint_deploy_returns_record(wp_dir, client):
    p = _mk_wp(wp_dir)
    res = client.post("/api/waypoints/t120-wp/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 200, res.text
    rec = res.json()
    assert rec["artifact_type"] == "waypoints"
    assert rec["name"] == "t120-wp"
    assert rec["scene"] == "mill19_building"
    assert rec["target"] == "px4-sitl"
    assert rec["at"]
    # sha256 = 登记时文件字节摘要
    assert rec["sha256"] == hashlib.sha256(p.read_bytes()).hexdigest()
    # sidecar 落盘（按航线名分桶）
    sidecar = wp_dir / "deploys.json"
    assert sidecar.is_file()
    assert json.loads(sidecar.read_text(encoding="utf-8"))["t120-wp"][0]["sha256"] == rec["sha256"]


def test_waypoint_deploy_appends_and_list_additive(wp_dir, client):
    _mk_wp(wp_dir)
    client.post("/api/waypoints/t120-wp/deploy", json={"target": "px4-sitl"})
    res = client.post("/api/waypoints/t120-wp/deploy", json={"target": "offboard-sitl"})
    assert res.status_code == 200
    rows = client.get("/api/waypoints").json()
    row = next(r for r in rows if r["name"] == "t120-wp")
    # additive：既有字段原样，deploys 为新增
    assert {"name", "size", "mtime", "scene"} <= set(row)
    assert [d["target"] for d in row["deploys"]] == ["px4-sitl", "offboard-sitl"]


def test_waypoint_deploy_no_scene_declared_is_none(wp_dir, client):
    _mk_wp(wp_dir, name="t120-corridor", text="TAKEOFF_ALT 30\nWP 0 0 30 0\n")
    rec = client.post("/api/waypoints/t120-corridor/deploy", json={"target": "px4-sitl"}).json()
    assert rec["scene"] is None


def test_waypoint_deploy_unknown_404(wp_dir, client):
    res = client.post("/api/waypoints/no-such-wp/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 404


def test_waypoint_deploy_bad_target_422(wp_dir, client):
    _mk_wp(wp_dir)
    res = client.post("/api/waypoints/t120-wp/deploy", json={"target": "real-drone"})
    assert res.status_code == 422


def test_waypoint_deploy_bad_name_422(wp_dir, client):
    res = client.post("/api/waypoints/bad%20name/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 422


# ---------- 场景 flight_plan 登记（DB） ----------


async def _mk_scene_row(sf, meta=None):
    async with sf() as session:
        await session.execute(delete(SceneAsset).where(SceneAsset.name == SCENE))
        session.add(
            SceneAsset(
                name=SCENE,
                source="reconstructed",
                path=f"assets/scenes/{SCENE}",
                status="ready",
                meta=meta or {"renderer": "replica"},
            )
        )
        await session.commit()


async def _cleanup_scene(sf):
    async with sf() as session:
        await session.execute(delete(SceneAsset).where(SceneAsset.name == SCENE))
        await session.commit()


async def test_flight_plan_deploy_appends_and_persists(tmp_path, monkeypatch, client):
    from app.core.db import create_engine, make_session_factory
    from app.services import drone_deploy

    plan = tmp_path / "flight_plan.json"
    plan.write_text(json.dumps({"spawn_enu": [0.0, 0.0, 30.2]}), encoding="utf-8")
    monkeypatch.setattr(drone_deploy, "flight_plan_path", lambda sid: plan)

    engine = create_engine()
    sf = make_session_factory(engine)
    try:
        await _mk_scene_row(sf)
        res = client.post(f"/api/scenes/{SCENE}/flight-plan/deploy", json={"target": "offboard-sitl"})
        assert res.status_code == 200, res.text
        rec = res.json()
        assert rec["artifact_type"] == "flight_plan"
        assert rec["name"] == "flight_plan.json"
        assert rec["scene"] == SCENE
        assert rec["sha256"] == hashlib.sha256(plan.read_bytes()).hexdigest()
        # 「重启后仍可读」口径：新开会话查 DB
        async with sf() as session:
            row = (await session.scalars(select(SceneAsset).where(SceneAsset.name == SCENE))).first()
            assert row.meta["deploys"][-1]["sha256"] == rec["sha256"]
    finally:
        await _cleanup_scene(sf)
        await engine.dispose()


async def test_flight_plan_deploy_unregistered_scene_404(client):
    ghost = f"t120-ghost-{uuid.uuid4().hex[:8]}"
    res = client.post(f"/api/scenes/{ghost}/flight-plan/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 404


async def test_flight_plan_deploy_missing_plan_404(tmp_path, monkeypatch, client):
    from app.core.db import create_engine, make_session_factory
    from app.services import drone_deploy

    monkeypatch.setattr(drone_deploy, "flight_plan_path", lambda sid: None)
    engine = create_engine()
    sf = make_session_factory(engine)
    try:
        await _mk_scene_row(sf)
        res = client.post(f"/api/scenes/{SCENE}/flight-plan/deploy", json={"target": "px4-sitl"})
        assert res.status_code == 404
    finally:
        await _cleanup_scene(sf)
        await engine.dispose()


async def test_scene_sync_preserves_deploys(monkeypatch):
    """票120 关键坑：sync_scene_assets 刷新 meta 基座不得抹掉 deploys 登记。"""
    from app.core.db import create_engine, make_session_factory
    from app.services import scene_registry

    legacy = {"artifact_type": "flight_plan", "target": "px4-sitl", "at": "2026-10-24 00:00:00"}

    def fake_scan_all():
        return [
            {
                "name": SCENE,
                "source": "reconstructed",
                "path": f"assets/scenes/{SCENE}",
                "status": "ready",
                "meta": {"renderer": "replica", "flight_plan": True},
            }
        ]

    monkeypatch.setattr(scene_registry, "scan_all", fake_scan_all)
    engine = create_engine()
    sf = make_session_factory(engine)
    try:
        await _mk_scene_row(sf, meta={"renderer": "replica", "deploys": [legacy]})
        async with sf() as session:
            rows = await scene_registry.sync_scene_assets(session)
        row = next(r for r in rows if r.name == SCENE)
        assert row.meta["deploys"] == [legacy]
        assert row.meta["flight_plan"] is True  # 扫描值照常刷新
    finally:
        await _cleanup_scene(sf)
        await engine.dispose()
