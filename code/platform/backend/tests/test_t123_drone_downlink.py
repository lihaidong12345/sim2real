"""票 123 刀1 · 无人机下发链真实化：Mock 伴飞机网关（子进程真 HTTP）+ downlink 模块 +
无人机两端点真下发/登记台账。

覆盖票面验收：upload/loaded/对账（网关子进程）、sha256 对账失败如实拒绝、
restart 回读（磁盘态）、下发失败登记照常（ok:false + hil_verify failed，不打假通过）。
"""
import hashlib
import json
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import httpx
import pytest
from fastapi.testclient import TestClient

ROOT = Path(__file__).resolve().parents[4]
GATEWAY = ROOT / "code" / "m2a" / "gateway_drone_mock.py"
VENV_PY = ROOT / "code" / ".venv" / "Scripts" / "python.exe"

WP_TEXT = "# SCENE mill19_building\nTAKEOFF_ALT 30\nWP 0 0 30 0\nWP 10 0 30 3\n"
FP_DOC = {"scene": "t123", "spawn_enu": [0.0, 0.0, 0.2],
          "waypoints_enu": [[0.0, 0.0, 30.0], [10.0, 0.0, 30.0]]}


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _req(port: int, method: str, path: str, body: bytes | None = None, timeout: float = 10.0):
    url = f"http://127.0.0.1:{port}{path}"
    r = urllib.request.Request(url, data=body, method=method,
                               headers={"Content-Type": "application/octet-stream"} if body else {})
    try:
        with urllib.request.urlopen(r, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def _wait_health(port: int, deadline_s: float = 20.0) -> None:
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        try:
            _req(port, "GET", "/health", timeout=2.0)
            return
        except Exception:
            time.sleep(0.1)
    raise RuntimeError("伴飞机网关健康检查超时")


def _spawn(port: int, store: Path) -> subprocess.Popen:
    proc = subprocess.Popen(
        [str(sys.executable if not VENV_PY.is_file() else VENV_PY), str(GATEWAY), str(port),
         "--store", str(store)],
        cwd=str(GATEWAY.parent), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    _wait_health(port)
    return proc


@pytest.fixture
def gw(tmp_path_factory):
    port = _free_port()
    store = tmp_path_factory.mktemp("t123_store")
    proc = _spawn(port, store)
    yield port, store
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()


# ---------- 网关子进程（真 HTTP 真落盘） ----------


def test_gateway_health_and_upload_loaded(gw):
    port, store = gw
    code, health = _req(port, "GET", "/health")
    assert code == 200 and health["variant"] == "platform-drone-mock"

    code, ack = _req(port, "POST", f"/api/v1/mission/upload?name=t123-wp&kind=waypoints",
                     WP_TEXT.encode("utf-8"))
    assert code == 200 and ack["ok"] and ack["items"] == 2
    assert ack["sha256"] == hashlib.sha256(WP_TEXT.encode("utf-8")).hexdigest()
    assert (store / "t123-wp.waypoints").read_text(encoding="utf-8") == WP_TEXT

    code, loaded = _req(port, "GET", "/api/v1/mission/loaded")
    entry = next(e for e in loaded["loaded"] if e["name"] == "t123-wp")
    assert entry["kind"] == "waypoints" and entry["sha256"] == ack["sha256"]
    assert entry["scene"] == "mill19_building" and entry["at"]


def test_gateway_upload_flight_plan_and_rejects(gw):
    port, _ = gw
    code, ack = _req(port, "POST", "/api/v1/mission/upload?name=t123-scene&kind=flight_plan",
                     json.dumps(FP_DOC).encode("utf-8"))
    assert code == 200 and ack["ok"] and ack["items"] == 2

    # flight_plan 结构检查：坏 JSON / 空 waypoints_enu / 非三维点
    for bad in (b"{not json", json.dumps({"spawn_enu": [0, 0, 0]}).encode(),
                json.dumps({"waypoints_enu": [[1, 2]]}).encode()):
        code, err = _req(port, "POST", "/api/v1/mission/upload?name=bad&kind=flight_plan", bad)
        assert code == 400 and err["error"]

    # waypoints 严格解析：未知关键字 / 无 WP 行
    code, err = _req(port, "POST", "/api/v1/mission/upload?name=bad&kind=waypoints",
                     b"MYSTERY 1 2 3\n")
    assert code == 400 and "未知关键字" in err["error"]
    code, err = _req(port, "POST", "/api/v1/mission/upload?name=bad2&kind=waypoints",
                     b"# only comments\n")
    assert code == 400 and "没有任何 WP 行" in err["error"]


def test_gateway_rejects_bad_name_and_kind(gw):
    port, _ = gw
    code, err = _req(port, "POST",
                     "/api/v1/mission/upload?name=..%5Cevil&kind=waypoints", b"WP 0 0 0 0\n")
    assert code == 400
    code, err = _req(port, "POST", "/api/v1/mission/upload?name=x&kind=npz", b"x")
    assert code == 400 and "kind" in err["error"]


def test_gateway_restart_reloads_store(gw):
    port, store = gw
    _req(port, "POST", "/api/v1/mission/upload?name=t123-wp&kind=waypoints",
         WP_TEXT.encode("utf-8"))
    # 第二个进程同 store（重启回读口径）
    port2 = _free_port()
    proc2 = _spawn(port2, store)
    try:
        code, loaded = _req(port2, "GET", "/api/v1/mission/loaded")
        entry = next(e for e in loaded["loaded"] if e["name"] == "t123-wp")
        assert entry["sha256"] == hashlib.sha256(WP_TEXT.encode("utf-8")).hexdigest()
    finally:
        proc2.terminate()
        try:
            proc2.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc2.kill()


# ---------- downlink 模块（MockTransport） ----------


def _gw_transport(store: dict) -> httpx.MockTransport:
    def handler(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/api/v1/mission/upload":
            name = request.url.params["name"]
            sha = hashlib.sha256(request.content).hexdigest()
            store[name] = sha
            return httpx.Response(200, json={"ok": True, "name": name, "items": 2, "sha256": sha,
                                             "at": "2026-10-24 00:00:00"})
        if request.url.path == "/api/v1/mission/loaded":
            kind = request.url.params.get("kind")
            loaded = [{"name": n, "kind": "waypoints", "sha256": s, "at": "x"}
                      for n, s in store.items()]
            loaded = [e for e in loaded if kind is None or e["kind"] == kind]
            return httpx.Response(200, json={"ok": True, "count": len(loaded), "loaded": loaded})
        return httpx.Response(404, json={"error": "not found"})

    return httpx.MockTransport(handler)


async def test_upload_mission_reconciles():
    store: dict = {}
    async with httpx.AsyncClient(transport=_gw_transport(store)) as client:
        ack = await upload_mission_ok(client, store)
    assert ack["reconciled"] is True and ack["loaded_at"] == "x"


async def upload_mission_ok(client, store) -> dict:
    from app.services.drone_downlink import upload_mission

    return await upload_mission(client, "http://gw", "t123-wp", "waypoints", b"WPBYTES")


async def test_upload_mission_sha_mismatch_raises():
    from app.services.drone_downlink import DownlinkError, upload_mission

    def handler(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/api/v1/mission/upload":
            return httpx.Response(200, json={"ok": True, "name": "x", "items": 1,
                                             "sha256": "deadbeef"})
        return httpx.Response(200, json={"loaded": [{"name": "x", "kind": "waypoints",
                                                     "sha256": "cafebabe"}]})

    async with httpx.AsyncClient(transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(DownlinkError, match="对账失败"):
            await upload_mission(client, "http://gw", "x", "waypoints", b"BYTES")


async def test_upload_mission_loaded_missing_entry_raises():
    from app.services.drone_downlink import DownlinkError, upload_mission

    def handler(request: httpx.Request) -> httpx.Response:
        if request.url.path == "/api/v1/mission/upload":
            return httpx.Response(200, json={"ok": True, "name": "x", "items": 1, "sha256": "aa"})
        return httpx.Response(200, json={"loaded": []})

    async with httpx.AsyncClient(transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(DownlinkError, match="未找到本次装载"):
            await upload_mission(client, "http://gw", "x", "waypoints", b"BYTES")


async def test_upload_mission_gateway_reject_raises():
    from app.services.drone_downlink import DownlinkError, upload_mission

    def handler(request: httpx.Request) -> httpx.Response:
        return httpx.Response(400, json={"error": "航线没有任何 WP 行"})

    async with httpx.AsyncClient(transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(DownlinkError, match="WP"):
            await upload_mission(client, "http://gw", "x", "waypoints", b"BAD")


# ---------- 模拟真机验证段 ----------


def test_verify_pass_and_broken_sha_fails():
    from app.services import mock_hil_verify

    good = {"ok": True, "items": 2, "sha256": "aa" * 32, "reconciled": True, "loaded_at": "x"}
    v = mock_hil_verify.verify_drone_mission("aa" * 32, good)
    assert v["result"] == "pass" and v["mode"] == "simulated"
    assert [c["check"] for c in v["checked"]] == [
        "mission_upload_ack", "sha256_upload_reconcile", "loaded_reconcile", "mission_parse_nonempty"]

    # 人为破坏 sha256（回执与本地不符）→ 如实 failed，不打假通过
    broken = {**good, "sha256": "bb" * 32}
    v = mock_hil_verify.verify_drone_mission("aa" * 32, broken)
    assert v["result"] == "failed"
    assert not next(c for c in v["checked"] if c["check"] == "sha256_upload_reconcile")["ok"]

    # 下发失败（ack=None + error）→ failed
    v = mock_hil_verify.verify_drone_mission("aa" * 32, None, error="网关不可达")
    assert v["result"] == "failed"


# ---------- 端点真下发（网关 mock；登记台账语义保留） ----------


@pytest.fixture
def wp_dir(tmp_path, monkeypatch):
    from app.services import waypoints as wp_svc

    d = tmp_path / "waypoints"
    d.mkdir()
    monkeypatch.setattr(wp_svc, "waypoints_dir", lambda: d)
    return d


@pytest.fixture
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


def _fake_downlink_ok(monkeypatch):
    from app.services import drone_downlink

    async def _ok(name, kind, data):
        return {"ok": True, "name": name, "kind": kind, "items": 2,
                "sha256": hashlib.sha256(data).hexdigest(), "at": "2026-10-24 00:00:00",
                "reconciled": True, "loaded_at": "2026-10-24 00:00:01",
                "gateway_port": 8422, "gateway_variant": "platform-drone-mock"}

    monkeypatch.setattr(drone_downlink, "deploy_mission_bytes", _ok)


def test_waypoint_deploy_real_downlink_record(wp_dir, client, monkeypatch):
    _fake_downlink_ok(monkeypatch)
    p = wp_dir / "t123-wp.waypoints"
    p.write_text(WP_TEXT, encoding="utf-8")
    local_sha = hashlib.sha256(p.read_bytes()).hexdigest()  # 盘上字节（Windows 文本态 \r\n）
    res = client.post("/api/waypoints/t123-wp/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 200, res.text
    rec = res.json()
    # 票120 登记六字段保留（审计台账）
    assert rec["artifact_type"] == "waypoints" and rec["name"] == "t123-wp"
    assert rec["sha256"] == local_sha
    # 票123 真下发 + 验证
    assert rec["ok"] is True and rec["gateway"] == "mock-drone-8422"
    assert rec["ack"]["reconciled"] is True
    assert rec["hil_verify"]["result"] == "pass" and rec["hil_verify"]["mode"] == "simulated"
    # sidecar 落盘（登记照常）
    sidecar = json.loads((wp_dir / "deploys.json").read_text(encoding="utf-8"))
    assert sidecar["t123-wp"][0]["hil_verify"]["result"] == "pass"


def test_waypoint_deploy_downlink_failure_registers(wp_dir, client, monkeypatch):
    from app.services import drone_downlink

    async def _fail(name, kind, data):
        raise drone_downlink.DownlinkError("伴飞机网关健康检查超时(20s)")

    monkeypatch.setattr(drone_downlink, "deploy_mission_bytes", _fail)
    (wp_dir / "t123-wp.waypoints").write_text(WP_TEXT, encoding="utf-8")
    res = client.post("/api/waypoints/t123-wp/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 200, res.text  # 下发失败登记照常
    rec = res.json()
    assert rec["ok"] is False and "超时" in rec["error"]
    assert rec["hil_verify"]["result"] == "failed"  # 不打假通过
    assert "ack" not in rec
    sidecar = json.loads((wp_dir / "deploys.json").read_text(encoding="utf-8"))
    assert sidecar["t123-wp"][0]["ok"] is False


def test_waypoint_deploy_unknown_404(wp_dir, client):
    res = client.post("/api/waypoints/no-such-wp/deploy", json={"target": "px4-sitl"})
    assert res.status_code == 404


# ---------- 场景 flight_plan 端点真下发（DB 落 meta.deploys） ----------


async def test_flight_plan_deploy_real_downlink_record(tmp_path, monkeypatch, client):
    import uuid

    from sqlalchemy import delete

    from app.core.db import create_engine, make_session_factory
    from app.models import SceneAsset
    from app.services import drone_deploy, drone_downlink

    scene = f"t123-fp-{uuid.uuid4().hex[:8]}"
    plan = tmp_path / "flight_plan.json"
    plan.write_text(json.dumps(FP_DOC), encoding="utf-8")
    monkeypatch.setattr(drone_deploy, "flight_plan_path", lambda sid: plan)
    _fake_downlink_ok(monkeypatch)

    engine = create_engine()
    sf = make_session_factory(engine)
    try:
        async with sf() as session:
            await session.execute(delete(SceneAsset).where(SceneAsset.name == scene))
            session.add(SceneAsset(name=scene, source="reconstructed",
                                   path=f"assets/scenes/{scene}", status="ready", meta={}))
            await session.commit()
        res = client.post(f"/api/scenes/{scene}/flight-plan/deploy",
                          json={"target": "offboard-sitl"})
        assert res.status_code == 200, res.text
        rec = res.json()
        assert rec["artifact_type"] == "flight_plan" and rec["scene"] == scene
        assert rec["sha256"] == hashlib.sha256(plan.read_bytes()).hexdigest()
        assert rec["ok"] is True and rec["ack"]["reconciled"] is True
        assert rec["hil_verify"]["result"] == "pass" and rec["hil_verify"]["mode"] == "simulated"
        # DB 持久（重启后仍可读口径）
        from sqlalchemy import select

        async with sf() as session:
            row = (await session.scalars(
                select(SceneAsset).where(SceneAsset.name == scene))).first()
            assert row.meta["deploys"][-1]["hil_verify"]["result"] == "pass"
    finally:
        async with sf() as session:
            await session.execute(delete(SceneAsset).where(SceneAsset.name == scene))
            await session.commit()
        await engine.dispose()
