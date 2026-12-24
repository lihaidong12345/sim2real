"""票 123 刀2 · 狗端策略中心真下发 + 会话 active 接线。

覆盖票面验收：策略中心下发选中策略后网关 policy=所选版本（stub 网关记录 deploy 名）、
deploys 最新记录含 ack + hil_verify pass(simulated)、预检可失败（sha 回执破坏/网关不可达
→ failed 不打假通过）、会话启动采用 active 策略（无 active 回约定名）。

网关用进程内 stub（线程 HTTPServer，deploy 回执带 sha256，state 透出 policy+policy_sha256）；
真 gateway_velocity 子进程的真链路归 test_teleop_gateway / probe89。
"""
import asyncio
import hashlib
import json
import threading
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from sqlalchemy import delete

from app.models import Policy
from app.services.teleop import TeleopError, TeleopManager

MANIFEST = {"name": "m4_vel_t_v1", "robot": "unitree_b2", "ctrl_dt": 0.02,
            "act_scale": 0.4, "action_clip": 1.0}
RUNTIME = {"schema_version": 1, "name": "m4_vel_t_v1", "robot": "unitree_b2",
           "control": {"ctrl_dt_s": 0.02, "control_hz": 50, "act_scale": 0.4, "action_clip": 1.0}}
NPZ_BYTES = b"NPZBYTES-t123"


# ---------- stub 设备网关（:8420 语义，deploy 带 sha256 回执） ----------

class _StubState:
    def __init__(self):
        self.lock = threading.Lock()
        self.deploys: list[str] = []          # deploy 名单（接线断言）
        self.policy = None                    # /api/v1/state 回传 policy
        self.policy_sha256 = None
        self.meta_posts = 0
        self.variant = "platform-velocity"
        self.robot = "unitree_b2"
        self.fence = 4.0


STUB = _StubState()


class _StubHandler(BaseHTTPRequestHandler):
    def _send(self, code: int, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/health":
            self._send(200, {"device_id": "b2-sim-001", "variant": STUB.variant,
                             "robot": STUB.robot, "status": "idle"})
        elif self.path == "/api/v1/state":
            with STUB.lock:
                self._send(200, {"policy": STUB.policy, "policy_sha256": STUB.policy_sha256,
                                 "fence": STUB.fence, "result": None, "t": 0.0,
                                 "joint_pos": [0.0] * 12, "quat": [1, 0, 0, 0]})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        if self.path.startswith("/api/v1/policy/deploy"):
            from urllib.parse import unquote

            name = unquote(self.path.split("name=")[-1].split("&")[0])  # httpx 会把 / 编码为 %2F（同真网关）
            sha = hashlib.sha256(body).hexdigest()
            with STUB.lock:
                STUB.deploys.append(name)
                STUB.policy = name
                STUB.policy_sha256 = sha
            self._send(200, {"ok": True, "obs_dim": 45, "act_dim": 12, "sha256": sha})
        elif self.path == "/api/v1/policy/meta":
            with STUB.lock:
                STUB.meta_posts += 1
            self._send(200, {"ok": True})
        elif self.path == "/api/v1/task":
            self._send(200, {"ok": True, "task_id": "task-9001"})
        elif self.path == "/api/v1/task/stop":
            self._send(200, {"ok": True})
        else:
            self._send(404, {"error": "not found"})


@pytest.fixture
async def stub_gateway():
    STUB.__init__()
    server = ThreadingHTTPServer(("127.0.0.1", 0), _StubHandler)
    port = server.server_address[1]
    threading.Thread(target=server.serve_forever, daemon=True).start()
    yield port
    server.shutdown()


@pytest.fixture
def active_path(tmp_path, monkeypatch):
    """active 记账 sidecar 指到 tmp（不动真实 assets/policies）。"""
    from app.services import policy_deploy

    p = tmp_path / "active_deploy.json"
    monkeypatch.setattr(policy_deploy, "active_deploy_path", lambda: p)
    return p


@pytest.fixture
async def db():
    from app.core.db import create_engine, make_session_factory

    engine = create_engine()
    sf = make_session_factory(engine)
    yield sf
    await engine.dispose()


async def _mk_policy(sf, run_dir: Path | None, name="m4_vel_t_v1") -> str:
    async with sf() as session:
        await session.execute(delete(Policy).where(Policy.name == name))
        row = Policy(name=name, algorithm="PPO", device_kind="quadruped",
                     checkpoint_path=str(run_dir / "policy.npz") if run_dir else None,
                     meta={})
        session.add(row)
        await session.commit()
        return str(row.id)


def _mk_run(tmp_path, npz=NPZ_BYTES, manifest=MANIFEST, runtime=RUNTIME, name="m4_vel_t_v1") -> Path:
    run = tmp_path / name
    run.mkdir(exist_ok=True)
    (run / "policy.npz").write_bytes(npz)
    if manifest is not None:
        (run / "policy_manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    if runtime is not None:
        (run / "policy_runtime.json").write_text(json.dumps(runtime), encoding="utf-8")
    return run


# ---------- verify_dog_deploy（模拟真机验证段·狗端） ----------


def test_verify_dog_deploy_pass_and_broken_sha_fails():
    from app.services import mock_hil_verify

    sha = hashlib.sha256(NPZ_BYTES).hexdigest()
    ack = {"ok": True, "deployed": ["policy.npz", "policy/meta"], "meta_sent": True,
           "gateway_deploy_sha256": sha}
    v = mock_hil_verify.verify_dog_deploy(sha, ack, pkg_consistent=True)
    assert v["result"] == "pass" and v["mode"] == "simulated"
    assert [c["check"] for c in v["checked"]] == [
        "pkg_consistency", "policy_deploy_ack", "sha256_deploy_reconcile"]

    # 人为破坏 sha256（回执与本地不符）→ 如实 failed
    v = mock_hil_verify.verify_dog_deploy(sha, {**ack, "gateway_deploy_sha256": "ff" * 32},
                                          pkg_consistent=True)
    assert v["result"] == "failed"
    # 旧网关无 sha 回执 → 如实 failed（不打假通过）
    v = mock_hil_verify.verify_dog_deploy(sha, {**ack, "gateway_deploy_sha256": None},
                                          pkg_consistent=True)
    assert v["result"] == "failed"
    # 网关不可达 → failed
    v = mock_hil_verify.verify_dog_deploy(sha, None, pkg_consistent=True, error="网关不在线")
    assert v["result"] == "failed"


# ---------- deploy_policy_real（策略中心真下发编排） ----------


async def test_deploy_policy_real_full_chain(tmp_path, stub_gateway, active_path, db, monkeypatch):
    from app.services import teleop
    from app.services.policy_deploy import deploy_policy_real

    run = _mk_run(tmp_path)
    pid = await _mk_policy(db, run)
    monkeypatch.setattr(teleop, "GATEWAY_PORT", stub_gateway)
    monkeypatch.setattr(teleop, "ensure_dog_gateway",
                        lambda robot: asyncio.sleep(0, result={"variant": "platform-velocity"}))

    async with db() as session:
        policy, rec = await deploy_policy_real(session, pid)
    assert rec["ok"] is True and rec["active"] is True
    assert rec["deploy"] == "strategy/m4_vel_t_v1" and rec["robot"] == "b2"
    assert rec["ack"]["gateway_deploy_sha256"] == hashlib.sha256(NPZ_BYTES).hexdigest()
    assert rec["ack"]["meta_sent"] is True
    assert rec["hil_verify"]["result"] == "pass" and rec["hil_verify"]["mode"] == "simulated"
    # 真字节到 stub 网关 + meta 侧车
    assert STUB.deploys == ["strategy/m4_vel_t_v1"] and STUB.meta_posts == 1
    assert STUB.policy == "strategy/m4_vel_t_v1"  # 票面验收:网关 policy = 所选版本
    # active 记账（会话接线运行时源）
    entry = json.loads(active_path.read_text(encoding="utf-8"))["b2"]
    assert entry["policy"] == "m4_vel_t_v1" and entry["deploy"] == "strategy/m4_vel_t_v1"
    # deploys 持久（DB）
    async with db() as session:
        row = await session.get(Policy, uuid.UUID(pid))
        assert row.meta["deploys"][-1]["hil_verify"]["result"] == "pass"


async def test_deploy_policy_real_gateway_down_registers(tmp_path, active_path, db, monkeypatch):
    from app.services import teleop
    from app.services.policy_deploy import deploy_policy_real

    run = _mk_run(tmp_path)
    pid = await _mk_policy(db, run)

    def _offline(robot):
        raise TeleopError("网关健康检查超时")

    monkeypatch.setattr(teleop, "ensure_dog_gateway", _offline)
    async with db() as session:
        policy, rec = await deploy_policy_real(session, pid)
    assert rec["ok"] is False and "超时" in rec["error"]  # 登记照常、状态可辨
    assert rec["hil_verify"]["result"] == "failed" and rec["active"] is False
    assert not active_path.exists()  # 失败不写 active 指针


async def test_deploy_policy_real_pkg_error_422(tmp_path, db):
    from app.services.policy_deploy import deploy_policy_real
    from app.services.policy_downlink import PolicyPkgError

    run = _mk_run(tmp_path, runtime={**RUNTIME, "name": "other"})  # 侧车版本不一致
    pid = await _mk_policy(db, run)
    with pytest.raises(PolicyPkgError):
        async with db() as session:
            await deploy_policy_real(session, pid)


async def test_deploy_policy_real_no_pkg_degrades_to_registry(tmp_path, active_path, db):
    from app.services.policy_deploy import deploy_policy_real

    pid = await _mk_policy(db, None, name="drone-placeholder")
    async with db() as session:
        policy, rec = await deploy_policy_real(session, pid)
    assert rec["ok"] is False and "仅登记" in rec["note"] and rec["active"] is False
    assert "hil_verify" not in rec  # 无可执行包:登记语义,无验证段


# ---------- 会话 active 接线（teleop.start） ----------


async def test_session_start_uses_active_policy(tmp_path, stub_gateway, active_path, monkeypatch):
    from app.services import teleop

    run = _mk_run(tmp_path)
    sha = hashlib.sha256(NPZ_BYTES).hexdigest()
    active_path.write_text(json.dumps({"b2": {
        "deploy": "strategy/m4_vel_t_v1", "policy": "m4_vel_t_v1",
        "run_dir": str(run), "policy_id": "x", "at": "2026-10-24 00:00:00"}}), encoding="utf-8")

    m = TeleopManager(port=stub_gateway)
    try:
        info = await m.start("b2")
        assert info["status"] == "running"
        assert STUB.deploys == ["strategy/m4_vel_t_v1"]  # active 版本真下发（跳过约定名）
        assert info["policy"] == "m4_vel_t_v1"
        # 幂等二次 start：网关已装载同名同字节 → 不再 re-deploy
        n = len(STUB.deploys)
        await m.stop()
        await m.start("b2")
        assert len(STUB.deploys) == n  # 跳过 re-deploy
    finally:
        await m.aclose()


async def test_session_start_without_active_uses_convention(tmp_path, stub_gateway, active_path):
    m = TeleopManager(port=stub_gateway)
    try:
        info = await m.start("b2")
        assert STUB.deploys == ["teleop/m4_vel_b2_v1"]  # 缺省回约定名（真包来自 m4_platform/runs）
        assert info["policy"] == "m4_vel_b2_v1"
    finally:
        await m.aclose()


async def test_session_start_active_pkg_missing_falls_back(tmp_path, stub_gateway, active_path):
    active_path.write_text(json.dumps({"b2": {
        "deploy": "strategy/ghost", "policy": "ghost", "run_dir": str(tmp_path / "nope"),
        "policy_id": "x", "at": "2026-10-24 00:00:00"}}), encoding="utf-8")
    m = TeleopManager(port=stub_gateway)
    try:
        await m.start("b2")
        assert STUB.deploys == ["teleop/m4_vel_b2_v1"]  # active 包缺失 → 回退约定名
    finally:
        await m.aclose()


# ---------- API 端点（TestClient） ----------


@pytest.fixture
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


async def test_deploy_endpoint_record_and_404(tmp_path, stub_gateway, active_path, db,
                                              monkeypatch, client):
    from app.services import teleop

    run = _mk_run(tmp_path)
    pid = await _mk_policy(db, run)
    monkeypatch.setattr(teleop, "GATEWAY_PORT", stub_gateway)
    monkeypatch.setattr(teleop, "ensure_dog_gateway",
                        lambda robot: asyncio.sleep(0, result={"variant": "platform-velocity"}))
    res = client.post(f"/api/policies/{pid}/deploy", json={"gateway": "mock-8420"})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["record"]["ok"] is True
    assert body["deploys"][-1]["hil_verify"]["result"] == "pass"

    res = client.post(f"/api/policies/{uuid.uuid4()}/deploy", json={"gateway": "mock-8420"})
    assert res.status_code == 404
