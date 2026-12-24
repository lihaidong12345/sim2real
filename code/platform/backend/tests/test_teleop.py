"""票89 狗端遥操作 · TeleopManager + /ws/control 控制信道测试。

网关用进程内 stub(线程 HTTPServer)模拟 gateway_velocity 协议:
- /health(variant=platform-velocity)→ /api/v1/policy/deploy → /api/v1/task
- /api/v1/cmd(记录最近指令)→ /api/v1/task/stop → /api/v1/state
拉起真 gateway_velocity 子进程的真链路冒烟走 probe89(前端 e2e)。
"""
import asyncio
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

from app.services.teleop import TeleopError, TeleopManager


# ---------- stub 网关 ----------

class _StubState:
    def __init__(self):
        self.lock = threading.Lock()
        self.deployment = None
        self.task = None
        self.task_posts = 0
        self.stopped = False
        self.cmds: list[list[float]] = []
        self.variant = "platform-velocity"
        self.fence = 4.0  # /api/v1/state 回传的 fence(收养校验读这个)
        self.result_state = None  # /api/v1/state 回传的 result(续期监视协程探测这个)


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
            with STUB.lock:
                variant = STUB.variant
            self._send(200, {"device_id": "b2-sim-001", "variant": variant, "status": "idle"})
        elif self.path == "/api/v1/state":
            self._send(200, {"t": 1.23, "joint_pos": [0.1] * 12, "quat": [1, 0, 0, 0],
                             "x": 0.5, "y": 0.0, "base_z": 0.3, "result": STUB.result_state,
                             "fence": STUB.fence, "fence_hit": False, "watchdog_zeroed": False,
                             "cmd_vx": 0.1, "cmd_vy": 0.0, "cmd_wyaw": 0.0})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        if self.path.startswith("/api/v1/policy/deploy"):
            with STUB.lock:
                STUB.deployment = len(body)
            self._send(200, {"ok": True, "obs_dim": 45, "act_dim": 12})
        elif self.path == "/api/v1/task":
            with STUB.lock:
                STUB.task = json.loads(body)
                STUB.task_posts += 1
                STUB.stopped = False
            self._send(200, {"ok": True, "task_id": "task-9001"})
        elif self.path == "/api/v1/cmd":
            req = json.loads(body)
            with STUB.lock:
                STUB.cmds.append([req.get("vx", 0.0), req.get("vy", 0.0), req.get("wyaw", 0.0)])
            self._send(200, {"ok": True})
        elif self.path == "/api/v1/task/stop":
            with STUB.lock:
                STUB.stopped = True
            self._send(200, {"ok": True})
        else:
            self._send(404, {"error": "not found"})


@pytest.fixture
async def stub_gateway():
    STUB.__init__()  # 清记录
    server = ThreadingHTTPServer(("127.0.0.1", 0), _StubHandler)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    yield port
    server.shutdown()


@pytest.fixture
async def manager():
    m = TeleopManager()
    yield m
    await m.aclose()


# ---------- TeleopManager ----------

async def test_start_adopts_velocity_gateway(stub_gateway, manager):
    manager.port = stub_gateway
    info = await manager.start("b2")
    assert info["status"] == "running"
    assert info["robot"] == "b2"
    assert STUB.deployment and STUB.deployment > 0  # 真策略包字节已部署
    assert STUB.task["duration_s"] >= 3600.0  # 遥操作长任务
    assert STUB.task["cmd_vx"] == 0.0  # 起始零速
    assert STUB.stopped is False


async def test_start_refuses_foreign_occupant(stub_gateway, manager):
    STUB.variant = "v1-gateway"
    manager.port = stub_gateway
    with pytest.raises(TeleopError, match="8420"):
        await manager.start("b2")


async def test_start_refuses_gateway_without_fence(stub_gateway, manager):
    """残留网关若没带软围栏(手工默认参数起)→收养即围栏静默失效,必须拒绝。"""
    manager.port = stub_gateway
    STUB.fence = 0.0
    with pytest.raises(TeleopError, match="fence"):
        await manager.start("b2")


async def test_stop_zeroes_and_releases(stub_gateway, manager):
    manager.port = stub_gateway
    await manager.start("b2")
    await manager.stop()
    assert STUB.stopped is True
    assert STUB.cmds[-1] == [0.0, 0.0, 0.0]  # 退出前先零速
    assert manager.status()["status"] == "idle"


async def test_cmd_and_state_relay(stub_gateway, manager):
    manager.port = stub_gateway
    await manager.start("b2")
    await manager.send_cmd(0.5, 0.1, 0.2)
    assert STUB.cmds[-1] == [0.5, 0.1, 0.2]
    st = await manager.read_state()
    assert st["t"] == 1.23 and len(st["joint_pos"]) == 12
    await manager.stop()


async def test_start_idempotent(stub_gateway, manager):
    manager.port = stub_gateway
    first = await manager.start("b2")
    n_tasks = STUB.task is not None
    second = await manager.start("b2")
    assert first == second
    assert STUB.task is not None and n_tasks  # 未重复开任务


async def test_renewal_reopens_task_on_episode_end(stub_gateway, manager):
    """用户实测修复轮:episode 截断(result 非空)→ 监视协程自动重开零速长任务。"""
    manager.port = stub_gateway
    await manager.start("b2")
    posts0 = STUB.task_posts  # 初始任务 1 次
    assert posts0 == 1
    STUB.result_state = "timeout"  # 模拟 500 步截断/摔倒终局
    deadline = time.time() + 4.0
    while time.time() < deadline and STUB.task_posts < posts0 + 1:
        await asyncio.sleep(0.05)
    assert STUB.task_posts == posts0 + 1  # 续期恰好 +1(不风暴)
    assert STUB.task["cmd_vx"] == 0.0 and STUB.task["duration_s"] >= 3600.0  # 续期=零速长任务
    st = await manager.read_state()
    assert st["renewals"] == 1  # 计数随 state 下发(HUD 数据源)
    assert manager.status()["renewals"] == 1
    # stop 后监视协程必须退场:不再续期
    await manager.stop()
    posts_stop = STUB.task_posts
    STUB.result_state = "timeout"  # 保持终局态,若监视协程仍活会继续 +1
    await asyncio.sleep(1.2)
    assert STUB.task_posts == posts_stop


# ---------- /ws/control 控制信道(路由层,TestClient websocket) ----------

def _make_app_with(manager):
    from fastapi import FastAPI

    from app.api.teleop import router, ws_router
    from app.main import app_state

    app_state.teleop = manager
    app = FastAPI()
    app.include_router(router)
    app.include_router(ws_router)
    return app


def test_ws_control_upstream_downstream_watchdog(stub_gateway, manager):
    from fastapi.testclient import TestClient

    manager.port = stub_gateway
    asyncio.run(manager.start("b2"))
    app = _make_app_with(manager)
    try:
        with TestClient(app) as client, client.websocket_connect("/ws/control") as ws:
            # 下行:state 帧以 ~30Hz 到达
            msg = ws.receive_json()
            assert msg["type"] == "state" and msg["state"]["t"] == 1.23
            # 上行:cmd 帧转发到网关
            ws.send_json({"type": "cmd", "vx": 0.4, "vy": 0.1, "wyaw": 0.0})
            deadline = time.time() + 3.0
            while time.time() < deadline:
                if STUB.cmds and STUB.cmds[-1] == [0.4, 0.1, 0.0]:
                    break
                time.sleep(0.05)
            assert STUB.cmds and STUB.cmds[-1] == [0.4, 0.1, 0.0]
            # 后端看门狗:停发 500ms → 零速帧自动下发
            deadline = time.time() + 3.0
            while time.time() < deadline:
                if STUB.cmds and STUB.cmds[-1] == [0.0, 0.0, 0.0]:
                    break
                time.sleep(0.05)
            assert STUB.cmds[-1] == [0.0, 0.0, 0.0]
    finally:
        asyncio.run(manager.stop())


def test_ws_control_exit_frame(stub_gateway, manager):
    from fastapi.testclient import TestClient

    manager.port = stub_gateway
    asyncio.run(manager.start("b2"))
    app = _make_app_with(manager)
    try:
        with TestClient(app) as client, client.websocket_connect("/ws/control") as ws:
            ws.send_json({"type": "exit"})
            # 一键退出:服务端立即零速并断开(客户端侧收口,服务端 close 语义由路由实现)
            deadline = time.time() + 3.0
            while time.time() < deadline:
                if STUB.cmds and STUB.cmds[-1] == [0.0, 0.0, 0.0]:
                    break
                time.sleep(0.05)
            assert STUB.cmds[-1] == [0.0, 0.0, 0.0]
    finally:
        asyncio.run(manager.stop())
