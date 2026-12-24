"""票94 无人机遥操作 · DroneSession + 机型分发测试(stub:假 WSL 链+进程内真 TCP 假桥)。

SITL 真机 e2e(起降/接管/退出/断连零速)按 grilling 拍板由用户在场时跑(挂账);
此处钉住:裸链派生参数(SITL 互斥/场景/围栏)/TCP 协议搬运/NED→ENU 换轴/
MANUAL 应答/TeleopManager 单活动会话互斥与 vz/mode 帧路由。
"""
import asyncio
import json
import time
from pathlib import Path

import pytest

from app.runners.wsl import WslError
from app.services.drone_session import DroneSession, fence_env, fence_from_meta
from app.services.teleop import TeleopError, TeleopManager


# ---------- 假桥(进程内 TCP,协议与 mavsdk_io ManualLink 对齐) ----------

class FakeBridge:
    def __init__(self):
        self.cmds = []
        self.mode_reqs = []
        self.fsm = "ENGAGED"
        self.server = None
        self.port = None

    async def start(self):
        self.server = await asyncio.start_server(self._on_client, "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]

    async def stop(self):
        self.server.close()
        await self.server.wait_closed()

    async def _on_client(self, reader, writer):
        writer.write((json.dumps({"type": "state", "t": time.time(), "fsm": self.fsm,
                                  "ned": [1.0, 2.0, -5.0], "vel": [0.1, 0.2, 0.0],
                                  "q": [1, 0, 0, 0], "manual_cmd": [0, 0, 0, 0],
                                  "watchdog_zeroed": False, "fence_hit": False,
                                  "fence": 30.0}) + "\n").encode())
        await writer.drain()
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                pkt = json.loads(line)
                if pkt.get("type") == "cmd":
                    self.cmds.append(pkt)
                elif pkt.get("type") == "mode":
                    self.mode_reqs.append(pkt["mode"])
                    self.fsm = "MANUAL" if pkt["mode"] == "manual" else "ENGAGED"
                    ack = {"type": "mode", "ok": True, "reason": None}
                    writer.write((json.dumps(ack) + "\n").encode())
                    await writer.drain()
        except Exception:
            pass
        writer.close()


class FakeChain:
    def __init__(self):
        self.terminated = False
        self.script_cmd = None

    def alive(self):
        return not self.terminated

    async def terminate(self, log):
        self.terminated = True


@pytest.fixture
async def bridge():
    b = FakeBridge()
    await b.start()
    yield b
    await b.stop()


def make_session(bridge, precheck=None):
    def factory(script_cmd, sink):
        chain = FakeChain()
        chain.script_cmd = script_cmd
        sink(f"[fake-chain] {script_cmd}")
        return chain
    async def ok_precheck():
        pass
    return DroneSession(port=bridge.port, chain_factory=factory,
                        precheck=precheck or ok_precheck)


# ---------- DroneSession ----------

async def test_start_relay_and_stop(bridge):
    d = make_session(bridge)
    st = await d.start("kannonzaki")
    assert st["status"] == "running" and st["robot"] == "x500"
    assert st["scene"] == "kannonzaki" and st["fence"] > 0
    # 状态换轴:NED(1,2,-5) → ENU(e,n,u)=(2,1,5);world = spawn_enu + ENU(ned)
    s = await d.read_state()
    assert s is not None and abs(s["x"] - (s["spawn_enu"][0] + 2.0)) < 0.01
    assert abs(s["y"] - (s["spawn_enu"][1] + 1.0)) < 0.01
    assert len(s["quat"]) == 4 and s["fsm"] == "ENGAGED"
    # 指令搬运:vz 顺序(vx,vy,vz,wyaw)
    await d.send_cmd(0.5, -0.2, 0.8, 0.1)
    await asyncio.sleep(0.1)
    assert bridge.cmds[-1] == {"type": "cmd", "vx": 0.5, "vy": -0.2, "vz": 0.8, "wyaw": 0.1}
    # MANUAL 接管应答(桥 ack 透传)
    ack = await d.set_manual(True)
    assert ack["ok"] is True and bridge.mode_reqs == ["manual"]
    # stop:假链被终止
    await d.stop()
    assert d.status()["status"] == "idle"
    d2 = d  # chain 在 factory 内,terminate 经 _teardown_chain;验证 via log/外部可观测
    assert d2._started_at is None


async def test_start_refuses_when_sitl_busy(bridge):
    async def busy():
        raise WslError("SITL 预检失败:检测到残留进程 px4(与 M2b/M3 任务互斥)")
    d = make_session(bridge, precheck=busy)
    with pytest.raises(WslError):
        await d.start("kannonzaki")


async def test_chain_script_carries_env(bridge):
    got = {}

    def factory(script_cmd, sink):
        got["cmd"] = script_cmd
        return FakeChain()

    d = DroneSession(port=bridge.port, chain_factory=factory, precheck=lambda: asyncio.sleep(0))
    await d.start("kannonzaki")
    cmd = got["cmd"]
    assert "M2B_SCENE=kannonzaki" in cmd and "M2B_MANUAL_PORT=" in cmd
    assert "M2B_FENCE=" in cmd and "M2B_SPAWN=" in cmd and "teleop_flight.sh" in cmd
    # 票91:围栏=矩形 4 值格式(n_min,n_max,e_min,e_max,spawn 相对)
    fence_val = cmd.split("M2B_FENCE=")[1].split(" ")[0]
    assert len(fence_val.split(",")) == 4
    await d.stop()


def test_flight_script_fence_equals_form():
    """409 修复轮回归:kannonzaki 矩形值以负号开头(-125.9,...),argparse 把
    `--fence "-125.9,..."` 当选项=「expected one argument」桥秒退(mavsdk_io rc=2),
    链尾死→无 14740→240s 超时 409。脚本必须用 `--fence=` 等号形式(对前导负号免疫)。"""
    script = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "teleop_flight.sh"
    text = script.read_text(encoding="utf-8")
    assert '--fence="${M2B_FENCE' in text, "teleop_flight.sh 必须以 --fence= 等号形式传围栏值"
    assert '--fence "${M2B_FENCE' not in text


# ---------- 票91:围栏绝对矩形口径 ----------

def test_fence_from_meta_absolute_rect():
    """bbox 内缩矩形(spawn 相对 NED),不绑 spawn/不受场地短边连坐;frame_offset 不再参与
    (旧口径系混用已修;kannonzaki 旧正方形围栏 26.4m 曾把 1 号观察点挡在界外 36m)。"""
    meta = {"bbox_local_m": {"min": [-72.94, -32.52, 0.0], "max": [72.94, 32.52, 17.88]}}
    box = fence_from_meta(meta, [56.0, -10.0, 0.2])
    assert box["e"] == [-125.9, 13.9]  # ±(72.94−3) − 56
    assert box["n"] == [-19.5, 39.5]   # ±(32.52−3) + 10
    assert fence_env(box) == "-19.5,39.5,-125.9,13.9"
    # frame_offset 混入不再影响(bbox_local_m 本就是局部 ENU)
    box3 = fence_from_meta({**meta, "frame_offset": [-99.0, -99.0, 0.0]}, [0.0, 0.0, 0.0])
    assert box3["e"] == [-69.9, 69.9]
    # 退化 bbox → ±30 方形兜底
    box2 = fence_from_meta({"bbox_local_m": {"min": [0, 0, 0], "max": [2, 2, 1]}}, [0.0, 0.0, 0.0])
    assert box2 == {"n": [-30.0, 30.0], "e": [-30.0, 30.0]}
    assert fence_from_meta(None, [0.0, 0.0, 0.0]) == {"n": [-30.0, 30.0], "e": [-30.0, 30.0]}


# ---------- TeleopManager 机型分发 ----------

class DroneStub:
    running = True

    async def start(self, scene=None):
        self.started = True
        return {"status": "running", "robot": "x500", "port": 14740, "policy": None,
                "started_at": 1.0, "renewals": 0, "pid": None, "scene": "kannonzaki",
                "fence": 30.0, "fsm": "ENGAGED"}

    def status(self):
        return {"status": "running" if self.running else "idle", "robot": "x500",
                "port": 14740, "policy": None, "started_at": 1.0, "renewals": 0,
                "pid": None, "scene": "kannonzaki", "fence": 30.0, "fsm": "MANUAL"}

    async def send_cmd(self, vx, vy, vz, wyaw):
        self.last = (vx, vy, vz, wyaw)

    async def set_manual(self, on):
        self.manual = on
        return {"ok": True, "reason": None}

    async def read_state(self):
        return {"fsm": "MANUAL", "x": 1.0}

    async def stop(self):
        self.running = False
        return self.status()

    async def aclose(self):
        pass


async def test_manager_routes_drone_and_mutex():
    m = TeleopManager()
    stub = DroneStub()
    m._drone = stub
    st = await m.start("x500")
    assert st["robot"] == "x500" and stub.started
    # 单活动会话:机在飞,狗端拒绝
    with pytest.raises(TeleopError, match="无人机"):
        await m.start("b2")
    # cmd 带 vz 路由到无人机,参数序 (vx,vy,vz,wyaw)
    await m.send_cmd(0.4, 0.0, 0.6, vz=0.9)
    assert stub.last == (0.4, 0.0, 0.9, 0.6)
    assert (await m.set_manual(True))["ok"] is True and stub.manual is True
    assert (await m.read_state())["fsm"] == "MANUAL"
    assert m.status()["robot"] == "x500"
    await m.stop()
    assert stub.running is False


async def test_manager_dog_refuses_when_drone_active():
    m = TeleopManager()
    m._drone = DroneStub()
    with pytest.raises(TeleopError, match="无人机"):
        await m.start("b2")
    await m.aclose()


def test_ws_mode_frame_forwarded(bridge):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from app.api.teleop import router, ws_router
    from app.main import app_state

    async def run():
        m = TeleopManager()
        stub = DroneStub()
        m._drone = stub
        app_state.teleop = m
        app = FastAPI()
        app.include_router(router)
        app.include_router(ws_router)
        with TestClient(app) as client:
            with client.websocket_connect("/ws/control") as ws:
                ws.send_json({"type": "mode", "on": True})
                ack = ws.receive_json()
                assert ack["type"] == "mode" and ack["ok"] is True
                ws.send_json({"type": "cmd", "vx": 0.3, "vy": 0.0, "vz": 0.5, "wyaw": 0.0})
                deadline = time.time() + 2.0
                while time.time() < deadline and not getattr(stub, "last", None):
                    await asyncio.sleep(0.05)
                assert stub.last == (0.3, 0.0, 0.5, 0.0)
        await m.aclose()
    asyncio.run(run())


# ---------- 票97:作业域显式矩形 + 高度顶 ----------

def test_fence_from_meta_operation_domain_priority():
    """票97:meta.flight.operation_domain_enu(观察点1-4 可行动空间,绝对 ENU)优先于
    bbox 内缩——旧 bbox 矩形把山体北坡/西坡全罩进围栏(用户实测「线框盖住洞口与遗址」)。"""
    meta = {"bbox_local_m": {"min": [-72.94, -32.52, 0.0], "max": [72.94, 32.52, 17.88]},
            "flight": {"operation_domain_enu": {"e": [-52.0, 71.0], "n": [-26.0, 16.0]}}}
    box = fence_from_meta(meta, [59.0, -8.0, 0.2])
    assert box["e"] == [-111.0, 12.0]  # 绝对域 − spawn(e59)
    assert box["n"] == [-18.0, 24.0]   # 绝对域 − spawn(n−8)
    # 域退化/缺 flight 段 → 回退 bbox 内缩(票91 口径不变,其他场景零改动)
    bad = {**meta, "flight": {"operation_domain_enu": {"e": [10.0, 12.0], "n": [0.0, 1.0]}}}
    box2 = fence_from_meta(bad, [56.0, -10.0, 0.2])
    assert box2["e"] == [-125.9, 13.9] and box2["n"] == [-19.5, 39.5]


def test_z_ceiling_from_meta():
    """票97:高度顶=bbox 顶+2m(kannonzaki 17.88→19.9);meta 缺失=20m 兜底。"""
    from app.services.drone_session import z_ceiling_from_meta
    assert z_ceiling_from_meta({"bbox_local_m": {"min": [0, 0, 0], "max": [72.94, 32.52, 17.88]}}) == 19.9
    assert z_ceiling_from_meta(None) == 20.0
    assert z_ceiling_from_meta({}) == 20.0


async def test_chain_script_carries_z_ceil_env(bridge):
    """票97:链路 env 必带 M2B_Z_CEIL(桥 --z-ceil 高度顶)。"""
    got = {}

    def factory(script_cmd, sink):
        got["cmd"] = script_cmd
        return FakeChain()

    d = DroneSession(port=bridge.port, chain_factory=factory, precheck=lambda: asyncio.sleep(0))
    await d.start("kannonzaki")
    assert "M2B_Z_CEIL=" in got["cmd"]
    await d.stop()
