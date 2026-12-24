"""票 123 无人机侧真下发模块（对称狗端 `policy_downlink.py`，显式化「下发物」通路）。

通路口径（票 100 契约 + 票 123 边界修正 2026-10-24）：Mock 网关以下全链真功能——
- 本模块负责平台后端 --HTTP/1.1--> Mock 伴飞机网关（127.0.0.1:8422，
  `code/m2a/gateway_drone_mock.py`）的真字节下发段：POST /api/v1/mission/upload
  （`.waypoints` 文本 / `flight_plan.json` 原始字节）→ GET /api/v1/mission/loaded
  （sha256 回读对账）。网关落盘 `assets/waypoints/mock_gateway/`（重启回读）。
- 网关不在线自动拉起（`GatewaySupervisor`，收养/拉起/拒绝异占用思路同
  `TeleopManager._adopt_or_spawn`）；平台退出时随 lifespan 收割子进程，残留网关
  靠收养路径复用（磁盘态可回读，无会话语义）。
- 真机 mission upload（MAVSDK `run_mission.py`）/ OFFBOARD 流（`m2b/mavsdk_io.py`）
  为硬件项不做；本网关 = 伴飞机载体仿真替身，狗端 npz 语义不进此通路。
"""
import asyncio
import time
from pathlib import Path

import httpx

from app.core import host
from app.core.config import get_settings

GATEWAY_PORT = 8422
GATEWAY_VARIANT = "platform-drone-mock"
KINDS = ("waypoints", "flight_plan")


class DownlinkError(RuntimeError):
    """下发通路失败（网关不可达/拉起失败/upload 拒绝/sha256 对账不齐）。"""


async def upload_mission(client: httpx.AsyncClient, base_url: str, name: str,
                         kind: str, data: bytes) -> dict:
    """真字节 upload → loaded 回读 sha256 对账；任一环不齐抛 DownlinkError。

    返回网关 upload ack + `{reconciled: True, loaded_at}`（对账证据，随 deploys 记录留痕）。
    """
    if kind not in KINDS:
        raise DownlinkError(f"未知 kind: {kind!r}（waypoints|flight_plan）")
    resp = await client.post(f"{base_url}/api/v1/mission/upload",
                             params={"name": name, "kind": kind}, content=data)
    if resp.status_code != 200:
        raise DownlinkError(f"网关 upload 拒绝({resp.status_code}): {resp.text[:200]}")
    ack = resp.json()
    resp = await client.get(f"{base_url}/api/v1/mission/loaded", params={"kind": kind})
    if resp.status_code != 200:
        raise DownlinkError(f"网关 loaded 回读失败({resp.status_code})")
    entry = next((e for e in resp.json().get("loaded", [])
                  if e.get("name") == ack.get("name") and e.get("kind") == kind), None)
    if entry is None:
        raise DownlinkError(f"loaded 回读未找到本次装载 {kind}/{name}（对账失败）")
    if entry.get("sha256") != ack.get("sha256"):
        raise DownlinkError(
            f"sha256 对账失败: upload={ack.get('sha256')} loaded={entry.get('sha256')}")
    return {**ack, "reconciled": True, "loaded_at": entry.get("at")}


class GatewaySupervisor:
    """8422 Mock 伴飞机网关看护：在线（variant 合）即收养；离线拉起子进程；
    被其他进程/网关占用 → DownlinkError（端口即资源，与遥操作 8420 同纪律）。"""

    def __init__(self, port: int = GATEWAY_PORT):
        self.port = port
        self._proc: asyncio.subprocess.Process | None = None
        self._lock = asyncio.Lock()
        self.client = httpx.AsyncClient(
            timeout=3.0,
            # 禁 keep-alive：连接不跨事件循环复用（测试与 TestClient 循环交替使用）
            limits=httpx.Limits(max_keepalive_connections=0))

    @property
    def base_url(self) -> str:
        return f"http://127.0.0.1:{self.port}"

    async def _health(self) -> dict | None:
        try:
            return (await self.client.get(f"{self.base_url}/health")).json()
        except Exception:
            return None

    async def ensure_online(self) -> dict:
        """确保网关在线并返回 health（忙锁内二次探测，防并发请求双拉）。"""
        async with self._lock:
            health = await self._health()
            if health and health.get("variant") == GATEWAY_VARIANT:
                return health
            if health:
                raise DownlinkError(
                    f"{self.port} 已被其他网关占用(variant={health.get('variant')})——伴飞机网关与设备网关互斥")
            return await self._spawn()

    async def _spawn(self) -> dict:
        root = Path(get_settings().project_root_win)
        py = host.venv_python(root / "code" / ".venv")
        script = root / "code" / "m2a" / "gateway_drone_mock.py"
        if not py.is_file() or not script.is_file():
            raise DownlinkError(f"网关拉起失败：解释器/脚本缺失({py}, {script})")
        self._proc = await asyncio.create_subprocess_exec(
            str(py), str(script), str(self.port),
            cwd=str(script.parent), stdout=asyncio.subprocess.DEVNULL,
            stderr=asyncio.subprocess.DEVNULL)
        deadline = time.time() + 20.0
        while time.time() < deadline:
            health = await self._health()
            if health and health.get("variant") == GATEWAY_VARIANT:
                return health
            if self._proc.returncode is not None:
                raise DownlinkError(f"伴飞机网关进程退出(code={self._proc.returncode})")
            await asyncio.sleep(0.2)
        raise DownlinkError("伴飞机网关健康检查超时(20s)")

    async def aclose(self) -> None:
        if self._proc is not None:
            try:
                self._proc.terminate()
                await asyncio.wait_for(self._proc.wait(), timeout=5.0)
            except (ProcessLookupError, asyncio.TimeoutError):
                if self._proc.returncode is None:
                    self._proc.kill()
                    await self._proc.wait()
            self._proc = None
        await self.client.aclose()


_supervisor: GatewaySupervisor | None = None


def get_supervisor() -> GatewaySupervisor:
    global _supervisor
    if _supervisor is None:
        _supervisor = GatewaySupervisor()
    return _supervisor


async def close_supervisor() -> None:
    """lifespan 收口：收割本进程拉起的网关子进程（残留网关走收养路径，无害）。"""
    global _supervisor
    if _supervisor is not None:
        await _supervisor.aclose()
        _supervisor = None


async def deploy_mission_bytes(name: str, kind: str, data: bytes) -> dict:
    """端点入口：网关在线（离线自动拉起）→ upload → sha256 对账 → ack。"""
    sup = get_supervisor()
    health = await sup.ensure_online()
    ack = await upload_mission(sup.client, sup.base_url, name, kind, data)
    return {**ack, "gateway_port": sup.port, "gateway_variant": health.get("variant")}
