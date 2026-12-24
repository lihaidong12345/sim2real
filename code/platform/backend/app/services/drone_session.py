"""票94 无人机端遥操作会话(裸 SITL 链宿主,grilling 拍板=TeleopManager 内部委托)。

职责:SITL 互斥预检 → 场景部署+拉起裸链(gz+px4+mavsdk_io --manual-port,无规划器)
→ TCP 127.0.0.1:<port> 行 JSON 双向信道(上行 cmd/mode 帧,下行 state 帧) → 供
/ws/control 转发;stop = mode auto(尽力) → 断信道 → WSL 三层终止 + 残留清扫。
与狗端网关完全异构:进程模型=WSL setsid 进程组(runners/wsl.py WslProcess),
无本地子进程、无 episode/续期语义;MANUAL 态语义在桥内(mavsdk_io.py 票94 注入),
本会话只做协议搬运与状态换轴(NED→ENU 世界系:world = spawn_enu + ENU(ned),票67 同式)。

互斥口径:与 M2b/M3 任务共用 SITL(gz-14540 实体资源)——启动前 precheck_sitl,
检测到 px4/gz 残留即拒绝(任务在跑或脏残留,语义同狗端 8420 端口互斥)。
"""
import asyncio
import collections
import inspect
import json
import math
import time
from pathlib import Path

from app.core.config import get_settings, win_to_wsl_path
from app.runners.scene_support import ground_spawn, load_flight_plan, validate_scene_dir
from app.runners.wsl import WslError, WslProcess, precheck_sitl

DRONE_ROBOT = "x500"
MANUAL_PORT = 14740
SCRIPT_REL = Path("code") / "platform" / "backend" / "app" / "runners" / "assets" / "teleop_flight.sh"
DEFAULT_SCENE = "kannonzaki"
CHAIN_BOOT_TIMEOUT_S = 240.0  # gz(12s)+px4+mavsdk_server 冷起,1-2min 余量
RECONNECT_BACKOFF_S = 1.0
# NED→ENU 姿态换算(ros_udp_bridge.py 同式:180° about (1,1,0)/√2)
Q_DELTA = (0.0, math.sqrt(2) / 2, math.sqrt(2) / 2, 0.0)


class DroneTeleopError(RuntimeError):
    pass


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def qnorm(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    return (w / n, x / n, y / n, z / n)


FENCE_MARGIN_M = 3.0
Z_CEIL_DEFAULT_M = 20.0


def _domain_from_meta(meta: dict) -> dict | None:
    """票97:meta 显式作业域(绝对 ENU 矩形)→ {"e":[min,max],"n":[min,max]}(ENU 米)。

    operation_domain_enu = 观察点 1-4 现实可行动空间(用户拍板口径,场景导入方维护);
    缺失/退化(任一边 <4m 或 min>=max)→ None(调用方回退 bbox 内缩)。"""
    try:
        dom = meta["flight"]["operation_domain_enu"]
        e0, e1 = float(dom["e"][0]), float(dom["e"][1])
        n0, n1 = float(dom["n"][0]), float(dom["n"][1])
        if not (e1 - e0 >= 4.0 and n1 - n0 >= 4.0):
            return None
        return {"e": [e0, e1], "n": [n0, n1]}
    except (KeyError, TypeError, IndexError, ValueError):
        return None


def z_ceiling_from_meta(meta: dict | None) -> float:
    """票97:高度顶(m,ENU z 上限)——场景 bbox 顶 +2m 余量;meta 缺失=20m 兜底。

    用户实测「上升到观察点附近后飞出地图」的 z 向无界爬升堵口;钳的是爬升,不 Touch 巡检
    常用 8-11m 航高。"""
    try:
        return round(float(meta["bbox_local_m"]["max"][2]) + 2.0, 1)
    except (KeyError, TypeError, IndexError, ValueError):
        return Z_CEIL_DEFAULT_M


def fence_from_meta(meta: dict | None, spawn: list[float]) -> dict:
    """围栏矩形(spawn 相对 NED 域,逐轴独立)。

    票97:优先 meta 显式作业域 operation_domain_enu(绝对 ENU,观察点 1-4 可行动空间,
    用户拍板口径——旧 bbox 矩形把山体北坡/西坡全罩进围栏,用户实测「线框盖住隧道洞口与
    遗址」);缺失回退票91 bbox 内缩 3m 绝对矩形。返回 {"n":[min,max],"e":[min,max]}
    (米,spawn 相对,NED 口径 north/east);meta 缺失或 bbox 退化=±30m 方形兜底。
    """
    dom = _domain_from_meta(meta) if meta else None
    if dom is not None:
        return {"n": [round(dom["n"][0] - spawn[1], 1), round(dom["n"][1] - spawn[1], 1)],
                "e": [round(dom["e"][0] - spawn[0], 1), round(dom["e"][1] - spawn[0], 1)]}
    try:
        bb = meta["bbox_local_m"]
        e0 = float(bb["min"][0]) + FENCE_MARGIN_M
        e1 = float(bb["max"][0]) - FENCE_MARGIN_M
        n0 = float(bb["min"][1]) + FENCE_MARGIN_M
        n1 = float(bb["max"][1]) - FENCE_MARGIN_M
        if e1 - e0 < 4.0 or n1 - n0 < 4.0:
            raise ValueError(f"bbox 过小:{e1 - e0:.1f}x{n1 - n0:.1f}")
        # ENU(e=x, n=y)→NED(north, east);spawn 相对(NED 原点=上电位置)
        return {"n": [round(n0 - spawn[1], 1), round(n1 - spawn[1], 1)],
                "e": [round(e0 - spawn[0], 1), round(e1 - spawn[0], 1)]}
    except Exception:
        return {"n": [-30.0, 30.0], "e": [-30.0, 30.0]}


def fence_env(box: dict) -> str:
    """围栏矩形→ M2B_FENCE env 值(n_min,n_max,e_min,e_max;mavsdk_io --fence 双格式之一)。"""
    return f"{box['n'][0]},{box['n'][1]},{box['e'][0]},{box['e'][1]}"


class DroneSession:
    def __init__(self, port: int = MANUAL_PORT, chain_factory=None, precheck=None):
        self.port = port
        self._chain = None
        self._chain_cmd: str | None = None
        self._started_at: float | None = None
        self._robot = DRONE_ROBOT
        self._scene: str | None = None
        self._fence = 0.0
        self._fence_box: dict | None = None
        self._z_ceiling = 0.0
        self._spawn: list[float] = []
        self._writer: asyncio.StreamWriter | None = None
        self._reader_task: asyncio.Task | None = None
        self._watch_task: asyncio.Task | None = None
        self._chain_dead = False
        self._latest: dict | None = None
        self._mode_ack: dict | None = None
        self._lock = asyncio.Lock()
        self.log: collections.deque[str] = collections.deque(maxlen=200)
        # 测试缝:chain_factory(script_cmd, line_sink) ->对象(alive/terminate);precheck 异步可调用
        self._chain_factory = chain_factory or self._wsl_chain
        self._precheck = precheck or precheck_sitl

    # ---- 派生与状态 ----

    async def _wsl_chain(self, script_cmd: str, line_sink):
        proc = WslProcess(script_cmd, line_sink)
        await proc.start()
        return proc

    def _log(self, line: str) -> None:
        self.log.append(line)

    @property
    def running(self) -> bool:
        if self._started_at is None:
            return False
        if self._chain is not None:
            alive = self._chain.alive()
            if not inspect.isawaitable(alive):
                return bool(alive)
            # WslProcess.alive 是协程:同步属性不可 await(票97 实勘——直接返回协程对象
            # 恒真值且刷 RuntimeWarning=链死后 status 仍「running」),以看门狗缓存为准
            return not self._chain_dead
        return True  # 测试缝注入的假链无 alive 语义时视为活

    async def _watch_chain(self) -> None:
        """票97:裸链存活看门狗——异步 alive() 协程的轮询落点,链死即落缓存+日志。"""
        while True:
            try:
                alive = self._chain.alive() if self._chain is not None else False
                if inspect.isawaitable(alive):
                    alive = await alive
            except Exception:
                alive = False
            if not alive:
                self._chain_dead = True
                self._log("[session] 裸链进程已退出(存活看门狗)")
                return
            await asyncio.sleep(2.0)

    def status(self) -> dict:
        fsm = None
        if self._latest:
            fsm = self._latest.get("fsm")
        return {
            "status": "running" if self.running else "idle",
            "robot": self._robot if self._started_at is not None else None,
            "port": self.port,
            "policy": "manual/VelocityNedYaw",
            "started_at": self._started_at,
            "renewals": 0,
            "pid": None,
            "scene": self._scene,
            "fence": self._fence,
            "fsm": fsm,
        }

    # ---- 信道 ----

    async def send_cmd(self, vx: float, vy: float, vz: float, wyaw: float) -> None:
        await self._send({"type": "cmd", "vx": vx, "vy": vy, "vz": vz, "wyaw": wyaw})

    async def set_manual(self, on: bool) -> dict:
        self._mode_ack = None
        await self._send({"type": "mode", "mode": "manual" if on else "auto"})
        deadline = time.time() + 2.0
        while time.time() < deadline and self._mode_ack is None:
            await asyncio.sleep(0.05)
        return self._mode_ack or {"type": "mode", "ok": False, "reason": "桥接无应答"}

    async def _send(self, pkt: dict) -> None:
        w = self._writer
        if w is None:
            return
        try:
            w.write((json.dumps(pkt) + "\n").encode())
            await w.drain()
        except Exception:
            self._writer = None  # 写炸即断:读循环自会走重连/自愈

    async def read_state(self) -> dict | None:
        st = self._latest
        if not st or not self.running:
            return None
        ned = st.get("ned") or (0.0, 0.0, 0.0)
        vel = st.get("vel") or (0.0, 0.0, 0.0)
        q_ned = st.get("q") or (1.0, 0.0, 0.0, 0.0)
        q_enu = qnorm(qmul(Q_DELTA, tuple(q_ned)))
        e, n, u = float(ned[1]), float(ned[0]), -float(ned[2])
        s = self._spawn or [0.0, 0.0, 0.0]
        return {
            "t": st.get("t", 0.0),
            "x": round(s[0] + e, 3), "y": round(s[1] + n, 3), "z": round(s[2] + u, 3),
            "vx": round(float(vel[1]), 3), "vy": round(float(vel[0]), 3), "vz": round(-float(vel[2]), 3),
            "quat": [round(float(v), 4) for v in q_enu],
            "base_z": round(s[2] + u, 3),
            "fsm": st.get("fsm"),
            "cmd_vx": (st.get("manual_cmd") or [0])[0], "cmd_vy": (st.get("manual_cmd") or [0])[1],
            "cmd_vz": (st.get("manual_cmd") or [0])[2], "cmd_wyaw": (st.get("manual_cmd") or [0])[3],
            "watchdog_zeroed": bool(st.get("watchdog_zeroed")),
            "armed": bool(st.get("armed")),  # 修复轮三:桥帧 armed 透传(修复轮二漏了这跳,HUD 恒显未解锁)
            "fence": self._fence, "fence_hit": bool(st.get("fence_hit")),
            "fence_hit_axes": [bool(v) for v in (st.get("fence_hit_axes") or [False] * 4)],
            "z_ceiling": self._z_ceiling, "z_ceiling_hit": bool(st.get("z_ceiling_hit")),
            "fence_box": self._fence_box,
            "robot": self._robot, "scene": self._scene,
            "spawn_enu": [round(float(v), 2) for v in self._spawn],
        }

    # ---- 生命周期 ----

    async def start(self, scene: str = DEFAULT_SCENE) -> dict:
        async with self._lock:
            if self.running:
                return self.status()
            s = get_settings()
            root = Path(s.project_root_win)
            scene_dir = validate_scene_dir(scene, root)
            plan = load_flight_plan(scene_dir / "flight_plan.json")
            spawn = ground_spawn(plan)
            try:
                meta = json.loads((scene_dir / "meta.json").read_text(encoding="utf-8"))
            except Exception:
                meta = None
            fbox = fence_from_meta(meta, spawn)
            await self._precheck()  # SITL 残留/任务在飞 → 拒绝(与 M2b/M3 互斥)

            script = root / SCRIPT_REL
            env = (f"M2B_SCENE={scene} M2B_SCENE_SRC={win_to_wsl_path(str(scene_dir))} "
                   f"M2B_SPAWN={','.join(str(round(v, 2)) for v in spawn)} "
                   f"M2B_FENCE={fence_env(fbox)} M2B_Z_CEIL={z_ceiling_from_meta(meta)} "
                   f"M2B_MANUAL_PORT={self.port}")
            script_cmd = f"{env} bash {win_to_wsl_path(str(script))}"
            self._latest = None
            self._mode_ack = None
            self._scene = scene
            self._spawn = [float(v) for v in spawn]
            # 显示口径 fence=矩形最大半宽(HUD 方框示意);fence_box=精确矩形(前端画矩形用)
            self._fence = round(max(abs(v) for v in fbox["n"] + fbox["e"]), 1)
            self._fence_box = fbox
            self._z_ceiling = z_ceiling_from_meta(meta)
            self._log(f"[session] 派生裸链: {script_cmd}")
            self._chain = None
            self._chain_cmd = script_cmd
            chain = self._chain_factory(script_cmd, self._log)
            if inspect.isawaitable(chain):
                chain = await chain  # 测试缝允许同步工厂;生产=WslProcess 异步派生
            self._chain = chain
            self._chain_dead = False
            self._watch_task = asyncio.create_task(self._watch_chain())
            try:
                await self._connect_bridge()
            except Exception:
                await self._teardown_chain()
                raise
            self._started_at = time.time()
            self._log("[session] 链路就绪(mavsdk_io 信道已通)")
            return self.status()

    async def _connect_bridge(self) -> None:
        deadline = time.time() + CHAIN_BOOT_TIMEOUT_S
        while True:
            alive = self._chain.alive() if self._chain is not None else False
            if inspect.isawaitable(alive):
                alive = await alive
            if not alive:
                raise DroneTeleopError(f"裸链进程提前退出(日志尾: {' | '.join(list(self.log)[-3:])})")
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection("127.0.0.1", self.port), 3.0)
                line = await asyncio.wait_for(reader.readline(), 60.0)
                if line:
                    self._latest = json.loads(line)
                self._writer = writer
                self._reader_task = asyncio.create_task(self._read_loop(reader))
                return
            except FileNotFoundError:
                pass  # 桥未监听:冷起中,继续等
            except (ConnectionRefusedError, OSError, asyncio.TimeoutError, json.JSONDecodeError):
                pass
            if time.time() > deadline:
                tail = " | ".join(list(self.log)[-4:]) or "(无日志输出)"
                raise DroneTeleopError(
                    f"SITL 链路 {CHAIN_BOOT_TIMEOUT_S:.0f}s 内未就绪(gz/px4/mavsdk 冷起慢或失败)"
                    f"——链路日志尾: {tail[:300]}")
            await asyncio.sleep(RECONNECT_BACKOFF_S)

    async def _read_loop(self, reader: asyncio.StreamReader) -> None:
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                try:
                    pkt = json.loads(line)
                except json.JSONDecodeError:
                    continue
                if pkt.get("type") == "mode":
                    self._mode_ack = pkt  # MANUAL 切换应答(set_manual 等它)
                else:
                    self._latest = pkt
        except Exception:
            pass
        # 信道断:桥进程死(随链自愈)或 WSL 侧异常——标记降级,status 显链死
        self._writer = None
        self._log("[session] 桥接信道断开")

    async def stop(self) -> dict:
        async with self._lock:
            if self._started_at is None:
                return self.status()
            try:
                await asyncio.wait_for(self._send({"type": "mode", "mode": "auto"}), 1.0)
            except Exception:
                pass
            await self._teardown_chain()
            self._started_at = None
            self._scene = None
            self._latest = None
            return self.status()

    async def _teardown_chain(self) -> None:
        if self._watch_task is not None:
            self._watch_task.cancel()
            try:
                await self._watch_task
            except (asyncio.CancelledError, Exception):
                pass
            self._watch_task = None
        if self._writer is not None:
            try:
                self._writer.close()
            except Exception:
                pass
            self._writer = None
        if self._reader_task is not None:
            self._reader_task.cancel()
            try:
                await self._reader_task
            except (asyncio.CancelledError, Exception):
                pass
            self._reader_task = None
        if self._chain is not None:
            try:
                await self._chain.terminate(self._log)
            except Exception as e:  # noqa: BLE001
                self._log(f"[session] 终止异常: {e!r}")
            self._chain = None
            # 兜底清扫:PX4/gz 残留即下次预检拒绝(脚本 trap 失效时)
            try:
                from app.runners.wsl import _capture
                await _capture(
                    "pkill -9 -f 'bin/px[4]' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; "
                    "pkill -9 -f mavsdk_serve[r] 2>/dev/null; pkill -9 -f mavsdk_io.p[y] 2>/dev/null; true",
                    timeout=20)
            except Exception:
                pass

    async def aclose(self) -> None:
        await self.stop()
