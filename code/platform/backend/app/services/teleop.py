"""票89 狗端遥操作会话管理器。

职责:拉起/收养 gateway_velocity 子进程(平台自持副本,票22 产物+票89 补丁)→部署
m4_vel_{robot}_v1 三维指令策略(票119:经 services/policy_downlink.py 三件套下发,
npz+manifest+runtime)→开长任务(起始零速)→供 /ws/control 控制信道转发指令
与轮询状态;stop = 零速 → 任务停 → 杀进程(端口即资源,进程走端口净)。

互斥口径:遥操作与 m4 训练/采集共用设备侧 8420 网关端口——启动前端口探测,已有
platform-velocity 网关则收养(部署+开任务),被其他进程占用则拒绝;留着 m4_collect
自会撞端口失败,双保险。fence=4.0m 软围栏、cmd 看门狗 0.5s 在网关侧拉起参数钉死
(双层兜底的里层,黑盒测试 test_teleop_gateway.py 覆盖)。

任务自动续期(2026-10-02 用户实测修复轮):评测环境 episode 有 500 步(10s)硬截断,
摔倒也会提前终止——任务线程结束即 STATE 冻结、指令失效。监视协程每 0.5s 探测
result 非空则自动重开零速长任务(renewals 计数随 state 下发,前端 HUD 提示),
位姿回原点=新 episode 语义;用户持杆时 50ms keepalive 立即重新激活看门狗,近似无感。

票94 机型分支(grilling 拍板=扩分支内委托):robot=b2/go2 走本地网关子进程(原路径);
robot=x500 委托 DroneSession(裸 SITL 链,WSL 进程组+TCP 信道,见 services/drone_session.py)。
单活动会话语义:狗/机不并存,异机型 start 显式拒绝(先退出当前会话);send_cmd/read_state/
stop/set_manual 按活动机型分发,WS 层零感知。

票123 会话接线(策略中心 active 下发优先):会话启动先读 active_deploy.json 机型指针——
有 active 版本(策略中心真下发记账)则装载该包并以 `strategy/<名>` 部署名对账,网关已装载
同名同字节(policy+policy_sha256 双证)则跳过 re-deploy,缺载/异版才发(热切换下一控制步
生效);无 active / active 包缺失损坏 → 缺省回约定名 m4_vel_{robot}_v1(原路径)。
模块级 ensure_dog_gateway 供策略中心真下发前置:8420 在线即收养,离线按遥操作同参数拉起
(fence/看门狗/单任务上限,后续会话收养可过 fence 校验)。
"""
import asyncio
import hashlib
import time
from pathlib import Path

import httpx

from app.core import host
from app.core.config import get_settings
from app.services.drone_session import DRONE_ROBOT, DroneSession, DroneTeleopError
from app.services.policy_deploy import read_active_deploy
from app.services.policy_downlink import PolicyPkgError, deploy_policy_pkg, load_policy_pkg

PKG_REL = Path("code") / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
VENV_REL = Path("code") / ".venv"
GATEWAY_PORT = 8420
FENCE_M = 4.0  # 与前端 DogTeleopView.vue buildFenceBox 黄框同源(票89 双源收敛:改动两端同步)
CMD_TIMEOUT_S = 0.5
TASK_DURATION_S = 3600.0
RENEWAL_POLL_S = 0.5
POLICY_NAME = "m4_vel_{robot}_v1"
ZERO_CMD = {"vx": 0.0, "vy": 0.0, "wyaw": 0.0}
DOG_ROBOTS = ("b2", "go2")


class TeleopError(RuntimeError):
    pass


class TeleopManager:
    def __init__(self, port: int = GATEWAY_PORT):
        self.port = port
        self._proc = None
        self._robot: str | None = None
        self._policy: str | None = None
        self._started_at: float | None = None
        self._renewals = 0
        self._monitor: asyncio.Task | None = None
        self._client = httpx.AsyncClient(
            timeout=3.0,
            # 禁 keep-alive:连接不跨事件循环复用(测试 asyncio.run 与 TestClient 循环交替使用)
            limits=httpx.Limits(max_keepalive_connections=0))
        self._lock = asyncio.Lock()
        self._drone: DroneSession | None = None  # 票94:x500 会话委托(懒建)

    # ---- 机型分发(票94) ----

    def _drone_sess(self) -> DroneSession:
        if self._drone is None:
            self._drone = DroneSession()
        return self._drone

    def _active(self) -> str | None:
        if self._drone is not None and self._drone.running:
            return "drone"
        if self._started_at is not None:
            return "dog"
        return None

    # ---- 状态 ----

    @property
    def running(self) -> bool:
        # asyncio.subprocess.Process 无 .poll()(同步 API),用 returncode 判活
        return self._proc is not None and self._proc.returncode is None

    def status(self) -> dict:
        # 票94:活动会话为无人机时状态由 DroneSession 给出(含 scene/fence/fsm)
        if self._active() == "drone":
            return self._drone_sess().status()
        # 自愈:进程已死则清会话态(否则 status 假活 + start() 幂等分支挡住重启)
        if self._started_at is not None and self._proc is not None and self._proc.returncode is not None:
            self._started_at = None
            self._robot = None
            self._policy = None
            self._renewals = 0
        return {
            "status": "running" if (self.running or self._started_at is not None) else "idle",
            "robot": self._robot,
            "port": self.port,
            "policy": self._policy,
            "started_at": self._started_at,
            "renewals": self._renewals,
            "pid": self._proc.pid if self.running else None,
        }

    # ---- 网关 HTTP ----

    async def _gw(self, method: str, path: str, json_body: dict | None = None,
                  content: bytes | None = None) -> dict:
        resp = await self._client.request(method, f"http://127.0.0.1:{self.port}{path}",
                                          json=json_body, content=content)
        resp.raise_for_status()
        return resp.json()

    async def _policy_loaded(self, deploy_name: str, pkg_obj) -> bool:
        """票123:网关已装载同名同字节策略(需 /api/v1/state 的 policy+policy_sha256 双证;
        旧网关无 sha 回执/状态不可达=不跳过,照常 re-deploy,行为不变)。"""
        try:
            state = await self._gw("GET", "/api/v1/state")
        except Exception:
            return False
        return (state.get("policy") == deploy_name
                and state.get("policy_sha256") == hashlib.sha256(pkg_obj.npz_bytes).hexdigest())

    async def send_cmd(self, vx: float, vy: float, wyaw: float, vz: float = 0.0) -> None:
        # 票94:无人机指令带 vz(机体系升降);狗端忽略 vz(适配域无该轴)
        if self._active() == "drone":
            await self._drone_sess().send_cmd(vx, vy, vz, wyaw)
            return
        await self._gw("POST", "/api/v1/cmd", {"vx": vx, "vy": vy, "wyaw": wyaw})

    async def set_manual(self, on: bool) -> dict:
        """票94:MANUAL 接管/交还(仅无人机;狗端恒应答 ok)。"""
        if self._active() == "drone":
            return await self._drone_sess().set_manual(on)
        return {"type": "mode", "ok": True, "reason": None if not on else "狗端无 MANUAL 态(恒速度指令)"}

    async def gait_estop(self) -> dict:
        """票 124 刀 2:狗端步态 FSM e_stop(即时清指令;恢复需显式 resume)。"""
        if self._active() == "drone":
            return {"ok": False, "reason": "无人机端无步态 FSM"}
        await self._gw("POST", "/api/v1/estop", {})
        return {"ok": True}

    async def gait_resume(self) -> dict:
        """票 124 刀 2:e_stop → stand(显式恢复)。"""
        if self._active() == "drone":
            return {"ok": False, "reason": "无人机端无步态 FSM"}
        await self._gw("POST", "/api/v1/resume", {})
        return {"ok": True}

    async def read_state(self) -> dict | None:
        if self._active() == "drone":
            return await self._drone_sess().read_state()
        try:
            state = await self._gw("GET", "/api/v1/state")
        except Exception:
            return None
        state["renewals"] = self._renewals  # 平台侧续期计数随 state 下发(HUD 提示数据源)
        return state

    # ---- 会话生命周期 ----

    async def start(self, robot: str = "b2") -> dict:
        # 票94:机型分支——x500 委托 DroneSession;异机型会话互斥(单活动会话)
        if robot == DRONE_ROBOT:
            async with self._lock:
                active = self._active()
                if active == "dog":
                    raise TeleopError("狗端遥操作会话运行中——先退出再进入无人机端")
                return await self._drone_sess().start()
        if robot not in DOG_ROBOTS:
            raise TeleopError(f"机型不支持: {robot}(b2/go2/x500)")
        async with self._lock:
            active = self._active()
            if active == "drone":
                raise TeleopError("无人机遥操作会话运行中——先退出再进入狗端")
            # 幂等:会话活着才返回(收养会话 _proc=None 亦算活);进程死落重启路径(status() 自愈亦可清)
            alive = self._started_at is not None and (self._proc is None or self._proc.returncode is None)
            if alive:
                self._ensure_monitor()
                return self.status()
            policy = POLICY_NAME.format(robot=robot)
            deploy_name = f"teleop/{policy}"
            s = get_settings()
            root = Path(s.project_root_win)
            pkg = root / PKG_REL
            # 票123：会话接线——策略中心 active 下发优先；无 active / active 包缺失损坏 →
            # 缺省回约定名 m4_vel_{robot}_v1（原路径，报错口径不变）
            pkg_obj = None
            active = read_active_deploy(robot)
            if active:
                try:
                    pkg_obj = load_policy_pkg(Path(active["run_dir"]))
                    deploy_name = str(active["deploy"])
                    policy = str(active["policy"])
                except PolicyPkgError:
                    pkg_obj = None  # active 包缺失/损坏 → 回退约定名
            if pkg_obj is None:
                try:  # 票119：三件套（npz/manifest/runtime）统一下发模块装载+一致性校验
                    pkg_obj = load_policy_pkg(pkg / "runs" / policy)
                except PolicyPkgError as e:
                    raise TeleopError(str(e))

            adopted = await self._adopt_or_spawn(root, pkg, robot)
            if not adopted:
                py = host.venv_python(root / VENV_REL)
                self._proc = await asyncio.create_subprocess_exec(
                    str(py), str(pkg / "gateway_velocity.py"), str(self.port),
                    "--robot", robot, "--fence", str(FENCE_M),
                    "--cmd-timeout", str(CMD_TIMEOUT_S), "--max-task-s", str(TASK_DURATION_S),
                    cwd=str(pkg), stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
            try:
                await self._wait_health()
                # 票123：网关已装载同名同字节 → 跳过 re-deploy（缺载/异版才发，热切换下一控制步生效）
                if not await self._policy_loaded(deploy_name, pkg_obj):
                    await deploy_policy_pkg(self._client, f"http://127.0.0.1:{self.port}", pkg_obj,
                                            deploy_name=deploy_name)
                await self._gw("POST", "/api/v1/task", {
                    "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
                    "duration_s": TASK_DURATION_S, "rt_factor": 1.0})
            except Exception:
                await self._kill_proc()
                raise
            self._robot = robot
            self._policy = policy
            self._started_at = time.time()
            self._renewals = 0
            self._ensure_monitor()
            return self.status()

    # ---- 任务自动续期(用户实测修复轮:episode 10s 截断/摔倒 → 无缝重开零速长任务) ----

    def _ensure_monitor(self) -> None:
        if self._monitor is None or self._monitor.done():
            self._monitor = asyncio.create_task(self._renewal_loop())

    async def _renewal_loop(self) -> None:
        try:
            while self._started_at is not None:
                await asyncio.sleep(RENEWAL_POLL_S)
                if self._started_at is None:
                    break  # stop() 竞态出口:取消前的最后一拍不再续
                state = await self.read_state()
                if state is None:
                    continue  # 网关暂不可达:下一拍再探(进程死由 status() 自愈兜底)
                if state.get("result") is None:
                    continue
                try:  # 旧任务线程刚死的窄窗口可能撞「已有任务在执行」→ 下一拍重试
                    await self._gw("POST", "/api/v1/task", {
                        "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
                        "duration_s": TASK_DURATION_S, "rt_factor": 1.0})
                    self._renewals += 1
                except Exception:
                    pass
        except asyncio.CancelledError:
            pass

    async def _adopt_or_spawn(self, root: Path, pkg: Path, robot: str) -> bool:
        """8420 已有 platform-velocity 网关(上会话残留)→收养;被其他进程占→拒绝;空闲→False 待拉起。"""
        try:
            health = (await self._client.get(f"http://127.0.0.1:{self.port}/health")).json()
        except Exception:
            return False
        if health.get("variant") != "platform-velocity":
            raise TeleopError(
                f"8420 已被其他网关占用(variant={health.get('variant')})——与 m4 训练/采集互斥")
        if health.get("robot") and not str(health["robot"]).endswith(robot):
            raise TeleopError(f"残留网关机型不符: {health.get('robot')} ≠ {robot}")
        # fence 校验:收养网关若没带软围栏(如手工默认参数起)→ 围栏静默失效,拒绝(前端黄框按 4m 画)
        state = (await self._client.get(f"http://127.0.0.1:{self.port}/api/v1/state")).json()
        if float(state.get("fence") or 0.0) < FENCE_M:
            raise TeleopError(
                f"残留网关 fence={state.get('fence')} < {FENCE_M}(需 --fence {FENCE_M} 起动)——请先清理 8420 进程")
        return True

    async def _wait_health(self, deadline_s: float = 40.0) -> None:
        t0 = time.time()
        while time.time() - t0 < deadline_s:
            try:
                await self._gw("GET", "/health")
                return
            except Exception:
                if self._proc is not None and self._proc.returncode is not None:
                    raise TeleopError(f"网关进程退出(code={self._proc.returncode})")
                await asyncio.sleep(0.3)
        raise TeleopError("网关健康检查超时")

    async def stop(self) -> dict:
        async with self._lock:
            # 票94:活动会话为无人机 → 交还自动+拆链
            if self._active() == "drone":
                return await self._drone_sess().stop()
            if self._started_at is None:
                return self.status()
            self._started_at = None  # 先摘会话态:续期监视协程见 None 即退出,不再重开任务
            if self._monitor is not None:
                self._monitor.cancel()
                self._monitor = None
            for path, body in (("/api/v1/cmd", dict(ZERO_CMD)),
                               ("/api/v1/task/stop", None)):
                try:
                    await self._gw("POST", path, body)
                except Exception:
                    pass
            await self._kill_proc()
            self._robot = None
            self._policy = None
            self._renewals = 0
            return self.status()

    async def _kill_proc(self) -> None:
        if self._proc is None:
            return
        try:
            self._proc.terminate()
        except ProcessLookupError:
            pass
        try:
            await asyncio.wait_for(self._proc.wait(), timeout=5.0)
        except asyncio.TimeoutError:
            self._proc.kill()
            await self._proc.wait()
        self._proc = None

    async def aclose(self) -> None:
        if self._drone is not None:
            await self._drone.aclose()
        await self.stop()
        await self._client.aclose()


# ---- 票123:策略中心真下发前置——8420 设备网关看护(无会话语义,拉起后供后续会话收养) ----

_deploy_proc: asyncio.subprocess.Process | None = None


async def ensure_dog_gateway(robot: str) -> dict:
    """确保 8420 platform-velocity 网关在线并返回 /health。

    在线(机型相符)即收养——策略中心 deploy 走热切换(网关 deploy() 下一控制步生效);
    离线按遥操作同参数拉起(fence/看门狗/单任务上限,后续会话收养可过 fence 校验);
    被其他进程/异机型占用 → TeleopError(与 m4 训练/采集互斥,同 _adopt_or_spawn 纪律)。
    进程句柄登记在模块级 _deploy_proc,lifespan 收口收割(close_deploy_gateway)。
    """
    global _deploy_proc
    url = f"http://127.0.0.1:{GATEWAY_PORT}"
    async with httpx.AsyncClient(timeout=2.0,
                                 limits=httpx.Limits(max_keepalive_connections=0)) as client:
        try:
            health = (await client.get(f"{url}/health")).json()
        except Exception:
            health = None
        if health and health.get("variant") == "platform-velocity":
            if health.get("robot") and not str(health["robot"]).endswith(robot):
                raise TeleopError(f"8420 残留网关机型不符: {health.get('robot')} ≠ {robot}")
            return health
        if health:
            raise TeleopError(
                f"8420 已被其他网关占用(variant={health.get('variant')})——与 m4 训练/采集互斥")
        s = get_settings()
        root = Path(s.project_root_win)
        py = host.venv_python(root / VENV_REL)
        pkg = root / PKG_REL
        _deploy_proc = await asyncio.create_subprocess_exec(
            str(py), str(pkg / "gateway_velocity.py"), str(GATEWAY_PORT),
            "--robot", robot, "--fence", str(FENCE_M),
            "--cmd-timeout", str(CMD_TIMEOUT_S), "--max-task-s", str(TASK_DURATION_S),
            cwd=str(pkg), stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
        deadline = time.time() + 40.0
        while time.time() < deadline:
            try:
                health = (await client.get(f"{url}/health")).json()
                if health.get("variant") == "platform-velocity":
                    return health
            except Exception:
                pass
            if _deploy_proc.returncode is not None:
                raise TeleopError(f"网关进程退出(code={_deploy_proc.returncode})")
            await asyncio.sleep(0.3)
        raise TeleopError("网关健康检查超时")


async def close_deploy_gateway() -> None:
    """lifespan 收口:收割策略中心下发拉起的网关子进程(会话侧进程归 TeleopManager 管)。
    terminate→限时 wait→kill 兜底,与 GatewaySupervisor.aclose 同健壮度。"""
    global _deploy_proc
    if _deploy_proc is not None:
        try:
            _deploy_proc.terminate()
            await asyncio.wait_for(_deploy_proc.wait(), timeout=5.0)
        except (ProcessLookupError, asyncio.TimeoutError):
            if _deploy_proc.returncode is None:
                _deploy_proc.kill()
                await _deploy_proc.wait()
        _deploy_proc = None
