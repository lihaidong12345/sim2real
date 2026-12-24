"""票 216 · 3D 建图采集会话管理器（M2 双模式拆分——与巡检 PatrolManager 分离）。

职责:拉起 gateway_velocity 子进程(场景模式 + --lidar3d 3D 深度反投影雷达 + --profile
策略档案 + --cam,票 216 平台自持副本)→按采集通道开任务:
  - channel="route"(沿线巡游):复用巡检 route 基建(dog_loop.json 航点任务,档案路径
    pure_pursuit 跟随,票 214 同款)——0.6 m/s 带内低速,5Hz 扫描帧间重叠 >95%;
  - channel="teleop"(遥操作自由巡游):free_roam 零速长任务(跨 episode 截断连续步进,
    票 216 任务体新语义)——前端经 /ws/mapping 上行 cmd 驱动(网关 500ms 看门狗兜底)。
两通道共用同一 3D 雷达/累积/保存链(网关侧);stop = task stop → 杀进程。

端口纪律:建图网关独占 :8425——与遥操作 8420 / 巡检 8424 互不冲突,三者可并存;被其他
进程占用则拒绝。围栏口径:场景自由巡游无走廊系围栏语义(--fence 0),安全兜底=指令
看门狗 0.5s + FSM 急停(与走廊遥操作同源)。

诚实标注(票 215 定案 7):3D 建图=已知位姿仿真建图(非真 SLAM),先验地图 meta.json
强制 pose_source=sim_truth;建图/巡检页常驻角标由前端透出。
"""
import asyncio
import json
import time
from pathlib import Path

import httpx

from app.core import host
from app.core.config import get_settings
from app.services.patrol import (
    DEFAULT_PROFILE,
    PKG_REL,
    PatrolError,
    SCENE_SPAWN_PRESETS,
    VENV_REL,
    list_patrol_scenes,
    load_waypoints,
    scenes_root as patrol_scenes_root,
)

MAPPING_PORT = 8425
FENCE_M = 0.0                              # 场景自由巡游无走廊围栏语义(头注)
CMD_TIMEOUT_S = 0.5                        # 流式 cmd 看门狗(遥操作通道里层兜底)
DEFAULT_BUDGET_ROUTE_S = 300.0             # 沿线通道缺省预算(与巡检同口径)
DEFAULT_BUDGET_TELEOP_S = 1800.0           # 遥操作通道缺省预算(自由巡游建图)
ROUTE_V_CMD = 0.6                          # 票 213 定案④带内巡航(网关钳 [0.55,0.75])

# 票 215 定案 2:三档预设(platform 侧镜像,lidar3d.LIDAR3D_PRESETS 为单一来源;
# tier 键经 --lidar3d JSON 透传网关,网关按 tier 展开并允许显式键覆盖)。
LIDAR3D_PRESETS: dict[str, dict] = {
    "标准建图 4×96×64/20m": {
        "tier": "mapping_std", "width": 96, "height": 64,
        "range_m": 20.0, "rate_hz": 5.0, "voxel": 0.15,
        "notice": "标准 3D 建图采集主力档(hautefort 单帧 ~4ms/1.2万点)",
    },
    "精细建图 4×128×86/20m": {
        "tier": "mapping_fine", "width": 128, "height": 86,
        "range_m": 20.0, "rate_hz": 5.0, "voxel": 0.10,
        "notice": "离线先验高精度档(体素 0.10m,点云上限同 250k)",
    },
    "轻量巡检 4×64×64/12m": {
        "tier": "patrol_light", "width": 64, "height": 64,
        "range_m": 12.0, "rate_hz": 10.0, "voxel": 0.15,
        "elev_clip_deg": [-30.0, 35.0],
        "notice": "巡检实时叠加轻量档(10Hz,极低负载)",
    },
}
CHANNELS = ("teleop", "route")


class MappingError(RuntimeError):
    pass


def maps_root() -> Path:
    """assets/maps = assets/scenes 同级(票 215 定案 5:同口径 gitignore)。"""
    return scenes_root().parent / "maps"


def scenes_root() -> Path:
    s = get_settings()
    return Path(s.project_root_win) / "assets" / "scenes"


def list_mapping_scenes() -> list[dict]:
    """可建图场景(复用巡检场景清单口径——有 dog_loop.json 即两通道均可跑)。"""
    return list_patrol_scenes()


def _load_route_file(scene: str, filename: str) -> dict:
    p = patrol_scenes_root() / scene / filename
    if not p.is_file():
        raise MappingError(f"场景 {scene!r} 无路线文件 {filename}")
    cfg = json.loads(p.read_text(encoding="utf-8"))
    wps = cfg.get("waypoints_enu")
    if not wps:
        raise MappingError(f"{filename} 缺 waypoints_enu")
    return {
        "waypoints": [[float(a), float(b)] for a, b in wps],
        "loop": bool(cfg.get("loop", True)),
        "spawn_enu": cfg.get("spawn_enu"),
    }


def _resolve_mapping_route(scene: str, route_preset: str | None, spawn_enu: list | None) -> tuple[dict, list | None]:
    """票 218（票 217 定案 5）：解析建图沿线通道的路线与出生点（支持北广场/正面广场分台地采集）。"""
    presets = SCENE_SPAWN_PRESETS.get(scene, [])
    if route_preset:
        hit = next((pr for pr in presets if pr["id"] == route_preset), None)
        if hit is None:
            raise MappingError(f"场景 {scene!r} 无预置建图区域 {route_preset!r}")
        wp = _load_route_file(scene, hit["route_file"])
        return wp, (spawn_enu if spawn_enu else list(hit["spawn_enu"]))
    # 若在 hautefort 点选了正面广场（y < 5.0）且走沿线通道，自动匹配正面广场主路线，避免拉回北广场
    if scene == "hautefort" and spawn_enu is not None and len(spawn_enu) >= 2 and float(spawn_enu[1]) < 5.0:
        if (patrol_scenes_root() / scene / "dog_redroute_main.json").is_file():
            wp = _load_route_file(scene, "dog_redroute_main.json")
            # 从距 spawn_enu 最近的航点起序，避免首段跨建筑
            sx, sy = float(spawn_enu[0]), float(spawn_enu[1])
            pts = wp["waypoints"]
            i0 = min(range(len(pts)), key=lambda i: (pts[i][0] - sx) ** 2 + (pts[i][1] - sy) ** 2)
            wp["waypoints"] = pts[i0:] + pts[:i0]
            return wp, spawn_enu
    try:
        wp = load_waypoints(scene, "loop")   # 既有缺省：dog_loop.json
    except PatrolError as e:
        raise MappingError(str(e))
    return wp, spawn_enu


class MappingManager:
    """单建图会话:start(拉网关+开任务)/stop/status + WS 轮询数据源 + 地图保存代理。"""

    def __init__(self, port: int = MAPPING_PORT):
        self.port = port
        self._proc: asyncio.subprocess.Process | None = None
        self._scene: str | None = None
        self._channel: str | None = None
        self._robot: str | None = None
        self._policy: str | None = None
        self._lidar3d: dict | None = None
        self._task_id: str | None = None
        self._started_at: float | None = None
        self._last_state: dict | None = None
        self._client = httpx.AsyncClient(
            timeout=5.0,
            limits=httpx.Limits(max_keepalive_connections=8, keepalive_expiry=30.0))
        self._lock = asyncio.Lock()

    # ---- 状态 ----

    @property
    def running(self) -> bool:
        return self._proc is not None and self._proc.returncode is None

    def status(self) -> dict:
        if self._started_at is not None and self._proc is not None and self._proc.returncode is not None:
            self._reset()  # 进程死→自愈清会话态(同 PatrolManager 口径)
        ended = (self.running and self._last_state is not None
                 and self._last_state.get("result") is not None)
        return {
            "status": "ended" if ended else ("running" if self.running else "idle"),
            "scene": self._scene, "channel": self._channel, "port": self.port,
            "policy": self._policy, "lidar3d": self._lidar3d,
            "task_id": self._task_id, "started_at": self._started_at,
            "pid": self._proc.pid if self.running else None,
            "state": self._last_state,
        }

    def _reset(self) -> None:
        self._scene = self._channel = self._policy = self._task_id = None
        self._robot = None
        self._lidar3d = None
        self._started_at = None
        self._last_state = None

    # ---- 网关 HTTP ----

    async def _gw(self, method: str, path: str, json_body: dict | None = None,
                  timeout: float | None = None) -> dict:
        resp = await self._client.request(method, f"http://127.0.0.1:{self.port}{path}",
                                          json=json_body, timeout=timeout)
        resp.raise_for_status()
        return resp.json()

    async def read_state(self) -> dict | None:
        try:
            st = await self._gw("GET", "/api/v1/state")
        except Exception:
            return None
        self._last_state = st
        return st

    async def read_frames(self, since_seq: int) -> tuple[list, int]:
        """票 214 决策⑤同款:逐物理帧增量(seq 游标;驱动狗模型 60fps 插值)。"""
        try:
            r = await self._gw("GET", f"/api/v1/state/frames?since={int(since_seq)}")
        except Exception:
            return [], since_seq
        return (r.get("frames") or [], int(r.get("last", since_seq)))

    async def read_lidar3d(self) -> dict | None:
        try:
            return await self._gw("GET", "/api/v1/lidar3d")
        except Exception:
            return None

    async def read_lidar3d_frames(self, since_seq: int) -> tuple[list, int]:
        """票 216:3D 扫描帧增量(seq 游标;帧负载 b64 int16 cm)。"""
        try:
            r = await self._gw("GET", f"/api/v1/lidar3d/frames?since={int(since_seq)}")
        except Exception:
            return [], since_seq
        return (r.get("frames") or [], int(r.get("last", since_seq)))

    async def read_cloud3d(self) -> dict | None:
        try:
            return await self._gw("GET", "/api/v1/lidar3d/cloud")
        except Exception:
            return None

    async def read_map3d(self) -> dict | None:
        try:
            return await self._gw("GET", "/api/v1/lidar3d/map")
        except Exception:
            return None

    async def read_cam(self) -> dict | None:
        try:
            return await self._gw("GET", "/api/v1/cam")
        except Exception:
            return None

    async def send_cmd(self, vx: float, vy: float, wyaw: float) -> dict:
        """遥操作通道指令透传(网关钳幅+流式看门狗兜底;会话未运行时报错)。"""
        if not self.running:
            raise MappingError("建图会话未运行")
        return await self._gw("POST", "/api/v1/cmd",
                              {"vx": float(vx), "vy": float(vy), "wyaw": float(wyaw)})

    async def gait(self, action: str) -> dict:
        if action not in ("estop", "resume"):
            raise MappingError(f"action 须为 estop/resume,收到 {action!r}")
        return await self._gw("POST", f"/api/v1/{action}", {})

    async def save_map(self, map_id: str | None = None, voxel: float | None = None) -> dict:
        """先验地图保存代理(网关侧落盘 assets/maps/<scene>/<map_id>/)。"""
        if not self.running:
            raise MappingError("建图会话未运行(保存需网关进程持有累积点云)")
        body: dict = {}
        if map_id:
            body["map_id"] = str(map_id)
        if voxel is not None:
            body["voxel"] = float(voxel)
        try:
            return await self._gw("POST", "/api/v1/maps/save", body, timeout=30.0)
        except Exception as e:
            raise MappingError(f"地图保存失败: {e}")

    # ---- 会话生命周期 ----

    async def start(self, scene: str = "hautefort", channel: str = "route",
                    lidar3d: dict | None = None, budget_s: float | None = None,
                    profile: str | None = None, robot: str = "b2",
                    spawn_enu: list | None = None,
                    route_preset: str | None = None,
                    waypoints: list | None = None) -> dict:
        lidar3d = lidar3d or LIDAR3D_PRESETS["标准建图 4×96×64/20m"]
        tier = lidar3d.get("tier", "mapping_std")
        if tier not in ("mapping_std", "mapping_fine", "patrol_light") and "width" not in lidar3d:
            raise MappingError(f"lidar3d.tier 未知且无显式参数: {tier!r}")
        if channel not in CHANNELS:
            raise MappingError(f"channel 须为 teleop/route,收到 {channel!r}")
        # 票 216:策略恒走档案槽位(建图运动层=M1 新步态;显式 npz 下发链非建图面)
        profile_name = profile or DEFAULT_PROFILE
        wp: dict | None = None
        if channel == "route":
            if waypoints:
                wp = {"waypoints": [[float(p[0]), float(p[1])] for p in waypoints], "loop": False}
            else:
                wp, spawn_enu = _resolve_mapping_route(scene, route_preset, spawn_enu)
            budget = float(budget_s if budget_s is not None else DEFAULT_BUDGET_ROUTE_S)
        else:
            if route_preset and not spawn_enu:
                hit = next((pr for pr in SCENE_SPAWN_PRESETS.get(scene, []) if pr["id"] == route_preset), None)
                if hit:
                    spawn_enu = list(hit["spawn_enu"])
            budget = float(budget_s if budget_s is not None else DEFAULT_BUDGET_TELEOP_S)
        async with self._lock:
            if self.running and (self._scene != scene or self._robot != robot):
                raise MappingError(f"建图会话运行中(scene={self._scene})——先 stop 再换场景")
            if not self.running:
                await self._spawn(scene, robot, lidar3d, max_task_s=budget + 60.0,
                                  profile=profile_name)
            try:
                task_body = {"duration_s": budget, "rt_factor": 1.0,
                             "budget_s": budget}
                if channel == "route":
                    task_body.update({"waypoints": wp["waypoints"], "loop": wp["loop"],
                                      "v_cmd": ROUTE_V_CMD})
                else:
                    # 遥操作通道:零速 free_roam 长任务(跨 episode 截断连续步进),
                    # 指令由 /ws/mapping 上行驱动;fall 照常终局。
                    task_body.update({"cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
                                      "free_roam": True})
                if spawn_enu:
                    task_body["spawn_enu"] = [float(v) for v in spawn_enu]
                r = await self._gw("POST", "/api/v1/task", task_body)
            except Exception as e:
                await self._kill()
                raise MappingError(f"任务启动失败: {e}")
            self._task_id = r.get("task_id")
            self._last_state = None  # 票 182 同口径:新任务清上一任务冻结态
            self._scene, self._channel = scene, channel
            self._policy = f"profile:{profile_name}"
            self._lidar3d = lidar3d
            self._robot = robot
            if self._started_at is None:
                self._started_at = time.time()
            return {**self.status(),
                    "waypoints": len(wp["waypoints"]) if wp else 0}

    async def _spawn(self, scene: str, robot: str, lidar3d: dict, max_task_s: float,
                     profile: str) -> None:
        """端口空闲→拉起;被占(非本会话)→拒绝。3D 雷达+档案在网关启动即装载(fail-fast)。"""
        try:
            health = (await self._client.get(f"http://127.0.0.1:{self.port}/health")).json()
        except Exception:
            health = None
        if health:
            raise MappingError(
                f"{self.port} 已被占用(variant={health.get('variant')})——建图会话独占该端口")
        s = get_settings()
        root = Path(s.project_root_win)
        py = host.venv_python(root / VENV_REL)
        pkg = root / PKG_REL
        argv = [str(py), str(pkg / "gateway_velocity.py"), str(self.port),
                "--robot", robot, "--scene", scene,
                "--lidar3d", json.dumps(lidar3d, ensure_ascii=False),
                "--fence", str(FENCE_M), "--cmd-timeout", str(CMD_TIMEOUT_S),
                "--max-task-s", str(max_task_s), "--cam", "--profile", profile]
        self._proc = await asyncio.create_subprocess_exec(
            *argv,
            cwd=str(pkg), stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
        t0 = time.time()
        while time.time() - t0 < 60.0:
            try:
                h = await self._gw("GET", "/health")
                if (h.get("variant") == "platform-velocity" and h.get("scene") == scene
                        and (h.get("lidar3d") or {}).get("width")):
                    return
                raise MappingError(f"网关健康检查异常: {h}")
            except MappingError:
                raise
            except Exception:
                if self._proc.returncode is not None:
                    raise MappingError(f"网关进程退出(code={self._proc.returncode})——"
                                       "档案/雷达参数装载 fail-fast?")
                await asyncio.sleep(0.3)
        await self._kill()
        raise MappingError("网关健康检查超时(场景装载 >60s?)")

    async def stop(self) -> dict:
        async with self._lock:
            if self._started_at is None and not self.running:
                return self.status()
            try:
                await self._gw("POST", "/api/v1/task/stop", None)
            except Exception:
                pass
            await self._kill()
            self._reset()
            return self.status()

    async def _kill(self) -> None:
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
        await self.stop()
        await self._client.aclose()
