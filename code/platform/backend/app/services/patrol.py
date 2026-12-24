"""票 118 · 狗巡检雷达会话管理器。

职责:拉起 gateway_velocity 子进程(场景模式 + --lidar,平台自持副本)→部署巡检策略
(默认 t117nav4,crab 律,三件套经 services/policy_downlink.py)→开航点任务
(loop=dog_loop.json 环线 / coverage=coverage_patrol.json 覆盖巡检)→供 /ws/patrol
轮询推流(state 10Hz + 扫描帧 + 点云 1Hz + 三态栅格 2s)。

端口纪律:巡检网关独占 :8424(端口即资源)——与遥操作 8420 互不冲突,可并存;被其他
进程占用则拒绝。任务结束(预算耗尽/卡滞/跌倒)网关保持存活(会话可再开任务),
stop = task stop → 杀进程。

诚实标注(票 118 设计点 5):STATE 里的「扫描范围」是配置值、「实际命中」是仿真结果;
L2 地图一律称「已知位姿建图」——位姿来自 MuJoCo 真值,不是 SLAM。
"""
import asyncio
import hashlib
import json
import time
from pathlib import Path

import httpx

from app.core import host
from app.core.config import get_settings
from app.services.patrol_sessions import PatrolSessionRecorder  # 票206:会话录制(live 同源落盘)
from app.services.policy_downlink import PolicyPkgError, deploy_policy_pkg, load_policy_pkg

PKG_REL = Path("code") / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
VENV_REL = Path("code") / ".venv"
PATROL_PORT = 8424
FENCE_M = 4.0
CMD_TIMEOUT_S = 0.5
DEFAULT_POLICY_RUN = "m4_vel_b2_t117nav4"   # 117 终局策略(crab 律,环线 6 圈实证)
DEFAULT_PROFILE = "b2_rl_sar"               # 票 213 定案③:巡检缺省策略档案(B2 rl_sar,unicycle 律)
DEFAULT_BUDGET_S = 300.0
DEFAULT_RT_FACTOR = 1.0
V_CMD = 0.5                                 # 旧 npz 基线(policy_run 路径)巡航指令
PROFILE_V_CMD = 0.6                         # 票 213 定案④:档案路径巡航缺省(带 [0.55,0.75],网关带内钳幅)
D3_LOOKAHEAD_M = 1.5   # 票 209 刀 3:custom 计划路径 carrot 前瞻(t263 R4 诊断臂 B1c/B1bc
                       # 双计划完成位=充分性证据;仅 custom 分支注入,loop/coverage 零触)

# 票 218（票 217 定案 4）：navigate 模式缺省在线 3D 雷达档（patrol_light: 4×64×64 / 12m / 10Hz）
PATROL_LIGHT_LIDAR3D: dict = {
    "tier": "patrol_light",
    "width": 64,
    "height": 64,
    "range_m": 12.0,
    "rate_hz": 10.0,
    "voxel": 0.15,
    "elev_clip_deg": [-30.0, 35.0],
}

# 票 218（票 217 定案 5）：场景预置出生点与建图路线对照（/dog-mapping 与 /dog-patrol 单源共用）
# hautefort 北广场（z≈0.35m）与建筑正面广场（z≈2.75m）物理零连通，支持分台地独立建图与导航。
SCENE_SPAWN_PRESETS: dict[str, list[dict]] = {
    "hautefort": [
        {
            "id": "north_plaza",
            "label": "北广场（低台地 z≈0.35m）",
            "spawn_enu": [-2.0, 23.8, 0.0],
            "route_file": "dog_loop.json",
        },
        {
            "id": "front_plaza",
            "label": "建筑正面广场（高台地 z≈2.75m）",
            # 2026-12-02 迁位：旧点 (-3.803,-5.871) 距花坛 proxy OBB 面仅 0.465m（< 执行层
            # DWA 带 0.56m）→ 开局死锁终局 blocked（会话 20261202_224536）。东移 0.35m 后
            # 距全部 OBB 面 ≥0.81m、距足迹单元 ≥0.85m、可走栅格内（.scratch/scripts/
            # probe_spawn_relocation.py 离线核验）。route_file 红线老基线待 v4 重画（遗留）。
            "spawn_enu": [-3.453, -5.871, -0.803],
            "route_file": "dog_redroute_main.json",
        },
        {
            "id": "front_south",
            "label": "正面广场·南路中段（z≈2.75m）",
            "spawn_enu": [-4.0, -16.0, 0.0],
            "route_file": "dog_redroute_main.json",
        },
        {
            "id": "front_west",
            "label": "正面广场·西路入口（z≈2.75m）",
            "spawn_enu": [-9.0, -13.0, 2.356],
            "route_file": "dog_redroute_west.json",
        },
    ],
}
# 票 118 设计点 1 预设档(FOV/量程/线数/层高/频率;前端表单同源)。
# 票 174 观测域三分:2D 现役(不动)/「3D 在线试跑」(tier=online_trial,t169 ml4
# 冻结参数,票 169 门判 no-go 强制标注,允许起会话)/「3D 离线建图」(tier=
# offline_only,票 176 实测冻结参数,48 环超 LidarParams LAYERS_RANGE(1,4) 域,
# start 校验拒绝,票 177 扫描管线专用)。扩展字段 tier/notice/offline_only 经
# --lidar JSON 透传网关时由 LidarParams.from_json 白名单丢弃,零影响。
LIDAR_PRESETS = {
    "标准 360°/12m": {"fov_deg": 360.0, "range_m": 12.0, "rays": 360, "layers": [-0.25], "rate_hz": 10.0},
    "稠密 360°/12m": {"fov_deg": 360.0, "range_m": 12.0, "rays": 360, "layers": [-0.15, -0.35], "rate_hz": 10.0},
    "远距 360°/16m": {"fov_deg": 360.0, "range_m": 16.0, "rays": 270, "layers": [-0.25], "rate_hz": 10.0},
    "前向 270°/8m": {"fov_deg": 270.0, "range_m": 8.0, "rays": 180, "layers": [-0.25], "rate_hz": 20.0},
    # 票 174 试跑档:t169 ml4 冻结(rays 360≤1080,4 层含现役 -0.25 平面=严格超集)
    "3D 试跑 4线 360°/12m": {
        "fov_deg": 360.0, "range_m": 12.0, "rays": 360,
        "layers": [-0.05, -0.15, -0.25, -0.35], "rate_hz": 10.0,
        "tier": "online_trial",
        "notice": "no-go:在线 3D 观测无增量(票 169 门判)· 试跑/演示用",
    },
    # 票 174 离线档:票 176 实测冻结(48 环 -85°..+55° 线性含端点 ×720 方位@2Hz
    # 12m,扫描 138s+后段 94s/场景 ~67MB 原始云);layers=环数(整型),环仰角
    # (rings_elev_deg)非层 z 偏移——不经网关 LidarParams,仅票 177 扫描管线消费
    "3D 离线建图 48环/12m(票177)": {
        "fov_deg": 360.0, "range_m": 12.0, "rays": 720,
        "layers": 48, "rings_elev_deg": [-85.0, 55.0], "rate_hz": 2.0,
        "tier": "offline_only", "offline_only": True,
        "notice": "仅离线(票 177 扫描管线专用)——不进会话 start",
    },
}


class PatrolError(RuntimeError):
    pass


def scenes_root() -> Path:
    s = get_settings()
    return Path(s.project_root_win) / "assets" / "scenes"


def list_patrol_scenes() -> list[dict]:
    """有 dog_loop.json 的场景(可巡检);coverage_patrol.json 存在则标注覆盖巡检可用;
    spawn_enu=缺省出生点(票 172,雷达页自选出生点的缺省值/展示)。"""
    out = []
    base = scenes_root()
    if not base.is_dir():
        return out
    for d in sorted(base.iterdir()):
        if not (d / "dog_loop.json").is_file():
            continue
        spawn_enu = None
        try:
            spawn_enu = json.loads((d / "dog_loop.json").read_text(encoding="utf-8")).get("spawn_enu")
        except (json.JSONDecodeError, OSError):
            pass
        out.append({"scene": d.name,
                    "has_coverage": (d / "coverage_patrol.json").is_file(),
                    "glb": f"/assets/replica/{d.name}.glb",
                    "spawn_enu": spawn_enu,
                    "spawn_presets": SCENE_SPAWN_PRESETS.get(d.name, [])})
    return out


def load_dog_defects(scene: str) -> list[dict]:
    """票 170B:场景 meta 的 defects_dog 实例(170A 注册的狗视角近地缺陷);
    无该键/读失败=空列(锚框层缺席,会话照常)。"""
    try:
        meta = json.loads((scenes_root() / scene / "meta.json").read_text(encoding="utf-8"))
        return list((meta.get("defects_dog") or {}).get("instances") or [])
    except (json.JSONDecodeError, OSError):
        return []


def validate_spawn_walkable(scene: str, spawn_enu: list) -> None:
    """票 172:自选出生点可走性校验——复用场景 coverage_walk.npz 可走栅格
    (eval_coverage/coverage_plan 同源口径);栅格外或不可走格拒绝。
    场景无 coverage_walk.npz 时如实放行(如室内小场景),可走性由仿真落点兜底。"""
    if len(spawn_enu) < 2:
        raise PatrolError("spawn_enu 须至少含 [x, y](场景系 ENU)")
    npz = scenes_root() / scene / "coverage_walk.npz"
    if not npz.is_file():
        return
    import numpy as np

    z = np.load(npz, allow_pickle=False)
    walk = z["walk"]
    res, x0, y0 = float(z["meta_res"]), float(z["meta_x0"]), float(z["meta_y0"])
    x, y = float(spawn_enu[0]), float(spawn_enu[1])
    ix, iy = int((x - x0) / res), int((y - y0) / res)
    ok = 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0] and bool(walk[iy, ix])
    if not ok:
        raise PatrolError(
            f"出生点 ({x:.1f}, {y:.1f}) 不可走(scene={scene} 可走栅格拒绝)——请在地图可走区域点选")


def validate_spawn_scene_clearance(scene: str, spawn_enu: list) -> None:
    """起巡前出生点对场景固有障碍 proxy 物理箱面的净空闸门（2026-12-02 用户拍板 Q5A）。

    依据（会话 20261202_224536 实证）：规划层 footprint overlay 的 ±0.30m 出生豁免不覆盖
    执行层 DWA 净空带(0.56m)/前瞻拦停带(0.65m)——出生点距 proxy OBB 面 0.465m 时开局
    全原语不可行，blocked_wait 3.0s 终局。此处按执行层前瞻带同口径（0.65m）在起巡入口
    拒绝，把终局态前移成规划期报错。场景未启用 proxy = 放行（其他场景零变化）。
    """
    if not spawn_enu or len(spawn_enu) < 2:
        return
    from app.services.nav_map import _ensure_m4_path

    _ensure_m4_path()
    from scene_l0 import SPAWN_CLEAR_MIN_M, spawn_proxy_clearance

    res = spawn_proxy_clearance(scene, float(spawn_enu[0]), float(spawn_enu[1]))
    if res is None:
        return
    d, label = res
    if d < SPAWN_CLEAR_MIN_M:
        raise PatrolError(
            f"出生点距场景固有障碍「{label}」仅 {d:.2f}m（< {SPAWN_CLEAR_MIN_M}m 执行层净空带，"
            "开局将被局部避障死锁拦停）——请改用其他出生点预设或在地图上点选更远位置")


def list_patrol_profiles() -> list[dict]:
    """票 214:策略档案清单(policies/*/profile.json 摘要;切换面可见性,不装载权重)。
    与网关 policy_runner.list_profiles 同形;此处直接 json 读盘(backend 进程不 import
    m4_platform 包,避免跨 venv 耦合)。"""
    base = Path(get_settings().project_root_win) / PKG_REL / "policies"
    out = []
    if base.is_dir():
        for pj in sorted(base.glob("*/profile.json")):
            try:
                prof = json.loads(pj.read_text(encoding="utf-8"))
                out.append({"name": prof.get("name", pj.parent.name),
                            "backend": prof.get("backend"), "robot": prof.get("robot"),
                            "title": prof.get("title"), "license": prof.get("license")})
            except (ValueError, OSError):
                continue
    return out


def load_waypoints(scene: str, mode: str) -> dict:
    """航点源解析:loop=dog_loop.json(环线)/coverage=coverage_patrol.json(覆盖,非环)。"""
    if mode not in ("loop", "coverage"):
        raise PatrolError(f"mode 须为 loop/coverage,收到 {mode!r}")
    base = scenes_root() / scene
    fname = "dog_loop.json" if mode == "loop" else "coverage_patrol.json"
    p = base / fname
    if not p.is_file():
        raise PatrolError(f"场景 {scene!r} 无 {fname}(mode={mode})")
    cfg = json.loads(p.read_text(encoding="utf-8"))
    wps = cfg.get("waypoints_enu")
    if not wps:
        raise PatrolError(f"{fname} 缺 waypoints_enu")
    return {"waypoints": [[float(a), float(b)] for a, b in wps],
            "loop": bool(cfg.get("loop", mode == "loop")),
            "meta": {k: cfg.get(k) for k in ("note", "profile", "spawn_enu") if cfg.get(k) is not None}}


class PatrolManager:
    """单巡检会话:start(spawn+deploy+task)/stop/status + WS 轮询数据源。"""

    def __init__(self, port: int = PATROL_PORT):
        self.port = port
        self._proc: asyncio.subprocess.Process | None = None
        self._scene: str | None = None
        self._mode: str | None = None
        self._robot: str | None = None
        self._policy: str | None = None
        self._lidar: dict | None = None
        self._use_lidar3d: bool = False  # 票 218：navigate 模式默认走 --lidar3d patrol_light
        self._lidar3d: dict | None = None
        self._obstacles: list[dict] = []       # 票 218：已落地静态路障（含 ground_z/center_z）
        self._obstacles_spec: list[dict] = []  # 票 218：原始规范化规格（用于复用对比）
        self._map_id: str | None = None
        self._prior_map_dir: str | None = None
        self._defects: list[dict] = []  # 票 170B:ego 锚框实例(start 随场景装载)
        self._task_id: str | None = None
        self._started_at: float | None = None
        self._last_state: dict | None = None
        self._recorder: PatrolSessionRecorder | None = None  # 票206:会话回放录制
        # 票 214 决策⑤:ws 50Hz 轮询通路——网关已 HTTP/1.1 keepalive,客户端同步启用
        # 持久连接(旧 max_keepalive_connections=0 每请求新建连接,50Hz 下开销不可接受)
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
            self._reset()  # 进程死→自愈清会话态(同 TeleopManager 口径)
        # 票 182:任务终局态自愈——网关任务终局(result 已置)后进程仍存活并继续
        # 服务冻结态,running(=进程存活)恒真导致 UI 永显「运行中」;ended 三态
        # 如实透出。running 语义不变(start 复用进程路径不受扰;ended 同场景
        # 重启安全=网关 start_task 开局置 STATE["result"]=None)。
        ended = (self.running and self._last_state is not None
                 and self._last_state.get("result") is not None)
        return {
            "status": "ended" if ended else ("running" if self.running else "idle"),
            "scene": self._scene, "mode": self._mode, "port": self.port,
            "policy": self._policy, "lidar": self._lidar,
            "use_lidar3d": self._use_lidar3d, "lidar3d": self._lidar3d,
            "map_id": self._map_id, "obstacles": list(self._obstacles),
            "task_id": self._task_id, "started_at": self._started_at,
            "pid": self._proc.pid if self.running else None,
            "state": self._last_state,
        }

    def _reset(self) -> None:
        self._scene = self._mode = self._policy = self._task_id = None
        self._robot = None
        self._use_lidar3d = False
        self._lidar3d = None
        self._obstacles = []
        self._obstacles_spec = []
        self._map_id = None
        self._prior_map_dir = None
        self._started_at = None
        self._last_state = None
        self._defects = []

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
        """票 214 决策⑤:逐物理帧增量拉取(seq 游标;网关 1.8s 帧环,抖动免疫)。"""
        try:
            r = await self._gw("GET", f"/api/v1/state/frames?since={int(since_seq)}")
        except Exception:
            return [], since_seq
        return (r.get("frames") or [], int(r.get("last", since_seq)))

    async def read_lidar(self) -> dict | None:
        try:
            path = "/api/v1/lidar3d" if self._use_lidar3d else "/api/v1/lidar"
            return await self._gw("GET", path)
        except Exception:
            return None

    async def read_lidar3d_frames(self, since_seq: int) -> tuple[list, int]:
        """票 218：3D 巡检会话扫描帧增量（seq 游标；负载 b64 int16 cm）。"""
        if not self._use_lidar3d:
            return [], since_seq
        try:
            r = await self._gw("GET", f"/api/v1/lidar3d/frames?since={int(since_seq)}")
        except Exception:
            return [], since_seq
        return (r.get("frames") or [], int(r.get("last", since_seq)))

    async def read_cloud(self) -> dict | None:
        try:
            path = "/api/v1/lidar3d/cloud" if self._use_lidar3d else "/api/v1/lidar/cloud"
            return await self._gw("GET", path)
        except Exception:
            return None

    async def read_map(self) -> dict | None:
        try:
            path = "/api/v1/lidar3d/map" if self._use_lidar3d else "/api/v1/lidar/map"
            return await self._gw("GET", path)
        except Exception:
            return None

    async def read_nav_path(self) -> dict | None:
        """票 218：查询当前生效/重规划航点列与静态路障列表。"""
        try:
            return await self._gw("GET", "/api/v1/nav/path")
        except Exception:
            return None

    async def read_cam(self) -> dict | None:
        """票 170B:最新 ego 取景帧(--cam 会话;未启用/无帧返回 enabled=False)。"""
        try:
            return await self._gw("GET", "/api/v1/cam")
        except Exception:
            return None

    # ---- 会话生命周期 ----

    async def start(self, scene: str = "kannonzaki", mode: str = "loop",
                    lidar: dict | None = None, budget_s: float = DEFAULT_BUDGET_S,
                    rt_factor: float = DEFAULT_RT_FACTOR,
                    policy_run: str | None = None, robot: str = "b2",
                    spawn_enu: list | None = None,
                    custom_plan: dict | None = None,
                    profile: str | None = None,
                    map_id: str | None = None,
                    goals_enu: list | None = None,
                    obstacles: list[dict] | None = None,
                    lidar3d: dict | None = None,
                    local_avoidance: bool | None = None,
                    loop: bool | None = None) -> dict:
        # 票 218（票 217 定案 4）：未建图静态路障先于进程拉起校验
        norm_obstacles: list[dict] = []
        if obstacles:
            from app.services.nav_map import normalize_obstacles_safe

            try:
                norm_obstacles = normalize_obstacles_safe(obstacles)
            except ValueError as e:
                raise PatrolError(f"obstacles 参数非法: {e}")

        is_navigate = mode == "navigate"
        use_lidar3d = bool(is_navigate or lidar3d is not None)
        lidar3d_cfg = (dict(lidar3d) if lidar3d is not None
                       else (dict(PATROL_LIGHT_LIDAR3D) if is_navigate else None))
        use_local_avoid = (True if local_avoidance is None else bool(local_avoidance)) if is_navigate else bool(local_avoidance)

        if not use_lidar3d:
            lidar = lidar or LIDAR_PRESETS["标准 360°/12m"]
            if lidar.get("offline_only"):  # 票 174:离线建图档不进会话 start(48 环超网关域)
                raise PatrolError(
                    "该预设为 3D 离线建图档(offline_only),不进会话 start——"
                    "离线扫描请走票 177 扫描管线")
        else:
            lidar = lidar or None

        # 票 214:策略选择器二分——显式 policy_run=旧 npz 基线(既有下发链逐位保留);
        # 否则走档案槽位(缺省 b2_rl_sar,票 213 定案③,权重随仓网关本地装载)。
        use_profile = not policy_run
        profile_name = (profile or DEFAULT_PROFILE) if use_profile else None

        prior_dir: Path | None = None
        resolved_goals = goals_enu
        if is_navigate:
            # 票 218（票 217 定案 4/5）：navigate 模式基于先验地图可通行性图规划并启用 3D 局部避障
            if not map_id:
                raise PatrolError("navigate 模式必须指定先验地图 map_id")
            from app.services.nav_map import map_dir_for, plan_nav_route, load_or_build_map_traversability

            prior_dir = map_dir_for(scene, map_id)
            if not (prior_dir / "voxels.npz").is_file():
                raise PatrolError(f"先验地图不存在: {scene}/{map_id}")
            if custom_plan is not None:
                from app.services.patrol_plan import validate_custom_plan

                wp = validate_custom_plan(custom_plan)
                if spawn_enu is None:
                    tmap, _ = load_or_build_map_traversability(scene, map_id)
                    if tmap.recommended_spawn:
                        spawn_enu = [tmap.recommended_spawn[0], tmap.recommended_spawn[1], 0.0]
            elif goals_enu:
                plan = plan_nav_route(scene, map_id, spawn_enu, goals_enu, loop=bool(loop))
                if not plan["ok"]:
                    raise PatrolError(plan["reason"])
                wp = {
                    "waypoints": plan["waypoints_enu"],
                    "loop": bool(loop),
                    "meta": {"map_id": map_id, "goals_enu": plan["goals_enu"],
                             "length_m": plan["length_m"]},
                }
                if spawn_enu is None:
                    spawn_enu = [plan["start_enu"][0], plan["start_enu"][1], 0.0]
                resolved_goals = plan["goals_enu"]
            else:
                raise PatrolError("navigate 模式须提供 goals_enu 或已规划的 custom_plan")
        elif custom_plan is not None:  # 票 175:自定义计划载荷优先(mode 仅作会话标注)
            from app.services.patrol_plan import validate_custom_plan

            wp = validate_custom_plan(custom_plan)
            mode = "custom"
        elif mode not in ("loop", "coverage"):
            raise PatrolError(f"mode 须为 loop/coverage/navigate,收到 {mode!r}")
        else:
            wp = load_waypoints(scene, mode)

        if map_id and prior_dir is None:
            from app.services.nav_map import map_dir_for

            cand = map_dir_for(scene, map_id)
            if (cand / "voxels.npz").is_file():
                prior_dir = cand

        if spawn_enu:  # 票 172:自选出生点——可走栅格校验(先于网关拉起,拒绝不出进程)
            validate_spawn_walkable(scene, spawn_enu)
            validate_spawn_scene_clearance(scene, spawn_enu)
        async with self._lock:
            task_active = (self.running
                           and (self._last_state is None or self._last_state.get("result") is None))
            need_respawn = (
                self.running and (
                    self._scene != scene
                    or self._robot != robot
                    or self._use_lidar3d != use_lidar3d
                    or self._lidar3d != lidar3d_cfg
                    or self._obstacles_spec != norm_obstacles
                )
            )
            if self.running and (self._scene != scene or self._robot != robot):
                raise PatrolError(f"巡检会话运行中(scene={self._scene})——先 stop 再换场景")
            if need_respawn:
                if task_active:
                    raise PatrolError("巡检任务运行中——先 stop 再切换雷达模式或路障配置")
                await self._kill()
            if not self.running:
                await self._spawn(
                    scene, robot, lidar, max_task_s=float(budget_s) + 60.0,
                    profile=profile_name, lidar3d=lidar3d_cfg,
                    obstacles=norm_obstacles,
                    prior_map_dir=str(prior_dir) if prior_dir else None,
                )
            if use_profile:
                # 票 214:档案路径——权重随仓(policies/<name>/),网关 --profile 启动即装载
                # (fail-fast:档案缺失/契约违规=进程退出,健康检查拦截);不走 npz 下发链。
                pass
            else:
                try:
                    pkg = load_policy_pkg(self._pkg_dir() / "runs" / policy_run)
                except PolicyPkgError as e:
                    await self._kill()
                    raise PatrolError(str(e))
                deploy_name = f"patrol/{policy_run}"
                loaded = await self._policy_loaded(deploy_name, pkg)
                if not loaded:
                    try:
                        await deploy_policy_pkg(self._client, f"http://127.0.0.1:{self.port}", pkg,
                                                deploy_name=deploy_name)
                    except Exception as e:
                        await self._kill()
                        raise PatrolError(f"策略下发失败: {e}")
            try:
                task_body: dict = {"waypoints": wp["waypoints"], "loop": wp["loop"],
                                   "v_cmd": PROFILE_V_CMD if use_profile else V_CMD,
                                   "budget_s": float(budget_s),
                                   "rt_factor": float(rt_factor), "duration_s": float(budget_s)}
                if custom_plan is not None and not is_navigate:  # 票 209 刀 3:D3 carrot 接线(仅 custom 计划
                                                                 # 路径;loop/coverage/navigate 零触)
                    task_body["lookahead_m"] = D3_LOOKAHEAD_M
                if spawn_enu:  # 票 172:透传网关(网关缺省 None=dog_loop 固化 spawn,行为不变)
                    task_body["spawn_enu"] = [float(v) for v in spawn_enu]
                if use_local_avoid:
                    task_body["local_avoidance"] = True
                    if prior_dir is not None:
                        task_body["prior_map_dir"] = str(prior_dir)
                    if resolved_goals:
                        task_body["goals_enu"] = [[float(g[0]), float(g[1])] for g in resolved_goals]
                r = await self._gw("POST", "/api/v1/task", task_body)
            except Exception as e:
                await self._kill()
                raise PatrolError(f"任务启动失败: {e}")
            self._task_id = r.get("task_id")
            self._last_state = None  # 票 182:新任务清上一任务冻结态(ended 不跨任务残留)
            # 票 214:档案路径会话标注 profile:<name>(与 policy_run 命名空间区分)
            self._scene, self._mode = scene, mode
            self._policy = f"profile:{profile_name}" if use_profile else policy_run
            self._lidar = lidar
            self._use_lidar3d = use_lidar3d
            self._lidar3d = lidar3d_cfg
            self._obstacles_spec = norm_obstacles
            if not self._obstacles and norm_obstacles:
                self._obstacles = norm_obstacles
            self._map_id = map_id
            self._prior_map_dir = str(prior_dir) if prior_dir else None
            self._robot = robot
            self._defects = load_dog_defects(scene)  # 票 170B:锚框实例随会话装载
            if self._started_at is None:
                self._started_at = time.time()
            # 票 206:会话录制(live 同源数据落盘;网关协议零改动)
            await self._recorder_begin(wp, lidar3d_cfg if use_lidar3d else (lidar or {}),
                                       budget_s, rt_factor, spawn_enu)
            return {**self.status(), "waypoints": len(wp["waypoints"]), "wp_meta": wp["meta"]}

    # ---- 票 206:会话回放录制(live 同源;网关协议零改动) ----

    async def _recorder_begin(self, wp: dict, lidar: dict, budget_s: float,
                              rt_factor: float, spawn_enu: list | None) -> None:
        if self._recorder is not None:  # 复用进程再开任务:上一录制件收口
            await self._recorder.stop("superseded")
            self._recorder = None
        rec = PatrolSessionRecorder(self.read_state, self.read_map, lambda: self.running)
        rec.begin({
            "scene": self._scene, "mode": self._mode, "policy": self._policy,
            "robot": self._robot, "lidar": lidar, "task_id": self._task_id,
            "budget_s": float(budget_s), "rt_factor": float(rt_factor),
            "spawn_enu": spawn_enu,
            "waypoints": wp.get("waypoints"), "loop": bool(wp.get("loop")),
            "waypoint_count": len(wp.get("waypoints") or []),
            "waypoint_meta": wp.get("meta"),
        })
        rec.start()
        self._recorder = rec

    async def _recorder_stop(self, reason: str) -> None:
        if self._recorder is not None:
            await self._recorder.stop(reason)
            self._recorder = None

    async def _spawn(self, scene: str, robot: str, lidar: dict | None, max_task_s: float = 600.0,
                     profile: str | None = None, lidar3d: dict | None = None,
                     obstacles: list[dict] | None = None,
                     prior_map_dir: str | None = None) -> None:
        """端口空闲→拉起;被占(非本会话)→拒绝。票 214:profile;票 218:lidar3d/obstacles/prior_map。"""
        try:
            health = (await self._client.get(f"http://127.0.0.1:{self.port}/health")).json()
        except Exception:
            health = None
        if health:
            raise PatrolError(f"{self.port} 已被占用(variant={health.get('variant')})——巡检会话独占该端口")
        s = get_settings()
        root = Path(s.project_root_win)
        py = host.venv_python(root / VENV_REL)
        pkg = root / PKG_REL
        argv = [str(py), str(pkg / "gateway_velocity.py"), str(self.port),
                "--robot", robot, "--scene", scene]
        if lidar3d is not None:
            argv += ["--lidar3d", json.dumps(lidar3d, ensure_ascii=False)]
        elif lidar is not None:
            argv += ["--lidar", json.dumps(lidar, ensure_ascii=False)]
        argv += ["--fence", str(FENCE_M), "--cmd-timeout", str(CMD_TIMEOUT_S),
                 "--max-task-s", str(max_task_s), "--cam"]  # 票 170B:场景会话恒开 ego 取景
        if profile:
            argv += ["--profile", profile]  # 票 214:策略档案(网关启动即装载,fail-fast)
        if obstacles:
            argv += ["--obstacles", json.dumps(obstacles, ensure_ascii=False)]
        if prior_map_dir:
            argv += ["--prior-map", prior_map_dir]
        self._proc = await asyncio.create_subprocess_exec(
            *argv,
            cwd=str(pkg), stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
        t0 = time.time()
        while time.time() - t0 < 60.0:
            try:
                h = await self._gw("GET", "/health")
                if h.get("variant") == "platform-velocity" and h.get("scene") == scene:
                    if h.get("obstacles") is not None:
                        # 回填网关落地后的精确 ground_z / center_z 路障元信息
                        self._obstacles = list(h["obstacles"])
                    return
                raise PatrolError(f"网关健康检查异常: {h}")
            except PatrolError:
                raise
            except Exception:
                if self._proc.returncode is not None:
                    raise PatrolError(f"网关进程退出(code={self._proc.returncode})")
                await asyncio.sleep(0.3)
        await self._kill()
        raise PatrolError("网关健康检查超时(场景装载 >60s?)")

    async def _policy_loaded(self, deploy_name: str, pkg_obj) -> bool:
        try:
            state = await self._gw("GET", "/api/v1/state")
        except Exception:
            return False
        return (state.get("policy") == deploy_name
                and state.get("policy_sha256") == hashlib.sha256(pkg_obj.npz_bytes).hexdigest())

    async def stop(self) -> dict:
        async with self._lock:
            if self._started_at is None and not self.running:
                return self.status()
            for path, body in (("/api/v1/task/stop", None),):
                try:
                    await self._gw("POST", path, body)
                except Exception:
                    pass
            await self._kill()
            await self._recorder_stop("stopped")  # 票 206:录制收口落盘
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

    def _pkg_dir(self) -> Path:
        s = get_settings()
        return Path(s.project_root_win) / PKG_REL
