# M4 平台自持训练包 · Mock 设备网关副本（HTTP/JSON 简协议，端点与 v1 gateway.py 对齐）
# 存在理由（票据 22 已预告）：v1 网关执行循环只把 vx 写进 obs（obs[6]=cmd[0]），三维指令策略下发后
# 看不到 vy/wyaw；v1 代码只读 → 平台自持副本把完整 cmd 写进 obs[6:9]，其余协议/端点/字段不动。
# 用法（code/.venv）：python gateway_velocity.py [port] [--robot b2]
# 票89 遥操作补丁（本文件=平台自持副本非 v1，改动行以本注释留痕）：
#   - /api/v1/cmd 钳幅到适配域 CMD_LOW/HIGH（vx 无负向，后退=回零）；
#   - cmd 看门狗：首次 /api/v1/cmd POST 激活（流式遥操作语义），--cmd-timeout（默认 0.5s）无帧→
#     指令回零；一次性 cmd 闭环（run_velocity.ps1/eval_command_sweep）从不 POST cmd，不受影响；
#   - 软围栏 --fence（默认 0=关）：越界时朝外指令分量钳零（不 mutate self.cmd，退回自动解除）；
#   - STATE 补 quat（wxyz，票88 刀2 同款）+ fence/fence_hit/watchdog_zeroed；
#   - 任务时长上限 --max-task-s（默认 30 不变，遥操作会话拉长）。
# 票119 策略运行配置下发（platform-velocity 副本内消费）：
#   - 新增 POST /api/v1/policy/meta（manifest+runtime 侧车，与 policy.npz 三件同版本下发，
#     由平台 services/policy_downlink.py 依序调用）；
#   - 生效优先级：CLI 显式 > runtime 下发值 > 内置默认（policy_runtime.py 单一来源）；
#     未下发 meta 的旧 npz-only 协议不受影响（内置默认=今日硬编码值，逐位一致）；
#   - ctrl_dt/action_clip/cmd 限幅/看门狗/围栏/单任务上限随 runtime 生效；
#     kp/kd 只随包携带，不改 env 仿真 PD（票 119 非目标）；
#   - /health 与 /api/v1/state 暴露 runtime 生效摘要（验收口径）。
# 票123 下发链真实化（平台自持副本内消费）：
#   - deploy() 回执补 sha256（收到的 npz 字节摘要，平台 mock_hil_verify 对账口径）；
#   - STATE 补 policy_sha256（/api/v1/state 透出，会话启动「已装载同名同字节 → 跳过
#     re-deploy」判断依据；旧协议无此键=不跳过，行为不变）。
# 票117 航点跟随（L3→L1 桥，平台自持副本内注入——改动行以本注释留痕）：
#   - DeviceSim 增 scene 参数：--scene <name> 时设备环境换 SceneVelocityEnv（assets/scenes/<name>
#     的 L0 几何，票 117 刀 1 决策门选定 mesh 模式）；
#   - /api/v1/task 增 waypoints/loop/v_cmd/budget_s：航点任务由 waypoint_nav.WaypointFollower
#     逐步产生 eff 指令（刀 2），看门狗/软围栏不参与（围栏是走廊系遥操作语义，场景系无定义）；
#   - 终局口径：nav_completed / nav_timeout / stuck / fall；STATE.nav 透出航点进度；
#   - 不传 waypoints 的既有 cmd 任务行为逐位不变（含看门狗/围栏/max_task_s）。
# 票118 雷达扫描模拟（L1 真射线 + L2 已知位姿建图，平台自持副本内注入——改动行以本注释留痕）：
#   - --lidar <json>（需 --scene）：LidarParams 全参数化（FOV/量程/线数/层高/频率），
#     任务执行中按仿真时钟 rate_hz 扫描（mj_ray 水平射线，group 1 场景几何，狗自身天然排除）；
#   - 累积：体素点云（0.15m 去重）+ 三态占据栅格（0.25m，真值位姿积分——诚实命名「已知位姿建图」
#     非 SLAM）；雷达不进策略 obs（扫描与策略解耦，盲走策略不改）；
#   - 新端点：GET /api/v1/lidar（最新扫描帧+摘要）/api/v1/lidar/cloud（b64 int16 紧凑点云）
#     /api/v1/lidar/map（b64 uint8 三态栅格）；STATE.lidar 摘要 + /health 透出参数；
#   - 不开 --lidar 的既有行为逐位不变（端点恒在，enabled=False）。
# 票 214（M1 实现，M1 决策②③④⑤落地，平台自持副本内注入——改动行以本注释留痕）：
#   - Policy Profile 档案槽位：--profile <name>（缺省 None=既有 npz-only 协议逐位不变），
#     档案= policies/<name>/profile.json（policy_runner.py 声明式契约：三后端
#     legacy_npz/torchscript/onnxruntime、obs 按名组装、关节序按名换表、历史帧互斥两档）；
#   - 契约红线三条落地：action_clip=±100（红线①）、髋 action_scale=0.125 逐关节（红线②）、
#     PD 随档案走 env.set_profile_control 覆盖（红线③，B2 kp=160/kd=5.0 禁用本地 PD）；
#   - 新端点：GET /api/v1/profiles（档案清单）/ POST /api/v1/profile（配置/API 级切换，
#     任务运行中拒绝）；deploy npz 仍可用（显式下发=切回旧协议，清档案）；
#   - waypoints 跟随器按档案 follower 节构造（pure_pursuit=票 213 定案④：vy≡0、
#     v_cmd 缺省 0.6 带 [0.55,0.75]、v_min=0.45、r_reach=1.0、枢转带、Ld=2.5、kp_yaw）；
#     无档案=既有 crab 缺省逐位不变；任务体显式 lookahead_m 仍最高优先（票 209 语义）；
#   - HTTP/1.1 keepalive（决策⑤ 50Hz 推送的轮询通路；响应恒带 Content-Length，安全）。
# 票 216（M2 实现，票 215 定案 1/2/5/7 落地，平台自持副本内注入——改动行以本注释留痕）：
#   - --lidar3d <json>（需 --scene）：GPU 深度 4×90° 反投影 3D 雷达主引擎（lidar3d.py，
#     t212 权威实现平移；五条工程红线逐条核对——offsamples=0 构造期恢复/averageCamera+
#     平面反投影/azimuth=deg(yaw)/znear 临时收窄/Renderer 任务线程内建关），三档全参数化；
#     旧单层 --lidar mj_ray 链零触碰保留（离线测试/无 GPU 回退口径）；
#   - 扫描帧走票 214 同款帧环+seq 增量（GET /api/v1/lidar3d/frames?since=，帧负载
#     b64 int16 cm 紧凑数组；点云累积硬上限 max_points 缺省 250k，满额停止新增如实透出）；
#   - GridMap 兼容：3D 命中点按方位角 1° 分箱机身带最小距离聚合虚拟射线（零额外 mj_ray），
#     GET /api/v1/lidar3d/map 与旧 2D 栅格接口同形；
#   - 先验地图落盘/加载：POST /api/v1/maps/save（assets/maps/<scene>/<map_id>/
#     voxels.npz int16+meta.json pose_source=sim_truth 强制）+ GET /api/v1/maps（清单）；
#   - 任务体 free_roam：场景 cmd 任务跨 episode 截断连续步进（遥操作建图自由巡游语义；
#     缺省 False=既有 10s 截断口径逐位不变）。
#   - 渲染器生命周期随本票收口：_cam_renderer 跨任务缓存隐患一并消除（原写法=票 212
#     T2 实测静默损坏面），RGB/深度渲染器均改 _run 任务线程内构造、finally 关闭。
# 票 218（M3 实现，票 217 定案 3/4 落地，平台自持副本内注入——改动行以本注释留痕）：
#   - --obstacles <json>（需 --scene）：未建图静态路障注入 SceneVelocityEnv（group=1 静态
#     世界体：真物理碰撞 + DepthLidar3DEngine static_scene_cache=True 可见）；
#   - --prior-map <dir> 与任务体 prior_map_dir / local_avoidance / goals_enu：启用网关内
#     local_avoidance.LocalAvoidanceController（10m×10m@0.15m 滑动占据窗 + 先验防跌落掩码
#     + 无障 3m 直通 M1 pure_pursuit + 冷却 ≥1s A* 重规划 + B2 原语 DWA + 封路 3s blocked
#     终局）；local_avoidance 缺省 False = 既有 --lidar 2D / loop / coverage / custom 零触碰；
#   - 新增 GET /api/v1/nav/path（暴露当前生效/重规划航点列与避障状态）；/health 透出 obstacles。
import argparse
import base64
import collections
import hashlib
import io
import json
import math
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote

import mujoco  # noqa: E402  (票 170B ego 相机)
import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from cmds import CMD_HIGH, CMD_LOW  # noqa: E402
from robots import JOINT_NAMES as JOINT_NAMES_ENV  # noqa: E402  (票 214：档案关节序换表基准)
import height_scan as hs  # noqa: E402  (票 130 刀 3：obs 契约分派)
from waypoint_nav import quat_yaw  # noqa: E402  (票 179 刀 3：yaw 提取单一来源)
from policy_runtime import (  # noqa: E402  票119：内置默认单一来源（轻模块，无 mujoco）
    ACTION_CLIP,
    CTRL_DT,
    FENCE_DEFAULT_M,
    MAX_TASK_S,
    WATCHDOG_TIMEOUT_S,
)

STATE = {
    "t": 0.0, "base_z": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "tilt_deg": 0.0,
    "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
    "vx": 0.0, "vy": 0.0, "wz": 0.0, "x": 0.0, "y": 0.0,
    "rms": 0.0, "result": None, "task_id": None, "policy": None, "robot": None,
    "policy_sha256": None,
    "joint_pos": [0.0] * 12, "foot_contacts": [False] * 4,
    "quat": [1.0, 0.0, 0.0, 0.0], "fence": 0.0, "fence_hit": False, "watchdog_zeroed": False,
    # 票 117 航点任务态（waypoints 任务存在时有效；恒在，缺省 0/None 不影响旧协议）
    "nav": None,
    # 票 118 雷达摘要（--lidar 开启时有效；恒在，缺省 enabled=False 不影响旧协议）
    "lidar": {"enabled": False},
    # 票 216 3D 雷达摘要（--lidar3d 开启时有效；恒在，缺省 enabled=False 不影响旧协议）
    "lidar3d": {"enabled": False},
    # 票 124 刀 2：步态 FSM 三态（stand/walk/e_stop）+ 相位观测开关（契约可见性）
    "fsm": "stand",
    "gait_phase": False,
    # 票 214：策略档案（--profile/POST /api/v1/profile 装载时有效；None=旧 npz-only 协议）
    "profile": None,
    "policy_backend": None,
}


def pts_b64_cm(pts: np.ndarray) -> str:
    """点云 → b64 int16 cm 紧凑数组（票 118 设计点 2 口径：规避 JSON 数组膨胀）。"""
    cm = np.clip(np.round(np.asarray(pts, dtype=np.float64) * 100.0),
                 -32767, 32767).astype(np.int16)
    return base64.b64encode(cm.tobytes()).decode("ascii")


class DeviceSim:
    """B2/Go2 模拟设备：部署策略后按 50Hz 执行感知-决策-控制闭环（三维指令进 obs）。
    票 117：--scene 场景模式——设备环境换 SceneVelocityEnv（assets/scenes/<scene> L0 几何），
    且 /api/v1/task 支持 waypoints 航点任务（waypoint_nav.WaypointFollower 桥 L3→L1，
    每控制步由跟随器产生 eff 指令）；不传 waypoints 的既有 cmd 任务行为逐位不变。"""

    def __init__(self, robot: str = "b2", rt_factor: float = 1.0,
                 fence: float | None = None, cmd_timeout: float | None = None,
                 max_task_s: float | None = None, scene: str | None = None,
                 lidar_json: str | None = None, cam: bool = False,
                 profile: str | None = None, lidar3d_json: str | None = None,
                 obstacles_json: str | None = None, prior_map_dir: str | None = None):
        self.robot = robot
        parsed_obs = json.loads(obstacles_json) if obstacles_json else None
        if parsed_obs and not scene:
            raise ValueError("--obstacles 需 --scene 场景模式")
        if scene:
            from env_scene import SceneVelocityEnv

            # 票 179 刀 3:场景会话=名义动力学(对齐 eval_scene_loop/eval_coverage 证据
            # 口径)——parse_dr(None)=四组 DR 全开,旧缺省让全部线上巡检在满档域随机
            # (摩擦 0.5-1.25/质量/PD/力矩)下行走,实速被拖到证据口径的 ~1/5
            self.env = SceneVelocityEnv(robot=robot, scene=scene,
                                        dr_cfg={"friction": None, "mass": None,
                                                "pd": None, "torque": None},
                                        obstacles=parsed_obs)
            self.scene = scene
        else:
            from env_velocity import VelocityTrackingEnv

            self.env = VelocityTrackingEnv(robot=robot, seed=77)
            self.scene = None
        # 票 218：静态路障列表 + 先验可通行性图缓存 + 局部避障控制器引用
        self.obstacles: list[dict] = list(getattr(self.env, "obstacles", []) or [])
        self._default_prior_map_dir: str | None = prior_map_dir
        self._prior_tmap_cache: dict[str, object] = {}
        self._avoid_ctrl = None
        self._active_waypoints: list[list[float]] = []
        self.rt_factor = rt_factor
        # 票 124 刀 2：轻量步态 FSM（stand/walk/e_stop；任务/指令层，不进策略 obs）
        from gait_fsm import GaitFSM

        self.fsm = GaitFSM()
        # 票119：CLI 显式值（None=未给 → 依 runtime 下发值/内置默认解析）
        self.fence = fence
        self.cmd_timeout = cmd_timeout
        self.max_task_s = max_task_s
        self.manifest = None  # 票119：POST /api/v1/policy/meta 装载
        self.runtime = None
        self.policy_npz = None
        self.policy_name = None
        self.runner = None  # 票 214：策略档案推理器（--profile / POST /api/v1/profile 装载）
        self.cmd = np.array([0.6, 0.0, 0.0])
        self.lock = threading.Lock()
        self.log_rows: list[list] = []
        self.frames = collections.deque(maxlen=90)  # 票 214：50Hz 逐物理帧环（1.8s 积压上限）
        self._frame_seq = 0
        self._task_seq = 0
        self._thread = None
        self._armed = False  # 看门狗：首次 /api/v1/cmd POST 激活（流式语义），一次性闭环不激活
        self._last_cmd_ts = 0.0
        # 票 118 雷达（--lidar 需 --scene；扫描与策略 obs 解耦）
        self.lidar_params = None
        self.lidar_cloud = None
        self.lidar_map = None
        self.lidar_n_scans = 0
        self.lidar_scan = None            # 最新扫描帧快照（world 系命中点 + 位姿）
        self.lidar_ms_last = 0.0
        # 票 170B：ego 取景相机（--cam 且场景模式；缺省 off=旧会话逐位不变）
        self.cam_enabled = bool(cam and scene)
        # 票 216：_cam_renderer 跨任务缓存已删（红线⑤——渲染器改 _run 任务线程内
        # 建关；原懒建缓存跨 threading.Thread 复用 = t212 T2 实测 WGL 静默损坏面）
        self._cam_frame: dict | None = None
        self._last_cam_t = -1e9
        self.lidar_ms_sum = 0.0
        self._last_scan_t = -1e9
        if lidar_json is not None:
            if not scene:
                raise ValueError("--lidar 需 --scene 场景模式（雷达扫描是场景巡检语义）")
            from lidar_sim import CloudAccumulator, LidarParams
            from grid_map import GridMap

            self.lidar_params = LidarParams.from_json(lidar_json)
            lo, hi = self.env.scene_info["bbox_min"], self.env.scene_info["bbox_max"]
            m = self.lidar_params.range_m + 2.0
            self.lidar_map = GridMap.from_bbox(
                res=0.25, bbox=(lo[0] - m, lo[1] - m, hi[0] + m, hi[1] + m))
            self.lidar_cloud = CloudAccumulator(voxel=0.15)
            STATE["lidar"] = {"enabled": True, "params": self.lidar_params.to_dict(),
                              "n_scans": 0, "cloud_n": 0, "map": self.lidar_map.stats()}
        if profile:
            self._load_profile(profile)  # 票 214：档案槽位（任务未启动，装载即生效）
        # 票 216：3D 雷达（--lidar3d 需 --scene；参数在此解析，Renderer 引擎只在任务线程
        # _run 内构造/关闭——红线⑤禁止跨线程复用，t212 T2/T2b 实测静默损坏面）。
        # 累积器/栅格/帧环/轨迹为会话级（跨任务续存——遥操作任务重开不清图，建图语义）。
        self.lidar3d_params = None
        self.lidar3d_cloud = None
        self.lidar3d_map = None
        self.lidar3d_frames = None       # 扫描帧环（seq 增量；b64 int16 cm 帧负载）
        self.lidar3d_n_scans = 0
        self.lidar3d_ms_sum = 0.0
        self.lidar3d_traj: list[list] = []   # 真值轨迹采样（先验地图 meta 用；≤20k 行）
        self._lidar3d_frame_seq = 0
        self._last_lidar3d_t = -1e9
        if lidar3d_json is not None:
            if not scene:
                raise ValueError("--lidar3d 需 --scene 场景模式（3D 扫描是场景建图语义）")
            from lidar3d import FastCloudAccumulator, Lidar3DParams

            self.lidar3d_params = Lidar3DParams.from_json(lidar3d_json)
            lo, hi = self.env.scene_info["bbox_min"], self.env.scene_info["bbox_max"]
            m3 = self.lidar3d_params.range_m + 2.0
            from grid_map import GridMap

            self.lidar3d_map = GridMap.from_bbox(
                res=0.25, bbox=(lo[0] - m3, lo[1] - m3, hi[0] + m3, hi[1] + m3))
            self.lidar3d_cloud = FastCloudAccumulator(
                voxel=self.lidar3d_params.voxel, max_points=self.lidar3d_params.max_points)
            # 帧环积压上限 = 2s 扫描帧（seq 游标兜底同票 214 帧环口径）
            ring_len = max(20, int(math.ceil(self.lidar3d_params.rate_hz * 2.0)) * 2)
            self.lidar3d_frames = collections.deque(maxlen=ring_len)
            STATE["lidar3d"] = {"enabled": True, "params": self.lidar3d_params.to_dict(),
                                "n_scans": 0, "cloud_n": 0, "cloud_full": False,
                                "map": self.lidar3d_map.stats()}

    # ---- 票 214：策略档案装载/切换（配置/API 级；任务运行中拒绝） ----

    def _load_profile(self, name: str) -> dict:
        if self._thread and self._thread.is_alive():
            raise RuntimeError("任务运行中禁切策略档案（PD/obs 连续性，任务间切换）")
        from policy_runner import load_policy_runner

        runner = load_policy_runner(name, JOINT_NAMES_ENV, pkg_dir=PKG_DIR)
        # 契约红线③：PD 随档案走——非 legacy 档案覆盖 env PD 内环（None=本地口径逐位不变）
        self.env.set_profile_control(None if runner.backend == "legacy_npz" else runner.control)
        if runner.backend == "legacy_npz":
            # 旧基线档案经档案槽位走通：obs 开关对齐档案 obs_dim（45/47/234 契约双兼容同口径）
            hs.apply_obs_switch(self.env, runner.obs_dim)
        with self.lock:
            self.runner = runner
            self.policy_npz = None
            self.manifest = None
            self.runtime = None
            STATE["profile"] = runner.name
            STATE["policy_backend"] = runner.backend
            STATE["policy"] = runner.name
            STATE["policy_sha256"] = runner.weights_sha256
            STATE["robot"] = self.robot
            STATE["gait_phase"] = bool(runner.backend == "legacy_npz" and runner.obs_dim >= 47)
        return {"ok": True, "profile": runner.name, "backend": runner.backend,
                "obs_dim": runner.obs_dim, "sha256": runner.weights_sha256}

    # ---- 票 118：单帧扫描（任务线程内按仿真时钟调用） ----

    def _lidar_tick(self, t_sim: float) -> None:
        """rate_hz 节流后的扫描：mj_ray → 点云/栅格累积 + STATE 摘要刷新（持锁快照）。"""
        from lidar_sim import scan as lidar_scan

        d = self.env.data
        x, y, z = float(d.qpos[0]), float(d.qpos[1]), float(d.qpos[2])
        # 票 179 刀 3:旧内联式 den=x²+y² 把 |yaw|>90° 折回锐角(雷达朝向盲区同源),
        # 收敛 quat_yaw 单一来源(den=y²+z²,对齐 eval_scene_loop/eval_coverage 正例)
        yaw = quat_yaw(float(d.qpos[3]), float(d.qpos[4]), float(d.qpos[5]), float(d.qpos[6]))
        fr = lidar_scan(self.env.model, d, self.lidar_params, x, y, z, yaw)
        self.lidar_cloud.integrate(fr["hit_xyz"])
        self.lidar_map.integrate(x, y, fr["endpoints"][:, :2], fr["dists"] > 0)
        self.lidar_n_scans += 1
        self.lidar_ms_last = fr["elapsed_ms"]
        self.lidar_ms_sum += fr["elapsed_ms"]
        with self.lock:
            self.lidar_scan = {"t": round(t_sim, 2), "pose": [round(x, 3), round(y, 3),
                                                              round(z, 3), round(yaw, 4)],
                               "n_hits": int(fr["n_hits"]), "n_rays": int(fr["n_rays"]),
                               "hit_xyz": np.round(fr["hit_xyz"], 2)}
            STATE["lidar"] = {"enabled": True, "params": self.lidar_params.to_dict(),
                              "n_scans": self.lidar_n_scans,
                              "scan_ms_last": round(self.lidar_ms_last, 3),
                              "scan_ms_mean": round(self.lidar_ms_sum / self.lidar_n_scans, 3),
                              "cloud_n": len(self.lidar_cloud),
                              "map": self.lidar_map.stats()}

    # ---- 票 216：3D 雷达单帧扫描（任务线程内按仿真时钟调用；engine=本任务线程构造） ----

    def _lidar3d_tick(self, t_sim: float, engine) -> None:
        """rate_hz 节流后的 3D 扫描：GPU 深度反投影 → 点云累积（250k 上限）+ 虚拟射线
        喂 GridMap（零额外 mj_ray）+ 扫描帧入环（seq 增量）+ STATE 摘要刷新。"""
        from lidar3d import azimuth_rays_z

        d = self.env.data
        x, y, z = float(d.qpos[0]), float(d.qpos[1]), float(d.qpos[2])
        yaw = quat_yaw(float(d.qpos[3]), float(d.qpos[4]), float(d.qpos[5]), float(d.qpos[6]))
        eye = (x, y, z + 0.10)  # 背负式挂高（t212 精度/自遮挡实证口径，_cam_tick 同源）
        fr = engine.scan(d, np.asarray(eye, dtype=np.float64), yaw)
        # 票 218：若本任务启用了 M3 局部避障，直接将 10Hz 3D 扫描点喂入滑动占据窗
        if self._avoid_ctrl is not None:
            self._avoid_ctrl.update_scan(fr["hit_xyz"], x, y, z, t_sim)
        added = self.lidar3d_cloud.integrate(fr["hit_xyz"])
        ep2d, hit2d = azimuth_rays_z(fr["hit_xyz"], eye, self.lidar3d_params.range_m)
        self.lidar3d_map.integrate(x, y, ep2d, hit2d)
        self.lidar3d_n_scans += 1
        ms = fr["elapsed_ms"]
        self.lidar3d_ms_sum += ms
        if len(self.lidar3d_traj) < 20000:
            self.lidar3d_traj.append([round(t_sim, 2), round(x, 3), round(y, 3), round(z, 3)])
        # 扫描帧入环（seq 增量；负载=b64 int16 cm——1.2 万点 ~74KB，JSON 数组 ~0.9MB 不可接受）
        self._lidar3d_frame_seq += 1
        frame = {"seq": self._lidar3d_frame_seq, "t": round(t_sim, 2),
                 "pose": [round(x, 3), round(y, 3), round(z, 3), round(yaw, 4)],
                 "eye": [round(v, 3) for v in eye],
                 "n_hits": int(fr["n_hits"]), "n_rays": int(fr["n_rays"]),
                 "points_b64": pts_b64_cm(fr["hit_xyz"]),
                 "scan_ms": round(ms, 3)}
        with self.lock:
            self.lidar3d_frames.append(frame)
            STATE["lidar3d"] = {"enabled": True, "params": self.lidar3d_params.to_dict(),
                                "n_scans": self.lidar3d_n_scans,
                                "scan_ms_last": round(ms, 3),
                                "scan_ms_mean": round(self.lidar3d_ms_sum / self.lidar3d_n_scans, 3),
                                "cloud_n": len(self.lidar3d_cloud),
                                "cloud_full": bool(self.lidar3d_cloud.full),
                                "cloud_added_last": int(added),
                                "map": self.lidar3d_map.stats()}

    # ---- 票 170B：ego 取景（任务线程内按仿真时钟调用，2Hz 节流） ----

    CAM_W, CAM_H, CAM_FOVY, CAM_ELEV_DEG, CAM_RATE_HZ = 480, 270, 45.0, -18.0, 2.0

    def _cam_tick(self, t_sim: float, cam_renderer) -> None:
        """ego 相机帧:free camera 眼=狗位姿(base_z+0.10,标定探针 t170b/calib_ego_cam
        实证),视线=体朝向 yaw/俯角 −18°,自体隐藏(geomgroup 2/3=机器人,场景组 1 保留
        ——杆塔语义,防自遮挡);JPEG b64 + 相机位姿随帧下发(锚框投影在平台侧)。
        票 216 红线⑤：cam_renderer 由 _run 任务线程构造并传入（原 self._cam_renderer
        跨任务缓存=票 212 T2 实测 WGL 静默损坏面，随本票一并消除）。"""
        if cam_renderer is None:
            return
        if t_sim - self._last_cam_t < 1.0 / self.CAM_RATE_HZ - 1e-9:
            return
        self._last_cam_t = t_sim
        import io

        d = self.env.data
        x, y = float(d.qpos[0]), float(d.qpos[1])
        base_z = float(d.qpos[2])
        yaw = quat_yaw(*(float(v) for v in d.qpos[3:7]))
        eye = (x, y, base_z + 0.10)
        az = -math.degrees(yaw) - 90.0
        el = self.CAM_ELEV_DEG
        fwd = np.array([-math.sin(math.radians(az)) * math.cos(math.radians(el)),
                        -math.cos(math.radians(az)) * math.cos(math.radians(el)),
                        math.sin(math.radians(el))])
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = np.asarray(eye) + fwd * 1.2
        cam.distance = 1.2
        cam.azimuth = az
        cam.elevation = el
        opt = mujoco.MjvOption()
        opt.geomgroup[2] = 0   # 机器人组隐藏(标定实证:robot geoms=组 2/3,场景=组 1)
        opt.geomgroup[3] = 0
        cam_renderer.update_scene(d, camera=cam, scene_option=opt)
        rgb = cam_renderer.render().copy()
        from PIL import Image

        buf = io.BytesIO()
        Image.fromarray(rgb).save(buf, format="JPEG", quality=70)
        with self.lock:
            self._cam_frame = {"b64": base64.b64encode(buf.getvalue()).decode("ascii"),
                               "w": self.CAM_W, "h": self.CAM_H, "fovy": self.CAM_FOVY,
                               "eye": [round(v, 3) for v in eye],
                               "yaw_deg": round(math.degrees(yaw), 1),
                               "elev_deg": el, "t": round(t_sim, 2)}

    # ---- 票119：生效配置解析（CLI 显式 > runtime 下发 > 内置默认） ----

    def _cfg(self) -> dict:
        ctrl = (self.runtime or {}).get("control") or {}
        cmd = (self.runtime or {}).get("command") or {}
        safety = (self.runtime or {}).get("safety") or {}
        return {
            "ctrl_dt_s": float(ctrl.get("ctrl_dt_s", CTRL_DT)),
            "action_clip": float(ctrl.get("action_clip", ACTION_CLIP)),
            "cmd_low": np.asarray(cmd.get("cmd_low", CMD_LOW), dtype=np.float64),
            "cmd_high": np.asarray(cmd.get("cmd_high", CMD_HIGH), dtype=np.float64),
            "cmd_timeout_s": float(self.cmd_timeout if self.cmd_timeout is not None
                                   else safety.get("watchdog_timeout_s", WATCHDOG_TIMEOUT_S)),
            "fence_m": float(self.fence if self.fence is not None
                             else safety.get("fence_default_m", FENCE_DEFAULT_M)),
            "max_task_s": float(self.max_task_s if self.max_task_s is not None
                                else safety.get("max_task_s", MAX_TASK_S)),
        }

    def runtime_summary(self) -> dict:
        """生效配置摘要（/health 与 /api/v1/state 暴露，验收口径）。"""
        cfg = self._cfg()
        return {
            "source": "runtime" if self.runtime else "default",
            "schema_version": (self.runtime or {}).get("schema_version"),
            "robot": (self.runtime or {}).get("robot"),
            # 票 214：档案槽位透出（None=旧 npz-only 协议）
            "profile": STATE.get("profile"),
            "policy_backend": STATE.get("policy_backend"),
            "ctrl_dt_s": cfg["ctrl_dt_s"],
            "control_hz": round(1.0 / cfg["ctrl_dt_s"]),
            "action_clip": cfg["action_clip"],
            "cmd_low": [float(v) for v in cfg["cmd_low"]],
            "cmd_high": [float(v) for v in cfg["cmd_high"]],
            "cmd_timeout_s": cfg["cmd_timeout_s"],
            "fence_m": cfg["fence_m"],
            "max_task_s": cfg["max_task_s"],
        }

    def apply_meta(self, name: str | None, manifest: dict | None, runtime: dict | None) -> dict:
        """票119：装载 policy_manifest + policy_runtime 侧车（与已部署 npz 同版本）。"""
        for tag, doc in (("manifest", manifest), ("runtime", runtime)):
            robot = (doc or {}).get("robot")
            if robot and not str(robot).endswith(self.robot):
                raise ValueError(f"{tag}.robot={robot!r} 与网关机型 unitree_{self.robot} 不符")
        with self.lock:
            self.manifest = manifest
            self.runtime = runtime
            STATE["fence"] = self._cfg()["fence_m"]  # 围栏生效值随配置刷新（收养/验收可见）
        return {"ok": True, "applied": self.runtime_summary()}

    def _clamp_cmd(self, v: np.ndarray) -> np.ndarray:
        cfg = self._cfg()
        return np.clip(v, cfg["cmd_low"], cfg["cmd_high"])

    def deploy(self, name: str, npz_bytes: bytes) -> dict:
        z = np.load(io.BytesIO(npz_bytes))
        for k in ("W0", "b0", "W1", "b1", "W2", "b2"):
            assert k in z.files, f"策略包缺 {k}"
        sha256 = hashlib.sha256(npz_bytes).hexdigest()  # 票123：对账回执
        with self.lock:
            # 票 214：显式 npz 下发=切回旧协议（清档案槽位与 PD 覆盖，既有行为逐位不变）
            self.runner = None
            self.env.set_profile_control(None)
            STATE["profile"] = None
            STATE["policy_backend"] = None
            self.policy_npz = {k: z[k].astype(np.float32) for k in z.files}
            self.policy_name = name
            STATE["policy"] = name
            STATE["policy_sha256"] = sha256
            STATE["robot"] = self.robot
            # 票 124/130 契约双兼容：obs_dim 即判据——47=相位观测开、234=相位+高度扫描开、
            # 45=关（v1 旧包照常）。任务运行中禁切（env obs 维度切换须在 reset 前），
            # 运行中部署沿用当前模式。
            obs_dim = int(z["W0"].shape[1])
            if self._thread is None or not self._thread.is_alive():
                hs.apply_obs_switch(self.env, obs_dim)
            STATE["gait_phase"] = bool(obs_dim >= 47)
        return {"ok": True, "obs_dim": obs_dim, "act_dim": int(z["W2"].shape[0]),
                "sha256": sha256}

    def _get_prior_tmap(self, prior_map_dir: str | None):
        """票 218：按需装载并缓存先验地图 2.5D 可通行性代价图（供 M3 局部避障防跌落掩码与重规划）。"""
        pdir = prior_map_dir or self._default_prior_map_dir
        if not pdir:
            return None
        key = str(Path(pdir).resolve())
        if key not in self._prior_tmap_cache:
            from traversability import load_or_build_traversability

            tmap, _ = load_or_build_traversability(Path(pdir))
            self._prior_tmap_cache[key] = tmap
        return self._prior_tmap_cache[key]

    def start_task(self, feature: str | None, cmd: np.ndarray, duration_s: float,
                   rt_factor: float | None, waypoints: list | None = None,
                   loop: bool = False, v_cmd: float = 0.5, budget_s: float | None = None,
                   spawn_enu: list | None = None,
                   lookahead_m: float | None = None,
                   free_roam: bool = False,
                   local_avoidance: bool = False,
                   prior_map_dir: str | None = None,
                   goals_enu: list | None = None) -> dict:
        if self.policy_npz is None and self.runner is None:
            raise RuntimeError("未部署策略（先 POST /api/v1/policy/deploy 或 --profile 档案装载）")
        if self._thread and self._thread.is_alive():
            raise RuntimeError("已有任务在执行")
        # 票 117：航点任务（场景模式）——跟随器在此构造，_run 逐控制步取 eff 指令
        follower = None
        avoid_ctrl = None
        spawn = ([float(spawn_enu[0]), float(spawn_enu[1]),
                  float(spawn_enu[2]) if len(spawn_enu) > 2 else 0.0]
                 if (spawn_enu and self.scene) else None)
        if waypoints:
            if not self.scene:
                raise ValueError("waypoints 任务需 --scene 场景模式（走廊环境无场景系航点语义）")
            from waypoint_nav import PursuitConfig, WaypointFollower

            # 票 181：网关维持既有口径（判负收口——十轮 A/B 全谱=W1 不可走系策略域,
            # 计划侧杠杆无一组合达成且基线锚有微扰;carrot/护盾/停摆助挂基建入库缺省关,
            # 复开条件见票面执行记录「复开面」节）。
            fl = (self.runner.follower_cfg if self.runner is not None else None) or {}
            cfg_kw = {"v_cmd": v_cmd}
            if fl.get("steer") == "pure_pursuit":
                # 票 214：档案 follower 节映射（pure_pursuit=票 213 定案④：vy≡0、巡航
                # v_cmd 缺省 0.6 带 [0.55,0.75] 内钳幅、v_min=0.45 地板、r_reach=1.0、
                # 枢转带、Ld=2.5、kp_yaw）；任务体缺省 v_cmd=0.5 亦被钳入带（>0.55）。
                band = fl.get("v_band") or [0.55, 0.75]
                cfg_kw = {
                    "v_cmd": float(np.clip(v_cmd, float(band[0]), float(band[1]))),
                    "steer": "pure_pursuit",
                    "v_min": float(fl["v_min"]),
                    "tolerance": float(fl["reach_radius"]),
                    "slow_radius": float(fl.get("slow_radius", 1.2)),
                    "lookahead_m": float(fl["lookahead_m"]),
                    "yaw_gain": float(fl["kp_yaw"]),
                    "pivot_enter_deg": float(fl["pivot_enter_deg"]),
                    "pivot_exit_deg": float(fl["pivot_exit_deg"]),
                    "pivot_wyaw_lo": float(fl["pivot_wyaw_lo"]),
                    "pivot_wyaw_hi": float(fl["pivot_wyaw_hi"]),
                    # pure_pursuit 指令域：vy 恒 0（上下界同值=结构性钳死）、wyaw ±1.0
                    "cmd_low": np.array([0.0, 0.0, -1.0]),
                    "cmd_high": np.array([float(band[1]), 0.4, 1.0]),
                }
            if lookahead_m is not None:   # 票 209 刀 3:custom 计划路径 carrot(平台侧注入;
                                          # 缺省 None=既有口径逐位不变,loop/coverage 零触;
                                          # 票 214:档案 Ld 之上任务体显式值仍最高优先)
                cfg_kw["lookahead_m"] = float(lookahead_m)
            follower = WaypointFollower(
                [[float(p[0]), float(p[1])] for p in waypoints],
                cfg=PursuitConfig(**cfg_kw), loop=loop)
            # 票 172：spawn_enu 任务体覆盖（雷达页地图点选自选出生点）；缺省 None = dog_loop.json
            # 固化 spawn，既有行为逐位不变。env.reset 支持 options={"spawn"}（env_scene 既有契约）。
            spawn_wp = spawn if spawn is not None else self.env.default_spawn
            follower.reset(spawn_wp[0], spawn_wp[1], spawn_wp[2] if len(spawn_wp) > 2 else 0.0)
            follower.set_start_segment([spawn_wp[0], spawn_wp[1]])
            spawn = spawn_wp
            duration_s = float(budget_s if budget_s is not None else duration_s)
            if local_avoidance:
                # 票 218（票 217 定案 3）：M3 局部滑动窗 + 双级避障控制器
                from local_avoidance import LocalAvoidanceController

                tmap = self._get_prior_tmap(prior_map_dir)
                avoid_ctrl = LocalAvoidanceController(
                    follower, prior_tmap=tmap, goals_enu=goals_enu, loop=loop
                )
        with self.lock:
            self._task_seq += 1
            task_id = f"task-{self._task_seq:04d}"
            self.feature = feature or "flat"
            self.cmd = cmd
            self.log_rows = []
            self._avoid_ctrl = avoid_ctrl
            self._active_waypoints = [[float(p[0]), float(p[1])] for p in waypoints] if waypoints else []
            self._last_scan_t = -1e9  # 票 118：任务重开即重新扫描（仿真时钟每任务从 0 起）
            # 票 216：3D 扫描/ego 节流游标同口径复位——仿真时钟每任务从 0 重启，跨任务残留
            # 游标会把 tick 冻结到旧任务时刻（_cam_tick 残留=既有隐性冻结 bug，随本票收口）
            self._last_lidar3d_t = -1e9
            self._last_cam_t = -1e9
            # 票89：流式看门狗按任务重置——一次性 cmd 闭环(run_velocity.ps1/eval)永不受上一任务影响
            self._armed = False
            STATE["watchdog_zeroed"] = False
            # 票 124 刀 2：FSM 随任务重置（e_stop 不跨任务残留；恢复需显式指令是任务内语义）
            self.fsm = type(self.fsm)()
            STATE["fsm"] = "stand"
        STATE["result"] = None
        STATE["task_id"] = task_id
        STATE["nav"] = {"waypoints": len(waypoints) if waypoints else 0, "loop": loop,
                        "wp_index": 0, "laps": 0, "done": False} if waypoints else None
        self._thread = threading.Thread(target=self._run,
                                        args=(task_id, duration_s, rt_factor or self.rt_factor, follower,
                                              spawn, free_roam, avoid_ctrl),
                                        daemon=True)
        self._thread.start()
        return {"ok": True, "task_id": task_id,
                "feature": self.feature,
                **({"scene": self.scene, "nav": "waypoints",
                    "local_avoidance": bool(avoid_ctrl is not None)} if waypoints else {})}

    def _forward(self, obs: np.ndarray) -> np.ndarray:
        z = self.policy_npz
        h = np.tanh(obs @ z["W0"].T + z["b0"])
        h = np.tanh(h @ z["W1"].T + z["b1"])
        return h @ z["W2"].T + z["b2"]

    def _run(self, task_id: str, duration_s: float, rt_factor: float, follower=None, spawn=None,
             free_roam: bool = False, avoid_ctrl=None):
        cfg = self._cfg()  # 票119：任务开始时快照生效配置（任务内确定，meta 后续变更不追溯）
        dt = cfg["ctrl_dt_s"]
        env = self.env
        if follower is not None:
            # 票 117 航点任务：场景模式 reset（spawn 缺省固化于 dog_loop.json；票 172 任务体
            # spawn_enu 覆盖经 options={"spawn"} 注入），指令由跟随器逐步产生；
            # 看门狗/软围栏不参与（围栏是走廊系遥操作安全语义，场景系无定义——留痕说明）
            opts = {"spawn": spawn} if spawn is not None else None  # 票 172：None=既有行为逐位不变
            obs, info = env.reset(seed=5150, options=opts)
        else:
            opts_cmd: dict = {"feature": self.feature, "cmd": self.cmd.tolist()}
            if spawn is not None:  # 票 218：场景遥操作建图（free_roam）支持显式 spawn_enu
                opts_cmd["spawn"] = spawn
            obs, info = env.reset(seed=5150, options=opts_cmd)
        if self.runner is not None:
            self.runner.reset()  # 票 214：历史帧/上一动作随任务清零（obs 闭环连续性）
        # 票 216 红线⑤：全部渲染器在本任务线程内构造、finally 关闭（3D 深度引擎+ego 相机；
        # 跨线程/跨任务复用 = WGL 上下文静默损坏面，t212 T2/T2b 实测——引擎构造 ~0.3s
        # 为任务启动一次性开销，T3 四连任务全过口径）。
        lidar3d_engine = None
        if self.lidar3d_params is not None:
            from lidar3d import DepthLidar3DEngine

            lidar3d_engine = DepthLidar3DEngine(env.model, self.lidar3d_params)
        cam_renderer = None
        if self.cam_enabled:
            cam_renderer = mujoco.Renderer(env.model, height=self.CAM_H, width=self.CAM_W)
        max_steps = int(min(duration_s, cfg["max_task_s"]) / dt)
        t_start = time.time()
        result = None
        prev_v = (0.0, 0.0)  # 票 179 刀 3:世界系实际速度(prev step info,eval 工具同口径)
        pos_hist: list[tuple[float, float]] = []
        try:
            for i in range(max_steps):
                with self.lock:
                    # 票89：生效指令 = self.cmd 经看门狗（流式静默回零）与软围栏（朝外钳零）两级修正
                    eff = self.cmd.copy()
                    watchdog_hit = self._armed and (time.time() - self._last_cmd_ts) > cfg["cmd_timeout_s"]
                    if watchdog_hit:
                        eff[:] = 0.0
                    # reset info 无 x/y（只有 step info 有）——首步按 0 处理
                    x_prev, y_prev = float(info.get("x", 0.0)), float(info.get("y", 0.0))
                    fence_hit = False
                    if follower is not None:
                        # 票 117：航点任务——跟随器桥 L3→L1（场景系位姿 → 三维速度指令）
                        # 票 179 刀 3 两处桥装缺口修复:①yaw 提取旧内联式 den=x²+y² 把
                        #   |yaw|>90° 体朝向折回锐角(W1 E2E 实证:体朝 -163.6° 被读成
                        #   -15.8°,err 恒入不了转体阈,指令平稳原地打滑 300s)→ quat_yaw
                        #   单一来源;②世界系速度反馈漏传——crab 律=「速度矢量纯追踪」
                        #   (waypoint_nav 头注/t117 定案),eval_scene_loop/eval_coverage
                        #   两处证据工具均传 prev_v,网关缺省漏传 → psi_v 退回体朝向,
                        #   蟹行体漂即误判航向差。语义=对齐已验证评测口径,非新杠杆。
                        yaw = quat_yaw(*(float(v) for v in env.data.qpos[3:7]))
                        if avoid_ctrl is not None:
                            # 票 218（票 217 定案 3）：M3 双级局部避障（无障 3m 直通 M1 pure_pursuit；
                            # 遇障重规划 + B2 原语 DWA 护栏；封路 ≥3s 主动站定终局 blocked）
                            nav = avoid_ctrl.step(
                                float(env.data.qpos[0]), float(env.data.qpos[1]), yaw,
                                prev_v[0], prev_v[1], i * dt)
                            eff = np.asarray(nav["cmd"])[:3].copy()
                            watchdog_hit = False
                            self._active_waypoints = avoid_ctrl.active_waypoints
                            STATE["nav"] = {
                                "waypoints": len(avoid_ctrl.follower.wps),
                                "loop": avoid_ctrl.loop,
                                "wp_index": nav["wp_index"],
                                "laps": nav["laps"],
                                "wp_dist": round(float(nav["wp_dist"]), 3),
                                "done": bool(nav["done"] and not avoid_ctrl.loop),
                                "avoid_mode": nav.get("avoid_mode"),
                                "replan_count": int(nav.get("replan_count", 0)),
                                "local_obs_cells": int(nav.get("local_obs_cells", 0)),
                                "blocked_s": float(nav.get("blocked_s", 0.0)),
                            }
                            if nav.get("blocked"):
                                eff[:] = 0.0
                                result = "blocked"
                            elif nav["done"] and not avoid_ctrl.loop:
                                result = "nav_completed"
                        else:
                            nav = follower.update(float(env.data.qpos[0]), float(env.data.qpos[1]), yaw,
                                                  prev_v[0], prev_v[1])
                            # 票 205 刀 14：cmd 契约 4 通道（第 4 通道=psi_d 腿向参考）——网关 3 维
                            # 消费面切片（obs[6:9]/set_phase_cmd/fsm；cmd[0..2] 数值逐位不变=行为零变更）
                            eff = np.asarray(nav["cmd"])[:3].copy()
                            watchdog_hit = False
                            STATE["nav"] = {"waypoints": len(follower.wps), "loop": follower.loop,
                                            "wp_index": nav["wp_index"], "laps": nav["laps"],
                                            "wp_dist": round(float(nav["wp_dist"]), 3),
                                            "done": bool(nav["done"] and not follower.loop)}
                            if nav["done"] and not follower.loop:
                                result = "nav_completed"
                    elif cfg["fence_m"] > 0.0:
                        if x_prev >= cfg["fence_m"] and eff[0] > 0.0:
                            eff[0] = 0.0
                            fence_hit = True
                        if x_prev <= -cfg["fence_m"] and eff[0] < 0.0:
                            eff[0] = 0.0
                            fence_hit = True
                        if y_prev >= cfg["fence_m"] and eff[1] > 0.0:
                            eff[1] = 0.0
                            fence_hit = True
                        if y_prev <= -cfg["fence_m"] and eff[1] < 0.0:
                            eff[1] = 0.0
                            fence_hit = True
                    # 票 124 刀 2：FSM 三态门（stand/walk 滞回切换；e_stop 输出恒零且相位随
                    # eff=0 自动冻结——刀 1 同机制）。gait off 时零消耗（纯状态标注透传）。
                    fsm_state, eff = self.fsm.update(eff)
                    if self.runner is None:
                        obs[6:9] = eff  # obs 布局: 0-2 重力投影, 3-5 gyro, 6-8 cmd（三维完整下发，副本核心差异）
                    # 票 124 刀 1：相位发生器输入 = 实际生效指令（看门狗/围栏/e_stop 修正后的 eff；
                    # eff 归零即相位冻结）。gait off 时 env 不消费，行为不变。
                    env.set_phase_cmd(eff)
                if self.runner is not None:
                    # 票 214：档案推理路径（obs 按档案组装+后端前向+档案裁剪，红线① ±100；
                    # env._obs 本地布局不消费，PD 内环已经 set_profile_control 随档案走）
                    action = self.runner.act(env, eff)
                else:
                    action = np.clip(self._forward(obs), -cfg["action_clip"], cfg["action_clip"])
                obs, r, term, trunc, info = env.step(action)
                prev_v = (float(info.get("vx", 0.0)), float(info.get("vy", 0.0)))
                d = env.data
                g1 = d.contact.geom1[: d.ncon] if d.ncon else ()
                g2 = d.contact.geom2[: d.ncon] if d.ncon else ()
                contacts = [bool(np.any(g1 == g) or np.any(g2 == g)) for g in env.foot_gids]
                with self.lock:
                    STATE.update(t=round(i * dt, 2), base_z=round(float(d.qpos[2]), 3),
                                 quat=[round(float(v), 4) for v in d.qpos[3:7]],
                                 cmd_vx=round(float(eff[0]), 2), cmd_vy=round(float(eff[1]), 2),
                                 cmd_wyaw=round(float(eff[2]), 2),
                                 vx=round(info["vx"], 3), vy=round(info["vy"], 3), wz=round(info["wz"], 3),
                                 x=round(info["x"], 2), y=round(info["y"], 2), rms=round(info["rms"], 3),
                                 tilt_deg=round(info["tilt_deg"], 1),
                                 fence_hit=fence_hit, watchdog_zeroed=bool(watchdog_hit),
                                 fsm=fsm_state,  # 票 124 刀 2：三态透出（前端/巡检可见）
                                 joint_pos=[round(float(v), 3) for v in d.qpos[env.qa]],
                                 foot_contacts=contacts)
                    self.log_rows.append([
                        round(i * dt, 2), STATE["cmd_vx"], STATE["cmd_vy"], STATE["cmd_wyaw"],
                        STATE["vx"], STATE["vy"], STATE["wz"], STATE["base_z"], STATE["tilt_deg"],
                        round(info["rms"], 3)] + STATE["joint_pos"])
                    # 票 214 决策⑤：50Hz 逐物理帧环（slim 帧=关节角+基座位姿+即时运动态，
                    # ~350B/帧）——ws 侧按 seq 增量拉取，传输抖动免疫（1.8s 积压上限）
                    self._frame_seq += 1
                    self.frames.append({
                        "seq": self._frame_seq, "t": STATE["t"],
                        "x": STATE["x"], "y": STATE["y"], "z": STATE["base_z"],
                        "quat": STATE["quat"], "joint_pos": STATE["joint_pos"],
                        "foot_contacts": STATE["foot_contacts"],
                        "cmd": [STATE["cmd_vx"], STATE["cmd_vy"], STATE["cmd_wyaw"]],
                        "vx": STATE["vx"], "vy": STATE["vy"], "wz": STATE["wz"],
                        "tilt_deg": STATE["tilt_deg"], "fsm": STATE["fsm"],
                        "nav": dict(STATE["nav"]) if STATE["nav"] else None})
                if follower is not None:
                    # 票 117：航点任务终局口径——全部抵达=nav_completed；预算耗尽=nav_timeout；
                    # 20s 窗口位移<0.05m=stuck（覆盖一次完整枢转，3s 实测误判）；跌倒=fall
                    x, y = float(info["x"]), float(info["y"])
                    pos_hist.append((x, y))
                    if len(pos_hist) > 1000:
                        pos_hist.pop(0)
                        if result is None and np.hypot(x - pos_hist[0][0], y - pos_hist[0][1]) < 0.05:
                            result = "stuck"
                # 票 118：雷达扫描（--lidar 开启时；仿真时钟节流，rt_factor 无关）
                if self.lidar_params is not None:
                    t_now = i * dt
                    if t_now - self._last_scan_t >= 1.0 / self.lidar_params.rate_hz - 1e-9:
                        self._lidar_tick(t_now)
                        self._last_scan_t = t_now
                # 票 216：3D 扫描（--lidar3d 开启时；仿真时钟 rate_hz 节流，engine=本线程构造）
                if lidar3d_engine is not None:
                    t_now = i * dt
                    if t_now - self._last_lidar3d_t >= 1.0 / self.lidar3d_params.rate_hz - 1e-9:
                        self._lidar3d_tick(t_now, lidar3d_engine)
                        self._last_lidar3d_t = t_now
                # 票 170B：ego 取景（--cam 开启时；仿真时钟 2Hz 节流，同 lidar 口径）
                if self.cam_enabled:
                    self._cam_tick(i * dt, cam_renderer)
                if term or (trunc and follower is None and not free_roam):
                    # 票 118：航点任务不因 episode 截断(10s 硬截断,max_ep_steps 默认 500)提前结束——
                    # env 不自复位,eval_scene_loop 同口径跨截断继续步进;预算耗尽(max_steps)仍是
                    # nav_timeout,卡滞/跌倒照常终局。走廊 cmd 任务保持既有 10s 语义(续期监视器依赖)。
                    # 票 216：free_roam 场景 cmd 任务同口径跨截断连续步进（遥操作建图自由巡游
                    # 语义——10s 截断回位姿会打断建图巡游；fall 照常终局）。缺省 False=既有口径。
                    if follower is not None and result is None and not term:
                        result = "nav_timeout"
                    elif result is None or term:
                        result = info.get("terminal_result", "timeout")
                    break
                if result in ("nav_completed", "blocked"):
                    break
                target = (i + 1) * dt / rt_factor
                delay = t_start + target - time.time()
                if delay > 0:
                    time.sleep(delay)
        finally:
            self._avoid_ctrl = None
            # 票 216 红线⑤：渲染器随任务线程收口（跨任务复用=静默损坏面）
            if lidar3d_engine is not None:
                lidar3d_engine.close()
            if cam_renderer is not None:
                cam_renderer.close()
        with self.lock:
            # 票 181：航点任务预算自然耗尽=nav_timeout（头注终局口径四态,旧代码此路
            # 落 timeout 与注释不符;旧场景恒以 stuck 先触发掩盖,realign 后狗保持移动
            # 而暴露——测试 test_waypoint_task_full_chain 抓出）。
            if result is None and follower is not None:
                result = "nav_timeout"
            STATE["result"] = result or "timeout"
            print(f"[gateway] {task_id} 结束: result={STATE['result']} rms={STATE['rms']:.3f}", flush=True)

    def export_csv(self) -> tuple[str, int]:
        import csv as _csv

        from io import StringIO

        buf = StringIO()
        w = _csv.writer(buf)
        w.writerow(["t", "cmd_vx", "cmd_vy", "cmd_wyaw", "vx", "vy", "wz", "base_z", "tilt_deg", "rms"] +
                   [f"q{i}" for i in range(12)])
        with self.lock:
            w.writerows(self.log_rows)
            n = len(self.log_rows)
        return buf.getvalue(), n


SIM = DeviceSim()


class Handler(BaseHTTPRequestHandler):
    # 票 214 决策⑤：HTTP/1.1 keepalive——平台 ws 50Hz 轮询 /api/v1/state 的通路前提
    # （本类所有响应恒带 Content-Length，持久化安全；旧协议调用方无感）。
    protocol_version = "HTTP/1.1"

    def _send(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):  # 静默默认访问日志
        pass

    def do_GET(self):
        if self.path == "/health":
            self._send(200, {"device_id": f"{SIM.robot}-sim-001", "robot": f"unitree_{SIM.robot}",
                             "mode": "sim-mock", "variant": "platform-velocity",
                             "status": "running" if (SIM._thread and SIM._thread.is_alive()) else "idle",
                             "policy": STATE["policy"], "protocol": "v1",
                             "scene": SIM.scene,  # 票 117：场景模式透出
                             "lidar": SIM.lidar_params.to_dict() if SIM.lidar_params else None,  # 票 118
                             "lidar3d": SIM.lidar3d_params.to_dict() if SIM.lidar3d_params else None,  # 票 216
                             "obstacles": SIM.obstacles,  # 票 218：静态路障摘要
                             "runtime": SIM.runtime_summary()})  # 票119：生效配置摘要
        elif self.path.startswith("/api/v1/state/frames"):  # 票 214 决策⑤：逐物理帧增量
            since = 0
            if "since=" in self.path:
                try:
                    since = int(self.path.split("since=")[-1].split("&")[0])
                except ValueError:
                    since = 0
            with SIM.lock:
                out = [f for f in SIM.frames if f["seq"] > since]
                last = SIM._frame_seq
            self._send(200, {"frames": out, "last": last})
        elif self.path == "/api/v1/state":
            with SIM.lock:
                payload = dict(STATE)
            payload["runtime"] = SIM.runtime_summary()  # 票119
            self._send(200, payload)
        elif self.path == "/api/v1/cam":  # 票 170B：最新 ego 帧（--cam 才有内容）
            with SIM.lock:
                frame = dict(SIM._cam_frame) if SIM._cam_frame else None
            self._send(200, {"enabled": SIM.cam_enabled, "frame": frame})
        elif self.path.startswith("/api/v1/logs/export"):
            csv_text, n = SIM.export_csv()
            body = csv_text.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="run_log.csv"')
            self.send_header("Content-Length", str(len(body)))  # 票 214：HTTP/1.1 keepalive 须显式判界
            self.end_headers()
            self.wfile.write(body)
            print(f"[gateway] 回流日志 {n} 行", flush=True)
        elif self.path == "/api/v1/profiles":  # 票 214：档案清单（切换面可见性）
            from policy_runner import list_profiles

            self._send(200, {"profiles": list_profiles(PKG_DIR),
                             "active": STATE.get("profile")})
        elif self.path == "/api/v1/lidar":
            # 票 118：最新扫描帧 + 摘要（扫描范围=配置值 / 实际命中=仿真结果，两口径分列）
            with SIM.lock:
                scan = SIM.lidar_scan
                if scan is not None:
                    scan = {**scan, "hit_xyz": scan["hit_xyz"].tolist()}
                summary = dict(STATE["lidar"])
            self._send(200, {"enabled": SIM.lidar_params is not None,
                             "params": SIM.lidar_params.to_dict() if SIM.lidar_params else None,
                             "n_scans": SIM.lidar_n_scans, "scan": scan, "summary": summary})
        elif self.path == "/api/v1/lidar/cloud":
            # 票 118：累积点云（b64 int16 cm 紧凑数组——设计点 2：避免 JSON 膨胀）
            import base64

            with SIM.lock:
                pts = SIM.lidar_cloud.array() if SIM.lidar_cloud is not None \
                    else np.zeros((0, 3), np.float32)
                meta = {"voxel": SIM.lidar_cloud.voxel if SIM.lidar_cloud is not None else None,
                        "seq": SIM.lidar_n_scans}
            cm = np.clip(np.round(pts.astype(np.float64) * 100.0), -32767, 32767).astype(np.int16)
            self._send(200, {"n": int(pts.shape[0]), "unit": "cm_int16", **meta,
                             "points_b64": base64.b64encode(cm.tobytes()).decode("ascii")})
        elif self.path == "/api/v1/lidar/map":
            # 票 118 L2：三态占据栅格快照（b64 uint8；已知位姿建图——非 SLAM）
            import base64

            with SIM.lock:
                if SIM.lidar_map is None:
                    self._send(200, {"enabled": False})
                    return
                g = SIM.lidar_map.snapshot()
                st = SIM.lidar_map.stats()
            self._send(200, {"enabled": True, **st,
                             "cells_b64": base64.b64encode(g.tobytes(order="C")).decode("ascii"),
                             "layout": "row=y asc, col=x asc, 0=unknown 1=free 2=occupied"})
        elif self.path == "/api/v1/lidar3d":
            # 票 216：最新 3D 扫描帧（b64 int16 cm 负载）+ 摘要
            with SIM.lock:
                frame = SIM.lidar3d_frames[-1] if SIM.lidar3d_frames else None
                summary = dict(STATE["lidar3d"])
            self._send(200, {"enabled": SIM.lidar3d_params is not None,
                             "params": SIM.lidar3d_params.to_dict() if SIM.lidar3d_params else None,
                             "n_scans": SIM.lidar3d_n_scans, "frame": frame, "summary": summary})
        elif self.path.startswith("/api/v1/lidar3d/frames"):
            # 票 216：扫描帧 seq 增量（票 214 帧环同口径——Windows 时钟粒度免疫）
            since = 0
            if "since=" in self.path:
                try:
                    since = int(self.path.split("since=")[-1].split("&")[0])
                except ValueError:
                    since = 0
            with SIM.lock:
                out = [f for f in SIM.lidar3d_frames if f["seq"] > since]
                last = SIM._lidar3d_frame_seq
            self._send(200, {"frames": out, "last": last})
        elif self.path == "/api/v1/lidar3d/cloud":
            # 票 216：累积点云（b64 int16 cm；满额=cloud_full 如实透出）
            with SIM.lock:
                pts = SIM.lidar3d_cloud.array() if SIM.lidar3d_cloud is not None \
                    else np.zeros((0, 3), np.float32)
                meta = {"voxel": SIM.lidar3d_cloud.voxel if SIM.lidar3d_cloud is not None else None,
                        "seq": SIM.lidar3d_n_scans,
                        "full": bool(SIM.lidar3d_cloud.full) if SIM.lidar3d_cloud is not None else False,
                        "max_points": SIM.lidar3d_params.max_points if SIM.lidar3d_params else None}
            self._send(200, {"n": int(pts.shape[0]), "unit": "cm_int16", **meta,
                             "points_b64": pts_b64_cm(pts)})
        elif self.path == "/api/v1/lidar3d/map":
            # 票 216 L2：虚拟射线喂入的三态栅格（与旧 2D 接口同形——GridMap 兼容口径）
            import base64

            with SIM.lock:
                if SIM.lidar3d_map is None:
                    self._send(200, {"enabled": False})
                    return
                g = SIM.lidar3d_map.snapshot()
                st = SIM.lidar3d_map.stats()
            self._send(200, {"enabled": True, **st,
                             "cells_b64": base64.b64encode(g.tobytes(order="C")).decode("ascii"),
                             "layout": "row=y asc, col=x asc, 0=unknown 1=free 2=occupied"})
        elif self.path == "/api/v1/maps":
            # 票 216：先验地图清单（assets/maps/<scene>/<map_id>/，meta.json 摘要）
            from scene_l0 import scenes_root
            from lidar3d import list_prior_maps, maps_root_for

            self._send(200, {"maps": list_prior_maps(maps_root_for(scenes_root()),
                                                     SIM.scene)})
        elif self.path == "/api/v1/nav/path":
            # 票 218：当前生效/重规划航点列 + 避障状态 + 静态路障清单
            with SIM.lock:
                wps = list(SIM._active_waypoints)
                nav = dict(STATE["nav"]) if STATE["nav"] else None
            self._send(200, {"waypoints": wps, "nav": nav, "obstacles": SIM.obstacles})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        try:
            if self.path.startswith("/api/v1/policy/deploy"):
                name = unquote(self.path.split("name=")[-1].split("&")[0]) or "unnamed"  # httpx params 会把 / 编码为 %2F
                self._send(200, SIM.deploy(name, body))
            elif self.path == "/api/v1/policy/meta":
                # 票119：manifest+runtime 侧车（与已部署 npz 同版本；npz-only 旧协议不发此端点）
                req = json.loads(body or b"{}")
                self._send(200, SIM.apply_meta(req.get("name"), req.get("manifest"),
                                               req.get("runtime")))
            elif self.path == "/api/v1/task":
                req = json.loads(body or b"{}")
                cmd = np.array([float(req.get("cmd_vx", 0.6)), float(req.get("cmd_vy", 0.0)),
                                float(req.get("cmd_wyaw", 0.0))])
                # 票 117：waypoints 航点任务（场景模式；缺省 None = 既有 cmd 任务，行为不变）
                # 票 218：local_avoidance / prior_map_dir / goals_enu（缺省 False/None 零影响）
                self._send(200, SIM.start_task(req.get("feature"), cmd,
                                               float(req.get("duration_s", 20.0)),
                                               float(req.get("rt_factor", 1.0)),
                                               waypoints=req.get("waypoints"),
                                               loop=bool(req.get("loop", False)),
                                               v_cmd=float(req.get("v_cmd", 0.5)),
                                               budget_s=(float(req["budget_s"])
                                                         if req.get("budget_s") is not None else None),
                                               spawn_enu=req.get("spawn_enu"),
                                               lookahead_m=(float(req["lookahead_m"])
                                                            if req.get("lookahead_m")
                                                            is not None else None),
                                               free_roam=bool(req.get("free_roam", False)),
                                               local_avoidance=bool(req.get("local_avoidance", False)),
                                               prior_map_dir=req.get("prior_map_dir"),
                                               goals_enu=req.get("goals_enu")))
            elif self.path == "/api/v1/cmd":
                req = json.loads(body or b"{}")
                with SIM.lock:
                    # 票89：钳幅到适配域 + 首次 POST 激活看门狗（流式遥操作语义）
                    SIM.cmd = SIM._clamp_cmd(np.array([float(req.get("vx", SIM.cmd[0])),
                                                       float(req.get("vy", SIM.cmd[1])),
                                                       float(req.get("wyaw", SIM.cmd[2]))]))
                    if not SIM._armed:
                        SIM._armed = True
                        STATE["watchdog_zeroed"] = False
                    SIM._last_cmd_ts = time.time()
                self._send(200, {"ok": True, "cmd": [round(v, 2) for v in SIM.cmd]})
            elif self.path == "/api/v1/profile":
                # 票 214：配置/API 级切换策略档案（缺省 npz-only 协议不发此端点，行为不变）
                req = json.loads(body or b"{}")
                self._send(200, SIM._load_profile(str(req.get("name"))))
            elif self.path == "/api/v1/task/stop":
                with SIM.lock:
                    STATE["result"] = "stopped"
                self._send(200, {"ok": True})
            elif self.path == "/api/v1/estop":
                # 票 124 刀 2：e_stop——即时清指令入 e_stop 态（任务不中断，eff 恒零；
                # 相位随 eff=0 冻结）；恢复需显式 /api/v1/resume
                with SIM.lock:
                    SIM.cmd = np.zeros(3)
                    state = SIM.fsm.estop()
                    STATE["fsm"] = state
                self._send(200, {"ok": True, "fsm": state})
            elif self.path == "/api/v1/resume":
                # 票 124 刀 2：e_stop → stand（显式恢复；新指令不自动解除）
                with SIM.lock:
                    state = SIM.fsm.resume()
                    STATE["fsm"] = state
                self._send(200, {"ok": True, "fsm": state})
            elif self.path == "/api/v1/maps/save":
                # 票 216：累积点云 → 先验地图落盘（assets/maps/<scene>/<map_id>/，
                # voxels.npz int16 + meta.json pose_source=sim_truth 强制——票 215 定案 5/7）
                req = json.loads(body or b"{}")
                if SIM.lidar3d_cloud is None or len(SIM.lidar3d_cloud) == 0:
                    raise RuntimeError("无累积点云可保存（--lidar3d 会话并完成扫描后可用）")
                from scene_l0 import scenes_root
                from lidar3d import save_prior_map, maps_root_for

                voxel = float(req.get("voxel") or SIM.lidar3d_params.voxel)
                with SIM.lock:
                    pts = SIM.lidar3d_cloud.array().copy()
                    n_scans = SIM.lidar3d_n_scans
                    traj = list(SIM.lidar3d_traj)
                r = save_prior_map(
                    pts, voxel, maps_root_for(scenes_root()), SIM.scene,
                    map_id=(str(req["map_id"]) if req.get("map_id") else None),
                    extra_meta={
                        "lidar3d": SIM.lidar3d_params.to_dict(),
                        "n_scans": n_scans,
                        "duration_s": traj[-1][0] if traj else 0.0,
                        "robot": SIM.robot,
                        "profile": STATE.get("profile"),
                        "trajectory": traj,
                        "coverage_m2_est": round(len(SIM.lidar3d_cloud) * voxel * voxel, 1),
                    })
                self._send(200, {"ok": True, **r})
            else:
                self._send(404, {"error": "not found"})
        except Exception as e:
            self._send(400, {"error": str(e)})


def serve(port: int = 8420, robot: str = "b2", fence: float | None = None,
          cmd_timeout: float | None = None, max_task_s: float | None = None,
          scene: str | None = None, lidar_json: str | None = None, cam: bool = False,
          profile: str | None = None, lidar3d_json: str | None = None,
          obstacles_json: str | None = None, prior_map_dir: str | None = None):
    global SIM
    SIM = DeviceSim(robot=robot, fence=fence, cmd_timeout=cmd_timeout, max_task_s=max_task_s,
                    scene=scene, lidar_json=lidar_json, cam=cam,
                    profile=profile, lidar3d_json=lidar3d_json,
                    obstacles_json=obstacles_json, prior_map_dir=prior_map_dir)  # 票 218：+路障/先验图
    STATE["fence"] = SIM._cfg()["fence_m"]
    httpd = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"[gateway] Mock 设备网关(velocity 副本) http://127.0.0.1:{port} (device {SIM.robot}-sim-001"
          + (f" scene={scene}" if scene else "")
          + (f" lidar={SIM.lidar_params.to_dict()}" if SIM.lidar_params else "")
          + (f" lidar3d={SIM.lidar3d_params.to_dict()}" if SIM.lidar3d_params else "")
          + (f" obstacles={len(SIM.obstacles)}" if SIM.obstacles else "") + ")", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", type=int, default=8420)
    ap.add_argument("--robot", choices=("b2", "go2"), default="b2")
    # 票119：缺省 None=未给 → 依 runtime 下发值/内置默认（0.0/0.5/30.0，与今日行为一致）
    ap.add_argument("--fence", type=float, default=None, help="软围栏半宽 m（显式给则优先于 runtime）")
    ap.add_argument("--cmd-timeout", type=float, default=None, help="流式 cmd 看门狗超时 s（显式给则优先于 runtime）")
    ap.add_argument("--max-task-s", type=float, default=None, help="单任务时长上限 s（显式给则优先于 runtime）")
    ap.add_argument("--scene", type=str, default=None, help="票 117：场景模式（assets/scenes/<name>），启用航点任务")
    ap.add_argument("--lidar", type=str, default=None,
                    help='票 118：雷达扫描参数 JSON（需 --scene），如 \'{"fov_deg":360,"range_m":12,'
                         '"rays":360,"layers":[-0.25],"rate_hz":10}\'')
    ap.add_argument("--lidar3d", type=str, default=None,
                    help='票 216：3D 深度反投影雷达参数 JSON（需 --scene；tier=mapping_std/'
                         'mapping_fine/patrol_light 预设+显式键覆盖），如 \'{"tier":"mapping_std"}\'')
    ap.add_argument("--cam", action="store_true",
                    help="票 170B：ego 取景相机（需 --scene；2Hz 480x270 JPEG）")
    ap.add_argument("--profile", type=str, default=None,
                    help="票 214：策略档案名（policies/<name>/profile.json；缺省 None=旧 npz-only 协议）")
    ap.add_argument("--obstacles", type=str, default=None,
                    help='票 218：未建图静态路障 JSON 列表（需 --scene），'
                         '如 \'[{"type":"box","pos":[0,-16],"size":[1.2,0.8,0.9],"yaw_deg":0}]\'')
    ap.add_argument("--prior-map", type=str, default=None,
                    help="票 218：先验地图目录路径（用于 M3 局部避障先验防跌落掩码与重规划）")
    a = ap.parse_args()
    serve(port=a.port, robot=a.robot, fence=a.fence, cmd_timeout=a.cmd_timeout,
          max_task_s=a.max_task_s, scene=a.scene, lidar_json=a.lidar, cam=a.cam,
          profile=a.profile, lidar3d_json=a.lidar3d,
          obstacles_json=a.obstacles, prior_map_dir=a.prior_map)
