"""M3 Real2Sim 环飞 runner。

两条路线（票据 21 参数化）：
  - 默认（无 scene 参数）：包装 v1 `scripts/linux/run_m3.sh`（v1 一字不改），场景 = m3_office0
    （Replica office_0 网格），证据 → .scratch/evidence/m3_ring/。
  - scene=<平台重建场景>：assets/scenes/<scene>/（scene_import 产物：model+worlds+flight_plan）
    → 平台自持 WSL 脚本 `m3_scene_flight.sh`（部署 ext4 → gz sim → PX4 x500 OFFBOARD 环飞），
    航线来自 flight_plan.json（scene_import 按场景 bbox 自适应建议，票45），真值评估 gz ground truth
    （C17 口径：假 GPS 漂移下以物理事实为准）。证据 → .scratch/evidence/m3_scene-<时间戳>/
    （票45 默认每跑唯一；evidence_name 参数可显式指定）。

运行期实时 trace 在 WSL ext4 ~/sim2real/m3_trace_live.csv（列 t_s,phase,x_ned,y_ned,z_ned,seq，
世界系 NED→ENU 换算后发布）；UNC 在 mirrored 网络不可达（C30），经 WslTail 回传。
资源令牌：gz-14540。flight_mode=wall_probe 为碰撞冒烟（航线指向墙,作证据不作门槛）。
"""
import json
import re
from dataclasses import dataclass
from pathlib import Path

from app.core.config import get_settings
from app.runners.trace_chain import run_wsl_trace_chain
from app.runners.scene_support import (  # noqa: F401 (load_flight_plan 旧导入路径兼容)
    is_indoor_plan,
    load_flight_plan,
    stamp_evidence,
)
from app.runners.trace_bridge import parse_ned_line
from app.services.orchestrator import RunnerContext

V1_SCRIPT_REL = "scripts/linux/run_m3.sh"
SCENE_SCRIPT_REL = "code/platform/backend/app/runners/assets/m3_scene_flight.sh"
EVIDENCE_SUBDIR = "m3_ring"
SCENE_EVIDENCE_SUBDIR = "m3_scene"
LIVE_TRACE = "m3_trace_live.csv"
_NAME_RE = re.compile(r"^[a-z][a-z0-9_-]*$")


@dataclass
class SceneFlightConfig:
    scene: str
    scene_dir: Path
    flight_mode: str  # ring | wall_probe
    evidence_name: str  # 证据子目录(.scratch/evidence/ 下),默认 m3_scene
    gz_spawn: list[float] | None  # 操作员覆盖 Gazebo 出生位姿(证据飞行稳定性;票据 24)
    ev_mode: bool  # C33/票39:室内场景(ring_kind=indoor)→EV 视觉定位注入+关 GPS 融合


def validate_params(params: dict, root: Path) -> tuple[int, SceneFlightConfig | None]:
    """纯参数校验（单测直测）。返回 (duration, scene_cfg|None)。"""
    duration = int(params.get("duration_s", 180))
    if not 60 <= duration <= 1200:
        raise ValueError(f"运行时长须在 60-1200s，收到 {duration}")

    scene = str(params.get("scene", "")).strip()
    if not scene:
        return duration, None
    if not _NAME_RE.match(scene):
        raise ValueError(f"scene 参数非法:{scene!r}(scene_import 入库的场景名,如 courtyard_recon)")
    scene_dir = root / "assets" / "scenes" / scene
    for rel in ("model/model.sdf", f"worlds/{scene}.sdf", "flight_plan.json"):
        if not (scene_dir / rel).is_file():
            raise ValueError(
                f"场景资产缺失:{scene_dir / rel}(先在场景管理向导跑 scene_import 入库)")
    flight_mode = str(params.get("flight_mode", "ring")).strip().lower()
    if flight_mode not in ("ring", "wall_probe"):
        raise ValueError(f"flight_mode 非法:{flight_mode!r}(ring / wall_probe)")
    if flight_mode == "wall_probe":
        plan = load_flight_plan(scene_dir / "flight_plan.json")
        if not plan.get("wall_probe"):
            raise ValueError(f"场景 {scene} 无碰撞冒烟靶点(scene_import 未找到 2-8m 撞面),不可用 wall_probe")
    # 证据目录默认沿用 m3_scene;多场景/多轮实飞(票据 24)用 evidence_name 分目录防覆盖
    evidence_name = str(params.get("evidence_name", "")).strip().strip("/")
    if evidence_name and not re.match(r"^[a-z0-9][a-z0-9_/-]*$", evidence_name):
        raise ValueError(f"evidence_name 非法:{evidence_name!r}(小写字母/数字/下划线/连字符/一级子目录)")
    gz_spawn = params.get("gz_spawn")
    if gz_spawn is not None:
        if (not isinstance(gz_spawn, list) or len(gz_spawn) != 3
                or not all(isinstance(v, (int, float)) for v in gz_spawn)):
            raise ValueError(f"gz_spawn 须为 [x,y,z] 数字列表,收到 {gz_spawn!r}")
    ev_mode = is_indoor_plan(load_flight_plan(scene_dir / "flight_plan.json"))
    return duration, SceneFlightConfig(scene=scene, scene_dir=scene_dir, flight_mode=flight_mode,
                                       evidence_name=evidence_name or stamp_evidence(SCENE_EVIDENCE_SUBDIR),
                                       gz_spawn=gz_spawn, ev_mode=ev_mode)


async def run_m3(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    duration, scene_cfg = validate_params(dict(ctx.params), root)
    if "gz-14540" not in ctx.resource_tokens:
        raise ValueError("M3 需要 gz-14540 资源令牌（SITL 实例互斥）")

    if scene_cfg is None:
        timeout_s = duration * 3 + 900
        ev_name = stamp_evidence(EVIDENCE_SUBDIR)  # 票45:每跑唯一,不再覆盖上一轮
        await run_wsl_trace_chain(
            ctx,
            script_rel=V1_SCRIPT_REL,
            env_assignments=[f"M3_EV_NAME={ev_name}"],
            script_args=[str(duration)],
            live_trace=LIVE_TRACE,
            parse_line=parse_ned_line,
            evidence_subdir=ev_name,
            timeout_s=timeout_s,
            log_head=f"M3 室内环飞启动：时长 {duration}s（看门狗 {timeout_s:.0f}s）",
        )
        return

    # 平台重建场景路线(票据 21):平台自持 WSL 脚本,v1 只读不动
    from app.core.config import win_to_wsl_path

    timeout_s = duration * 3 + 900
    scene_src_wsl = win_to_wsl_path(str(scene_cfg.scene_dir))
    # 票67:m3 trace=PX4 本地系(原点=boot=出生点)——出生世界系 ENU 随实时样本下发
    # (取数与 m3_scene_flight.sh SPAWN 同式:操作员覆盖 > gazebo_spawn_enu > spawn_enu;
    # 解析失败不阻塞飞行,仅实时监控不补偿,回放端 replay_spawn_enu 同源兜底)
    spawn_enu: tuple[float, float, float] | None = None
    try:
        plan = load_flight_plan(scene_cfg.scene_dir / "flight_plan.json")
        raw = scene_cfg.gz_spawn or plan.get("gazebo_spawn_enu") or plan["spawn_enu"]
        spawn_enu = (float(raw[0]), float(raw[1]), float(raw[2]))
    except (ValueError, OSError, TypeError, KeyError) as exc:
        await ctx.log(f"spawn_enu 解析失败（监控不补偿）: {exc}", level="warning")
    await run_wsl_trace_chain(
        ctx,
        script_rel=SCENE_SCRIPT_REL,
        env_assignments=[
            f"M3_EV_NAME={scene_cfg.evidence_name}",
            f"M3_SCENE={scene_cfg.scene}",
            f"M3_SCENE_SRC={scene_src_wsl}",
            f"M3_FLIGHT_MODE={scene_cfg.flight_mode}",
            f"M3_EV_MODE={1 if scene_cfg.ev_mode else 0}",
            *( [f"M3_GZ_SPAWN={','.join(str(v) for v in scene_cfg.gz_spawn)}"]
               if scene_cfg.gz_spawn else [] ),
        ],
        script_args=[str(duration)],
        live_trace=LIVE_TRACE,
        parse_line=parse_ned_line,
        evidence_subdir=scene_cfg.evidence_name,
        timeout_s=timeout_s,
        spawn_enu=spawn_enu,
        log_head=(
            f"M3 重建场景环飞启动：scene={scene_cfg.scene} mode={scene_cfg.flight_mode} "
            f"定位源={'EV·视觉(室内仿真等效完美VIO,票39)' if scene_cfg.ev_mode else 'GPS(户外)'} "
            f"时长 {duration}s（看门狗 {timeout_s:.0f}s）"
        ),
    )
