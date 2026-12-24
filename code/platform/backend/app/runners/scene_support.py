"""票43 链路场景泛化共享助手（m2a/m2b/m4f runner 共用）。

场景资产 = scene_import 产物 assets/scenes/<scene>/（model+worlds+flight_plan+网格），
出生点 = flight_plan 安全选址（scene_import 自由空间分析产物，票 21/24）+ 落地 z 档，
航线坐标系声明 = .waypoints 头部 `# SCENE <名>`（票据 33，None=走廊）。
票45 起兼管证据目录默认命名：stamp_evidence 基名+时间戳，每跑唯一不再互相覆盖。
"""
import json
import re
from datetime import datetime
from pathlib import Path

SCENE_NAME_RE = re.compile(r"^[a-z][a-z0-9_-]*$")
CORRIDOR_SCENE = "电力走廊（程序化）"
GROUND_SPAWN_Z = 0.2  # 落地出生高（indoor 档同款）：boot 位置确定 → planner 帧平移确定


def load_flight_plan(path: Path) -> dict:
    """flight_plan.json 读取与结构校验（纯函数,单测直测;m3 正典件,票45 起住本模块,
    m3.py re-export 保持旧导入路径）。"""
    try:
        plan = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"flight_plan.json 不可读:{path}({exc})") from exc
    for key in ("spawn_enu", "waypoints_enu"):
        if not isinstance(plan.get(key), list) or not plan[key]:
            raise ValueError(f"flight_plan 缺字段或为空:{key}")
    if len(plan["waypoints_enu"]) < 4:
        raise ValueError(f"flight_plan 航点过少:{len(plan['waypoints_enu'])}(需 ≥4)")
    for name in ("spawn_enu", *(f"wp{i}" for i in range(len(plan["waypoints_enu"])))):
        vec = plan["spawn_enu"] if name == "spawn_enu" else plan["waypoints_enu"][int(name[2:])]
        if len(vec) != 3:
            raise ValueError(f"航点坐标须为 [x,y,z]:{name}={vec}")
    return plan


def stamp_evidence(base: str, now: datetime | None = None) -> str:
    """默认证据目录 = 基名+时间戳（票45，治票42「每跑覆盖」尾段）。

    基名保留链路归属（m2b_loop/m3_scene/m4f_ext/m4f_scene…），时间戳后缀保证每跑
    唯一；显式 evidence_name 参数仍可完全覆盖（既有口径不变）。"""
    ts = (now or datetime.now()).strftime("%m%d-%H%M%S")
    return f"{base}-{ts}"


def validate_scene_dir(scene: str, root: Path) -> Path:
    """场景名 → 资产目录（缺任一产物即报错，错误信息指向 scene_import）。"""
    if not SCENE_NAME_RE.match(scene):
        raise ValueError(f"scene 参数非法:{scene!r}(scene_import 入库的场景名,如 courtyard_recon)")
    scene_dir = root / "assets" / "scenes" / scene
    for rel in ("model/model.sdf", f"worlds/{scene}.sdf", "flight_plan.json",
                "model/meshes/visual.obj"):
        if not (scene_dir / rel).is_file():
            raise ValueError(f"场景资产缺失:{scene_dir / rel}(先在场景管理向导跑 scene_import 入库)")
    return scene_dir


def ground_spawn(plan: dict, gz_spawn=None) -> list[float]:
    """落地出生 [x,y,z]：flight_plan 安全选址 (x,y) + 地面 z 档（票43 拍板）。

    planner 帧原点=上电位置，落地出生使航点/点云平移 −spawn 确定；outdoor 空中出生
    自由落体后上电位置不定（票据 24 实锤）不可用。gz_spawn=操作员覆盖（票据 24 口径）。
    票97 追加③:plan 显式携带 spawn_ground_z(编辑器保存时射线实测当地地面+0.2)则启用
    ——台地场景局部地面 2-4m,钉 0.2=机体生在台面下(用户实测实锤);缺省回退 0.2 档,
    legacy 场景零改动。
    """
    if gz_spawn is not None:
        if (not isinstance(gz_spawn, list) or len(gz_spawn) != 3
                or not all(isinstance(v, (int, float)) for v in gz_spawn)):
            raise ValueError(f"gz_spawn 须为 [x,y,z] 数字列表,收到 {gz_spawn!r}")
        return [float(v) for v in gz_spawn]
    s = plan.get("spawn_enu")
    if not isinstance(s, list) or len(s) != 3 or not all(isinstance(v, (int, float)) for v in s):
        raise ValueError(f"flight_plan spawn_enu 非法:{s!r}")
    gz = plan.get("spawn_ground_z")
    if isinstance(gz, (int, float)):
        return [float(s[0]), float(s[1]), float(gz)]
    return [float(s[0]), float(s[1]), GROUND_SPAWN_Z]


def is_indoor_plan(plan: dict) -> bool:
    """flight_plan 是否室内场景（C33/票39：indoor → EV 视觉定位注入 + 关 GPS 融合）。

    门控信号 = scene_import 产物的 ring_kind（indoor / envelope 等），缺失视为户外
    （v1 走廊链路与旧产物零改动）。"""
    return plan.get("ring_kind") == "indoor"


def parse_route_scene(path: Path) -> str | None:
    """.waypoints 头部 `# SCENE <名>` 声明（票据 33）；无声明 = None（走廊，v1 文件）。"""
    try:
        with open(path, encoding="utf-8") as f:
            for _ in range(10):
                line = f.readline()
                if not line:
                    break
                s = line.strip()
                if s.startswith("# SCENE "):
                    return s[len("# SCENE "):].strip()
                if s and not s.startswith("#"):
                    break  # 进正文仍未声明
    except OSError as exc:
        raise ValueError(f"航线文件不可读:{path}({exc})") from exc
    return None


def check_route_scene(route_scene: str | None, scene: str | None) -> None:
    """帧一致性校验（防误飞票43 口径，替代「M2b 固定走廊」拦截）：
    航线坐标系场景必须等于执行场景——M2b 按执行世界解算航线坐标，错配即轨迹错位。"""
    route = route_scene or CORRIDOR_SCENE
    target = scene or CORRIDOR_SCENE
    if route != target:
        raise ValueError(
            f"航线坐标系场景（{route}）与执行场景（{target}）不一致——防误飞拦截："
            f"请在航线编辑器把航线场景声明改为 {target}，或改选对应坐标系航线")
