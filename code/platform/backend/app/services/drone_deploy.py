"""无人机侧下发登记 + 真下发编排——对称狗端 `policy.meta.deploys`（票 100 §2.2 契约）。

票 120 建立登记台账（纯元数据）；票 123 边界修正（2026-10-24）升级为「登记并下发」：
- 登记端点保留为审计台账（记录六字段 `{artifact_type, name, scene, sha256, target, at, note?}`）；
- 另经 `services/drone_downlink.py` 对 Mock 伴飞机网关（:8422）真字节下发
  （upload → loaded sha256 对账），并追加 `services/mock_hil_verify.py` 的模拟真机
  验证结论（pass/failed + mode=simulated）；
- **下发失败登记照常**（`ok: false` + `error`，hil_verify 如实 failed），状态可辨。

存储落点按载体分流（不变）：
- `flight_plan`：追加 `SceneAsset.meta.deploys`（JSONB，DB 持久；与 Policy.meta.deploys 同构）；
- `.waypoints`（无 DB 行）：`assets/waypoints/deploys.json` 轻量索引（按航线名分桶，原子写），
  不新增表/不做迁移。
`sha256` 为登记时产物字节摘要，回答「下发的是哪个版本」；重新上传产物后旧记录不回改。
"""
import hashlib
import json
import os
import time
from pathlib import Path

from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.models import SceneAsset
from app.services import drone_downlink
from app.services import mock_hil_verify
from app.services.drone_downlink import DownlinkError

TARGETS = ("px4-sitl", "offboard-sitl")
DRONE_GATEWAY_TAG = f"mock-drone-{drone_downlink.GATEWAY_PORT}"


class ArtifactNotFound(LookupError):
    """登记对象在盘上不存在（航线文件 / flight_plan.json）。"""


class SceneNotRegistered(LookupError):
    """场景目录存在但未注册进 scene_assets（无 glb / splat 未就绪），无处落 meta.deploys。"""


def _sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _record(artifact_type: str, name: str, scene: str | None, digest: str, target: str, note: str | None) -> dict:
    rec = {
        "artifact_type": artifact_type,
        "name": name,
        "scene": scene,
        "sha256": digest,
        "target": target,
        "at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    if note:
        rec["note"] = note
    return rec


def deploys_path() -> Path:
    from app.services.waypoints import waypoints_dir

    return waypoints_dir() / "deploys.json"


def read_deploys() -> dict[str, list[dict]]:
    """全量读取 sidecar；缺失/损坏回空桶（读路径宁可不抛错，登记路径会重建索引）。"""
    p = deploys_path()
    if not p.is_file():
        return {}
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        return {}
    return data if isinstance(data, dict) else {}


def _persist_waypoint_record(fname: str, rec: dict) -> None:
    buckets = read_deploys()
    deploys = list(buckets.get(fname, []))
    deploys.append(rec)
    buckets[fname] = deploys
    path = deploys_path()
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(buckets, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def _waypoint_scene(p: Path) -> str | None:
    for raw in p.read_text(encoding="utf-8", errors="replace").splitlines()[:6]:
        st = raw.strip()
        if st.startswith("#"):
            head = st.lstrip("#").split()
            if len(head) >= 2 and head[0] == "SCENE":
                return head[1]
    return None


def _attach_downlink(rec: dict, ack: dict | None, error: str | None) -> None:
    """票123：下发回执装配（登记台账 additive 字段 ok/ack/error）+ 模拟真机验证结论。"""
    rec["ok"] = ack is not None
    if ack is not None:
        rec["ack"] = ack
    if error:
        rec["error"] = error
    rec["hil_verify"] = mock_hil_verify.verify_drone_mission(rec["sha256"], ack, error)


async def deploy_waypoints(name: str, target: str, note: str | None = None) -> dict:
    """航线下发全编排（票 123）：登记台账 → Mock 伴飞机真字节 upload → sha256 对账 →
    模拟真机验证 → 落 sidecar。返回本次记录（含 ok/ack/hil_verify）。

    scene 取文件头 `# SCENE` 声明（走廊/未声明航线为 None）；航线不存在 → ArtifactNotFound，
    航线名非法 → ValueError（API 层分别映射 404/422）。下发失败登记照常（ok:false）。
    """
    from app.services import waypoints as wp_svc

    fname = wp_svc.safe_name(name)
    p = wp_svc.waypoints_dir() / f"{fname}.waypoints"
    if not p.is_file():
        raise ArtifactNotFound(f"航线不存在: {name}")
    data = p.read_bytes()
    rec = _record("waypoints", fname, _waypoint_scene(p), _sha256(p), target, note)
    rec["gateway"] = DRONE_GATEWAY_TAG
    ack = None
    error = None
    try:
        ack = await drone_downlink.deploy_mission_bytes(fname, "waypoints", data)
    except DownlinkError as exc:
        error = str(exc)
    _attach_downlink(rec, ack, error)
    _persist_waypoint_record(fname, rec)
    return rec


def flight_plan_path(scene_id: str) -> Path | None:
    from app.services.scene_registry import project_root

    p = project_root() / "assets" / "scenes" / scene_id / "flight_plan.json"
    return p if p.is_file() else None


async def deploy_flight_plan(session: AsyncSession, scene_id: str, target: str, note: str | None = None) -> dict:
    """场景 flight_plan 下发全编排（票 123，登记落 DB meta.deploys，余同 deploy_waypoints）。

    scene_id = assets/scenes 目录名（与 /api/scenes/{id}/spawn 同口径）。未注册场景
    SceneNotRegistered、盘上无 flight_plan.json → ArtifactNotFound（API 层均 404）。
    sync_scene_assets 侧 deploys 已入 PRESERVED_META_KEYS，扫描刷新不抹登记。
    """
    row = (await session.scalars(select(SceneAsset).where(SceneAsset.name == scene_id))).first()
    if row is None:
        raise SceneNotRegistered(f"场景未注册: {scene_id}")
    plan = flight_plan_path(scene_id)
    if plan is None:
        raise ArtifactNotFound(f"场景无 flight_plan.json: {scene_id}")
    data = plan.read_bytes()
    rec = _record("flight_plan", "flight_plan.json", scene_id, _sha256(plan), target, note)
    rec["gateway"] = DRONE_GATEWAY_TAG
    ack = None
    error = None
    try:
        ack = await drone_downlink.deploy_mission_bytes(scene_id, "flight_plan", data)
    except DownlinkError as exc:
        error = str(exc)
    _attach_downlink(rec, ack, error)
    meta = dict(row.meta or {})
    deploys = list(meta.get("deploys", []))
    deploys.append(rec)
    meta["deploys"] = deploys
    row.meta = meta
    await session.commit()
    return rec
