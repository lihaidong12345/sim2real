"""REST：目录域——场景资产 / 出生点 / datasets / 重建工作区 / 算力队列。

项6/S3 按域拆分后本模块保留「场景资产」主域：航线→api/waypoints.py、策略→
api/policies.py、设备→api/devices.py、证据→api/evidence.py、行业→api/industry.py。
出生点选址几何（碰撞下探/环测回退/坡度门）下沉 app/services/scene_siting.py，
本层只留编排壳。URL、请求/响应形状、tags 与拆分前完全一致（外部契约 #6 冻结）。
数据来源 = 文件系统扫描 + 七表，不做登录（后端只听本机）。
"""
from pathlib import Path
import asyncio
import json

from fastapi import APIRouter, Depends, HTTPException, Query
from pydantic import BaseModel, Field
from sqlalchemy.ext.asyncio import AsyncSession

from app.api.deps import get_orchestrator
from app.core.config import get_settings
from app.core.db import get_session
from app.runners.scene_support import SCENE_NAME_RE
from app.services import scene_registry
from app.services.orchestrator import Orchestrator
from app.services.scene_siting import (
    SPAWN_CLAMP_M,
    SPAWN_DOMAIN_MARGIN_M,
    SPAWN_MAX_TILT_DEG,
    ground_tilt_deg,
    ground_z,
    load_collision_concat,
    read_json,
    write_json,
)

router = APIRouter(tags=["catalog"])


def tokens_snapshot(orch: Orchestrator | None) -> list[dict]:
    """编排器资源令牌快照 → 列表（resources.py / queue 共用）。"""
    if orch is None:
        return []
    return [{"token": name, **snap} for name, snap in orch.resources_snapshot().items()]


# ---------- 场景资产 ----------


@router.get("/api/scene-assets")
async def list_scene_assets(session: AsyncSession = Depends(get_session)):
    rows = await scene_registry.sync_scene_assets(session)
    return [
        {
            "id": str(r.id),
            "name": r.name,
            "source": r.source,
            "path": r.path,
            "status": r.status,
            "meta": r.meta,
            "created_at": r.created_at.isoformat() if r.created_at else None,
        }
        for r in rows
    ]


@router.get("/api/scenes/{scene_id}/collision-manifest")
async def scene_collision_manifest(scene_id: str):
    """票50 碰撞体叠加图层:某场景碰撞凸包清单(保留/停用前缀分类,前端按需拉 obj)。"""
    from app.services import collision_manifest

    try:
        return collision_manifest.list_chunks(scene_id)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@router.get("/api/scenes/{scene_id}/collision-file")
async def scene_collision_file(scene_id: str, name: str = Query(...)):
    """票50 碰撞块 obj 原样下发(路径封闭校验同 evidence 口径)。"""
    from fastapi.responses import FileResponse

    from app.services import collision_manifest

    try:
        p = collision_manifest.file_path(scene_id, name)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    # 票56 帧重建教训:碰撞 OBJ 会被浏览器启发式缓存(无 Cache-Control 时),资产重建后
    # 页面仍渲旧几何——no-cache=每次协商复验(ETag 304 近零成本)
    return FileResponse(p, media_type="model/obj", headers={"Cache-Control": "no-cache"})


class SceneSpawnBody(BaseModel):
    e: float = Field(..., description="出生点 ENU 东坐标 m")
    n: float = Field(..., description="出生点 ENU 北坐标 m")


@router.put("/api/scenes/{scene_id}/spawn")
async def put_scene_spawn(scene_id: str, body: SceneSpawnBody):
    """票97:编辑器拖拽出生点 → 写回共用源(flight_plan.spawn_enu + meta.flight.spawn_enu)。

    遥测/M2b/M3 出生单一源随动。出生 z=**当地地面+0.2**(追加③:下探碰撞网格实测,
    空洞/无网格回退 world 面 0.2 档)——修「从地面下方起飞」;spawn_ground_z 键随盘,
    ground_spawn 见此键才启用(legacy 场景零改动)。meta 有作业域矩形时**自动扩界**包含
    新点(±6m margin)——围栏必须含出生点,否则 ENGAGED 交接钳制就把机体往域内拽。
    钳幅=bbox 外扩 15m(防拖出离谱值)。
    2026-10-04 坡度门:当地地面坡度 >10° 拒绝保存——出生点落坡机体倾斜,PX4 预检
    「Attitude failure」拒解锁,链路静默到时长收尾报 done(实飞 0-t62-demo「已完成未飞」
    根因,ec80a35c/d3b98433 双实证);四点射线有 miss(洞区)不阻塞,保守放行。
    选址几何(下探/环测/坡度)在 app/services/scene_siting.py(项6/S3 下沉)。
    """
    if not SCENE_NAME_RE.match(scene_id or ""):
        raise HTTPException(status_code=422, detail=f"scene 参数非法:{scene_id!r}")
    base = scene_registry.project_root() / "assets" / "scenes" / scene_id
    plan_path = base / "flight_plan.json"
    meta_path = base / "meta.json"
    if not plan_path.is_file():
        raise HTTPException(status_code=404, detail=f"场景无 flight_plan.json: {scene_id}")
    plan = read_json(plan_path)
    meta = read_json(meta_path) if meta_path.is_file() else {}

    e, n = float(body.e), float(body.n)
    bb = meta.get("bbox_local_m") or {}
    try:
        e = min(max(e, float(bb["min"][0]) - SPAWN_CLAMP_M), float(bb["max"][0]) + SPAWN_CLAMP_M)
        n = min(max(n, float(bb["min"][1]) - SPAWN_CLAMP_M), float(bb["max"][1]) + SPAWN_CLAMP_M)
    except (KeyError, TypeError, IndexError, ValueError):
        pass  # 无 bbox 不钳,信任编辑器拖拽值
    e, n = round(e, 1), round(n, 1)

    col = load_collision_concat(base)
    z_g = ground_z(base, e, n, col=col)
    if col is not None:
        tilt = ground_tilt_deg(col, e, n, z_g)
        if tilt is not None and tilt > SPAWN_MAX_TILT_DEG:
            raise HTTPException(
                status_code=400,
                detail=f"出生点地面坡度 {tilt:.0f}° 超过 {SPAWN_MAX_TILT_DEG:.0f}°:"
                f"机体落坡倾斜会被 PX4 预检拒解锁(实飞「已完成未飞」根因),"
                f"请拖到平缓地面(坡度≤{SPAWN_MAX_TILT_DEG:.0f}°)再保存",
            )
    z = round((z_g if z_g is not None else 0.0) + 0.2, 2)
    plan["spawn_enu"] = [e, n, z]
    plan["spawn_ground_z"] = z
    write_json(plan_path, plan)

    dom = None
    flight = meta.setdefault("flight", {})
    flight["spawn_enu"] = [e, n, z]
    od = flight.get("operation_domain_enu")
    if isinstance(od, dict) and isinstance(od.get("e"), list) and isinstance(od.get("n"), list):
        try:
            m = SPAWN_DOMAIN_MARGIN_M
            od["e"] = [round(min(float(od["e"][0]), e - m), 1), round(max(float(od["e"][1]), e + m), 1)]
            od["n"] = [round(min(float(od["n"][0]), n - m), 1), round(max(float(od["n"][1]), n + m), 1)]
            dom = od
        except (KeyError, TypeError, IndexError, ValueError):
            dom = None
    write_json(meta_path, meta)
    return {"scene": scene_id, "spawn_enu": [e, n, z], "ground_z": z_g,
            "operation_domain_enu": dom}


class FlightPlanDeployBody(BaseModel):
    target: str = Field(pattern="^(px4-sitl|offboard-sitl)$")
    note: str | None = Field(None, max_length=200)


@router.post("/api/scenes/{scene_id}/flight-plan/deploy")
async def deploy_flight_plan(
    scene_id: str,
    body: FlightPlanDeployBody,
    session: AsyncSession = Depends(get_session),
):
    """票120 登记台账 + 票123 真下发：flight_plan 字节 upload Mock 伴飞机网关(:8422) →
    sha256 对账 → 模拟真机验证（pass/failed + simulated 标）。

    scene_id = assets/scenes 目录名（与 spawn 同口径）；未注册场景 / 无 flight_plan.json
    均 404（场景库只列已注册行，按钮入口天然收窄）；非法 scene 名 422；下发失败
    登记照常（记录 ok:false + error，状态可辨）。
    """
    from app.services.drone_deploy import deploy_flight_plan

    if not SCENE_NAME_RE.match(scene_id or ""):
        raise HTTPException(status_code=422, detail=f"scene 参数非法:{scene_id!r}")
    try:
        return await deploy_flight_plan(session, scene_id, body.target, body.note)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


# ---------- 场景 onboarding(票 188 出范围面 API 化,票 189 落地) ----------


def _load_onboard_module():
    """tools/scan_pipeline/onboard_scene.py 按文件路径加载(defects.py texture_core 同式
    先例):其模块级 sys.path.insert 为自身 import 服务,backend 进程内 app.* 已可导入,
    副作用幂等无害;onboard() 本体纯读零写入。"""
    import importlib.util

    mod_path = Path(get_settings().project_root_win) / "tools" / "scan_pipeline" / "onboard_scene.py"
    if not mod_path.is_file():
        raise HTTPException(status_code=404, detail=f"onboard_scene 工具缺失:{mod_path}")
    spec = importlib.util.spec_from_file_location("onboard_scene_api", mod_path)
    assert spec and spec.loader
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _onboard_payload(rep: dict) -> dict:
    """np 标量 default=float 归一(CLI 落盘同式)→ 纯 JSON 可序列化。"""
    return json.loads(json.dumps(rep, ensure_ascii=False, default=float))


def _scene_pkg_dir(scene_id: str) -> Path:
    if not SCENE_NAME_RE.match(scene_id or ""):
        raise HTTPException(status_code=422, detail=f"scene 参数非法:{scene_id!r}")
    pkg = Path(get_settings().project_root_win) / "assets" / "scenes" / scene_id
    if not pkg.is_dir():
        raise HTTPException(status_code=404, detail=f"场景目录不存在:{scene_id}")
    return pkg


class OnboardBody(BaseModel):
    write: bool = Field(False, description="true=同 CLI --in-place 落包(recipe.json+报告 json/md);缺省只读预检")


@router.post("/api/scenes/{scene_id}/onboard")
async def post_scene_onboard(scene_id: str, body: OnboardBody | None = None):
    """票 188 onboarding 四段门预检 API 化:消费端 onboard() 直连=运行时判定无第二实现。
    scene_id = assets/scenes 目录名;缺省只读(不落包),write=true 走 CLI --in-place
    同式落包(recipe.json/onboarding_report_<name>.json+md,加文件零干扰既有件)。
    门 FAIL 时 HTTP 仍 200——预检结论=载荷本体(pass 键),非传输错误。"""
    pkg = _scene_pkg_dir(scene_id)
    mod = _load_onboard_module()
    try:
        rep = mod.onboard(pkg, scene_id)
    except Exception as exc:  # noqa: BLE001  CLI 退出码 2 同面(装载失败)
        raise HTTPException(status_code=422, detail=f"onboard 装载失败:{exc.__class__.__name__}: {exc}") from exc
    written: list[str] = []
    if body and body.write:
        (pkg / "recipe.json").write_text(
            json.dumps(rep.get("recipe", {}), ensure_ascii=False, indent=1), encoding="utf-8")
        (pkg / f"onboarding_report_{scene_id}.json").write_text(
            json.dumps(rep, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
        (pkg / f"onboarding_report_{scene_id}.md").write_text(mod.to_md(rep), encoding="utf-8")
        written = ["recipe.json", f"onboarding_report_{scene_id}.json", f"onboarding_report_{scene_id}.md"]
    return {"pass": bool(rep.get("pass")), "written": written, "report": _onboard_payload(rep)}


@router.get("/api/scenes/{scene_id}/onboard")
async def get_scene_onboard(scene_id: str):
    """既有 onboarding 报告只读回看(最近一份);未跑过=404。"""
    pkg = _scene_pkg_dir(scene_id)
    reports = sorted(pkg.glob("onboarding_report_*.json"))
    if not reports:
        raise HTTPException(status_code=404, detail=f"{scene_id} 尚无 onboarding 报告(POST 预检生成)")
    rep = json.loads(reports[-1].read_text(encoding="utf-8"))
    return {"file": reports[-1].name, "report": _onboard_payload(rep)}


def _dataset_items() -> list[dict]:
    """datasets/ 下每个数据集的概览。要遍历所有文件才能算出大小，目录大或盘慢时很耗时。"""
    root = Path(get_settings().project_root_win) / "datasets"
    if not root.is_dir():
        return []
    registered_paths = {e["path"] for e in scene_registry.scan_all()}
    items = []
    for p in sorted(root.iterdir(), key=lambda p: p.name):
        size = sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) if p.is_dir() else p.stat().st_size
        items.append(
            {
                "name": p.name,
                "is_dir": p.is_dir(),
                "size_mb": round(size / 2**20, 1),
                "registered": f"datasets/{p.name}" in registered_paths,
            }
        )
    return items


@router.get("/api/datasets")
async def list_datasets():
    """datasets/ 只读根目录概览（票据 08：只读注册，不做写操作）。

    遍历放进线程：后端只有一个事件循环，同步遍历期间（挂载盘上实测约一分钟）其他请求都得不到响应。
    """
    return {"root": "datasets/", "read_only": True, "items": await asyncio.to_thread(_dataset_items)}


@router.get("/api/reconstruct-workspaces")
async def list_reconstruct_workspaces():
    """scene_reconstruct 工作区清单（票据 21：场景管理向导「重建产物入库」数据源）。"""
    import json

    from app.runners.scene_reconstruct import ply_face_count

    base = Path(get_settings().project_root_win) / "assets" / "reconstruct"
    items = []
    if base.is_dir():
        for p in sorted(base.iterdir(), key=lambda p: p.name):
            if not p.is_dir():
                continue
            dense = p / "dense"
            mesh = dense / "meshed-poisson-simplified.ply"
            chunks = dense / "collision"
            n_chunks = len(list(chunks.glob("part_*.obj"))) if chunks.is_dir() else 0
            item = {
                "workspace": p.name,
                "dataset": p.name.split("-")[0],
                "ready": mesh.is_file() and n_chunks > 0,
                "mesh_faces": None,
                "collision_chunks": n_chunks,
                "imported_scene": None,
            }
            report = p / "report.json"
            if report.is_file():
                try:
                    item["dataset"] = str(json.loads(report.read_text(encoding="utf-8")).get("dataset") or item["dataset"])
                except (json.JSONDecodeError, OSError):
                    pass
            meta = p / "meta.json"
            if meta.is_file():
                try:
                    item["imported_scene"] = json.loads(meta.read_text(encoding="utf-8")).get("scene")
                except (json.JSONDecodeError, OSError):
                    pass
            if mesh.is_file():
                try:
                    item["mesh_faces"] = ply_face_count(mesh)
                except OSError:
                    pass
            items.append(item)
    return {"items": items}


# ---------- 算力队列 ----------

resources_router = APIRouter(prefix="/api/system", tags=["system"])


@resources_router.get("/queue")
async def system_queue(
    session: AsyncSession = Depends(get_session),
    orch: Orchestrator = Depends(get_orchestrator),
):
    """任务队列视图：资源令牌占用 + 运行中/排队中任务（三补充项：任务队列）。"""
    from sqlalchemy import select

    from app.models import Task, TaskStatus

    tokens = tokens_snapshot(orch)
    rows = (
        await session.scalars(
            select(Task)
            .where(Task.status.in_([TaskStatus.queued, TaskStatus.running]))
            .order_by(Task.created_at)
        )
    ).all()
    return {
        "tokens": tokens,
        "tasks": [
            {
                "id": str(t.id),
                "kind": t.kind,
                "name": t.name,
                "status": t.status.value if hasattr(t.status, "value") else str(t.status),
                "tokens": t.resource_tokens,
                "progress": t.progress,
                "created_at": t.created_at.isoformat() if t.created_at else None,
            }
            for t in rows
        ],
    }
