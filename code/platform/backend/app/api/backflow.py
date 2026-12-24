"""数据回流 API（票 115；票 101 §定案）。

POST /api/backflow/upload   multipart 流式上传（扩展名白名单+magic 嗅探+大小上限）→ staged
GET  /api/backflow/items    血缘清单（kind/level/status 过滤）
GET  /api/backflow/items/{id}   单项详情（含子项=血缘下游）
POST /api/backflow/import   按类型路由优化链：L0 拒绝（仅索引）；L1 轻链内联（遥测/ulog/
                            视频/压缩包），重链走编排器（YOLO 数据集/COLMAP/网格全链）；
                            L2 标注登记待人工。
GET  /api/backflow/items/{id}/download  原文件下载（L0 下载语义 + 任意项取回）
POST /api/backflow/collect  运行时回流源收口（票 115 §7）：狗端网关 CSV / 证据目录执行
                            产物 / scene_convert 裸产物 → 统一血缘登记（与上传同一张表）
"""
import hashlib
import json
import time
import uuid
from pathlib import Path
from typing import Any

from fastapi import APIRouter, Depends, HTTPException, Query, UploadFile
from fastapi.responses import FileResponse
from pydantic import BaseModel, ConfigDict, Field, ValidationError, field_validator
from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.api.deps import get_orchestrator
from app.core.config import get_settings
from app.core.db import get_session
from app.core.runtime import require_host_runtime
from app.models import BackflowItem
from app.services import backflow as bf
from app.services import backflow_labels as bl

router = APIRouter(tags=["backflow"])

_UPLOAD_CHUNK = 1 << 20


class ImportBody(BaseModel):
    """POST /api/backflow/import 的请求体。params 的形状随条目类型变化：label / photo 的
    由 SceneImportParams 校验，其余类型原样透传。"""

    item_id: str = ""  # 留给处理函数转 UUID，保住原有的报错文案
    params: dict[str, Any] = Field(default_factory=dict)

    @field_validator("params", mode="before")
    @classmethod
    def _null_params_mean_none(cls, value: Any) -> Any:
        return {} if value is None else value  # 沿用原来的口径："params": null 等同没给


class SceneImportParams(BaseModel):
    """label / photo 导入用的 params。scene 会拼进队列文件名，只收白名单字符
    （与 backflow_labels.queue_path 同一条规则）。"""

    model_config = ConfigDict(extra="ignore")

    scene: str | None = None

    @field_validator("scene", mode="before")
    @classmethod
    def _scene_is_a_safe_name(cls, value: Any) -> str | None:
        if not value:  # 缺省或空值：由各导入函数回落到默认场景
            return None
        scene = str(value)
        if not bl.is_safe_name(scene):
            raise ValueError("非法场景名")
        return scene


def _item_out(item: BackflowItem) -> dict:
    return {
        "id": str(item.id),
        "parent_id": str(item.parent_id) if item.parent_id else None,
        "source": item.source,
        "kind": item.kind,
        "level": item.level,
        "status": item.status,
        "path": item.path,
        "sha256": item.sha256,
        "size": item.size,
        "sniffed_type": item.sniffed_type,
        "task_id": str(item.task_id) if item.task_id else None,
        "dest": item.dest,
        "dest_ref": item.dest_ref,
        "meta": item.meta or {},
        "error": item.error,
        "created_at": item.created_at.isoformat() if item.created_at else None,
    }


async def _get_item(session: AsyncSession, item_id: uuid.UUID) -> BackflowItem:
    item = await session.get(BackflowItem, item_id)
    if item is None:
        raise HTTPException(status_code=404, detail="回流项不存在")
    return item


@router.post("/api/backflow/upload", status_code=201)
async def upload_backflow(files: list[UploadFile], session: AsyncSession = Depends(get_session)):
    """multipart 流式上传：逐文件落 assets/backflow/<batch>/，嗅探裁决入库。

    多文件同批（同一 batch 目录）；单文件超限/魔数不符 → 该文件 400，其余已入库的不回滚
    （逐文件独立结果，前端可辨）。
    """
    require_host_runtime("backflow")
    if not files:
        raise HTTPException(status_code=400, detail="缺文件（multipart 字段名 files）")
    batch = f"{uuid.uuid4().hex[:12]}"
    batch_dir = Path(get_settings().project_root_win) / bf.BACKFLOW_ROOT / batch
    batch_dir.mkdir(parents=True, exist_ok=True)
    out: list[dict] = []
    rejected: list[dict] = []
    for f in files:
        try:
            with bf.StagedWriter(batch_dir, f.filename or "unnamed") as w:
                while chunk := await f.read(_UPLOAD_CHUNK):
                    w.write(chunk)
                info = w.finish()
        except ValueError as exc:
            rejected.append({"filename": f.filename, "error": str(exc)})
            continue
        finally:
            await f.close()
        level = bf.level_of(info["kind"])
        item = BackflowItem(
            source="upload",
            kind=info["kind"],
            level=level,
            status="indexed" if level == "L0" else ("pending_review" if level == "L2" else "staged"),
            path=info["rel"],
            sha256=info["sha256"],
            size=info["size"],
            sniffed_type=info["sniffed"],
            meta={"batch": batch, "sniffed": info["sniffed"]},
        )
        session.add(item)
        await session.flush()
        out.append({"filename": info["name"], "item_id": str(item.id), "kind": info["kind"],
                    "level": level, "sha256": info["sha256"], "size": info["size"],
                    "sniffed_type": info["sniffed"], "path": info["rel"]})
    if not out:
        raise HTTPException(status_code=400, detail={"message": "全部文件被拒绝", "rejected": rejected})
    await session.commit()
    return {"batch": batch, "items": out, "rejected": rejected}


@router.get("/api/backflow/items")
async def list_backflow(
    kind: str | None = Query(default=None),
    level: str | None = Query(default=None),
    status: str | None = Query(default=None),
    source: str | None = Query(default=None),
    limit: int = Query(default=200, ge=1, le=1000),
    session: AsyncSession = Depends(get_session),
):
    stmt = select(BackflowItem).order_by(BackflowItem.created_at.desc()).limit(limit)
    for col, val in ((BackflowItem.kind, kind), (BackflowItem.level, level),
                     (BackflowItem.status, status), (BackflowItem.source, source)):
        if val:
            stmt = stmt.where(col == val)
    rows = (await session.scalars(stmt)).all()
    return {"items": [_item_out(r) for r in rows]}


@router.get("/api/backflow/items/{item_id}")
async def backflow_detail(item_id: uuid.UUID, session: AsyncSession = Depends(get_session)):
    item = await _get_item(session, item_id)
    children = (
        await session.scalars(
            select(BackflowItem).where(BackflowItem.parent_id == item_id).order_by(BackflowItem.created_at)
        )
    ).all()
    return {**_item_out(item), "children": [_item_out(c) for c in children]}


@router.post("/api/backflow/import")
async def import_backflow(
    body: ImportBody,
    session: AsyncSession = Depends(get_session),
    orch=Depends(get_orchestrator),
):
    """按类型路由优化链（幂等：已 imported 的项拒绝重复导入）。"""
    require_host_runtime("backflow")
    try:
        item_id = uuid.UUID(body.item_id)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail="item_id 须为 UUID") from exc
    item = await _get_item(session, item_id)
    if item.status == "imported" or (item.status == "pending_review" and item.kind != "label"):
        # label 项天生 pending_review（L2 待人工），import=解析进队列，不受该守卫拦
        raise HTTPException(status_code=409, detail=f"该项已处理（status={item.status}）")
    if item.level == "L0":
        raise HTTPException(status_code=422, detail=f"L0 类型仅索引（{item.kind}），无优化链")
    root = Path(get_settings().project_root_win)
    src = root / item.path
    if item.kind not in ("mesh",) and not src.exists():
        raise HTTPException(status_code=404, detail=f"staged 文件缺失:{item.path}")
    if item.kind in ("label", "photo"):
        try:
            scene_params = SceneImportParams.model_validate(body.params)
        except ValidationError as exc:
            raise HTTPException(status_code=422, detail="非法场景名") from exc
        if item.kind == "label":
            return await _import_label(session, item, src, scene_params)
        return await _import_photo(session, item, src, scene_params)
    if item.kind == "mesh":
        return await _import_mesh(session, orch, item, body.params)
    try:
        if item.kind in ("telemetry", "ulog"):
            return await _import_metrics(session, item, src)
        if item.kind == "video":
            return await _import_video(session, item, src)
        if item.kind == "archive":
            return await _import_archive(session, item, src, orch)
    except ValueError as exc:
        item.status = "failed"
        item.error = str(exc)
        await session.commit()
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    raise HTTPException(status_code=422, detail=f"未接线的类型:{item.kind}")


async def _import_metrics(session: AsyncSession, item: BackflowItem, src: Path) -> dict:
    """遥测 csv/json / ulog → 指标聚合（内联）→ 派生 metrics 子项。"""
    metrics = bf.telemetry_metrics(src) if item.kind == "telemetry" else await _metrics_thread(src)
    derived = Path(bf.DERIVED_ROOT) / f"{item.path.split('/')[-1]}_{item.id.hex[:8]}.metrics.json"
    out_abs = Path(get_settings().project_root_win) / derived
    out_abs.parent.mkdir(parents=True, exist_ok=True)
    out_abs.write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
    child = BackflowItem(
        parent_id=item.id, source="derive", kind="metrics", level="L1", status="imported",
        path=str(derived).replace("\\", "/"), size=out_abs.stat().st_size,
        sniffed_type="application/json", dest="metrics", dest_ref=str(derived).replace("\\", "/"),
        meta={"metrics": metrics, "from_kind": item.kind},
    )
    item.status = "imported"
    item.dest = "metrics"
    item.dest_ref = str(derived).replace("\\", "/")
    session.add(child)
    await session.commit()
    return {"item": _item_out(item), "child": _item_out(child), "metrics": metrics}


async def _metrics_thread(src: Path) -> dict:
    import asyncio

    return await asyncio.to_thread(bf.ulog_metrics, src)


async def _import_video(session: AsyncSession, item: BackflowItem, src: Path) -> dict:
    """视频 → 抽帧（≤100 张）→ photo 子项（staged，检出链随刀 2）。"""
    import asyncio

    frames_dir = Path(bf.DERIVED_ROOT) / f"{item.id.hex[:8]}_frames"
    out_abs = Path(get_settings().project_root_win) / frames_dir
    out_abs.mkdir(parents=True, exist_ok=True)
    frames = await asyncio.to_thread(bf.extract_frames, src, out_abs)
    children = []
    for i, frame in enumerate(frames):
        child = BackflowItem(
            parent_id=item.id, source="derive", kind="photo", level="L1", status="staged",
            path=bf._rel(frame), size=frame.stat().st_size, sniffed_type="image/jpeg",
            dest="frames", meta={"frame_index": i, "from_video": item.path},
        )
        session.add(child)
        children.append(child)
    item.status = "imported"
    item.dest = "frames"
    item.dest_ref = str(frames_dir).replace("\\", "/")
    item.meta = {**(item.meta or {}), "frames": len(frames)}
    await session.commit()
    return {"item": _item_out(item), "children": [_item_out(c) for c in children]}


async def _import_archive(session: AsyncSession, item: BackflowItem, src: Path, orch) -> dict:
    """zip/7z 安全解压 → 内容路由：数据集目录走重链（编排器任务），散文件逐个登记。"""
    import asyncio

    extract_dir = Path(bf.DERIVED_ROOT) / f"{item.id.hex[:8]}_x"
    out_abs = Path(get_settings().project_root_win) / extract_dir
    out_abs.parent.mkdir(parents=True, exist_ok=True)
    if src.suffix.lower() == ".zip":
        files = await asyncio.to_thread(bf.safe_extract_zip, src, out_abs)
    else:
        files = await asyncio.to_thread(bf.safe_extract_7z, src, out_abs)

    routing = bf.route_extracted(out_abs)
    children: list[BackflowItem] = []
    ds = routing["dataset"]
    if ds is not None:
        child = await _dispatch_dataset(session, orch, item, ds["kind"], ds["path"])
        children.append(child)
        files = [p for p in files if ds["path"] not in p.parents]
    overflow = max(0, len(files) - bf.MAX_ARCHIVE_CHILD_ITEMS)
    for p in files[: bf.MAX_ARCHIVE_CHILD_ITEMS]:
        with p.open("rb") as fh:
            head = fh.read(64)
        kind, sniffed, _trusted = bf.classify_file(p, head)
        level = bf.level_of(kind)
        children.append(BackflowItem(
            parent_id=item.id, source="derive", kind=kind, level=level,
            status="indexed" if level == "L0" else ("pending_review" if level == "L2" else "staged"),
            path=bf._rel(p), size=p.stat().st_size, sniffed_type=sniffed,
            dest=None, meta={"from_archive": item.path, "sniffed": sniffed},
        ))
        session.add(children[-1])
    item.status = "imported"
    item.dest = "dataset" if ds is not None else None
    if ds is not None:
        item.dest_ref = children[0].dest_ref
    item.meta = {**(item.meta or {}), "extracted_files": len(files),
                 "children": len(children), "overflow_files": overflow,
                 "dataset_kind": ds["kind"] if ds else None}
    await session.commit()
    return {"item": _item_out(item), "children": [_item_out(c) for c in children]}


async def _dispatch_dataset(session: AsyncSession, orch, item: BackflowItem, ds_kind: str, ds_path: Path) -> BackflowItem:
    """数据集目录 → 重链编排任务。YOLO：staged 路径直跑 yolo_finetune；
    COLMAP：复制进 datasets/<name> 后 scene_reconstruct（runner 契约只认 datasets/）。"""
    import asyncio

    if ds_kind == "dataset_yolo":
        params = {"dataset": bf._rel(ds_path), "epochs": 40}
        kind, name, tokens = "yolo_finetune", f"YOLO 微调（回流 {ds_path.name}）", ["gpu"]
        dest_ref = bf._rel(ds_path)
    elif ds_kind == "dataset_colmap":
        ds_name, dest = await asyncio.to_thread(bf.dispatch_dataset_colmap, ds_path)
        params = {"dataset": ds_name}
        kind, name, tokens = "scene_reconstruct", f"COLMAP 重建（回流 {ds_name}）", ["gpu"]
        dest_ref = f"datasets/{ds_name}"
    else:
        raise HTTPException(status_code=422, detail=f"未接线的目录类型:{ds_kind}")
    task = await orch.submit(kind, name, params, tokens)
    child = BackflowItem(
        parent_id=item.id, source="derive", kind=ds_kind, level="L1", status="imported",
        path=bf._rel(ds_path), sniffed_type=f"dataset/{ds_kind.removeprefix('dataset_')}",
        task_id=task.id, dest="dataset", dest_ref=dest_ref,
        meta={"task_id": str(task.id), "task_kind": kind, "from_archive": item.path},
    )
    session.add(child)
    return child


@router.get("/api/backflow/items/{item_id}/download")
async def download_backflow(item_id: uuid.UUID, session: AsyncSession = Depends(get_session)):
    item = await _get_item(session, item_id)
    root = Path(get_settings().project_root_win).resolve()
    p = (root / item.path).resolve()
    if not (p == root or root in p.parents) or not p.is_file():
        raise HTTPException(status_code=404, detail=f"文件缺失:{item.path}")
    return FileResponse(p, filename=p.name)


# ---- 网格全链（scene_import mesh 模式；scene_convert 产物接线同此链） ----


async def _import_mesh(session: AsyncSession, orch, item: BackflowItem, params: dict) -> dict:
    """mesh → scene_import mesh 模式编排任务（减面/CoACD/结构壳/SDF/航线全链）。
    失败由 runner 抛错（任务 failed + 场景注册 partial，不得 ready——票 101 §3）。

    缺省场景名：bare_scenes 收口项优先用其场景目录名（同目录重建=原位升级，消除
    scene_convert 死端后场景名不换）；上传网格按文件名推导（与 runner mesh 模式同形）。"""
    import asyncio
    import shutil

    scene_name = (str(params.get("scene_name") or "").strip()
                  or str((item.meta or {}).get("bare_scene") or "").strip()
                  or bf.default_scene_name(Path(item.path)))
    mesh_path = item.path
    bare_scene = str((item.meta or {}).get("bare_scene") or "").strip()
    if bare_scene and f"/assets/scenes/{bare_scene}/" in f"/{item.path}":
        # bare 场景同目录重建：runner 先 rmtree 场景目录，源 glb 在其中会被删——
        # 先复制到 derived/，mesh_path 指副本（原始产物保留在 staging 语义之外不回写）
        import shutil

        src_abs = Path(get_settings().project_root_win) / item.path
        copy_abs = Path(get_settings().project_root_win) / bf.DERIVED_ROOT / f"{item.id.hex[:8]}_{src_abs.name}"
        copy_abs.parent.mkdir(parents=True, exist_ok=True)
        await asyncio.to_thread(shutil.copyfile, src_abs, copy_abs)
        mesh_path = bf._rel(copy_abs)
    task = await orch.submit(
        "scene_import",
        f"场景入库（回流 {Path(item.path).name}）",
        {
            "source": "mesh",
            "mesh_path": mesh_path,
            "scene_name": scene_name,
            "decimate_faces": int(params.get("decimate_faces", 150_000)),
            "coacd_threshold": float(params.get("coacd_threshold", 0.05)),
        },
        [],
    )
    item.status = "imported"
    item.dest = "scene"
    item.dest_ref = scene_name
    item.task_id = task.id
    item.meta = {**(item.meta or {}), "task_id": str(task.id), "task_kind": "scene_import",
                 "source_kind": "backflow_mesh"}
    await session.commit()
    return {"item": _item_out(item), "task_id": str(task.id), "scene_name": scene_name}


# ---- 照片检出链（统一入口照片 → YOLO 检出 → L2 待确认队列） ----


def _pixel_detections(model, src: Path) -> list[dict]:
    """无位姿照片的像素级检出（类/置信度/框/掩码轮廓）——反投影/实例匹配需要相机
    位姿，归 /api/defects/ingest 通道；统一入口照片以升标签为目标，像素指纹即够。"""
    import numpy as np

    from app.services.defects import CLASSES as DEFECT_CLASSES

    res = model.predict(source=str(src), conf=0.25, verbose=False)[0]
    boxes, masks = res.boxes, res.masks
    polys = masks.xy if masks is not None else []
    dets = []
    for i in range(len(boxes)):
        cls = DEFECT_CLASSES.get(int(boxes.cls[i]), str(int(boxes.cls[i])))
        poly = ([[round(float(x), 1), round(float(y), 1)] for x, y in polys[i]]
                if i < len(polys) else [])
        dets.append({
            "class": cls, "conf": round(float(boxes.conf[i]), 3),
            "box": [round(float(v), 1) for v in boxes.xyxy[i].cpu().numpy()],
            "mask_poly": poly,
        })
    return dets


async def _import_photo(
    session: AsyncSession, item: BackflowItem, src: Path, params: SceneImportParams
) -> dict:
    """photo → YOLO 检出（模型/权重缺位如实 409，不假通过）→ 待确认队列（L2）。

    scene 参数（可选）把检出挂到指定场景的队列；缺省挂 `upload` 伪场景队列。
    """
    import asyncio

    from app.services import backflow_labels as bl
    from app.services.defects import defect_service

    root = Path(get_settings().project_root_win)
    # 请求里的 scene 已在模型里校验；条目自带的 meta.scene（collect 登记时写入）没有，这里补上
    scene = str(params.scene or (item.meta or {}).get("scene") or "upload")
    if not bl.is_safe_name(scene):
        raise HTTPException(status_code=422, detail="非法场景名")  # 在跑检出之前拒绝

    def _detect() -> list[dict]:
        model = defect_service._ensure_model(root, None)  # noqa: SLF001 — 复用进程级懒加载
        return _pixel_detections(model, src)

    try:
        dets = await asyncio.to_thread(_detect)
    except RuntimeError as exc:  # 无权重/模型缺位
        raise HTTPException(status_code=409, detail=f"检出链不可用（项保持 staged 可重试）:{exc}") from exc

    pseudo_cache = {"photos": [{
        "photo_id": src.stem, "rgb": src.name, "source": "upload",
        "image_rel": item.path, "detections": dets,
    }]}
    queue = bl.sync_from_cache(scene, pseudo_cache)
    pending = sum(1 for i in queue["items"] if i["status"] == "pending")
    item.status = "imported"
    item.dest = "defect"
    item.dest_ref = f"label_queue/{scene}"
    item.meta = {**(item.meta or {}), "scene": scene, "detections": len(dets),
                 "queue_pending": pending}
    await session.commit()
    return {"item": _item_out(item), "detections": len(dets), "queue": queue}


# ---- L2 待确认队列（检出/外部标注 → 人工复核 → labels/*.txt） ----


def _parse_label_file(src: Path) -> tuple[list[str], list[str], int]:
    """标注文件解析 → (yolo-seg 行, 出现的类名, 跳过行数)。支持 YOLO-seg txt 与 COCO json。

    COCO：segmentation 多边形 → 归一化展开（images[].width/height）；category 名对齐
    缺陷三类（services.defects.CLASSES），未知类别跳过并计数（不静默混入训练集）。
    """
    from app.services.defects import CLASSES as DEFECT_CLASSES

    if src.suffix.lower() == ".json":
        data = json.loads(src.read_text(encoding="utf-8"))
        cats = {c["id"]: c["name"] for c in data.get("categories", [])}
        imgs = {i["id"]: i for i in data.get("images", [])}
        lines: list[str] = []
        used: list[str] = []
        skipped = 0
        for ann in data.get("annotations", []):
            cls_name = cats.get(ann.get("category_id"), "")
            if cls_name not in DEFECT_CLASSES.values():
                skipped += 1
                continue
            img = imgs.get(ann.get("image_id"))
            if img is None:
                skipped += 1
                continue
            w_img, h_img = img.get("width"), img.get("height")
            if not w_img or not h_img:
                skipped += 1
                continue
            cls_id = list(DEFECT_CLASSES.values()).index(cls_name)
            for seg in ann.get("segmentation") or []:
                if not isinstance(seg, list) or len(seg) < 6:
                    continue
                pts = list(zip(seg[0::2], seg[1::2]))
                norm = " ".join(f"{min(max(x / w_img, 0.0), 1.0):.6f} {min(max(y / h_img, 0.0), 1.0):.6f}"
                                for x, y in pts)
                lines.append(f"{cls_id} {norm}")
                if cls_name not in used:
                    used.append(cls_name)
        return lines, used, skipped
    lines = src.read_text(encoding="utf-8").splitlines()
    used: list[str] = []
    kept: list[str] = []
    skipped = 0
    for ln in (l.strip() for l in lines):
        if not ln:
            continue
        parts = ln.split()
        # YOLO-seg 行契约：类 id ∈ 缺陷三类 + ≥3 个坐标点（≥6 个数值）；坏行/未知类跳过计数
        if (len(parts) >= 7 and parts[0].isdigit() and int(parts[0]) in DEFECT_CLASSES
                and all(_is_float(p) for p in parts[1:])):
            kept.append(ln)
            cls_name = DEFECT_CLASSES[int(parts[0])]
            if cls_name not in used:
                used.append(cls_name)
        else:
            skipped += 1
    return kept, used, skipped


def _is_float(tok: str) -> bool:
    try:
        float(tok)
        return True
    except ValueError:
        return False


async def _import_label(
    session: AsyncSession, item: BackflowItem, src: Path, params: SceneImportParams
) -> dict:
    """外部标注文件 → 待确认队列（origin=file；并入数据集必须经人工 review——票 101 §2）。"""
    scene = params.scene or "upload"
    try:
        lines, used, skipped = _parse_label_file(src)
    except (json.JSONDecodeError, ValueError, IndexError) as exc:
        raise HTTPException(status_code=422, detail=f"标注文件解析失败:{exc}") from exc
    if not lines:
        raise HTTPException(status_code=422, detail="标注文件无可用行（类别须为 crack/spall/seepage）")
    bl.add_file_label(scene, item.path, lines, used)
    item.meta = {**(item.meta or {}), "scene": scene, "lines": len(lines),
                 "classes": used, "skipped": skipped}
    await session.commit()
    return {"item": _item_out(item), "lines": len(lines), "classes": used,
            "skipped": skipped, "scene": scene}


@router.get("/api/backflow/labels/queues")
async def label_queues(session: AsyncSession = Depends(get_session)):
    """全部队列摘要（场景 × 状态计数）。"""
    root = Path(get_settings().project_root_win)
    out = []
    for p in sorted((root / bl.QUEUE_ROOT).glob("*.json")) if (root / bl.QUEUE_ROOT).is_dir() else []:
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        counts: dict[str, int] = {}
        for i in data.get("items", []):
            counts[i["status"]] = counts.get(i["status"], 0) + 1
        out.append({"scene": data.get("scene", p.stem), "counts": counts,
                    "total": len(data.get("items", []))})
    return {"queues": out}


@router.get("/api/backflow/labels/{scene}/queue")
async def label_queue(scene: str, session: AsyncSession = Depends(get_session)):
    """场景队列（先把检出缓存里的新检出补挂进来——幂等，已复核不回退）。"""
    if not bl.is_safe_name(scene):
        raise HTTPException(status_code=400, detail="非法场景名")
    from app.services.defects import defect_service

    cache = defect_service._cache.get(scene)  # noqa: SLF001 — 只读检出缓存
    queue = bl.sync_from_cache(scene, cache)
    return queue


@router.post("/api/backflow/labels/{scene}/review")
async def label_review(scene: str, body: dict, session: AsyncSession = Depends(get_session)):
    """人工复核（票 101 §2）：accept/reject/reclassify/delete，qids 批量；接受才写标签。"""
    if not bl.is_safe_name(scene):
        raise HTTPException(status_code=400, detail="非法场景名")
    action = str(body.get("action", ""))
    qids = [str(q) for q in (body.get("qids") or [])]
    if not qids:
        raise HTTPException(status_code=422, detail="缺 qids")
    try:
        out = bl.review(scene, action, qids,
                        target_class=body.get("target_class"),
                        reviewer=str(body.get("reviewer") or ""),
                        dataset=str(body.get("dataset") or "defect_backflow"))
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return out


@router.get("/api/backflow/labels/datasets")
async def label_datasets(session: AsyncSession = Depends(get_session)):
    """回流数据集清单（yolo_finetune 可直接吃的 data.yaml 目录）。"""
    root = Path(get_settings().project_root_win)
    base = root / bl.DATASETS_ROOT
    out = []
    if base.is_dir():
        for d in sorted(p for p in base.iterdir() if p.is_dir()):
            n_img = len(list((d / "images").glob("*"))) if (d / "images").is_dir() else 0
            n_lbl = len(list((d / "labels").glob("*.txt"))) if (d / "labels").is_dir() else 0
            out.append({"name": d.name, "path": str(bl.DATASETS_ROOT / d.name).replace("\\", "/"),
                        "images": n_img, "label_files": n_lbl,
                        "has_yaml": (d / "data.yaml").is_file()})
    return {"datasets": out}


# ---- 运行时回流源（票 115 §7）：Mock 执行产物 → 统一血缘登记 ----


@router.post("/api/backflow/collect")
async def collect_backflow(body: dict, session: AsyncSession = Depends(get_session)):
    """运行时产物收口（与 multipart 文件回流同一张血缘表）：

    - gateway：狗端 Mock 网关 :8420 `/api/v1/logs/export` CSV（遥操作/会话执行日志）拉回登记；
    - evidence：证据目录最新执行产物（trace.csv / ulog）登记（已在证据中心可见的不动，
      只补血缘）；ulog 死格式经登记后即可走指标优化链；
    - bare_scenes：scene_convert 裸产物（assets/scenes/*/visual.glb 无 flight_plan）登记为
      可接线 mesh 项——一键回流优化的真实数据源。
    全部按 sha256/路径幂等，重复 collect 不重复登记。
    """
    require_host_runtime("backflow")
    root = Path(get_settings().project_root_win)
    source = str(body.get("source") or "")
    registered: list[dict] = []
    skipped = 0

    async def _runtime_item(path: Path, kind: str, sniffed: str, meta: dict) -> None:
        nonlocal skipped
        sha = hashlib.sha256()
        with path.open("rb") as f:
            while chunk := f.read(1 << 20):
                sha.update(chunk)
        sha_hex = sha.hexdigest()
        size = path.stat().st_size
        dup = (await session.scalars(
            select(BackflowItem).where(BackflowItem.source == "runtime")
            .where(BackflowItem.sha256 == sha_hex).limit(1)
        )).first()
        if dup is not None:
            skipped += 1
            return
        session.add(BackflowItem(
            source="runtime", kind=kind, level=bf.level_of(kind),
            status="staged" if bf.level_of(kind) == "L1" else "indexed",
            path=bf._rel(path), sha256=sha_hex, size=size, sniffed_type=sniffed,
            meta={**(meta or {}), "collected_at": time.strftime("%Y-%m-%d %H:%M:%S")},
        ))
        registered.append({"path": bf._rel(path), "kind": kind})

    if source == "gateway":
        import httpx

        try:
            port = int(body.get("gateway_port") or 8420)
        except (TypeError, ValueError) as exc:
            raise HTTPException(status_code=422, detail=f"gateway_port 非法:{body.get('gateway_port')!r}") from exc
        try:
            async with httpx.AsyncClient(timeout=httpx.Timeout(10.0)) as hc:
                resp = await hc.get(f"http://127.0.0.1:{port}/api/v1/logs/export")
                resp.raise_for_status()
        except (httpx.HTTPError, OSError) as exc:
            raise HTTPException(status_code=409, detail=f"网关 :{port} 不可达（先开会话/下发拉起）:{exc}") from exc
        out_dir = root / bf.BACKFLOW_ROOT / "runtime"
        out_dir.mkdir(parents=True, exist_ok=True)
        out = out_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_run_log.csv"
        out.write_bytes(resp.content)
        await _runtime_item(out, "telemetry", "text/csv",
                            {"origin": f"gateway:{port}", "gateway_variant": "platform-velocity"})
    elif source == "evidence":
        ev = root / ".scratch" / "evidence"
        if ev.is_dir():
            cands = [p for pat in ("*trace.csv", "*.ulg") for p in ev.rglob(pat) if p.is_file()]
            cands.sort(key=lambda p: p.stat().st_mtime, reverse=True)
            for p in cands[:30]:
                if p.stat().st_size > 500 * 1024 * 1024:
                    continue
                kind = "telemetry" if p.suffix == ".csv" else "ulog"
                await _runtime_item(p, kind, f"{'text/csv' if kind == 'telemetry' else 'px4/ulog'}",
                                    {"origin": "evidence"})
        await session.commit()
        return {"source": source, "registered": registered, "skipped": skipped}
    elif source == "bare_scenes":
        scenes = root / "assets" / "scenes"
        if scenes.is_dir():
            for scene_dir in sorted(p for p in scenes.iterdir() if p.is_dir()):
                glb = scene_dir / "visual.glb"
                if not glb.is_file() or (scene_dir / "flight_plan.json").is_file():
                    continue  # 完整链场景不重复登记
                dup = (await session.scalars(
                    select(BackflowItem).where(BackflowItem.source == "runtime")
                    .where(BackflowItem.kind == "mesh").where(BackflowItem.path == bf._rel(glb))
                    .limit(1)
                )).first()
                if dup is not None:
                    skipped += 1
                    continue
                session.add(BackflowItem(
                    source="runtime", kind="mesh", level="L1", status="staged",
                    path=bf._rel(glb), size=glb.stat().st_size, sniffed_type="model/gltf-binary",
                    dest=None, meta={"bare_scene": scene_dir.name,
                                     "note": "scene_convert 裸产物（无 flight_plan）→ 网格全链接线"},
                ))
                registered.append({"path": bf._rel(glb), "kind": "mesh"})
    else:
        raise HTTPException(status_code=422, detail="source 须为 gateway / evidence / bare_scenes")
    await session.commit()
    return {"source": source, "registered": registered, "skipped": skipped}
