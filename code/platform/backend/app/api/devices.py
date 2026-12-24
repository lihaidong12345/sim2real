"""REST：设备域（/api/devices*）——列表状态聚合 + 机器人设备 CRUD（票据 30 设备池）。

项6/S3 自 api/catalog.py 按域拆出：URL、请求/响应形状、tags 与拆分前完全一致
（外部契约 #6 冻结）。绑定只发生在机器人设备上，基础设施设备由系统管理。
"""
import uuid

from fastapi import APIRouter, Depends, HTTPException
from sqlalchemy.ext.asyncio import AsyncSession

from app.api.deps import get_orchestrator
from app.core.db import get_session
from app.schemas.task import DeviceCreate, DeviceUpdate
from app.services import catalog_seed
from app.services.orchestrator import Orchestrator

router = APIRouter(tags=["catalog"])


@router.get("/api/devices")
async def list_devices(
    session: AsyncSession = Depends(get_session),
    orch: Orchestrator = Depends(get_orchestrator),
):
    rows = await catalog_seed.ensure_devices(session)
    return await catalog_seed.compute_device_status(rows, orch, session)


@router.post("/api/devices", status_code=201)
async def create_device(
    body: DeviceCreate,
    session: AsyncSession = Depends(get_session),
):
    from app.models import Device

    d = Device(name=body.name, kind=body.kind, status="online", meta={"type": "robot", "model": body.model})
    session.add(d)
    await session.commit()
    await session.refresh(d)
    return {
        "id": str(d.id),
        "name": d.name,
        "kind": d.kind,
        "type": "robot",
        "model": body.model,
        "status": "online",
        "meta": d.meta,
        "running_task_id": None,
        "updated_at": d.updated_at.isoformat() if d.updated_at else None,
    }


@router.patch("/api/devices/{device_id}")
async def update_device(
    device_id: uuid.UUID,
    body: DeviceUpdate,
    session: AsyncSession = Depends(get_session),
):
    from app.models import Device

    d = await session.get(Device, device_id)
    if d is None or (d.meta or {}).get("type") != "robot":
        raise HTTPException(status_code=404, detail="机器人设备不存在（基础设施设备由系统管理）")
    if body.name is not None:
        d.name = body.name
    if body.status is not None:
        d.status = body.status
    await session.commit()
    return {"id": str(d.id), "name": d.name, "status": d.status}


@router.delete("/api/devices/{device_id}")
async def delete_device(
    device_id: uuid.UUID,
    session: AsyncSession = Depends(get_session),
):
    from sqlalchemy import select

    from app.models import Device, Task
    from app.services.device_pool import ACTIVE

    d = await session.get(Device, device_id)
    if d is None or (d.meta or {}).get("type") != "robot":
        raise HTTPException(status_code=404, detail="机器人设备不存在（基础设施设备由系统管理）")
    bound = (
        await session.scalars(select(Task).where(Task.status.in_(ACTIVE), Task.device_id == device_id))
    ).first()
    if bound is not None:
        raise HTTPException(status_code=422, detail=f"设备有排队/运行中任务（{bound.name}），先取消再删除")
    # 历史任务 device_id 由 FK ON DELETE SET NULL 置空；名称快照在 params.device_snapshot
    await session.delete(d)
    await session.commit()
    return {"deleted": str(device_id)}
