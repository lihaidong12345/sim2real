"""模拟设备池（票据 30）：机器人设备的注册/分配/忙碌推导。

领域口径（票据 30 拍板）：
- 绑定只发生在机器人设备（meta.type='robot'）上；SITL/网关/训练器/重建器属基础设施，
  仍由 catalog_seed 种子 + 令牌/探活推导，不参与任务绑定。
- 兼容性：m2a/m2b/m3/m4f → drone；m4 → quadruped；其余 kind（fake/scene_import）不绑设备。
- 状态：offline=手动禁用（不参与分配）；busy=有排队/运行中任务绑定；online=空闲可接。
"""
import uuid

from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.models import Device, Task, TaskStatus

# 链路 → 设备品类（链路×场景兼容性同源思路：数据口径，不硬编码 UI）
KIND_DEVICE: dict[str, str] = {
    "m2a": "drone",
    "m2b": "drone",
    "m3": "drone",
    "m4f": "drone",
    "m4": "quadruped",
}

ACTIVE = (TaskStatus.queued, TaskStatus.running)


async def busy_device_ids(session: AsyncSession) -> set[uuid.UUID]:
    """当前被排队/运行中任务占用的设备 id 集合。"""
    rows = await session.scalars(select(Task.device_id).where(Task.status.in_(ACTIVE), Task.device_id.is_not(None)))
    return set(rows)


async def list_robot_devices(session: AsyncSession) -> list[Device]:
    rows = (await session.scalars(select(Device).order_by(Device.created_at))).all()
    return [d for d in rows if (d.meta or {}).get("type") == "robot"]


async def pick_device(session: AsyncSession, kind: str) -> Device | None:
    """按品类自动分配：最早的在线且未被占用的机器人设备；无则 None（任务照发，未绑定）。"""
    want = KIND_DEVICE.get(kind)
    if want is None:
        return None
    busy = await busy_device_ids(session)
    for d in await list_robot_devices(session):
        if d.kind == want and d.status == "online" and d.id not in busy:
            return d
    return None


async def validate_binding(session: AsyncSession, device_id: uuid.UUID, kind: str) -> Device:
    """显式指定设备时的校验：存在/机器人/品类匹配/在线/未被占用，违规抛 ValueError。"""
    d = await session.get(Device, device_id)
    if d is None:
        raise ValueError("设备不存在")
    if (d.meta or {}).get("type") != "robot":
        raise ValueError("基础设施设备不参与任务绑定（仅机器人设备可绑定）")
    want = KIND_DEVICE.get(kind)
    if want is None:
        raise ValueError(f"链路 {kind} 不支持设备绑定")
    if d.kind != want:
        raise ValueError(f"设备品类不匹配：任务需要 {want}，设备为 {d.kind}")
    if d.status != "online":
        raise ValueError("设备已禁用（offline），不参与绑定")
    if d.id in await busy_device_ids(session):
        raise ValueError("设备忙碌（已有排队/运行中任务绑定），请选其他设备或使用自动分配")
    return d
