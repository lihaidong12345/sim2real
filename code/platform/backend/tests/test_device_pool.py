"""票据 30 回归：模拟设备池——自动分配/绑定校验/名称快照/忙碌推导（真实 PG）。"""
import uuid

from sqlalchemy import delete, select

from app.models import Device, Task, TaskStatus
from app.services import device_pool
from app.services.catalog_seed import compute_device_status


async def _seed_devices(session) -> dict[str, Device]:
    await session.execute(delete(Task))
    await session.execute(delete(Device))
    rows = {
        "drone1": Device(name="无人机 A", kind="drone", status="online", meta={"type": "robot", "model": "x500"}),
        "drone2": Device(name="无人机 B", kind="drone", status="online", meta={"type": "robot", "model": "x500"}),
        "dog1": Device(name="机器狗 A", kind="quadruped", status="online", meta={"type": "robot", "model": "b2"}),
        "dog_off": Device(name="机器狗 禁用", kind="quadruped", status="offline", meta={"type": "robot", "model": "go2"}),
        "infra": Device(name="PX4 SITL", kind="drone", status="offline", meta={"type": "sitl", "token": "gz-14540"}),
    }
    for d in rows.values():
        session.add(d)
    await session.commit()
    return rows


async def _bind_queued(session, device_id) -> Task:
    """直接落一条排队任务占用设备（不经编排器，避免 fake 任务秒完成造成竞态）。"""
    t = Task(kind="m2a", name="占位任务", params={}, resource_tokens=[], status=TaskStatus.queued, device_id=device_id)
    session.add(t)
    await session.commit()
    return t


async def test_pick_device_by_category(stack):
    async with stack.sf() as session:
        rows = await _seed_devices(session)

    async with stack.sf() as session:
        got = await device_pool.pick_device(session, "m2a")
        assert got is not None and got.id == rows["drone1"].id  # 最早创建的在线无人机
        got = await device_pool.pick_device(session, "m4")
        assert got is not None and got.id == rows["dog1"].id  # 禁用机不参与
        assert await device_pool.pick_device(session, "fake") is None


async def test_pick_device_skips_busy(stack):
    async with stack.sf() as session:
        rows = await _seed_devices(session)
        await _bind_queued(session, rows["drone1"].id)

        async with stack.sf() as session2:
            got = await device_pool.pick_device(session2, "m2b")
            assert got is not None and got.id == rows["drone2"].id  # drone1 忙 → 落到 drone2

            import pytest

            with pytest.raises(ValueError, match="忙碌"):
                await device_pool.validate_binding(session2, rows["drone1"].id, "m2a")
            with pytest.raises(ValueError, match="品类不匹配"):
                await device_pool.validate_binding(session2, rows["drone1"].id, "m4")
            with pytest.raises(ValueError, match="禁用"):
                await device_pool.validate_binding(session2, rows["dog_off"].id, "m4")
            with pytest.raises(ValueError, match="基础设施"):
                await device_pool.validate_binding(session2, rows["infra"].id, "m2a")


async def test_submit_snapshot_and_robot_busy_status(stack):
    async with stack.sf() as session:
        rows = await _seed_devices(session)
        await _bind_queued(session, rows["drone1"].id)

    task = await stack.orch.submit("fake", "快照任务", {"steps": 1, "step_seconds": 0.05}, [], device_id=rows["drone2"].id, device_name="无人机 B")
    assert task.device_id == rows["drone2"].id
    assert task.params["device_snapshot"] == {"id": str(rows["drone2"].id), "name": "无人机 B"}

    async with stack.sf() as session:
        all_rows = (await session.scalars(select(Device))).all()
        status = await compute_device_status(all_rows, stack.orch, session)
        by_id = {r["id"]: r for r in status}
        assert by_id[str(rows["drone1"].id)]["status"] == "busy"  # queued 绑定即忙
        assert by_id[str(rows["drone2"].id)]["status"] in ("busy", "online")  # 提交后很快跑完，两态皆合法
        assert by_id[str(rows["dog_off"].id)]["status"] == "offline"
        assert by_id[str(rows["infra"].id)]["status"] in ("running", "idle")  # 基础设施口径不变（令牌推导）


async def test_delete_device_falls_back_to_snapshot(stack):
    async with stack.sf() as session:
        rows = await _seed_devices(session)
    task = await stack.orch.submit("fake", "历史任务", {"steps": 1, "step_seconds": 0.05}, [], device_id=rows["drone1"].id, device_name="无人机 A")

    async with stack.sf() as session:
        d = await session.get(Device, rows["drone1"].id)
        await session.delete(d)
        await session.commit()

    async with stack.sf() as session:
        t = await session.get(Task, task.id)
        assert t.device_id is None  # FK ON DELETE SET NULL
        assert t.params["device_snapshot"]["name"] == "无人机 A"  # 快照兜底可读
        assert (await session.scalars(select(Device).where(Device.id == rows["drone1"].id))).all() == []
        assert isinstance(uuid.UUID(str(t.id)), uuid.UUID)
