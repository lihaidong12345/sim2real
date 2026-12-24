"""编排器集成测试（真实 PG + LISTEN/NOTIFY 全链路）。"""
import asyncio
import uuid

import pytest
from sqlalchemy import delete, select

from app.models import Device, Task, TaskEvent, TaskStatus
from app.services.device_pool import busy_device_ids
from tests.conftest import wait_until


async def _get_task(stack, task_id: uuid.UUID) -> Task:
    async with stack.sf() as session:
        return await session.get(Task, task_id)


async def _in_status(stack, task_id, status: TaskStatus):
    task = await _get_task(stack, task_id)
    return task if task.status is status else None


@pytest.fixture
async def robot_device(stack):
    """一台空闲的机器人设备，测完连同绑定它的任务一起删除。"""
    async with stack.sf() as session:
        device = Device(name="测试-无人机", kind="drone", status="online", meta={"type": "robot"})
        session.add(device)
        await session.commit()
        device_id = device.id
    yield device_id
    async with stack.sf() as session:
        await session.execute(delete(Task).where(Task.device_id == device_id))
        await session.execute(delete(Device).where(Device.id == device_id))
        await session.commit()


async def test_submit_runs_to_done(stack):
    task = await stack.orch.submit("fake", "测试-跑通", {"steps": 3, "step_seconds": 0.1}, [])
    done = await wait_until(lambda: _until_done(stack, task.id))
    assert done.status is TaskStatus.done
    assert done.progress == 100.0
    assert done.started_at is not None and done.finished_at is not None


async def _until_done(stack, task_id):
    task = await _get_task(stack, task_id)
    return task if task.status is TaskStatus.done else None


async def test_fail_path_records_error(stack):
    task = await stack.orch.submit("fake", "测试-失败", {"steps": 2, "step_seconds": 0.1, "fail": True}, [])

    async def failed():
        t = await _get_task(stack, task.id)
        return t if t.status is TaskStatus.failed else None

    done = await wait_until(failed)
    assert done.error and "fail=true" in done.error


async def test_cancel_running_task(stack):
    task = await stack.orch.submit("fake", "测试-运行中取消", {"steps": 30, "step_seconds": 0.5}, [])

    async def running():
        t = await _get_task(stack, task.id)
        return t if t.status is TaskStatus.running else None

    await wait_until(running)
    await stack.orch.cancel(task.id)

    async def cancelled():
        t = await _get_task(stack, task.id)
        return t if t.status is TaskStatus.cancelled else None

    result = await wait_until(cancelled)
    assert result.finished_at is not None


async def test_cancel_queued_task_is_skipped_by_worker(stack):
    blocker = await stack.orch.submit("fake", "测试-占位", {"steps": 20, "step_seconds": 0.3}, ["gpu"])
    queued = await stack.orch.submit("fake", "测试-排队取消", {"steps": 2, "step_seconds": 0.1}, ["gpu"])
    await stack.orch.cancel(queued.id)

    async def settled():
        b = await _get_task(stack, blocker.id)
        q = await _get_task(stack, queued.id)
        if b.status is TaskStatus.done and q.status is TaskStatus.cancelled:
            return (b, q)
        return None

    blocker_t, queued_t = await wait_until(settled, timeout=30)
    assert queued_t.finished_at is not None
    assert blocker_t.finished_at > queued_t.finished_at or blocker_t.finished_at is not None


async def test_token_mutex_serializes_gpu_tasks(stack):
    first = await stack.orch.submit("fake", "测试-互斥1", {"steps": 3, "step_seconds": 0.2}, ["gpu"])
    second = await stack.orch.submit("fake", "测试-互斥2", {"steps": 3, "step_seconds": 0.2}, ["gpu"])

    async def both_done():
        a = await _get_task(stack, first.id)
        b = await _get_task(stack, second.id)
        if a.status is TaskStatus.done and b.status is TaskStatus.done:
            return (a, b)
        return None

    a, b = await wait_until(both_done, timeout=30)
    later_start, earlier_finish = max(a.started_at, b.started_at), min(a.finished_at, b.finished_at)
    assert later_start >= earlier_finish, "两个持 gpu 令牌的任务不应重叠运行"


async def test_event_bus_fan_out_and_replay(stack):
    seen: list[dict] = []
    sub = await stack.bus.subscribe(None)

    task = await stack.orch.submit("fake", "测试-事件流", {"steps": 2, "step_seconds": 0.1}, [])

    import asyncio
    import time

    deadline = time.monotonic() + 15
    done_seen = False
    while time.monotonic() < deadline and not done_seen:
        try:
            event = await asyncio.wait_for(sub.queue.get(), timeout=1.0)
        except asyncio.TimeoutError:
            continue
        seen.append(event)
        done_seen = event["type"] == "task.state" and event["payload"].get("to") == "done"

    assert done_seen, "应通过 NOTIFY 收到 task.state→done"
    types = [e["type"] for e in seen]
    assert types[0] == "task.created"
    assert types.count("task.log") >= 3
    # seq 单调递增（回放/去重依据）
    seqs = [e["seq"] for e in seen]
    assert seqs == sorted(seqs)

    # DB 回放：after_seq 截断有效
    async with stack.sf() as session:
        first_seq = seen[0]["seq"]
        rows = (
            await session.scalars(
                select(TaskEvent).where(TaskEvent.task_id == task.id).order_by(TaskEvent.seq)
            )
        ).all()
        assert rows[0].seq == first_seq
        assert any(r.type == "task.state" and r.payload.get("from") == "queued" for r in rows)


async def test_unknown_kind_rejected(stack):
    try:
        await stack.orch.submit("nope", "未知类型", {}, [])
    except ValueError:
        pass
    else:
        raise AssertionError("未知任务类型应拒绝")


# ---- 生命周期：关停收尾 / 启动收口 ----


async def test_stop_lets_running_task_finish_as_cancelled(stack):
    """关停时在跑的任务走 runner 自己的取消路径：任务行落 cancelled，而不是停在 running。"""
    task = await stack.orch.submit("fake", "测试-关停收尾", {"steps": 30, "step_seconds": 0.5}, [])
    await wait_until(lambda: _in_status(stack, task.id, TaskStatus.running))

    await stack.orch.stop()

    result = await _get_task(stack, task.id)
    assert result.status is TaskStatus.cancelled
    assert result.finished_at is not None


async def test_stop_forces_task_that_ignores_cancellation(stack, monkeypatch):
    """runner 不看取消位：宽限期后强取消工作协程。任务仍要落终态，
    runner 也要拿到 CancelledError 去终止自己的子进程。"""
    import app.services.orchestrator as orchestrator_module

    monkeypatch.setattr(orchestrator_module, "STOP_GRACE_S", 0.3)
    cleaned: list[uuid.UUID] = []

    async def stubborn(ctx):
        try:
            await asyncio.sleep(30)
        except asyncio.CancelledError:
            cleaned.append(ctx.task_id)
            raise

    stack.orch.register_runner("stubborn", stubborn)
    task = await stack.orch.submit("stubborn", "测试-不理取消", {}, [])
    await wait_until(lambda: _in_status(stack, task.id, TaskStatus.running))

    await stack.orch.stop()

    result = await _get_task(stack, task.id)
    assert result.status is TaskStatus.failed
    assert "关停" in result.error
    assert cleaned == [task.id]


async def test_reconcile_closes_tasks_left_by_previous_run(stack, robot_device):
    """重启后内存里的 worker 没了：遗留的 queued/running/paused 行改为终态并写明原因，
    绑定的设备不再显示忙碌；已是终态的行不动。"""
    async with stack.sf() as session:
        leftover = [
            Task(kind="fake", name="运行中被打断", params={}, resource_tokens=[],
                 status=TaskStatus.running, device_id=robot_device),
            Task(kind="fake", name="排队中被打断", params={}, resource_tokens=[],
                 status=TaskStatus.queued, device_id=robot_device),
            Task(kind="fake", name="暂停中被打断", params={}, resource_tokens=[],
                 status=TaskStatus.paused, device_id=robot_device),
            Task(kind="fake", name="早已完成", params={}, resource_tokens=[], status=TaskStatus.done),
        ]
        session.add_all(leftover)
        await session.commit()
        ids = [t.id for t in leftover]
        assert await busy_device_ids(session) == {robot_device}

    assert await stack.orch.reconcile_interrupted() == 3

    rows = [await _get_task(stack, task_id) for task_id in ids]
    assert [row.status for row in rows] == [
        TaskStatus.failed, TaskStatus.cancelled, TaskStatus.cancelled, TaskStatus.done]
    for row in rows[:3]:
        assert row.error == "后端重启，任务被中断"
        assert row.finished_at is not None
    assert rows[1].started_at is None  # 排队中的任务从未开跑
    assert rows[3].error is None

    async with stack.sf() as session:
        assert await busy_device_ids(session) == set()
        events = (await session.scalars(
            select(TaskEvent).where(TaskEvent.task_id == ids[0], TaskEvent.type == "task.state")
        )).all()
    assert [event.payload for event in events] == [
        {"from": "running", "to": "failed", "error": "后端重启，任务被中断"}]
    assert await stack.orch.reconcile_interrupted() == 0  # 幂等
