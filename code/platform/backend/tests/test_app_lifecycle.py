"""后端进程生命周期：启动时收口上一个进程留下的任务（数据库没就绪也不挡启动），
关停时每一步清理都执行。"""
import asyncio
import logging
import uuid

import pytest
from asyncpg.exceptions import InvalidPasswordError
from fastapi.testclient import TestClient
from sqlalchemy.exc import OperationalError

from app.core.db import create_engine, make_session_factory
from app.models import Task, TaskStatus


async def _seed_running_task() -> uuid.UUID:
    """模拟上一个进程被中断：库里留下一行 running 的任务。"""
    engine = create_engine()
    try:
        async with make_session_factory(engine)() as session:
            task = Task(kind="fake", name="上一个进程留下的任务", params={}, resource_tokens=[],
                        status=TaskStatus.running)
            session.add(task)
            await session.commit()
            return task.id
    finally:
        await engine.dispose()


async def _read_task(task_id: uuid.UUID) -> Task:
    engine = create_engine()
    try:
        async with make_session_factory(engine)() as session:
            return await session.get(Task, task_id)
    finally:
        await engine.dispose()


def test_startup_closes_tasks_interrupted_by_previous_run():
    """上一个进程崩溃或被杀后，库里停在 running 的任务不会再被执行，也取消不了：
    启动时收口为 failed，并写明是重启造成的。"""
    from app.main import app

    task_id = asyncio.run(_seed_running_task())

    with TestClient(app):
        pass

    task = asyncio.run(_read_task(task_id))
    assert task.status is TaskStatus.failed
    assert task.error == "后端重启，任务被中断"
    assert task.finished_at is not None


def test_shutdown_runs_every_cleanup_step_even_if_one_fails(monkeypatch):
    """关停链上任何一步抛错，后面的清理（停编排器、事件总线、监听、释放连接）仍要执行。"""
    from app.main import app
    from app.services import drone_downlink
    from app.services.event_bus import EventBus

    stopped: list[str] = []
    original_stop = EventBus.stop

    async def fail_first_step() -> None:
        raise RuntimeError("boom")

    async def recording_stop(self) -> None:
        await original_stop(self)
        stopped.append("event bus")

    monkeypatch.setattr(drone_downlink, "close_supervisor", fail_first_step)
    monkeypatch.setattr(EventBus, "stop", recording_stop)

    with pytest.raises(RuntimeError, match="boom"):
        with TestClient(app):
            pass
    assert stopped == ["event bus"]


@pytest.mark.parametrize(
    "db_error",
    [
        ConnectionRefusedError(111, "Connection refused"),  # 数据库进程没起
        InvalidPasswordError("password authentication failed"),  # 角色或库还不存在：asyncpg 的原始异常
        OperationalError("SELECT …", {}, OSError("connection lost")),  # 执行语句时的 SQLAlchemy 异常
        TimeoutError(),  # 连接超时
    ],
    ids=["connection-refused", "asyncpg-raw", "sqlalchemy", "timeout"],
)
def test_startup_survives_database_not_ready(monkeypatch, caplog, db_error):
    """后端一贯允许先于数据库启动：compose 在全新数据卷上是先起全套、再进容器建库，
    demo-postgres 没起时后端也是先起来等它。启动收口连不上库时只记日志，不能让后端起不来。
    库没就绪时抛出的异常类型不止一种（compose 实跑撞到的是没被 SQLAlchemy 包装的 asyncpg 异常），
    所以这里逐种钉住。"""
    from app.main import app
    from app.services import orchestrator as orchestrator_module

    async def database_is_down(self) -> int:
        raise db_error

    monkeypatch.setattr(orchestrator_module.Orchestrator, "reconcile_interrupted", database_is_down)
    with caplog.at_level(logging.WARNING, logger="app.main"):
        with TestClient(app) as client:
            assert client.get("/api/system/health").status_code == 200
    assert "启动收口未执行" in caplog.text


def test_tasks_left_by_previous_run_are_closed_on_the_next_start(monkeypatch, caplog):
    """第一次启动时库还没就绪、没收口；库就绪后下一次启动要把遗留任务收掉。"""
    from app.main import app
    from app.services import orchestrator as orchestrator_module

    task_id = asyncio.run(_seed_running_task())
    original_reconcile = orchestrator_module.Orchestrator.reconcile_interrupted
    outcomes = iter((ConnectionRefusedError(111, "Connection refused"), None))

    async def flaky_reconcile(self) -> int:
        error = next(outcomes)
        if error is not None:
            raise error
        return await original_reconcile(self)

    monkeypatch.setattr(orchestrator_module.Orchestrator, "reconcile_interrupted", flaky_reconcile)
    with TestClient(app):
        pass
    assert asyncio.run(_read_task(task_id)).status is TaskStatus.running  # 第一次：库没就绪，原样留着

    with TestClient(app):
        pass
    task = asyncio.run(_read_task(task_id))
    assert task.status is TaskStatus.failed
    assert task.error == "后端重启，任务被中断"
