"""测试装配：真实 PG 上的编排栈夹具；每用例前清任务域表。

票据 15 §7 建议：测试固定用临时库 sim2real_test（勿打 dev 库）——env 须在
import app 前设置；Settings 在模块顶部就实例化一次，用来守卫库名。
"""
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from sqlalchemy import text

TEST_DB = "sim2real_test"

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from app.core.config import get_settings  # noqa: E402

# 夹具每个用例前 TRUNCATE 任务域表，库名因此无视环境变量强制指定：环境里已有的
# SIM2REAL_PG_DB（如 compose 容器的 sim2real）指向的库宁可连不上，也不能被测试清空。
os.environ["SIM2REAL_PG_DB"] = TEST_DB
_suite_db = get_settings().pg_db
if not _suite_db.endswith("_test"):
    raise RuntimeError(f"测试只能连以 _test 结尾的库，当前配置指向 {_suite_db!r}")

from app.core.db import NotifyListener, create_engine, make_session_factory  # noqa: E402
from app.runners.fake import run_fake_task  # noqa: E402
from app.services.event_bus import EventBus  # noqa: E402
from app.services.orchestrator import Orchestrator  # noqa: E402


@pytest.fixture
async def stack():
    engine = create_engine()
    sf = make_session_factory(engine)
    bus = EventBus(sf)
    orch = Orchestrator(sf, bus)
    orch.register_runner("fake", run_fake_task)
    listener = NotifyListener(engine, bus.feed_notify)

    async with sf() as session:
        await session.execute(text("TRUNCATE task_artifacts, events, tasks RESTART IDENTITY CASCADE"))
        await session.commit()

    bus.start()
    listener.start()
    orch.start()
    yield SimpleNamespace(engine=engine, sf=sf, bus=bus, orch=orch)
    await orch.stop()
    await bus.stop()
    await listener.stop()
    await engine.dispose()


async def wait_until(predicate, timeout: float = 15.0, interval: float = 0.1):
    import asyncio
    import time

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = await predicate()
        if result:
            return result
        await asyncio.sleep(interval)
    raise TimeoutError("条件等待超时")
