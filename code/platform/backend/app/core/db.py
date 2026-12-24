"""异步引擎/会话与事件监听连接（票据 11：outbox + LISTEN/NOTIFY）。"""
import asyncio
import contextlib
import json
import logging
from typing import Callable

from sqlalchemy.ext.asyncio import (
    AsyncEngine,
    AsyncSession,
    async_sessionmaker,
    create_async_engine,
)
from sqlalchemy.orm import DeclarativeBase

from app.core.config import get_settings

logger = logging.getLogger(__name__)

NOTIFY_CHANNEL = "sim2real_events"


class Base(DeclarativeBase):
    pass


def create_engine() -> AsyncEngine:
    return create_async_engine(get_settings().async_db_url, pool_pre_ping=True)


def make_session_factory(engine: AsyncEngine) -> async_sessionmaker:
    return async_sessionmaker(engine, expire_on_commit=False)


async def get_session() -> AsyncSession:
    """FastAPI 依赖：请求级会话。工厂由 main 启动时装配。"""
    from app.main import app_state

    async with app_state.session_factory() as session:
        yield session


@contextlib.asynccontextmanager
async def get_session_cm() -> AsyncSession:
    """非依赖注入场景（WS 路由等）的会话上下文。"""
    from app.main import app_state

    async with app_state.session_factory() as session:
        yield session


class NotifyListener:
    """独占 asyncpg 连接 LISTEN 事件通道，回调注入；断线自动重连。

    NOTIFY 由写事务提交后投递，天然与 outbox 行一致（票据 11 决策）。
    """

    def __init__(self, engine: AsyncEngine, on_notify: Callable[[dict], None]):
        self._engine = engine
        self._on_notify = on_notify
        self._task: asyncio.Task | None = None

    def start(self) -> None:
        self._task = asyncio.create_task(self._run(), name="notify-listener")

    async def stop(self) -> None:
        if self._task:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._task
            self._task = None

    async def _run(self) -> None:
        while True:
            conn = None
            try:
                conn = await self._engine.connect()
                raw = await conn.get_raw_connection()
                driver_conn = raw.driver_connection
                await driver_conn.add_listener(NOTIFY_CHANNEL, self._on_notify_raw)
                logger.info("LISTEN %s 已建立", NOTIFY_CHANNEL)
                while True:
                    await asyncio.sleep(3600)
            except asyncio.CancelledError:
                if conn is not None:
                    with contextlib.suppress(Exception):
                        await conn.close()
                raise
            except Exception:
                logger.exception("NOTIFY 监听断开，5s 后重连")
                if conn is not None:
                    with contextlib.suppress(Exception):
                        await conn.close()
                await asyncio.sleep(5)

    def _on_notify_raw(self, connection, pid, channel, payload) -> None:
        try:
            self._on_notify(json.loads(payload))
        except (json.JSONDecodeError, TypeError):
            logger.warning("收到无法解析的 NOTIFY 载荷: %r", payload)
