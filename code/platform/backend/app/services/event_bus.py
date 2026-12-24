"""事件总线：outbox 发布 + NOTIFY 监听泵 + 进程内订阅扇出（票据 08/11）。

发布路径：同一事务内 INSERT events + pg_notify（提交后投递，outbox 一致性）。
订阅路径：/ws/events 等经 subscribe() 拿队列；监听泵把 NOTIFY 转投订阅者，
载荷超过 ~7KB 时只发 {ref:true}，泵回查库后广播（绕开 NOTIFY 8000 字节上限）。
"""
import asyncio
import contextlib
import json
import logging
import uuid

from sqlalchemy import select, text
from sqlalchemy.ext.asyncio import AsyncSession, async_sessionmaker

from app.core.db import NOTIFY_CHANNEL
from app.models import TaskEvent

logger = logging.getLogger(__name__)

_NOTIFY_PAYLOAD_LIMIT = 7000


class Subscriber:
    def __init__(self, task_id: uuid.UUID | None = None):
        self.task_id = task_id
        self.queue: asyncio.Queue[dict | None] = asyncio.Queue(maxsize=1000)

    def matches(self, event: dict) -> bool:
        return self.task_id is None or event.get("task_id") == str(self.task_id)


class EventBus:
    def __init__(self, session_factory: async_sessionmaker):
        self._session_factory = session_factory
        self._subscribers: list[Subscriber] = []
        self._lock = asyncio.Lock()
        self._notify_queue: asyncio.Queue[dict] = asyncio.Queue(maxsize=10000)
        self._pump: asyncio.Task | None = None

    # ---- 发布（与业务写同一 session/事务） ----

    async def publish(
        self, session: AsyncSession, task_id: uuid.UUID | None, type_: str, payload: dict
    ) -> int:
        event = TaskEvent(task_id=task_id, type=type_, payload=payload)
        session.add(event)
        await session.flush()
        body = {"seq": event.seq, "task_id": str(task_id) if task_id else None, "type": type_}
        if len(json.dumps(body | {"payload": payload}, default=str)) <= _NOTIFY_PAYLOAD_LIMIT:
            body["payload"] = payload
        else:
            body["ref"] = True  # 大载荷：通知只带 seq，泵回查后广播
        await session.execute(
            text("SELECT pg_notify(:channel, :payload)"),
            {"channel": NOTIFY_CHANNEL, "payload": json.dumps(body, default=str)},
        )
        return event.seq

    # ---- 订阅 ----

    async def subscribe(self, task_id: uuid.UUID | None = None) -> Subscriber:
        sub = Subscriber(task_id)
        async with self._lock:
            self._subscribers.append(sub)
        return sub

    async def unsubscribe(self, sub: Subscriber) -> None:
        async with self._lock:
            with contextlib.suppress(ValueError):
                self._subscribers.remove(sub)

    def _fan_out(self, event: dict) -> None:
        for sub in list(self._subscribers):
            if sub.matches(event):
                with contextlib.suppress(asyncio.QueueFull):
                    sub.queue.put_nowait(event)

    # ---- NOTIFY 泵 ----

    def start(self) -> None:
        self._pump = asyncio.create_task(self._run_pump(), name="event-bus-pump")

    async def stop(self) -> None:
        if self._pump:
            self._pump.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._pump
            self._pump = None

    def feed_notify(self, body: dict) -> None:
        """NotifyListener 回调入口。"""
        with contextlib.suppress(asyncio.QueueFull):
            self._notify_queue.put_nowait(body)

    async def _run_pump(self) -> None:
        while True:
            body = await self._notify_queue.get()
            try:
                if body.get("ref"):
                    event = await self._fetch_event(body["seq"])
                    if event:
                        self._fan_out(event)
                    continue
                self._fan_out(body)
            except Exception:
                logger.exception("事件泵处理失败: %r", body)

    async def _fetch_event(self, seq: int) -> dict | None:
        async with self._session_factory() as session:
            row = await session.get(TaskEvent, seq)
            if row is None:
                return None
            return {
                "seq": row.seq,
                "task_id": str(row.task_id) if row.task_id else None,
                "type": row.type,
                "payload": row.payload,
            }


async def replay_events(session: AsyncSession, after_seq: int, task_id: uuid.UUID | None = None) -> list[dict]:
    """last_event_id 重连回放：按 seq 升序取 after_seq 之后的事件（票据 11）。"""
    stmt = select(TaskEvent).where(TaskEvent.seq > after_seq).order_by(TaskEvent.seq)
    if task_id is not None:
        stmt = stmt.where(TaskEvent.task_id == task_id)
    rows = (await session.scalars(stmt)).all()
    return [
        {
            "seq": r.seq,
            "task_id": str(r.task_id) if r.task_id else None,
            "type": r.type,
            "payload": r.payload,
            "created_at": r.created_at.isoformat() if r.created_at else None,
        }
        for r in rows
    ]
