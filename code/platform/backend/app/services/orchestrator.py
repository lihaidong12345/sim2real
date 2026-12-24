"""自研 asyncio 轻编排：状态机 + 资源令牌互斥 + 单 worker 队列（票据 08/11）。

M0′ 只注册假任务 runner；M1′ 在 runners 注册真实链路（wsl/win/网关代理）并加看门狗。
状态机：queued→running→done|failed|cancelled（paused 保留，M1′ 接暂停语义）。
"""
import asyncio
import contextlib
import logging
import uuid
from datetime import datetime, timezone

from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession, async_sessionmaker

from app.models import Task, TaskArtifact, TaskStatus
from app.services.event_bus import EventBus

logger = logging.getLogger(__name__)

# 合法状态迁移（票据 08 状态机）
TRANSITIONS: dict[TaskStatus, set[TaskStatus]] = {
    TaskStatus.queued: {TaskStatus.running, TaskStatus.cancelled},
    TaskStatus.running: {TaskStatus.done, TaskStatus.failed, TaskStatus.cancelled, TaskStatus.paused},
    TaskStatus.paused: {TaskStatus.running, TaskStatus.cancelled},
    TaskStatus.done: set(),
    TaskStatus.failed: set(),
    TaskStatus.cancelled: set(),
}

KNOWN_TOKENS = ("gpu", "gz-14540", "m4-train")

# 启动收口：上一个进程没跑完的任务改为终态。受状态机约束，queued/paused 只能到 cancelled
INTERRUPTED_FINAL: dict[TaskStatus, TaskStatus] = {
    TaskStatus.queued: TaskStatus.cancelled,
    TaskStatus.running: TaskStatus.failed,
    TaskStatus.paused: TaskStatus.cancelled,
}
INTERRUPTED_ERROR = "后端重启，任务被中断"
FORCED_STOP_ERROR = "后端关停时任务未在宽限期内自行终止，已被强制取消"
STOP_GRACE_S = 15.0  # 关停时等在跑的任务自行终止子进程并落库的时间


class IllegalTransition(Exception):
    pass


class TaskCancelledError(Exception):
    """runner 内部协作取消信号。"""


class RunnerContext:
    """runner 执行上下文：分阶段写事件（log/progress）+ 产物登记 + 协作取消。"""

    def __init__(
        self,
        task_id: uuid.UUID,
        params: dict,
        resource_tokens: list[str],
        session_factory: async_sessionmaker,
        bus: EventBus,
        cancel_event: asyncio.Event,
    ):
        self.task_id = task_id
        self.params = params
        self.resource_tokens = resource_tokens
        self._session_factory = session_factory
        self._bus = bus
        self._cancel_event = cancel_event

    async def sleep(self, seconds: float) -> None:
        """分片睡眠，随时响应取消。"""
        steps = max(int(seconds / 0.1), 1)
        for _ in range(steps):
            if self._cancel_event.is_set():
                raise TaskCancelledError
            await asyncio.sleep(min(0.1, seconds / steps))

    @property
    def cancelled(self) -> bool:
        return self._cancel_event.is_set()

    async def log(self, message: str, level: str = "info") -> None:
        async with self._session_factory() as session:
            await self._bus.publish(session, self.task_id, "task.log", {"level": level, "message": message})
            await session.commit()

    async def progress(self, value: float, stage: str | None = None) -> None:
        async with self._session_factory() as session:
            task = await session.get(Task, self.task_id)
            if task and task.status is TaskStatus.running:
                task.progress = min(max(value, 0.0), 100.0)
                await self._bus.publish(
                    session, self.task_id, "task.progress", {"progress": task.progress, "stage": stage}
                )
                await session.commit()

    async def artifact(self, path: str, size: int, kind: str = "file") -> None:
        """登记产物（task_artifacts 表 + task.artifact 事件，前端证据面板实时可见）。"""
        async with self._session_factory() as session:
            session.add(TaskArtifact(task_id=self.task_id, kind=kind, path=path, meta={"size": size}))
            await self._bus.publish(session, self.task_id, "task.artifact", {"path": path, "size": size})
            await session.commit()

    async def event(self, type_: str, payload: dict) -> None:
        """票95：runner 自定义事件（如 task.photo_trigger）——事件总线全类型透传
        （task_events 表可回放 + task stream WS 实时推），前端按 type 订阅消费。"""
        async with self._session_factory() as session:
            await self._bus.publish(session, self.task_id, type_, payload)
            await session.commit()


class Orchestrator:
    def __init__(self, session_factory: async_sessionmaker, bus: EventBus):
        self._session_factory = session_factory
        self._bus = bus
        self._queue: asyncio.Queue[uuid.UUID] = asyncio.Queue(maxsize=1000)
        self._tokens: dict[str, tuple[asyncio.Lock, uuid.UUID | None]] = {t: (asyncio.Lock(), None) for t in KNOWN_TOKENS}
        self._runners: dict[str, object] = {}  # kind -> async def run(ctx)
        self._cancel_events: dict[uuid.UUID, asyncio.Event] = {}
        self._worker: asyncio.Task | None = None
        self._stopping = False

    # ---- 装配 ----

    def register_runner(self, kind: str, runner) -> None:
        self._runners[kind] = runner

    def start(self) -> None:
        self._stopping = False
        self._worker = asyncio.create_task(self._work(), name="orchestrator-worker")

    async def reconcile_interrupted(self) -> int:
        """启动收口：把上一个进程留下的 queued/running/paused 任务改为终态。

        worker 是内存态的，这些行重启后不会再被执行，也取消不了（cancel 对 running 行
        只是设置一个没人等待的事件），绑定的设备还会一直显示忙碌。须在 start() 之前
        调用。返回收口的任务数。"""
        async with self._session_factory() as session:
            tasks = (await session.scalars(
                select(Task).where(Task.status.in_(tuple(INTERRUPTED_FINAL)))
            )).all()
            for task in tasks:
                await self._apply_transition(
                    session, task, INTERRUPTED_FINAL[task.status], error=INTERRUPTED_ERROR)
            await session.commit()
        if tasks:
            logger.warning("启动收口：%d 个未完成任务被标记为中断", len(tasks))
        return len(tasks)

    async def stop(self) -> None:
        """关停：先协作取消，让在跑的任务走完自己的取消路径（终止子进程、落 cancelled）；
        超过宽限期再强取消工作协程，由 _run_one 的取消分支兜底落终态。"""
        worker, self._worker = self._worker, None
        if worker is None:
            return
        self._stopping = True
        for event in list(self._cancel_events.values()):
            event.set()
        if self._cancel_events:
            _, pending = await asyncio.wait({worker}, timeout=STOP_GRACE_S)
            if pending:
                logger.warning(
                    "关停：%.0fs 内仍有 %d 个任务未自行终止，强制取消工作协程",
                    STOP_GRACE_S, len(self._cancel_events),
                )
        worker.cancel()
        with contextlib.suppress(asyncio.CancelledError):
            await worker

    # ---- 查询 ----

    def resources_snapshot(self) -> dict:
        return {
            name: {"held": holder is not None, "task_id": str(holder) if holder else None}
            for name, (_lock, holder) in self._tokens.items()
        }

    def queue_size(self) -> int:
        return self._queue.qsize()

    # ---- 提交 / 取消 ----

    async def submit(
        self,
        kind: str,
        name: str,
        params: dict,
        tokens: list[str],
        device_id: uuid.UUID | None = None,
        device_name: str | None = None,
    ) -> Task:
        if kind not in self._runners:
            raise ValueError(f"未知任务类型: {kind}（可用: {sorted(self._runners)}）")
        unknown = [t for t in tokens if t not in KNOWN_TOKENS]
        if unknown:
            raise ValueError(f"未知资源令牌: {unknown}（可用: {list(KNOWN_TOKENS)}）")
        async with self._session_factory() as session:
            # 票据 30：设备名称快照随任务落库（设备删除/改名后历史仍可读）
            full_params = dict(params)
            if device_id is not None and device_name:
                full_params["device_snapshot"] = {"id": str(device_id), "name": device_name}
            task = Task(
                kind=kind,
                name=name,
                params=full_params,
                resource_tokens=tokens,
                status=TaskStatus.queued,
                device_id=device_id,
            )
            session.add(task)
            await session.flush()
            await self._bus.publish(
                session,
                task.id,
                "task.created",
                {"kind": kind, "name": name, "tokens": tokens, "device_id": str(device_id) if device_id else None},
            )
            await session.commit()
            await session.refresh(task)
        await self._queue.put(task.id)
        return task

    async def cancel(self, task_id: uuid.UUID) -> Task:
        async with self._session_factory() as session:
            task = await session.get(Task, task_id)
            if task is None:
                raise LookupError("任务不存在")
            if task.status not in (TaskStatus.queued, TaskStatus.running):
                raise IllegalTransition(f"任务处于终态 {task.status.value}，不可取消")
            if task.status is TaskStatus.queued:
                await self._apply_transition(session, task, TaskStatus.cancelled)
            else:
                event = self._cancel_events.get(task_id)
                if event is None:  # runner 未就绪的窄窗口：标记取消事件，worker 启动时补发
                    event = asyncio.Event()
                    self._cancel_events[task_id] = event
                event.set()
            await session.commit()
            return task

    # ---- 状态机 ----

    async def _apply_transition(
        self, session: AsyncSession, task: Task, to_status: TaskStatus, error: str | None = None
    ) -> None:
        if to_status not in TRANSITIONS[task.status]:
            raise IllegalTransition(f"非法状态迁移 {task.status.value} → {to_status.value}")
        now = datetime.now(timezone.utc)
        event_payload = {"from": task.status.value, "to": to_status.value}
        task.status = to_status
        if to_status is TaskStatus.running:
            task.started_at = now
        if to_status in (TaskStatus.done, TaskStatus.failed, TaskStatus.cancelled):
            task.finished_at = now
            if to_status is TaskStatus.done:
                task.progress = 100.0
            if error is not None:
                task.error = error
                event_payload["error"] = error
        await self._bus.publish(session, task.id, "task.state", event_payload)

    # ---- worker ----

    async def _work(self) -> None:
        while True:
            task_id = await self._queue.get()
            try:
                await self._run_one(task_id)
            except Exception:
                logger.exception("任务 %s 执行异常", task_id)
            finally:
                self._queue.task_done()
            if self._stopping:
                return  # 关停：当前任务收尾后不再领取新任务

    async def _run_one(self, task_id: uuid.UUID) -> None:
        async with self._session_factory() as session:
            task = await session.get(Task, task_id)
        if task is None or task.status is not TaskStatus.queued:
            return  # 已被取消/不存在：跳过

        held: list[str] = []
        try:
            for token in task.resource_tokens:
                lock, holder = self._tokens[token]
                await lock.acquire()
                self._tokens[token] = (lock, task_id)
                held.append(token)
            await self._execute(task)
            await self._finish(task, TaskStatus.done)
        except TaskCancelledError:
            await self._finish(task, TaskStatus.cancelled)
        except Exception as exc:
            await self._finish(task, TaskStatus.failed, error=f"{type(exc).__name__}: {exc}")
        except asyncio.CancelledError:
            # 工作协程被外部取消（关停兜底）：runner 已在自己的取消分支里终止子进程，
            # 这里尽力把任务落成终态再让取消继续传播。清理中若再次被取消，shield 保住这次落库
            try:
                await asyncio.shield(self._finish(task, TaskStatus.failed, error=FORCED_STOP_ERROR))
            except Exception:
                logger.exception("任务 %s 被强制取消后落终态失败", task.id)
            raise
        finally:
            for token in held:
                lock, _ = self._tokens[token]
                self._tokens[token] = (lock, None)
                lock.release()

    async def _execute(self, task: Task) -> None:
        cancel_event = asyncio.Event()
        self._cancel_events[task.id] = cancel_event
        try:
            async with self._session_factory() as session:
                fresh = await session.get(Task, task.id)
                if fresh is None or fresh.status is not TaskStatus.queued:
                    return
                await self._apply_transition(session, fresh, TaskStatus.running)
                await session.commit()
            ctx = RunnerContext(
                task.id, dict(task.params), list(task.resource_tokens),
                self._session_factory, self._bus, cancel_event,
            )
            runner = self._runners[task.kind]
            await runner(ctx)  # TaskCancelledError / 异常向上抛
        finally:
            self._cancel_events.pop(task.id, None)

    async def _finish(
        self, task: Task, status: TaskStatus, error: str | None = None
    ) -> None:
        async with self._session_factory() as session:
            fresh = await session.get(Task, task.id)
            if fresh is None:
                return
            if fresh.status is not TaskStatus.running:
                return  # 终态已由他处写入（如 queued 取消竞态）
            await self._apply_transition(session, fresh, status, error=error)
            await session.commit()


async def get_task(session: AsyncSession, task_id: uuid.UUID) -> Task | None:
    return await session.get(Task, task_id)


async def list_tasks(session: AsyncSession, status: TaskStatus | None = None, limit: int = 50) -> list[Task]:
    stmt = select(Task).order_by(Task.created_at.desc()).limit(min(limit, 200))
    if status is not None:
        stmt = stmt.where(Task.status == status)
    return list((await session.scalars(stmt)).all())
