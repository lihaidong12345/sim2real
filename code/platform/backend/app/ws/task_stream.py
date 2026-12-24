"""WS：/ws/tasks/{task_id}/stream —— 单任务快照 + 状态/日志/进度实时流（票据 08 契约）。"""
import asyncio
import uuid

from fastapi import APIRouter, Query, WebSocket, WebSocketDisconnect

from app.models import Task

router = APIRouter()


@router.websocket("/ws/tasks/{task_id}/stream")
async def ws_task_stream(websocket: WebSocket, task_id: uuid.UUID, after_seq: int = Query(default=0, ge=0)):
    from app.core.db import get_session_cm
    from app.main import app_state
    from app.services.event_bus import replay_events

    await websocket.accept()
    sub = await app_state.bus.subscribe(task_id)

    async def pump() -> None:
        while True:
            event = await sub.queue.get()
            await websocket.send_json(event)

    pump_task = asyncio.create_task(pump())
    try:
        async with get_session_cm() as session:
            task = await session.get(Task, task_id)
        if task is None:
            await websocket.send_json({"type": "task.missing"})
            await websocket.close(code=4404)
            return
        await websocket.send_json(
            {
                "type": "task.snapshot",
                "task": {
                    "id": str(task.id),
                    "kind": task.kind,
                    "name": task.name,
                    "status": task.status.value,
                    "progress": task.progress,
                    "params": task.params,
                    "resource_tokens": task.resource_tokens,
                    "error": task.error,
                    "created_at": task.created_at.isoformat() if task.created_at else None,
                    "started_at": task.started_at.isoformat() if task.started_at else None,
                    "finished_at": task.finished_at.isoformat() if task.finished_at else None,
                },
            }
        )
        async with get_session_cm() as session:
            for event in await replay_events(session, after_seq, task_id):
                await websocket.send_json(event)
        await websocket.send_json({"type": "replay.done"})
        while True:
            message = await websocket.receive_text()
            if message == "ping":
                await websocket.send_json({"type": "pong"})
    except WebSocketDisconnect:
        pass
    finally:
        pump_task.cancel()
        await app_state.bus.unsubscribe(sub)
