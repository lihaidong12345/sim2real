"""遥测 WS：/ws/tasks/{id}/telemetry —— 实时尾随（运行中）/ 全量重放（已完成）。"""
import asyncio
import uuid

from fastapi import APIRouter, WebSocket, WebSocketDisconnect

router = APIRouter()


@router.websocket("/ws/tasks/{task_id}/telemetry")
async def ws_task_telemetry(websocket: WebSocket, task_id: uuid.UUID):
    from app.main import app_state

    await websocket.accept()
    hub = app_state.telemetry_hub
    queue = hub.subscribe(str(task_id))
    try:
        while True:
            try:
                sample = await asyncio.wait_for(queue.get(), timeout=10.0)
            except asyncio.TimeoutError:
                await websocket.send_json({"type": "heartbeat"})
                continue
            await websocket.send_json({"type": "telemetry", "sample": sample})
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
    finally:
        hub.unsubscribe(str(task_id), queue)
