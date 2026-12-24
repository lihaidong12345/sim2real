"""WS：/ws/events —— 全局事件流，last_event_id 重连回放（票据 08/11 契约）。

协议：连接即先回放 seq > last_event_id 的历史事件，再发 {"type":"replay.done"}，
之后为实时事件。消息按 seq 可能重复，客户端以 seq 单调去重（幂等）。
"""
import asyncio

from fastapi import APIRouter, Query, WebSocket, WebSocketDisconnect

router = APIRouter()


@router.websocket("/ws/events")
async def ws_events(websocket: WebSocket, last_event_id: int = Query(default=0, ge=0)):
    from app.core.db import get_session_cm
    from app.main import app_state
    from app.services.event_bus import replay_events

    await websocket.accept()
    sub = await app_state.bus.subscribe(None)

    async def pump() -> None:
        while True:
            event = await sub.queue.get()
            await websocket.send_json(event)

    pump_task = asyncio.create_task(pump())
    try:
        async with get_session_cm() as session:
            for event in await replay_events(session, last_event_id):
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
