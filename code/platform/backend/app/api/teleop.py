"""票89 狗端遥操作:REST 会话端点 + /ws/control 双向控制信道。

上行:浏览器 Gamepad/键盘合成的 {type:"cmd", vx,vy,wyaw} 帧(20Hz keepalive)→ 限频
转发网关 /api/v1/cmd(网关侧还有指令钳幅+500ms 流式看门狗=里层兜底)。
下行:~30Hz 轮询网关 /api/v1/state → {type:"state", state} 驱动前端实况 3D。
兜底语义(81 调研四层,独立于票60 FAILSAFE_ABORT):WS 断开/静默 500ms → 本路由零速;
exit 帧 → 零速并断开(一键退出);会话停止/围栏在 manager/网关层。
"""
import asyncio
import time

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel

from app.services.drone_session import DroneTeleopError
from app.services.teleop import ZERO_CMD, TeleopError, TeleopManager

router = APIRouter(prefix="/api/teleop", tags=["teleop"])
ws_router = APIRouter(tags=["teleop"])

CMD_FORWARD_MIN_INTERVAL_S = 1 / 30  # 上行转发限频 30Hz(浏览器 20Hz keepalive 绰绰有余)
BACKEND_WATCHDOG_S = 0.5             # 双层看门狗外层:WS 帧静默超窗 → 零速
STATE_POLL_S = 1 / 30                # 下行 state 轮询频率
ROBOTS = ("b2", "go2", "x500")       # 票94:+x500(无人机端)


class TeleopStartReq(BaseModel):
    robot: str = "b2"


def _manager() -> TeleopManager:
    from app.main import app_state

    mgr = getattr(app_state, "teleop", None)
    if mgr is None:
        raise HTTPException(503, "遥操作服务未初始化")
    return mgr


@router.post("/start")
async def teleop_start(req: TeleopStartReq):
    mgr = _manager()
    if req.robot not in ROBOTS:
        raise HTTPException(400, f"机型不支持: {req.robot}(b2/go2/x500)")
    try:
        return await mgr.start(req.robot)
    except (TeleopError, DroneTeleopError) as e:
        raise HTTPException(409, str(e))


@router.post("/stop")
async def teleop_stop():
    return await _manager().stop()


@router.get("/status")
async def teleop_status():
    return _manager().status()


@ws_router.websocket("/ws/control")
async def ws_control(websocket: WebSocket):
    from app.main import app_state

    mgr: TeleopManager = app_state.teleop
    await websocket.accept()
    if mgr is None or mgr.status()["status"] != "running":
        await websocket.send_json({"type": "error", "detail": "遥操作会话未启动(先 POST /api/teleop/start)"})
        await websocket.close()
        return

    last_frame = time.monotonic()
    last_fwd = 0.0
    zeroed = False
    try:
        while True:
            try:
                frame = await asyncio.wait_for(websocket.receive_json(), timeout=STATE_POLL_S)
                ftype = frame.get("type")
                if ftype == "exit":
                    await mgr.send_cmd(**ZERO_CMD)  # 一键退出:先零速再断开
                    zeroed = True
                    break
                if ftype == "cmd":
                    now = time.monotonic()
                    if now - last_fwd >= CMD_FORWARD_MIN_INTERVAL_S:
                        # 票94:无人机指令含 vz(机体系升降);狗端 manager 忽略 vz
                        await mgr.send_cmd(float(frame.get("vx", 0.0)), float(frame.get("vy", 0.0)),
                                           float(frame.get("wyaw", 0.0)), vz=float(frame.get("vz", 0.0)))
                        last_fwd = now
                    last_frame = now
                    zeroed = False
                elif ftype == "mode":
                    # 票94:MANUAL 接管/交还(仅无人机语义;狗端恒 ok)
                    ack = await mgr.set_manual(bool(frame.get("on")))
                    await websocket.send_json({"type": "mode", **{k: v for k, v in ack.items() if k != "type"}})
                elif ftype in ("estop", "resume"):
                    # 票 124 刀 2:步态 FSM 急停/显式恢复(狗端语义;无人机端应答不支持)
                    ack = await (mgr.gait_estop() if ftype == "estop" else mgr.gait_resume())
                    await websocket.send_json({"type": "fsm", "action": ftype, **ack})
            except asyncio.TimeoutError:
                pass
            state = await mgr.read_state()
            if state is not None:
                await websocket.send_json({"type": "state", "state": state})
            if not zeroed and time.monotonic() - last_frame > BACKEND_WATCHDOG_S:
                await mgr.send_cmd(**ZERO_CMD)
                zeroed = True
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
    finally:
        try:
            await mgr.send_cmd(**ZERO_CMD)  # 断开兜底零速(双层看门狗外层第二击)
        except Exception:
            pass
