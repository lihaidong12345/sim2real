"""票 216 · 3D 建图采集:REST 会话端点 + /ws/mapping 推流信道(双模式拆分独立路由)。

推流(轮询网关→WS 下行,单连接一份数据源;与 /ws/patrol 同形态,+3D 扫描帧):
  {type:"session"}   会话快照(start 即发);
  {type:"state"}     ~10Hz 设备态(HUD/终局/runtime);
  {type:"frame"}     50Hz 逐物理帧(网关帧环 seq 增量——狗模型 60fps 插值,票 214 同款);
  {type:"scan3d"}    3D 扫描帧(seq 增量读取;负载 b64 int16 cm——实时点云高亮层);
  {type:"cloud3d"}   ~1Hz 累积点云(b64 int16 cm + cloud_full 满额旗标);
  {type:"map3d"}     ~2s 三态占据栅格(虚拟射线喂入,旧 2D 接口同形);
  {type:"cam"}       0.5s ego 取景帧(锚框投影在平台侧)。
上行:ping/pong、{type:"cmd",vx,vy,wyaw}(遥操作通道指令,限频 30Hz+静默 500ms 回零
——ws_control 同款双层看门狗的外层)、{type:"estop"/"resume"} FSM。
诚实标注:scan3d/cloud3d 负载为仿真 3D 建图(已知位姿)结果,非真 SLAM。
"""
import asyncio
import time

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel

from app.services.mapping import LIDAR3D_PRESETS, MappingError, MappingManager, list_mapping_scenes

router = APIRouter(prefix="/api/mapping", tags=["mapping"])
ws_router = APIRouter(tags=["mapping"])

STATE_POLL_S = 0.1        # 完整 state 10Hz(HUD/终局/runtime 通道)
SCAN3D_EVERY_S = 0.1      # 3D 扫描帧读取节流 10Hz(帧环 seq 增量,不丢帧不放大)
CLOUD_EVERY_S = 1.0
MAP_EVERY_S = 2.0
CAM_EVERY_S = 0.5
CMD_FORWARD_MIN_INTERVAL_S = 1 / 30   # 遥操作指令转发限频(浏览器 20Hz keepalive)
CMD_WATCHDOG_S = 0.5                  # 双层看门狗外层:WS 指令静默超窗 → 回零


class MappingStartReq(BaseModel):
    scene: str = "hautefort"
    channel: str = "route"                  # route(沿线巡游采集) / teleop(遥操作自由巡游)
    lidar3d: dict | None = None             # 缺省 = 标准建图档(mapping_std)
    budget_s: float | None = None           # 缺省按通道(route 300s / teleop 1800s)
    profile: str | None = None              # 策略档案(缺省 b2_rl_sar;建图恒走档案路径)
    robot: str = "b2"
    spawn_enu: list[float] | None = None    # 自选出生点(场景系 ENU);缺省 = dog_loop 固化值
    route_preset: str | None = None         # 票 218：预置采集区域（如 north_plaza / front_plaza）
    waypoints: list[list[float]] | None = None  # 票 218：可选显式沿线航点列


class MapSaveReq(BaseModel):
    map_id: str | None = None               # 缺省 = v<yyyymmdd_HHMM>_<voxel档> 自动命名
    voxel: float | None = None              # 保存体素分辨率(缺省 = 档位 voxel)


def _manager() -> MappingManager:
    from app.main import app_state

    mgr = getattr(app_state, "mapping", None)
    if mgr is None:
        raise HTTPException(503, "建图服务未初始化")
    return mgr


@router.get("/scenes")
async def mapping_scenes():
    """可建图场景列表 + 3D 雷达三档预设(前端表单同源)。"""
    return {"scenes": list_mapping_scenes(), "lidar3d_presets": LIDAR3D_PRESETS}


@router.get("/profiles")
async def mapping_profiles():
    """策略档案清单(建图恒走档案路径;切换面可见性)。"""
    from app.services.patrol import DEFAULT_PROFILE, list_patrol_profiles

    return {"profiles": list_patrol_profiles(), "default": DEFAULT_PROFILE}


@router.post("/start")
async def mapping_start(req: MappingStartReq):
    try:
        return await _manager().start(scene=req.scene, channel=req.channel,
                                      lidar3d=req.lidar3d, budget_s=req.budget_s,
                                      profile=req.profile, robot=req.robot,
                                      spawn_enu=req.spawn_enu,
                                      route_preset=req.route_preset,
                                      waypoints=req.waypoints)
    except MappingError as e:
        raise HTTPException(409, str(e))


@router.post("/stop")
async def mapping_stop():
    try:
        return await _manager().stop()
    except MappingError as e:
        raise HTTPException(409, str(e))


@router.get("/status")
async def mapping_status():
    return _manager().status()


@router.post("/maps/save")
async def mapping_save_map(req: MapSaveReq):
    """保存当前累积点云为场景先验地图(assets/maps/<scene>/<map_id>/;手动保存无自动判据)。"""
    try:
        return await _manager().save_map(map_id=req.map_id, voxel=req.voxel)
    except MappingError as e:
        raise HTTPException(409, str(e))


@ws_router.websocket("/ws/mapping")
async def ws_mapping(websocket: WebSocket):
    from app.main import app_state

    mgr: MappingManager | None = getattr(app_state, "mapping", None)
    await websocket.accept()
    if mgr is None or mgr.status()["status"] not in ("running", "ended"):
        await websocket.send_json({"type": "error",
                                   "detail": "建图会话未启动(先 POST /api/mapping/start)"})
        await websocket.close()
        return
    await websocket.send_json({"type": "session", **mgr.status()})
    last_state = 0.0
    last_scan3d = 0.0
    last_cloud = 0.0
    last_map = 0.0
    last_cam = 0.0
    frame_seq = 0      # 逐物理帧游标(50Hz 帧环)
    scan3d_seq = 0     # 3D 扫描帧游标
    end_notified = False
    last_cmd = 0.0     # 遥操作指令限频/看门狗
    zeroed = True
    try:
        while True:
            try:  # 上行:心跳 + 遥操作指令(FSM 应答);数据帧不受上行阻塞
                msg = await asyncio.wait_for(websocket.receive_json(), timeout=0.001)
                mtype = msg.get("type")
                if mtype == "ping":
                    await websocket.send_json({"type": "pong"})
                elif mtype == "cmd":
                    now = time.monotonic()
                    if now - last_cmd >= CMD_FORWARD_MIN_INTERVAL_S:
                        await mgr.send_cmd(float(msg.get("vx", 0.0)), float(msg.get("vy", 0.0)),
                                           float(msg.get("wyaw", 0.0)))
                        last_cmd = now
                    zeroed = False
                elif mtype in ("estop", "resume"):
                    ack = await mgr.gait(mtype)
                    await websocket.send_json({"type": "fsm", "action": mtype, **ack})
            except asyncio.TimeoutError:
                pass
            except MappingError:
                pass  # 会话刚收口时的指令透传竞态——下一拍 status 出口收线
            now = time.monotonic()
            # 遥操作指令静默看门狗(外层):500ms 无 cmd 帧 → 回零(网关层 500ms 兜底)
            if not zeroed and now - last_cmd > CMD_WATCHDOG_S:
                try:
                    await mgr.send_cmd(0.0, 0.0, 0.0)
                except MappingError:
                    pass
                zeroed = True
            # 50Hz 逐物理帧(seq 增量;狗模型插值主通道)
            frames, frame_seq = await mgr.read_frames(frame_seq)
            for f in frames:
                await websocket.send_json({"type": "frame", "frame": f})
            # 3D 扫描帧(seq 增量;读取节流 10Hz——帧环兜底不丢帧)
            if now - last_scan3d >= SCAN3D_EVERY_S:
                sframes, scan3d_seq = await mgr.read_lidar3d_frames(scan3d_seq)
                for f in sframes:
                    await websocket.send_json({"type": "scan3d", "frame": f})
                last_scan3d = now
            if now - last_state >= STATE_POLL_S:
                state = await mgr.read_state()
                if state is not None:
                    await websocket.send_json({"type": "state", "state": state})
                    if state.get("result") is not None and not end_notified:
                        end_notified = True
                        await websocket.send_json({"type": "session", **mgr.status()})
                last_state = now
            if now - last_cloud >= CLOUD_EVERY_S:
                cloud = await mgr.read_cloud3d()
                if cloud is not None:
                    await websocket.send_json({"type": "cloud3d", **cloud})
                last_cloud = now
            if now - last_map >= MAP_EVERY_S:
                gmap = await mgr.read_map3d()
                if gmap is not None and gmap.get("enabled"):
                    await websocket.send_json({"type": "map3d", **gmap})
                last_map = now
            if now - last_cam >= CAM_EVERY_S:
                cam = await mgr.read_cam()
                if cam and cam.get("enabled") and cam.get("frame"):
                    await websocket.send_json({"type": "cam", **cam["frame"]})
                    last_cam = now
            if state is not None and state.get("result") is not None \
                    and mgr.status()["status"] == "idle":
                break  # 会话已被 stop(进程死→reset)→收口
            await asyncio.sleep(0.002)
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
