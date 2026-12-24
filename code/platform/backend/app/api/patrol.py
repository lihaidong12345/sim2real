"""票 118 · 狗巡检雷达:REST 会话端点 + /ws/patrol 推流信道。

推流(轮询网关→WS 下行,单连接一份数据源):
  {type:"session"}  会话快照(start 即发);
  {type:"state"}    ~10Hz 设备态(位姿/关节/航点进度——驱动狗模型与 HUD);
  {type:"scan"}     扫描帧(最新命中点世界系+位姿——点云高亮/扇面/扫掠动画数据源);
  {type:"cloud"}    ~1Hz 累积点云(b64 int16 cm 紧凑数组,票 118 设计点 2);
  {type:"map"}      ~2s 三态占据栅格(b64 uint8;已知位姿建图,非 SLAM)。
上行仅 ping/pong。诚实标注:扫描范围=配置值 / 实际命中=仿真结果,前端分列。
"""
import asyncio
import time

from fastapi import APIRouter, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel

from app.services.patrol import (LIDAR_PRESETS, PatrolError, PatrolManager,
                                 list_patrol_scenes)

router = APIRouter(prefix="/api/patrol", tags=["patrol"])
ws_router = APIRouter(tags=["patrol"])

STATE_POLL_S = 0.1        # 票 214:完整 state 轮询节拍 10Hz(HUD/终局/runtime 通道);
                          # 50Hz 逐物理帧走网关帧环 seq 增量(见 ws_patrol frame 游标)
SCAN_EVERY_S = 0.1        # 票 214:扫描帧读取节流(保持 10Hz,随主循环提频不放大)
CLOUD_EVERY_S = 1.0
MAP_EVERY_S = 2.0
CAM_EVERY_S = 0.5         # 票 170B:ego 取景帧节流(网关 2Hz 渲染,ws 0.5s 取最新)


class PatrolStartReq(BaseModel):
    scene: str = "kannonzaki"
    mode: str = "loop"                     # loop / coverage / navigate（票 218 先验地图多目标导航）
    lidar: dict | None = None              # 缺省 = 「标准 360°/12m」预设（2D 模式）
    lidar3d: dict | None = None            # 票 218：3D 雷达覆盖（navigate 模式默认 patrol_light）
    budget_s: float = 300.0
    rt_factor: float = 1.0
    policy_run: str | None = None          # 显式给定 = 旧 npz 基线(t117nav4,既有下发链);缺省 None = 档案槽位
    profile: str | None = None             # 票 213 定案③:策略档案(policy_run 缺省时生效;None = 后端缺省 b2_rl_sar)
    robot: str = "b2"
    spawn_enu: list[float] | None = None   # 票 172:自选出生点(场景系 ENU);缺省 = dog_loop.json 固化值
    custom_plan: dict | None = None        # 票 175:自定义计划 {waypoints, loop};给定则优先于 mode
    map_id: str | None = None              # 票 218：先验地图版本（navigate 模式必填）
    goals_enu: list[list[float]] | None = None   # 票 218：多目标点列（ENU）
    obstacles: list[dict] | None = None    # 票 218（票 217 定案 4）：未建图静态路障注入列表
    local_avoidance: bool | None = None    # 票 218：局部避障开关（navigate 默认 True，其余默认 False）
    loop: bool | None = None               # 票 218：navigate 模式是否闭环


class PatrolPlanNavReq(BaseModel):
    """票 218（票 217 定案 1/2/5）：先验 3D 地图可通行性代价图上的多目标全局规划请求。"""
    scene: str = "hautefort"
    map_id: str
    start_enu: list[float] | None = None
    goals_enu: list[list[float]]
    loop: bool = False


class PatrolPlanReq(BaseModel):
    """票 175 / v4:自定义范围覆盖规划(多边形→可走裁剪→蛇形规划)。"""
    scene: str = "kannonzaki"
    polygon: list[list[float]]
    spacing: float = 12.0
    turn_r: float = 5.0
    shape: str | None = None              # "v4"=新版无D1限制(支持先验map_id);
                                          # "lawnmower"=旧D1; "arc"=legacy弧线
    map_id: str | None = None             # 可选：先验 3D 地图 ID（接入 2.5D 可通行性图）
    start_enu: list[float] | None = None  # 可选：出生点 ENU（用于 A* 衔接）


def _manager() -> PatrolManager:
    from app.main import app_state

    mgr = getattr(app_state, "patrol", None)
    if mgr is None:
        raise HTTPException(503, "巡检服务未初始化")
    return mgr


@router.get("/scenes")
async def patrol_scenes():
    """可巡检场景列表(有 dog_loop.json;coverage_patrol.json 存在则可覆盖巡检)。"""
    return {"scenes": list_patrol_scenes(), "lidar_presets": LIDAR_PRESETS}


@router.post("/plan_custom")
async def patrol_plan_custom(req: PatrolPlanReq):
    """票 175:多边形→可走栅格裁剪→覆盖规划(蛇形主案/窄区周界环回退,纯几何零仿真)。
    票 209 刀 3:D1_SHAPE_DEFAULT 已翻转 "lawnmower"(用户拍板)→缺省=D1 形状约束档;
    shape="arc"=legacy 逐字(golden bitwise 锚=t263 F1~F9 legacy 直调面)。"""
    from app.services import patrol_plan as _pp
    from app.services.patrol_plan import (
        plan_custom_range,
        plan_custom_range_d1,
        plan_custom_range_v4,
    )

    shape = req.shape or ("v4" if req.map_id else _pp.D1_SHAPE_DEFAULT)
    try:
        if shape == "v4":
            return plan_custom_range_v4(
                req.scene,
                req.polygon,
                map_id=req.map_id,
                start_enu=req.start_enu,
                spacing=req.spacing,
            )
        if shape == _pp.SHAPE_LAWNMOWER:
            return plan_custom_range_d1(req.scene, req.polygon, spacing=req.spacing,
                                        turn_r=req.turn_r)
        return plan_custom_range(req.scene, req.polygon, spacing=req.spacing, turn_r=req.turn_r)
    except PatrolError as e:
        raise HTTPException(409, str(e))


@router.post("/plan_nav")
async def patrol_plan_nav(req: PatrolPlanNavReq):
    """票 218（票 217 定案 1/2/5）：基于先验地图 2.5D 可通行性代价图的多目标加权 A* 全局规划。
    不可达/跨不连通台地/未知区目标等诚实拒绝返回 200 {ok:false, reason_code, reason, suggested_spawn}
    以便前端直接消费并引导一键切换出生点；地图缺失返回 404。"""
    from app.services.nav_map import plan_nav_route

    try:
        return plan_nav_route(
            req.scene, req.map_id, req.start_enu, req.goals_enu, loop=req.loop
        )
    except FileNotFoundError as e:
        raise HTTPException(404, str(e))
    except ValueError as e:
        raise HTTPException(400, str(e))


@router.get("/profiles")
async def patrol_profiles():
    """票 213 定案③/票 214:策略档案清单(policies/*/profile.json 摘要)+当前缺省。"""
    from app.services.patrol import DEFAULT_PROFILE, list_patrol_profiles

    return {"profiles": list_patrol_profiles(), "default": DEFAULT_PROFILE}


@router.get("/defects/{scene}")
async def patrol_defects(scene: str):
    """票 216:场景狗眼缺陷实例(巡检先验 3D 锚定层数据源;预注册实例·非实时检测,诚实口径同 170B 锚框)。"""
    from app.services.patrol import load_dog_defects

    return {"scene": scene, "instances": load_dog_defects(scene)}


@router.post("/start")
async def patrol_start(req: PatrolStartReq):
    try:
        return await _manager().start(scene=req.scene, mode=req.mode, lidar=req.lidar,
                                      budget_s=req.budget_s, rt_factor=req.rt_factor,
                                      policy_run=req.policy_run, robot=req.robot,
                                      spawn_enu=req.spawn_enu, custom_plan=req.custom_plan,
                                      profile=req.profile, map_id=req.map_id,
                                      goals_enu=req.goals_enu, obstacles=req.obstacles,
                                      lidar3d=req.lidar3d, local_avoidance=req.local_avoidance,
                                      loop=req.loop)
    except PatrolError as e:
        raise HTTPException(409, str(e))


@router.post("/stop")
async def patrol_stop():
    try:
        return await _manager().stop()
    except PatrolError as e:
        raise HTTPException(409, str(e))


@router.get("/status")
async def patrol_status():
    return _manager().status()


@router.get("/sessions")
async def patrol_sessions():
    """票 206 件①:巡检会话录制件列表(新→旧;eval_out/patrol_sessions/)。"""
    from app.services.patrol_sessions import list_session_summaries

    return {"sessions": list_session_summaries()}


@router.get("/sessions/{sid}")
async def patrol_session_detail(sid: str):
    """票 206 件①:单会话录制件全量(meta/samples/events/coverage/final_map)。"""
    from app.services.patrol_sessions import load_session

    try:
        return load_session(sid)
    except ValueError as e:
        raise HTTPException(400, str(e))
    except FileNotFoundError:
        raise HTTPException(404, f"会话不存在: {sid}")


@router.get("/coverage_grid/{scene}")
async def patrol_coverage_grid(scene: str):
    """票 206 件②:场景 coverage_walk.npz → JSON(177 资产包契约;rows='0'/'1'
    行串,行=y 增列=x 增,walk[iy,ix] 同 validate_spawn_walkable 口径)。"""
    from app.services.patrol_sessions import read_coverage_grid

    try:
        return read_coverage_grid(scene)
    except ValueError as e:
        raise HTTPException(400, str(e))
    except FileNotFoundError:
        raise HTTPException(404, f"场景 {scene!r} 无 coverage_walk.npz(可走栅格缺席)")


@ws_router.websocket("/ws/patrol")
async def ws_patrol(websocket: WebSocket):
    from app.main import app_state

    mgr: PatrolManager | None = getattr(app_state, "patrol", None)
    await websocket.accept()
    if mgr is None or mgr.status()["status"] not in ("running", "ended"):
        await websocket.send_json({"type": "error", "detail": "巡检会话未启动(先 POST /api/patrol/start)"})
        await websocket.close()
        return
    await websocket.send_json({"type": "session", **mgr.status()})
    last_cloud = 0.0
    last_map = 0.0
    last_cam = 0.0
    last_scan = 0.0  # 票 214:扫描帧读取节流(保持 10Hz 推送不随主循环提频放大)
    last_state = 0.0  # 票 214:完整 state 轮询降回 10Hz(HUD/终局/runtime 通道)
    frame_seq = 0    # 票 214 决策⑤:逐物理帧游标(网关 seq 增量,Windows 时钟粒度免疫)
    scan3d_seq = 0   # 票 218:navigate/3D 巡检扫描帧游标
    last_replan_sent = -1
    end_notified = False  # 票 182:终局态首见即补发 session 帧(前端翻「已结束」)
    # 票 218:连接即推送一次当前生效航点与路障(便于 3D 视图即时渲染)
    np0 = await mgr.read_nav_path()
    if np0 is not None:
        await websocket.send_json({"type": "nav_path", **np0})
        last_replan_sent = int((np0.get("nav") or {}).get("replan_count", 0))
    try:
        while True:
            try:  # 上行仅心跳;数据帧不受上行阻塞
                msg = await asyncio.wait_for(websocket.receive_json(), timeout=0.001)
                if msg.get("type") == "ping":
                    await websocket.send_json({"type": "pong"})
            except asyncio.TimeoutError:
                pass
            now = time.monotonic()
            # 票 214 决策⑤:50Hz 逐物理帧——网关帧环 seq 增量拉取,每帧必达;
            # 实测固定 sleep 轮询在 Windows(asyncio 时钟粒度 ~15.6ms)只能 ~24-28Hz。
            frames, frame_seq = await mgr.read_frames(frame_seq)
            for f in frames:
                await websocket.send_json({"type": "frame", "frame": f})
            state = None
            if now - last_state >= STATE_POLL_S:
                state = await mgr.read_state()
                if state is not None:
                    await websocket.send_json({"type": "state", "state": state})
                    # 票 218:局部避障发生重规划时实时下发最新航点列
                    rc = int((state.get("nav") or {}).get("replan_count", 0))
                    if rc != last_replan_sent:
                        np_cur = await mgr.read_nav_path()
                        if np_cur is not None:
                            await websocket.send_json({"type": "nav_path", **np_cur})
                            last_replan_sent = rc
                    # 票 182:任务终局(result 已置)→补发一帧 session(ended 态如实透出);
                    # 冻结帧照常推(刷新后重连仍可重建点云),进程死后走下方收口。
                    if state.get("result") is not None and not end_notified:
                        end_notified = True
                        await websocket.send_json({"type": "session", **mgr.status()})
                last_state = now
            if now - last_scan >= SCAN_EVERY_S:
                if mgr._use_lidar3d:
                    sframes, scan3d_seq = await mgr.read_lidar3d_frames(scan3d_seq)
                    if sframes:
                        await websocket.send_json({"type": "scan3d", "frame": sframes[-1]})
                else:
                    scan = await mgr.read_lidar()
                    if scan is not None and scan.get("scan") is not None:
                        await websocket.send_json({"type": "scan", **scan["scan"],
                                                   "summary": scan.get("summary")})
                last_scan = now
            if now - last_cloud >= CLOUD_EVERY_S:
                cloud = await mgr.read_cloud()
                if cloud is not None:
                    await websocket.send_json({"type": "cloud", **cloud})
                last_cloud = now
            if now - last_map >= MAP_EVERY_S:
                gmap = await mgr.read_map()
                if gmap is not None and gmap.get("enabled"):
                    await websocket.send_json({"type": "map", **gmap})
                last_map = now
            if now - last_cam >= CAM_EVERY_S:  # 票 170B:ego 帧+锚框(后端投影单一实现)
                cam = await mgr.read_cam()
                if cam and cam.get("enabled") and cam.get("frame"):
                    from app.services.cam_anchors import project_defects

                    frame = cam["frame"]
                    await websocket.send_json({"type": "cam", **frame,
                                               "boxes": project_defects(mgr._defects, frame)})
                    last_cam = now
            if state is not None and state.get("result") is not None \
                    and mgr.status()["status"] == "idle":
                break  # 会话已被 stop(进程死→reset)→收口(ended 态继续推冻结帧)
            # 票 214:帧游标增量兜底,主循环微歇让出事件环(时钟粒度不再丢帧——
            # 未拉走的帧留驻网关帧环,下一迭代 seq>cursor 补齐)
            await asyncio.sleep(0.002)
    except (WebSocketDisconnect, asyncio.CancelledError):
        pass
