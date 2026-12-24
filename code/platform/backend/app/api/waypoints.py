"""REST：航线域（/api/waypoints*）——CRUD / 校验 / 自动绕障 / 模板。

项6/S3 自 api/catalog.py 按域拆出：URL、请求/响应形状、tags 与拆分前完全一致
（外部契约 #6 冻结）。服务实态见 app/services/waypoints.py。
"""
from fastapi import APIRouter, HTTPException
from pydantic import BaseModel, Field

from app.services import waypoints as wp_svc

router = APIRouter(tags=["catalog"])


class WaypointBody(BaseModel):
    text: str = Field(min_length=1, max_length=200_000)


@router.get("/api/waypoints")
async def list_waypoints_():
    return wp_svc.list_waypoints()


@router.get("/api/waypoints/{name}")
async def get_waypoints(name: str):
    try:
        wf = wp_svc.parse_text(wp_svc.read_text(name), name=name)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"name": name, "text": wp_svc.serialize(wf), "stats": wp_svc.stats(wf)}


@router.put("/api/waypoints/{name}")
async def put_waypoints(name: str, body: WaypointBody):
    try:
        wf = wp_svc.parse_text(body.text, name=wp_svc.safe_name(name))
        wp_svc.validate_m2b_capacity(wf)  # 票33 v2：容量前置校验，超限 422（编辑器保存即红字）
        wf = wp_svc.write_text(name, body.text)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"name": wf.name, "stats": wp_svc.stats(wf)}


@router.delete("/api/waypoints/{name}")
async def delete_waypoints(name: str):
    try:
        wp_svc.delete(name)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"deleted": name}


class WaypointDeployBody(BaseModel):
    target: str = Field(pattern="^(px4-sitl|offboard-sitl)$")
    note: str | None = Field(None, max_length=200)


@router.post("/api/waypoints/{name}/deploy")
async def deploy_waypoints(name: str, body: WaypointDeployBody):
    """票120 登记台账 + 票123 真下发：字节 upload Mock 伴飞机网关(:8422) → sha256 对账 →
    模拟真机验证（pass/failed + simulated 标）。

    非法 target/航线名 422（pydantic/safe_name），航线不存在 404；下发失败登记照常
    （记录 ok:false + error，状态可辨）；返回本次记录。
    """
    from app.services.drone_deploy import deploy_waypoints

    try:
        return await deploy_waypoints(name, body.target, body.note)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@router.post("/api/waypoints/validate")
async def validate_waypoints(body: WaypointBody):
    try:
        wf = wp_svc.parse_text(body.text)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"ok": True, "stats": wp_svc.stats(wf)}


class AutoDetourBody(BaseModel):
    text: str = Field(min_length=1, max_length=200_000)
    prefer: str = Field("short", pattern="^(short|detour|over)$")


@router.post("/api/waypoints/auto-detour")
async def auto_detour_waypoints(body: AutoDetourBody):
    """票62：自动绕障预览——只算不落盘,保存门语义零改动（拍板=编辑器按钮）。

    场景航线逐段跑穿障检测（route_router,与保存门同一套 OBB 数学）,穿障段插入
    绕行/越顶航点序列;走廊/未声明场景无障碍代理,原样返回不做事。响应带 capacity
    预检（validate_m2b_capacity 对结果航线,含接力豁免口径）,编辑器据此提示;
    硬闸仍在保存时。"""
    try:
        wf = wp_svc.parse_text(body.text)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc

    from app.services import route_router as rr

    noop = {
        "ok": True, "applied": False, "note": "", "text": body.text, "wps": [],
        "inserted": [], "problems_before": [], "problems_after": [],
        "solutions": [], "chosen": None,
        "capacity": {"ok": True, "error": None},
    }
    if wf.scene is None:
        return {**noop, "note": "走廊/未声明场景无障碍代理，无需绕障"}
    spawn = rr.resolve_scene_spawn(wf.scene)
    meta = rr.scene_meta_path(wf.scene)
    if spawn is None or meta is None:
        return {**noop, "note": f"场景 {wf.scene} 缺 flight_plan/meta 障碍代理，无法校验穿障"}

    report = rr.plan_route([(w.x, w.y, w.z) for w in wf.wps], spawn, str(meta),
                           prefer=body.prefer)
    # 重建结果航线文本：用户航点属性（hold/speed/fly）逐字节保真,插入点=通过即走
    ins_at = {d["index"] for d in report["inserted"]}
    out = wf.__class__(name=wf.name, origin=wf.origin, takeoff_alt=wf.takeoff_alt,
                       speed_default=wf.speed_default, accept_radius=wf.accept_radius,
                       scene=wf.scene)
    ptr = 0
    for i, pos in enumerate(report["wps_out"]):
        if i in ins_at:
            out.wps.append(wp_svc.Waypoint(x=pos[0], y=pos[1], z=pos[2], hold=0.0,
                                           speed=None, fly=True))
        else:
            src = wf.wps[ptr]
            out.wps.append(wp_svc.Waypoint(x=src.x, y=src.y, z=src.z, hold=src.hold,
                                           speed=src.speed, fly=src.fly))
            ptr += 1
    result_text = wp_svc.serialize(out)
    capacity = {"ok": True, "error": None}
    try:
        wp_svc.validate_m2b_capacity(out)
    except ValueError as exc:
        capacity = {"ok": False, "error": str(exc)}
    return {
        "ok": report["ok"],
        "applied": bool(report["inserted"]),
        # 票98 修复③ 排查:notes(如「无建筑代理=校验盲区」声明)随 note 上浮,前端
        # 「res.note || '无需绕障（零穿障）'」兜底不再吞掉盲区声明。
        "note": "；".join([*report["reasons"], *report["notes"]]) if report["ok"]
        else "；".join(report["reasons"]),
        "text": result_text,
        "wps": [[round(p[0], 3), round(p[1], 3), round(p[2], 3)] for p in report["wps_out"]],
        "inserted": report["inserted"],
        "problems_before": report["problems_before"],
        "problems_after": report["problems_after"],
        "solutions": report["solutions"],
        "chosen": report["chosen"],
        "notes": report["notes"],
        "capacity": capacity,
    }


class TemplateBody(BaseModel):
    name: str
    type: str = Field(pattern="^(tower|corridor)$")
    radius_m: float = 60.0
    length_m: float = 240.0
    alt_m: float = 30.0


@router.post("/api/waypoints/templates", status_code=201)
async def create_from_template(body: TemplateBody):
    """标准航线模板生成（拍板：模板自动生成；视觉自动规划不做）。"""
    if body.type == "tower":
        wf = wp_svc.build_tower_ring(body.name, radius_m=body.radius_m, alt_m=body.alt_m)
    else:
        wf = wp_svc.build_corridor_sweep(body.name, length_m=body.length_m)
    text = wp_svc.serialize(wf)
    try:
        wp_svc.write_text(body.name, text)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"name": body.name, "type": body.type, "text": text, "stats": wp_svc.stats(wf)}
