"""平台后端入口：装配引擎/事件总线/编排器，挂载 REST+WS（票据 08）。

生产态（P1 compose 化前先可用）：若 frontend/dist 存在则由本服务托管静态产物。
"""
import logging
from contextlib import AsyncExitStack, asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles

from app.api.agent import router as agent_router
from app.api.backflow import router as backflow_router  # 票115:数据回流统一入口+血缘登记
from app.api.catalog import resources_router, router as catalog_router
from app.api.devices import router as devices_router  # 项6/S3 自 catalog 按域拆出
from app.api.evidence import router as evidence_router
from app.api.industry import router as industry_router
from app.api.m4stats import router as m4stats_router
from app.api.defects import router as defects_router
from app.api.policies import router as policies_router
from app.api.waypoints import router as waypoints_router
from app.api.yolo import router as yolo_router  # 票91 刀7:YOLO 训练效果页产物取图(白名单)
from app.api.system import router as system_router
from app.api.tasks import events_router, router as tasks_router
from app.api.teleop import router as teleop_router, ws_router as teleop_ws_router
from app.api.patrol import router as patrol_router, ws_router as patrol_ws_router  # 票118 巡检雷达
from app.api.mapping import router as mapping_router, ws_router as mapping_ws_router  # 票216 3D建图
from app.api.maps import router as maps_router  # 票216 场景先验地图资产
from app.api.visual import router as visual_router
from app.core.config import get_settings
from app.core.db import NotifyListener, create_engine, make_session_factory
from app.core.runtime import HostRuntimeRequired
from app.runners.fake import run_fake_task
from app.runners.m2a import run_m2a
from app.runners.m2b import run_m2b
from app.runners.m3 import run_m3
from app.runners.m4 import run_m4
from app.runners.m4_collect import run_m4_collect
from app.runners.m4f import run_m4f
from app.runners.scene_convert import run_scene_convert
from app.runners.scene_import import run_scene_import
from app.runners.scene_reconstruct import run_scene_reconstruct
from app.runners.yolo_finetune import run_yolo_finetune
from app.services.agent import AgentService
from app.services import drone_downlink  # 票123:Mock 伴飞机网关看护(下发按需拉起)
from app.services.event_bus import EventBus
from app.services.glm_client import GlmClient
from app.services.orchestrator import Orchestrator
from app.services.teleop import TeleopManager, close_deploy_gateway  # 票123:下发网关收割
from app.services.patrol import PatrolManager  # 票118:巡检雷达会话(拉起场景+雷达网关)
from app.services.mapping import MappingManager  # 票216:3D 建图采集会话(双模式拆分)
from app.services.telemetry_bridge import TelemetryHub
from app.services.visual_diagnosis import VisualDiagnosisService
from app.ws.events import router as ws_events_router
from app.ws.task_stream import router as ws_task_stream_router
from app.ws.telemetry import router as ws_telemetry_router

logger = logging.getLogger(__name__)


class AppState:
    engine = None
    session_factory = None
    bus: EventBus | None = None
    orchestrator: Orchestrator | None = None
    listener: NotifyListener | None = None
    telemetry_hub: TelemetryHub | None = None
    agent: AgentService | None = None
    visual: VisualDiagnosisService | None = None
    teleop: TeleopManager | None = None  # 票89 狗端遥操作会话管理器
    patrol: "PatrolManager | None" = None  # 票118 狗巡检雷达会话管理器
    mapping: "MappingManager | None" = None  # 票216 3D 建图采集会话管理器(双模式拆分)


app_state = AppState()


@asynccontextmanager
async def lifespan(_: FastAPI):
    async with AsyncExitStack() as shutdown:
        settings = get_settings()
        app_state.engine = create_engine()
        app_state.session_factory = make_session_factory(app_state.engine)
        app_state.bus = EventBus(app_state.session_factory)
        app_state.orchestrator = Orchestrator(app_state.session_factory, app_state.bus)
        app_state.orchestrator.register_runner("fake", run_fake_task)
        app_state.orchestrator.register_runner("m2a", run_m2a)
        app_state.orchestrator.register_runner("m2b", run_m2b)
        app_state.orchestrator.register_runner("m3", run_m3)
        app_state.orchestrator.register_runner("m4", run_m4)
        app_state.orchestrator.register_runner("m4_collect", run_m4_collect)
        app_state.orchestrator.register_runner("m4f", run_m4f)
        app_state.orchestrator.register_runner("scene_convert", run_scene_convert)
        app_state.orchestrator.register_runner("scene_reconstruct", run_scene_reconstruct)
        app_state.orchestrator.register_runner("scene_import", run_scene_import)
        app_state.orchestrator.register_runner("yolo_finetune", run_yolo_finetune)  # 票90 刀2:缺陷分割微调
        app_state.telemetry_hub = TelemetryHub()
        glm = GlmClient.from_settings()  # Agent 与视觉诊断共享一个 httpx 客户端（票据 26）
        app_state.agent = AgentService(app_state.session_factory, app_state.bus, app_state.orchestrator, glm)
        app_state.visual = VisualDiagnosisService(app_state.session_factory, glm)
        app_state.listener = NotifyListener(app_state.engine, app_state.bus.feed_notify)
        app_state.teleop = TeleopManager()  # 票89:遥操作会话按需拉起网关子进程
        app_state.patrol = PatrolManager()  # 票118:巡检雷达会话按需拉起场景+雷达网关子进程
        app_state.mapping = MappingManager()  # 票216:建图采集会话按需拉起场景+3D雷达网关子进程

        # 关停按下面的顺序执行。任一步抛错都不跳过后面的清理（否则子进程、连接会随一步
        # 失败全部遗留），全部执行完再抛出第一个异常。ExitStack 自下而上出栈，所以倒序登记。
        for step in reversed((
            drone_downlink.close_supervisor,  # 票123:收割本进程拉起的伴飞机网关子进程
            close_deploy_gateway,  # 票123:收割策略中心下发拉起的设备网关子进程
            app_state.teleop.aclose,  # 票89:停会话杀网关子进程(零速→task stop→kill)
            app_state.patrol.aclose,  # 票118:停巡检会话杀场景雷达网关子进程
            app_state.mapping.aclose,  # 票216:停建图会话杀场景+3D雷达网关子进程
            app_state.orchestrator.stop,
            app_state.bus.stop,
            app_state.listener.stop,
            app_state.agent.aclose,
            app_state.engine.dispose,
        )):
            shutdown.push_async_callback(step)

        app_state.bus.start()
        app_state.listener.start()
        # 启动收口是启动流程里唯一要连库的一步。后端一贯允许先于数据库启动（LISTEN 断了在后台
        # 重连）：compose 在全新数据卷上是先起全套、再进容器建库，demo-postgres 没起时后端也是
        # 先起来等它。连不上库就跳过收口照常启动，上个进程遗留的任务留到下次启动收口。
        # 库没就绪时抛出的异常类型不止一种（连接被拒是 OSError，角色或库不存在是 asyncpg 原始
        # 异常，表没建是 SQLAlchemy 异常），所以和 NotifyListener._run 一样整段兜住，只记日志。
        try:
            await app_state.orchestrator.reconcile_interrupted()
        except Exception:
            logger.exception("启动收口未执行：数据库连不上或还没建表，上个进程遗留的任务等下次启动收口")
        app_state.orchestrator.start()
        yield


# 接口文档跟着 SIM2REAL_API_DOCS_ENABLED 走（默认开；openapi_url 为 None 时 /docs、/redoc 一并消失）。
# 后端没有认证，只在确实只听本机的形态下开着；compose 在 docker/compose.platform.yml 里关掉它。
app = FastAPI(
    title="sim2real platform API",
    version="0.1.0",
    lifespan=lifespan,
    openapi_url="/openapi.json" if get_settings().api_docs_enabled else None,
)


# 容器编排面下调用宿主专用接口：统一回 422，把守卫里「切换宿主形态」的提示带给前端。
# 只在任务接口里就地转换的话，其余调用点会变成未处理的 500，提示到不了前端。
@app.exception_handler(HostRuntimeRequired)
async def host_runtime_required_handler(_: Request, exc: HostRuntimeRequired) -> JSONResponse:
    return JSONResponse(status_code=422, content={"detail": str(exc)})

# 票49：splat 排序 worker 依赖 SharedArrayBuffer → 生产托管页必须 crossOriginIsolated
# （dev 侧同款头在 vite.config.ts；API 响应带这组头无害，代理请求亦同源）
class _CrossOriginIsolatedHeaders:
    def __init__(self, app):  # noqa: ANN001
        self.app = app

    async def __call__(self, scope, receive, send):  # noqa: ANN001
        if scope["type"] != "http":
            await self.app(scope, receive, send)
            return

        async def send_with_headers(message):
            if message["type"] == "http.response.start":
                headers = dict(message.setdefault("headers", []))
                headers.setdefault(b"cross-origin-opener-policy", b"same-origin")
                headers.setdefault(b"cross-origin-embedder-policy", b"require-corp")
                message["headers"] = list(headers.items())
            await send(message)

        await self.app(scope, receive, send_with_headers)


app.add_middleware(_CrossOriginIsolatedHeaders)

# 仅本机前端 dev server 需要（不做登录，后端只听本机，票据 08 拍板）
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://localhost:5173", "http://127.0.0.1:5173"],
    allow_methods=["*"],
    allow_headers=["*"],
)

app.include_router(tasks_router)
app.include_router(events_router)
app.include_router(m4stats_router)
app.include_router(defects_router)  # 票90 刀2/3:缺陷检出+报告
app.include_router(yolo_router)  # 票91 刀7:YOLO 训练效果页产物取图
app.include_router(system_router)
app.include_router(catalog_router)
app.include_router(waypoints_router)  # 项6/S3:自 catalog 按域拆出,URL/tags 不变
app.include_router(policies_router)
app.include_router(devices_router)
app.include_router(evidence_router)
app.include_router(backflow_router)  # 票115:数据回流统一入口(multipart 上传+血缘+按类导入)
app.include_router(industry_router)
app.include_router(agent_router)
app.include_router(resources_router)
app.include_router(visual_router)
app.include_router(teleop_router)
app.include_router(teleop_ws_router)
app.include_router(patrol_router)  # 票118:巡检雷达会话
app.include_router(patrol_ws_router)
app.include_router(mapping_router)  # 票216:3D 建图采集会话(双模式拆分)
app.include_router(mapping_ws_router)
app.include_router(maps_router)  # 票216:场景先验地图资产
app.include_router(ws_events_router)
app.include_router(ws_task_stream_router)
app.include_router(ws_telemetry_router)


class _AssetStaticFiles(StaticFiles):
    """票73④/票99-S1：glb 同 URL 换内容后必须回源校验。

    StaticFiles 默认只带 ETag/Last-Modified，浏览器可凭启发式缓存直接吃旧副本
    （票79 实测 3ms/322B 假加载）。场景 glb 文件名不含内容哈希，这里补 no-cache
    强制每次协商——未变仍是 304，代价可忽略。
    """

    async def get_response(self, path, scope):
        response = await super().get_response(path, scope)
        if path.lower().endswith((".glb", ".gltf")):
            response.headers["Cache-Control"] = "no-cache"
        return response


_FRONTEND_DIST = Path(__file__).resolve().parents[2] / "frontend" / "dist"
if _FRONTEND_DIST.is_dir():
    # C38（票据 32）：StaticFiles(html=True) 无 SPA history 回退——深链 /scenes 等返回 404。
    # 资产目录精确挂载，其余 GET 由兜底路由回退 index.html（REST/WS 路由已先注册、优先匹配）。
    app.mount("/assets", _AssetStaticFiles(directory=_FRONTEND_DIST / "assets"), name="frontend-assets")

    from fastapi.responses import FileResponse

    @app.get("/{full_path:path}", include_in_schema=False)
    async def spa_fallback(full_path: str):
        # 票73:index.html 与 dist 内非哈希文件必须 no-cache——FileResponse 默认只带
        # ETag/Last-Modified,浏览器启发式缓存(10%·Age)会在重建后继续直用旧 index.html,
        # 引用已不存在的旧 bundle(票72「构建产物不重建」教训的浏览器侧孪生:dist 新了
        # 用户仍在旧码上验收)。no-cache=每次回源协商,未变走 304,代价可忽略;
        # /assets/* 中带内容哈希的 bundle 不受影响;glb/gltf 由 _AssetStaticFiles
        # 补 no-cache(场景文件名不含哈希,票79 304 假加载)。
        candidate = (_FRONTEND_DIST / full_path).resolve()
        if full_path and candidate.is_file() and candidate.is_relative_to(_FRONTEND_DIST.resolve()):
            return FileResponse(candidate, headers={"Cache-Control": "no-cache"})
        return FileResponse(_FRONTEND_DIST / "index.html", headers={"Cache-Control": "no-cache"})


def main() -> None:
    import uvicorn

    settings = get_settings()
    uvicorn.run("app.main:app", host=settings.api_host, port=settings.api_port, log_level="info")


if __name__ == "__main__":
    main()
