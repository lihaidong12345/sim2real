"""REST：Agent GLM 域端点（票据 08 契约 /api/agent/*；M4′）。

异常口径：LookupError→404、ValueError→409/422、AgentError→503（本地配置缺失）、
GlmError→502（上游 GLM API 错误，如 429 余额不足）。
"""
import uuid

from fastapi import APIRouter, Depends, HTTPException

from app.api.deps import get_agent_service
from app.schemas.agent import (
    AnnotationApplyIn,
    AnnotationIn,
    ConfirmIn,
    MaterialApplyIn,
    MaterialIn,
    MessageIn,
    SessionCreate,
)
from app.services.agent import AgentError, AgentService
from app.services.glm_client import GlmError

router = APIRouter(prefix="/api/agent", tags=["agent"])


async def _guard(coro):
    try:
        return await coro
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except AgentError as exc:
        raise HTTPException(status_code=503, detail=str(exc)) from exc
    except GlmError as exc:
        raise HTTPException(status_code=502, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.post("/sessions", status_code=201)
async def create_session(body: SessionCreate, agent: AgentService = Depends(get_agent_service)):
    return await agent.create_session(body.title)


@router.get("/sessions")
async def list_sessions(agent: AgentService = Depends(get_agent_service)):
    return await agent.list_sessions()


@router.get("/sessions/{sid}")
async def session_detail(sid: uuid.UUID, agent: AgentService = Depends(get_agent_service)):
    return await _guard(agent.get_session_detail(sid))


@router.post("/sessions/{sid}/messages")
async def send_message(
    sid: uuid.UUID, body: MessageIn, agent: AgentService = Depends(get_agent_service)
):
    """一轮对话（同步等工具循环完成；下发类工具返回待确认卡，不直接执行）。"""
    return await _guard(agent.handle_message(sid, body.text, body.image_b64))


@router.post("/sessions/{sid}/confirm")
async def confirm(sid: uuid.UUID, body: ConfirmIn, agent: AgentService = Depends(get_agent_service)):
    """人工确认/驳回确认卡（launch_task / deploy_policy 的唯一执行通道）。"""
    return await _guard(agent.confirm(sid, body.confirm_id, body.approved))


@router.get("/ai-launched-tasks")
async def ai_launched_tasks(agent: AgentService = Depends(get_agent_service)):
    """确认卡已执行的 launch_task → task_id 清单（AI 任务中心「发起方式：AI 生成」口径）。"""
    return {"task_ids": await agent.launched_task_ids()}


@router.get("/daily-report")
async def daily_report(agent: AgentService = Depends(get_agent_service)):
    """AI 运维日报（工作台）：任务库+证据库真实统计 → GLM 生成。"""
    return await _guard(agent.daily_report())


@router.post("/scene-annotation")
async def scene_annotation(body: AnnotationIn, agent: AgentService = Depends(get_agent_service)):
    """多模态①：场景截图 → GLM 语义标注草稿（不入库，人工确认后 apply）。"""
    return await _guard(agent.annotate_scene(body.scene_id, body.image_b64))


@router.post("/scene-annotation/apply")
async def scene_annotation_apply(
    body: AnnotationApplyIn, agent: AgentService = Depends(get_agent_service)
):
    """多模态①人工确认入库：写 scene_assets.meta.ai_annotation。"""
    return await _guard(agent.apply_scene_annotation(body.scene_id, body.annotation))


@router.post("/material-suggest")
async def material_suggest(body: MaterialIn, agent: AgentService = Depends(get_agent_service)):
    """多模态②：截图 → 材质识别 → 查本地材质表 → 物理参数建议草稿。"""
    return await _guard(agent.material_suggest(body.image_b64))


@router.post("/material-bindings/apply")
async def material_bindings_apply(
    body: MaterialApplyIn, agent: AgentService = Depends(get_agent_service)
):
    """多模态②人工确认绑定：写 scene_assets.meta.material_bindings。"""
    return await _guard(agent.apply_material_bindings(body.scene_id, body.bindings))
