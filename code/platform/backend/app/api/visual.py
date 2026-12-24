"""REST：多模态视觉诊断端点（票据 26 / P1⑥，契约 /api/visual/*）。

异常口径与 agent 路由一致：LookupError→404、AgentError→503（本地配置缺失）、
GlmError→502（上游 GLM API 错误）、ValueError→409。
"""
from fastapi import APIRouter, Depends, HTTPException

from app.api.deps import get_visual_service
from app.schemas.visual import (
    ChartInterpretIn,
    QualityApplyIn,
    SceneQualityIn,
    TrainingDiagnosisIn,
)
from app.services.agent import AgentError
from app.services.glm_client import GlmError
from app.services.visual_diagnosis import VisualDiagnosisService

router = APIRouter(prefix="/api/visual", tags=["visual"])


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


@router.post("/scene-quality")
async def scene_quality(body: SceneQualityIn, svc: VisualDiagnosisService = Depends(get_visual_service)):
    """多模态③：场景几何指标（平台实算）+ 预览截图 → GLM 质检解读草稿（不入库）。"""
    return await _guard(svc.scene_quality(body.scene_id, body.image_b64))


@router.post("/scene-quality/apply")
async def scene_quality_apply(
    body: QualityApplyIn, svc: VisualDiagnosisService = Depends(get_visual_service)
):
    """多模态③人工确认入库：写 scene_assets.meta.quality_report。"""
    return await _guard(svc.apply_scene_quality(body.scene_id, body.report))


@router.post("/training-diagnosis")
async def training_diagnosis(
    body: TrainingDiagnosisIn, svc: VisualDiagnosisService = Depends(get_visual_service)
):
    """多模态④：监控 3D 截图 + HUD/任务上下文 → GLM 过程诊断（就地展示）。"""
    return await _guard(svc.training_diagnosis(body.task_id, body.image_b64, body.hud))


@router.post("/chart-interpret")
async def chart_interpret(body: ChartInterpretIn, svc: VisualDiagnosisService = Depends(get_visual_service)):
    """多模态⑥：图表区域截图 + 结构化数据 → GLM 解读（就地展示）。"""
    return await _guard(svc.chart_interpret(body.title, body.data, body.image_b64))
