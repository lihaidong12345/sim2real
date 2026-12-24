"""REST：/api/system/health|resources（票据 08 契约）。"""
from fastapi import APIRouter, Depends
from sqlalchemy import text
from sqlalchemy.ext.asyncio import AsyncSession

from app.api.deps import get_orchestrator
from app.core.db import get_session
from app.services.orchestrator import Orchestrator

router = APIRouter(prefix="/api/system", tags=["system"])


@router.get("/health")
async def health(session: AsyncSession = Depends(get_session)):
    await session.execute(text("SELECT 1"))
    return {"status": "ok", "pg": "ok"}


@router.get("/resources")
async def resources(orch: Orchestrator = Depends(get_orchestrator)):
    """算力资源：M0′ 令牌快照 + M3′ 真实采样（CPU/内存/磁盘/GPU，算力中心看板）。"""
    from app.api.catalog import tokens_snapshot
    from app.services.system_resources import sample_resources

    sample = await sample_resources(token_status=tokens_snapshot(orch))
    sample["queued"] = orch.queue_size()
    return sample
