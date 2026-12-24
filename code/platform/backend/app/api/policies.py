"""REST：策略域（/api/policies*）——版本库列表 / Mock 网关下发登记 / 检查点导出。

项6/S3 自 api/catalog.py 按域拆出：URL、请求/响应形状、tags 与拆分前完全一致
（外部契约 #6 冻结）。
"""
import uuid
from pathlib import Path

from fastapi import APIRouter, Depends, HTTPException
from pydantic import BaseModel
from sqlalchemy.ext.asyncio import AsyncSession

from app.core.config import get_settings
from app.core.db import get_session
from app.services import catalog_seed

router = APIRouter(tags=["catalog"])


@router.get("/api/policies")
async def list_policies(session: AsyncSession = Depends(get_session)):
    rows = await catalog_seed.ensure_policies(session)
    return {
        "policies": [
            {
                "id": str(p.id),
                "name": p.name,
                "algorithm": p.algorithm,
                "device_kind": p.device_kind,
                "checkpoint_path": p.checkpoint_path,
                "meta": p.meta,
                "created_at": p.created_at.isoformat() if p.created_at else None,
            }
            for p in rows
        ],
        "eval_reports": catalog_seed.scan_eval_reports(),
    }


class DeployBody(BaseModel):
    gateway: str = "mock-8420"


@router.post("/api/policies/{policy_id}/deploy")
async def deploy_policy(
    policy_id: str,
    body: DeployBody,
    session: AsyncSession = Depends(get_session),
):
    """票120 登记台账 + 票123 真下发（狗端）：选中策略包三件套真字节 deploy 设备网关 :8420
    （无会话自动拉起、有会话热切换，下一控制步生效）→ 回执 sha256 对账 + 模拟真机验证
    （pass/failed + simulated 标）→ active 记账供会话启动接线。

    下发失败登记照常（记录 ok:false，状态可辨）；策略包缺失/侧车不一致/机型不可辨 422；
    无可执行策略包（占位行）降级纯登记语义。
    """
    from app.services.policy_deploy import PolicyNotFound, deploy_policy_real
    from app.services.policy_downlink import PolicyPkgError

    try:
        policy, record = await deploy_policy_real(session, policy_id, body.gateway)
    except PolicyNotFound as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except PolicyPkgError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return {"id": policy_id, "name": policy.name,
            "deploys": (policy.meta or {}).get("deploys", []), "record": record}


@router.get("/api/policies/{policy_id}/file")
async def policy_file(policy_id: str, session: AsyncSession = Depends(get_session)):
    """导出策略文件（policy.npz）；路径限制在 code/m4/runs 内。"""
    from fastapi.responses import FileResponse

    from app.models import Policy

    policy = await session.get(Policy, uuid.UUID(policy_id))
    if policy is None or not policy.checkpoint_path:
        raise HTTPException(status_code=404, detail="策略或检查点不存在")
    root = (Path(get_settings().project_root_win) / "code" / "m4" / "runs").resolve()
    p = Path(policy.checkpoint_path).resolve()
    if root not in p.parents or not p.is_file():
        raise HTTPException(status_code=422, detail="检查点路径非法或文件缺失")
    return FileResponse(p, filename=p.name, media_type="application/octet-stream")
