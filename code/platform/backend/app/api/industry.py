"""REST：行业域（/api/industry*）——行业包清单与详情。

项6/S3 自 api/catalog.py 按域拆出：URL、请求/响应形状、tags 与拆分前完全一致
（外部契约 #6 冻结）。服务实态见 app/services/industry.py。
"""
from fastapi import APIRouter, HTTPException

from app.services import industry

router = APIRouter(tags=["catalog"])


@router.get("/api/industry")
async def industry_packs():
    return industry.list_packs()


@router.get("/api/industry/{pack_id}")
async def industry_pack(pack_id: str):
    try:
        return industry.load_pack(pack_id)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
