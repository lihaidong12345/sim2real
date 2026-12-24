"""REST：证据域（/api/evidence*）——目录浏览 / 预览 / 全文下载。

项6/S3 自 api/catalog.py 按域拆出：URL、请求/响应形状、tags 与拆分前完全一致
（外部契约 #6 冻结）。服务实态见 app/services/evidence.py。
"""
from fastapi import APIRouter, HTTPException, Query

from app.services import evidence

router = APIRouter(tags=["catalog"])


@router.get("/api/evidence")
async def evidence_dir(dir: str = Query(default="", alias="dir")):
    try:
        return evidence.list_dir(dir)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@router.get("/api/evidence/file")
async def evidence_file(path: str = Query(...)):
    try:
        return evidence.read_file(path)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc


@router.get("/api/evidence/download")
async def evidence_download(path: str = Query(...)):
    """完整文件原样下载（票据 31：预览截断的日志/二进制 ulog 等的全文出口）。"""
    from fastapi.responses import FileResponse

    try:
        p = evidence.download_path(path)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    return FileResponse(p, filename=p.name, media_type="application/octet-stream")
