"""机器狗网关反代（票据 08 三件套之三）：httpx 流式反代 :8420，不内嵌网关逻辑。

M1′ 落结构（M4′ 机器狗链路接入时经 services 层调用）；
同时提供独立进程入口（uvicorn app.services.gateway_proxy:app），供网关本机代理调试。
"""
import httpx
from fastapi import FastAPI, Request
from fastapi.responses import StreamingResponse
from starlette.background import BackgroundTask

GATEWAY_BASE = "http://127.0.0.1:8420"

app = FastAPI(title="sim2real gateway proxy", version="0.1.0")


@app.api_route("/{path:path}", methods=["GET", "POST", "PUT", "DELETE"])
async def proxy(path: str, request: Request):
    """流式转发（SSE/大响应友好）；头按网关契约透传（除 hop-by-hop 项）。"""
    client = httpx.AsyncClient(base_url=GATEWAY_BASE, timeout=httpx.Timeout(30, read=None))
    req = client.build_request(
        request.method,
        httpx.URL(path=path, query=request.url.query.encode()),
        headers={k: v for k, v in request.headers.items() if k.lower() != "host"},
        content=await request.body(),
    )
    rp = await client.send(req, stream=True)
    return StreamingResponse(
        rp.aiter_raw(),
        status_code=rp.status_code,
        headers={
            k: v
            for k, v in rp.headers.items()
            if k.lower() not in ("content-length", "transfer-encoding")
        },
        background=BackgroundTask(client.aclose),
    )
