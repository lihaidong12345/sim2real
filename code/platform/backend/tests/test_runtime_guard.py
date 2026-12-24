"""票据 25：容器编排面守卫——SIM2REAL_DEPLOY=compose 时链路类任务/runner 拒绝发起。"""
import contextlib
import uuid

import httpx
import pytest

from app.core import runtime
from app.runners.wsl import WslProcess
from app.runners.win import run_command


def test_compose_deploy_rejects_chain_task(monkeypatch):
    monkeypatch.setenv(runtime.DEPLOY_ENV, runtime.DEPLOY_COMPOSE)
    with pytest.raises(RuntimeError, match="宿主后端执行"):
        runtime.require_host_runtime("m3")


def test_host_deploy_allows_chain_task(monkeypatch):
    monkeypatch.delenv(runtime.DEPLOY_ENV, raising=False)
    runtime.require_host_runtime("m3")  # 不抛即通过


@pytest.mark.asyncio
async def test_wsl_process_start_guard(monkeypatch):
    """WslProcess.start 首行守卫：容器形态不触达 wsl.exe 直接拒绝。"""
    monkeypatch.setenv(runtime.DEPLOY_ENV, runtime.DEPLOY_COMPOSE)
    proc = WslProcess("echo hi", lambda line: None)
    with pytest.raises(RuntimeError, match="宿主后端执行"):
        await proc.start()


@pytest.mark.asyncio
async def test_win_run_command_guard(monkeypatch):
    """win.run_command 守卫：容器形态不触达宿主进程直接拒绝。"""
    monkeypatch.setenv(runtime.DEPLOY_ENV, runtime.DEPLOY_COMPOSE)
    with pytest.raises(RuntimeError, match="宿主后端执行"):
        await run_command(ctx=None, argv=["cmd.exe", "/c", "echo hi"])  # 守卫先于 ctx 使用


@contextlib.asynccontextmanager
async def _running_app():
    """带启动流程的应用 + 直连的异步客户端：守卫接口都依赖请求级数据库会话。"""
    from app.main import app

    async with app.router.lifespan_context(app):
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as ac:
            yield ac


_GUARDED_REQUESTS = [
    ("POST", "/api/tasks", {"json": {"kind": "m2b_mission", "name": "probe", "params": {}}}),
    ("POST", "/api/defects/detect", {"json": {"scene": "probe"}}),
    (
        "POST",
        "/api/defects/ingest",
        {"json": {"scene": "probe", "image": "x", "pos_enu": [0, 0, 0], "dir_enu": [1, 0, 0]}},
    ),
    ("POST", "/api/backflow/import", {"json": {"item_id": str(uuid.uuid4())}}),
    ("POST", "/api/backflow/upload", {"files": {"files": ("a.txt", b"x", "text/plain")}}),
    ("POST", "/api/backflow/collect", {"json": {"source": "gateway"}}),
]


@pytest.mark.asyncio
@pytest.mark.parametrize(("method", "path", "kwargs"), _GUARDED_REQUESTS)
async def test_guarded_endpoints_answer_422_in_compose_mode(monkeypatch, method, path, kwargs):
    """容器编排面下，宿主专用接口统一回 422 并带切换指引。

    守卫抛出的异常如果没人处理，这些接口回 500，「切换宿主形态」的提示到不了前端。
    """
    monkeypatch.setenv(runtime.DEPLOY_ENV, runtime.DEPLOY_COMPOSE)
    async with _running_app() as ac:
        res = await ac.request(method, path, **kwargs)
    assert res.status_code == 422, res.text
    assert "宿主后端执行" in res.json()["detail"]
