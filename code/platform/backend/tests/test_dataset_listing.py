"""数据集列表：目录遍历是同步的慢操作，不能占住事件循环。"""
import asyncio
import contextlib
import threading
import time

import httpx
import pytest


@contextlib.asynccontextmanager
async def _running_app():
    from app.main import app

    async with app.router.lifespan_context(app):
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(transport=transport, base_url="http://test") as ac:
            yield ac


@pytest.mark.asyncio
async def test_dataset_listing_does_not_block_other_requests(monkeypatch):
    """遍历期间别的请求必须照常得到响应。

    开发机上实测过：同步遍历时 /api/datasets 跑了约 61 秒，期间健康检查得不到响应。
    """
    from app.api import catalog

    released = threading.Event()

    def slow_items() -> list[dict]:
        released.wait(3)  # 模拟慢速遍历：直到测试放行（或超时）才返回
        return [{"name": "a", "is_dir": True, "size_mb": 1.0, "registered": False}]

    monkeypatch.setattr(catalog, "_dataset_items", slow_items)
    async with _running_app() as ac:
        started = time.perf_counter()
        listing = asyncio.create_task(ac.get("/api/datasets"))
        # 遍历还没放行。它如果占着事件循环，下面这次请求只能等它超时之后才被处理。
        health = await ac.get("/api/system/health")
        blocked_for = time.perf_counter() - started
        released.set()
        res = await listing

    assert res.status_code == 200, res.text
    assert res.json()["items"][0]["name"] == "a"
    assert health.status_code == 200, health.text
    assert blocked_for < 2, f"遍历期间其他请求被卡了 {blocked_for:.1f} 秒"
