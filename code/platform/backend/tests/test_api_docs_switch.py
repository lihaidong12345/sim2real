"""接口文档开关与 compose 端口绑定。

后端没有认证。/docs、/redoc、/openapi.json 把全部接口摆在调用方面前，compose 形态默认关掉；
compose 发布到宿主的端口默认只绑回环地址，只能从本机访问。
"""

import os
import subprocess
import sys
import textwrap
from pathlib import Path

import yaml
from fastapi.testclient import TestClient

from app.core.config import get_settings
from app.main import app

BACKEND_DIR = Path(__file__).resolve().parents[1]
COMPOSE_FILE = BACKEND_DIR.parents[2] / "docker" / "compose.platform.yml"
DOC_PATHS = ("/openapi.json", "/docs", "/redoc")
API_TITLE = "sim2real platform API"  # Swagger / ReDoc 页面标题与 openapi.json 的 info.title
LOOPBACK_BINDING = "${SIM2REAL_BIND_ADDRESS:-127.0.0.1}:"


def _doc_bodies_without_startup():
    # 不进 with：TestClient 进出上下文会跑 lifespan（连库、起编排器），这里只需要路由表
    client = TestClient(app)
    return {p: client.get(p).text for p in DOC_PATHS}


def test_docs_are_served_by_default():
    # 宿主开发形态：后端默认只听本机，文档开着方便调试
    assert get_settings().api_docs_enabled is True
    for path, body in _doc_bodies_without_startup().items():
        assert API_TITLE in body, path


def test_docs_are_gone_once_switched_off():
    # 宿主上若构建过前端 dist，未知路径会落到 SPA 兜底返回 index.html（200），容器里没有 dist，
    # 是 404。两种机器上状态码不同，所以看的是响应里还有没有接口清单
    code = textwrap.dedent(
        """
        from fastapi.testclient import TestClient
        from app.main import app
        client = TestClient(app)
        for p in "/openapi.json", "/docs", "/redoc":
            print(p, "sim2real platform API" in client.get(p).text)
        """
    )
    done = subprocess.run(
        [sys.executable, "-c", code],
        cwd=BACKEND_DIR,
        env={**os.environ, "SIM2REAL_API_DOCS_ENABLED": "false"},
        capture_output=True,
        text=True,
        check=True,
    )
    assert done.stdout.splitlines() == ["/openapi.json False", "/docs False", "/redoc False"]


def _compose_services():
    return yaml.safe_load(COMPOSE_FILE.read_text(encoding="utf-8"))["services"]


def test_compose_publishes_ports_on_loopback_only_unless_overridden():
    published = [(name, port) for name, service in _compose_services().items() for port in service.get("ports", [])]
    assert [name for name, _ in published] == ["pg", "backend", "frontend"]
    for name, port in published:
        assert port.startswith(LOOPBACK_BINDING), (name, port)


def test_compose_switches_api_docs_off():
    assert _compose_services()["backend"]["environment"]["SIM2REAL_API_DOCS_ENABLED"] == "false"
