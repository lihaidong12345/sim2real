"""运行形态守卫（票据 25 双轨口径）。

SIM2REAL_DEPLOY=compose 标记「容器编排面」形态：任务 API/视图/证据/Agent 可用，
但链路类 runner 依赖宿主二进制（wsl.exe/powershell/Windows venv/colmap.exe），
容器内不存在 → 创建即拒，给出切换宿主形态的明确指引。

宿主形态内部再分两种操作系统（is_native_linux_host）：Windows 上链路经 WSL 执行，解释器和
外部工具带 .exe；Linux 服务器上链路与后端同机，解释器在虚拟环境的 bin/ 下。
"""
import os
import sys

DEPLOY_ENV = "SIM2REAL_DEPLOY"
DEPLOY_COMPOSE = "compose"

_HOST_HINT = (
    "cd code/platform/backend && .venv\\Scripts\\python -m uvicorn app.main:app "
    "--host 127.0.0.1 --port 8421（手册 §7）"
)


def is_compose_deploy() -> bool:
    return os.environ.get(DEPLOY_ENV, "") == DEPLOY_COMPOSE


def is_native_linux_host() -> bool:
    """Linux 宿主形态：后端进程直接跑在 Linux 主机上，链路与后端同机（不经 WSL）。

    容器编排面虽然也是 Linux，但不算宿主——那边链路类 runner 本就一律拒绝，其余路径口径
    （解释器、工具位置）保持原样。
    """
    return sys.platform.startswith("linux") and not is_compose_deploy()


class HostRuntimeRequired(RuntimeError):
    """容器编排面下调用了只有宿主才能执行的能力。

    接口层由 app.main 注册的全局处理器转成 422，把切换宿主形态的提示带给前端；runner
    内部仍按 RuntimeError 处理，原有 `except RuntimeError` 的写法不受影响。
    """


def require_host_runtime(kind: str) -> None:
    """链路类 runner 发起前调用；容器编排面形态下拒绝（票25：实飞链路发起=明确不可用提示）。"""
    if is_compose_deploy():
        raise HostRuntimeRequired(
            f"任务 {kind!r} 属链路类 runner，需宿主后端执行——容器编排面不含 wsl.exe/powershell "
            f"等宿主二进制（票据 25 双轨口径）。宿主形态启动：{_HOST_HINT}"
        )
