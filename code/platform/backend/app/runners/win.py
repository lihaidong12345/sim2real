"""宿主原生 runner（票据 08 三件套之二，原名 Windows 原生 runner）：包装 run_m4.ps1 / MuJoCo 训练进程。

M1′ 仅落结构并保持可测（简单命令可跑）；真实训练负载 M3′/M4′ 接入。
取消 = 强杀整棵进程树：Windows 无进程组，用 taskkill /T /F；Linux 宿主上进程启动时自成
进程组，用 kill -KILL 整组（训练子进程、网关一并收掉）。
"""
import asyncio
import os
import signal

from app.core import runtime
from app.core.runtime import require_host_runtime
from app.services.orchestrator import RunnerContext, TaskCancelledError


def tree_kill_label() -> str:
    """进程树的终止方式（日志用语；调用方拼进各自的提示句）。"""
    return "kill -KILL 进程组" if runtime.is_native_linux_host() else "taskkill"


class WinProcess:
    def __init__(self, argv: list[str], line_sink) -> None:
        self.argv = argv
        self._line_sink = line_sink
        self._proc: asyncio.subprocess.Process | None = None
        self._pump_task: asyncio.Task | None = None
        self.exit_code: int | None = None

    async def start(self) -> None:
        # Linux 宿主：自成会话与进程组（组号 = 本进程 pid），取消时才有「整组」可杀
        spawn_kw: dict = {"start_new_session": True} if runtime.is_native_linux_host() else {}
        self._proc = await asyncio.create_subprocess_exec(
            *self.argv,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
            **spawn_kw,
        )
        self._pump_task = asyncio.create_task(self._pump())

    async def _pump(self) -> None:
        assert self._proc and self._proc.stdout
        while True:
            raw = await self._proc.stdout.readline()
            if not raw:
                break
            await self._line_sink(raw.decode("utf-8", "replace").rstrip("\r\n"))
        self.exit_code = await self._proc.wait()

    async def wait(self) -> int:
        while self.exit_code is None:
            await asyncio.sleep(0.3)
        return self.exit_code

    async def alive(self) -> bool:
        return self.exit_code is None

    async def terminate(self, log) -> None:
        if self._proc and self._proc.pid and self._proc.returncode is None:
            if runtime.is_native_linux_host():
                await log(f"终止：{tree_kill_label()} pid={self._proc.pid}")
                try:
                    os.killpg(self._proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            else:
                await log(f"终止：taskkill /T /F pid={self._proc.pid}")
                killer = await asyncio.create_subprocess_exec(
                    "taskkill", "/T", "/F", "/PID", str(self._proc.pid),
                    stdout=asyncio.subprocess.DEVNULL,
                    stderr=asyncio.subprocess.DEVNULL,
                )
                await killer.wait()
        if self._proc and self._proc.returncode is None:
            self._proc.kill()

    async def close(self) -> None:
        if self._pump_task:
            self._pump_task.cancel()
            try:
                await self._pump_task
            except asyncio.CancelledError:
                pass


async def run_command(
    ctx: RunnerContext,
    argv: list[str],
    *,
    timeout_s: float = 1800,
) -> int:
    """跑一条宿主原生命令（如 powershell -File run_m4.ps1 ... / bash run_velocity.sh ...），流式上屏。"""
    require_host_runtime("win-chain")  # 容器编排面 backstop（票据 25 双轨）
    proc = WinProcess(argv, lambda line: ctx.log(line))
    await proc.start()
    start = asyncio.get_event_loop().time()
    try:
        while True:
            if ctx.cancelled:
                await ctx.log(f"收到取消请求，{tree_kill_label()} 终止进程树…", level="warning")
                await proc.terminate(ctx.log)
                raise TaskCancelledError
            if not await proc.alive():
                break
            if asyncio.get_event_loop().time() - start > timeout_s:
                await ctx.log(f"任务超时（>{timeout_s:.0f}s），终止进程树", level="error")
                await proc.terminate(ctx.log)
                raise RuntimeError(f"任务超时（>{timeout_s:.0f}s）被看门狗终止")
            await asyncio.sleep(0.5)
    except asyncio.CancelledError:
        # 工作协程被外部取消（编排器关停兜底）：循环内的终止走不到，这里补上
        await asyncio.shield(proc.terminate(ctx.log))
        raise
    finally:
        await proc.close()
    if proc.exit_code != 0:
        raise RuntimeError(f"命令退出码 {proc.exit_code}")
    return proc.exit_code
