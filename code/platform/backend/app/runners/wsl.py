"""WSL 链路 runner（票据 03/08 拍板：wsl.exe 派生 + 脚本内 setsid 成组 + 三层终止 + 流式日志）。

三层终止：kill -TERM 进程组 → kill -KILL 进程组 → `wsl --terminate`（兜底，殃及整发行版，
打日志大声提醒）。预检用 v1 同款「括号防自匹配」写法（C12/风险预案 1：残留进程占 14540）。

传输约定：所有 bash 内联命令经 base64 编码后由 Linux 侧 `base64 -d | bash` 执行——
wsl.exe 会按 Windows 规则重组命令行参数，复杂引号会被吃掉（M1′ 实测，见票据 13），
纯 base64 参数对任何引号规则免疫。

Linux 宿主上链路与后端同机：同一套内联命令直接交给本机 bash（chain_cmd），没有
wsl.exe 前缀；三层终止的前两层原样可用，第三层没有「发行版」可重启，改为清掉链路同名
进程。
"""
import asyncio
import base64
import inspect
import shlex

from app.core import runtime
from app.core.config import get_settings
from app.core.runtime import require_host_runtime
from app.services.orchestrator import RunnerContext, TaskCancelledError


class WslError(RuntimeError):
    pass


async def _emit(sink, line: str) -> None:
    """line_sink/log 兼容同步与异步 callable——DroneSession._log 是同步方法,泵若
    强 await 同步返回值=首行输出即 TypeError 崩掉(409 轮实锤:泵死后 exit_code 永远
    None,「裸链进程提前退出」快速失败失效,用户干等 240s 才见超时)。"""
    rv = sink(line)
    if inspect.isawaitable(rv):
        await rv


def _inner_sh(inner: str) -> str:
    """内联脚本 → 链路侧 bash 的执行命令行（base64 传输，见模块头注）。"""
    encoded = base64.b64encode(inner.encode("utf-8")).decode("ascii")
    return f"echo {encoded} | base64 -d | bash"


def wsl_cmd(distro: str, user: str, inner: str) -> list[str]:
    return ["wsl", "-d", distro, "-u", user, "--", "bash", "-c", _inner_sh(inner)]


def chain_cmd(inner: str) -> list[str]:
    """链路内联命令的派生形式：Windows 经 wsl.exe 进发行版；Linux 宿主直接交给本机 bash。

    两种形态只差 wsl.exe 前缀，后面的管道一字不差——链路脚本拿到的 stdin 等语义因此一致。
    """
    if runtime.is_native_linux_host():
        return ["bash", "-c", _inner_sh(inner)]
    settings = get_settings()
    return wsl_cmd(settings.wsl_distro, settings.wsl_user, inner)


async def _capture(inner: str, timeout: float = 30.0) -> tuple[int, str]:
    proc = await asyncio.create_subprocess_exec(
        *chain_cmd(inner),
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )
    try:
        out, _ = await asyncio.wait_for(proc.communicate(), timeout)
    except asyncio.TimeoutError:
        proc.kill()
        raise
    return proc.returncode or 0, out.decode("utf-8", "replace")


# 括号写法防止 pgrep -f 匹配到本条命令自身（v1 kill_sim 同款）
_RESIDUAL_PATTERN = "pgrep -f 'bin/px[4]'; pgrep -f 'gz si[m]'; pgrep -f 'mavsdk_serve[r]'; ss -uln | grep ':14540 ' && echo PORT_BUSY; true"


async def precheck_sitl() -> None:
    """启动前预检（风险预案 1）：SITL 残留进程或 14540 占用 → 拒绝发起。"""
    _rc, out = await _capture(_RESIDUAL_PATTERN, timeout=30)
    hits = [
        line.strip()
        for line in out.splitlines()
        if line.strip().isdigit() or "PORT_BUSY" in line
    ]
    if hits:
        cleanup_hint = (
            "请清理链路残留进程（pkill px4/gz/mavsdk_server）"
            if runtime.is_native_linux_host()
            else "请在 WSL 内清理（pkill px4/gz/mavsdk_server 或 wsl --terminate）"
        )
        raise WslError(
            "SITL 预检失败：检测到残留进程/端口占用（"
            + " ".join(hits)
            + f"）。{cleanup_hint}后重试"
        )


async def check_script(script_wsl_path: str) -> None:
    _rc, out = await _capture(
        f"test -f {shlex.quote(script_wsl_path)} && echo OK || echo MISSING", timeout=30
    )
    if "MISSING" in out:
        raise WslError(f"链路脚本不存在: {script_wsl_path}")


async def truncate_remote(path_wsl: str) -> None:
    """清空 WSL 侧文件（m2b/m3 实时 trace 启动前清零，防上一轮残留串味）。"""
    await _capture(f": > {shlex.quote(path_wsl)} 2>/dev/null; true", timeout=15)


class WslTail:
    """WSL 内 `tail -F` 流式跟随：stdout 逐行回调（m2b/m3 ext4 实时 trace 主通道）。

    UNC（\\\\wsl.localhost）在 mirrored 网络模式不可达（C30），故 tail 在 WSL 内跑、
    行经管道回传。复用 setsid + PGID 三层终止；tail 收 TERM 即退，不会走到兜底层。
    """

    def __init__(self, path_wsl: str, line_sink) -> None:
        self.script_cmd = f"tail -F -n +1 {shlex.quote(path_wsl)} 2>/dev/null"
        self._line_sink = line_sink
        self._proc: WslProcess | None = None

    async def start(self) -> None:
        self._proc = WslProcess(self.script_cmd, self._line_sink)
        await self._proc.start()

    @property
    def started_ok(self) -> bool:
        return self._proc is not None and self._proc.exit_code is None

    async def stop(self, log) -> None:
        if self._proc and self._proc.exit_code is None:
            await self._proc.terminate(log)
        if self._proc:
            await self._proc.close()


class WslProcess:
    """setsid 成组的 WSL 任务进程：首行回传 PGID，其余行经 line_sink 上屏。"""

    def __init__(self, script_cmd: str, line_sink) -> None:
        self.script_cmd = script_cmd
        self._line_sink = line_sink
        self.pgid: int | None = None
        self._proc: asyncio.subprocess.Process | None = None
        self._pump_task: asyncio.Task | None = None
        self.exit_code: int | None = None

    async def start(self) -> None:
        require_host_runtime("wsl-chain")  # 容器编排面 backstop（票据 25 双轨）
        inner = (
            f"setsid bash -c {shlex.quote(self.script_cmd)} & PG=$!; "
            'echo "PGID=$PG"; wait "$PG"; exit $?'
        )
        self._proc = await asyncio.create_subprocess_exec(
            *chain_cmd(inner),
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT,
        )
        self._pump_task = asyncio.create_task(self._pump())

    async def _pump(self) -> None:
        assert self._proc and self._proc.stdout
        while True:
            raw = await self._proc.stdout.readline()
            if not raw:
                break
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            if line.startswith("PGID="):
                try:
                    self.pgid = int(line[5:])
                except ValueError:
                    await _emit(self._line_sink, line)
                continue
            await _emit(self._line_sink, line)
        self.exit_code = await self._proc.wait()

    async def wait(self) -> int:
        while self.exit_code is None:
            await asyncio.sleep(0.3)
        return self.exit_code

    async def alive(self) -> bool:
        return self.exit_code is None

    async def terminate(self, log, *, allow_distro_terminate: bool = True) -> None:
        """三层终止（票据 03）。log 兼容同步/异步 callable（见 _emit）。

        allow_distro_terminate=False 时止步于前两层：关停路径上的取消不能连带杀掉
        整个发行版（同一发行版里可能有别的会话）；Linux 宿主上对应「不能误伤本机同名进程」。"""
        if self.pgid is None:
            await _emit(log, "终止：PGID 未知，跳过进程组操作（进程可能未启动成功）")
        else:
            for sig, label, grace in (("TERM", "TERM", 8.0), ("KILL", "KILL", 4.0)):
                await _emit(log, f"终止层{1 if sig == 'TERM' else 2}：kill -{label} 进程组 {self.pgid}")
                inner = f"kill -{sig} -- -{self.pgid} 2>/dev/null; true"
                try:
                    await _capture(inner, timeout=15)
                except Exception as exc:  # noqa: BLE001 — 终止路径尽力而为
                    await _emit(log, f"kill -{label} 下发异常：{exc}")
                try:
                    await asyncio.wait_for(self._wait_exit(), timeout=grace)
                    return
                except asyncio.TimeoutError:
                    continue
            if allow_distro_terminate:
                await _layer3(log)
        if self._proc and self._proc.returncode is None:
            self._proc.kill()

    async def _wait_exit(self) -> None:
        while self.exit_code is None:
            await asyncio.sleep(0.2)

    async def close(self) -> None:
        if self._pump_task:
            self._pump_task.cancel()
            try:
                await self._pump_task
            except asyncio.CancelledError:
                pass


# 第三层在 Linux 宿主上的清剿对象（括号防自匹配）；与 DroneSession 收链后的兜底清扫同名单
_LINUX_RESIDUAL_SWEEP = (
    "pkill -9 -f 'bin/px[4]' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; "
    "pkill -9 -f mavsdk_serve[r] 2>/dev/null; pkill -9 -f mavsdk_io.p[y] 2>/dev/null; true"
)


async def _layer3(log) -> None:
    """第三层兜底：Windows 上重启整个发行版；Linux 宿主上清掉链路同名进程。"""
    if runtime.is_native_linux_host():
        await _emit(log, "终止层3：清掉链路残留进程 px4/gz/mavsdk（兜底，影响本机全部同名进程）")
        await _capture(_LINUX_RESIDUAL_SWEEP, timeout=30)
        return
    settings = get_settings()
    await _emit(log, f"终止层3：wsl --terminate {settings.wsl_distro}（兜底，影响整个发行版）")
    proc = await asyncio.create_subprocess_exec("wsl", "--terminate", settings.wsl_distro)
    await proc.wait()


async def run_streaming(
    ctx: RunnerContext,
    script_wsl_path: str,
    args: list[str],
    *,
    precheck: bool = True,
    check: bool = True,
    timeout_s: float = 1800,
) -> int:
    """跑一条 WSL 链路脚本：预检 → setsid 派生 → 流式上屏 → 协作取消/超时 → RC。

    check=False 时跳过脚本存在性检查（用于 bash -c 内联命令的测试场景）。
    """
    if check:
        await check_script(script_wsl_path)
    if precheck:
        await ctx.log("启动前预检：检查 SITL 残留进程与 14540 端口…")
        await precheck_sitl()
        await ctx.log("预检通过：无残留、端口空闲")

    script_cmd = " ".join([script_wsl_path, *args])
    proc = WslProcess(script_cmd, lambda line: ctx.log(line))
    await proc.start()
    await ctx.log(f"已派生：{script_cmd}")

    start = asyncio.get_event_loop().time()
    lines = 0
    try:
        while True:
            if ctx.cancelled:
                await ctx.log("收到取消请求，开始三层终止…", level="warning")
                await proc.terminate(ctx.log)
                raise TaskCancelledError
            if not await proc.alive():
                break
            if asyncio.get_event_loop().time() - start > timeout_s:
                await ctx.log(f"任务超时（>{timeout_s:.0f}s），执行三层终止", level="error")
                await proc.terminate(ctx.log)
                raise RuntimeError(f"任务超时（>{timeout_s:.0f}s）被看门狗终止")
            await asyncio.sleep(0.5)
    except asyncio.CancelledError:
        # 工作协程被外部取消（编排器关停兜底）：循环里的三层终止走不到，这里补上。
        # 不用第三层：wsl --terminate 会杀掉整个发行版
        await asyncio.shield(proc.terminate(ctx.log, allow_distro_terminate=False))
        raise
    finally:
        await proc.close()

    if proc.exit_code != 0:
        raise RuntimeError(f"链路脚本退出码 {proc.exit_code}（日志见任务流与证据目录）")
    return proc.exit_code
