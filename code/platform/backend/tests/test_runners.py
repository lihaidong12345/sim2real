"""runner 单测（轻量命令，不碰 PX4/gz）：链路 runner（Windows 上走真实 wsl.exe，Linux 宿主上走
本机 bash）+ 原生 runner（Windows 走 taskkill，Linux 宿主上走进程组强杀）。"""
import asyncio
import time

import pytest

import app.runners.wsl as wsl
from app.core import runtime
from app.runners import win
from app.services.orchestrator import TaskCancelledError
from tests.conftest import wait_until

_LINUX_HOST = runtime.is_native_linux_host()


def _wsl_available() -> bool:
    try:
        out = asyncio.run(wsl._capture("echo OK", timeout=30))
        return "OK" in out[1]
    except Exception:
        return False


WSL_OK = _wsl_available()

pytestmark = pytest.mark.skipif(not WSL_OK, reason="wsl.exe 不可用")


class _Ctx:
    """最小 RunnerContext 替身：只记录日志与取消位。"""

    def __init__(self):
        self.lines: list[str] = []
        self._cancelled = asyncio.Event()

    async def log(self, message: str, level: str = "info") -> None:
        self.lines.append(message)

    @property
    def cancelled(self) -> bool:
        return self._cancelled.is_set()

    def cancel(self) -> None:
        self._cancelled.set()


async def test_streaming_captures_lines_and_rc():
    ctx = _Ctx()
    rc = await wsl.run_streaming(
        ctx, "bash", ["-c", "echo line1; echo line2; exit 0"],
        precheck=False, check=False, timeout_s=60,
    )
    assert rc == 0
    assert any("line1" in l for l in ctx.lines)
    assert any("line2" in l for l in ctx.lines)


async def test_nonzero_rc_raises():
    ctx = _Ctx()
    try:
        await wsl.run_streaming(
            ctx, "bash", ["-c", "echo boom; exit 3"],
            precheck=False, check=False, timeout_s=60,
        )
    except RuntimeError as exc:
        assert "3" in str(exc)
    else:
        raise AssertionError("非零退出码应抛 RuntimeError")


async def test_cancel_kills_process_group_promptly():
    ctx = _Ctx()
    start = time.monotonic()

    async def cancel_later() -> None:
        await asyncio.sleep(2.0)
        ctx.cancel()

    canceller = asyncio.create_task(cancel_later())
    with pytest.raises(TaskCancelledError):
        await wsl.run_streaming(
            ctx, "bash", ["-c", "echo started; sleep 60; echo never"],
            precheck=False, check=False, timeout_s=120,
        )
    elapsed = time.monotonic() - start
    await canceller
    assert elapsed < 20, f"取消应在数秒内生效，实际 {elapsed:.1f}s"


async def test_precheck_passes_on_clean_system():
    # 当前环境无 SITL 残留（14540 空闲）时通过；有残留则报错信息可读
    try:
        await wsl.precheck_sitl()
    except wsl.WslError as exc:
        assert "残留" in str(exc)


async def test_win_runner_echo():
    ctx = _Ctx()
    echo = ["bash", "-c", "echo hello-win"] if _LINUX_HOST else ["cmd", "/c", "echo hello-win"]
    rc = await win.run_command(ctx, echo, timeout_s=60)
    assert rc == 0
    assert any("hello-win" in l for l in ctx.lines)


async def test_wsl_process_tolerates_sync_line_sink():
    """409 修复轮回归:DroneSession 传同步 _log,WslProcess._pump 强 await 同步返回值
    =首行输出即 TypeError 泵死→exit_code 永 None→「裸链提前退出」快速失败失效
    (用户实锤:桥秒退仍干等 240s 才 409)。泵须兼容同步 sink 并正常落 exit_code。"""
    lines: list[str] = []
    proc = wsl.WslProcess("echo hello-sync-sink; exit 0", lines.append)
    await proc.start()
    assert await proc.wait() == 0
    assert any("hello-sync-sink" in l for l in lines)
    assert await proc.alive() is False


# ---- 工作协程被外部取消（编排器关停兜底）：子进程仍要被收掉 ----

_SLEEP_MARKER = "24680"  # 唯一标记：用来确认测试进程确实被收掉，也能按标记清理残留


async def _wsl_marker_process_count() -> int:
    _rc, out = await wsl._capture(f"pgrep -f 'sleep {_SLEEP_MARKER[:-1]}[0]' | wc -l", timeout=15)
    return int(out.strip() or 0)


async def _windows_command(script: str) -> str:
    proc = await asyncio.create_subprocess_exec(
        "powershell", "-NoProfile", "-Command", script,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
    )
    out, _ = await asyncio.wait_for(proc.communicate(), timeout=30)
    return out.decode("utf-8", "replace").strip()


async def _windows_marker_process_count() -> int:
    """命令行里带标记的 powershell 进程数。探针把标记拆开写，不会数到自己。"""
    marker = f"'*{_SLEEP_MARKER[:3]}' + '{_SLEEP_MARKER[3:]}*'"
    out = await _windows_command(
        "@(Get-CimInstance Win32_Process -Filter \"Name='powershell.exe'\" | "
        f"Where-Object {{ $_.CommandLine -like ({marker}) }}).Count")
    return int(out or 0)


async def _kill_windows_marker_processes() -> None:
    marker = f"'*{_SLEEP_MARKER[:3]}' + '{_SLEEP_MARKER[3:]}*'"
    await _windows_command(
        "Get-CimInstance Win32_Process -Filter \"Name='powershell.exe'\" | "
        f"Where-Object {{ $_.CommandLine -like ({marker}) }} | "
        "ForEach-Object { Stop-Process -Id $_.ProcessId -Force }")


async def _marker_process_count() -> int:
    """链路侧带标记的长睡进程数（Windows 查 powershell 命令行；Linux 宿主按命令行 pgrep）。"""
    return await (_wsl_marker_process_count() if _LINUX_HOST else _windows_marker_process_count())


async def _kill_marker_processes() -> None:
    if _LINUX_HOST:
        await wsl._capture(f"pkill -f 'sleep {_SLEEP_MARKER[:-1]}[0]'; true", timeout=15)
        return
    await _kill_windows_marker_processes()


async def test_external_cancel_still_terminates_wsl_process_group():
    """工作协程被外部取消时，循环里的三层终止走不到：取消分支必须收掉进程组，
    否则 WSL 里留下链路进程。"""
    ctx = _Ctx()
    try:
        run = asyncio.create_task(wsl.run_streaming(
            ctx, "bash", ["-c", f"'echo started; sleep {_SLEEP_MARKER}'"],
            precheck=False, check=False, timeout_s=120,
        ))

        async def started() -> bool:
            return any("started" in line for line in ctx.lines)

        await wait_until(started)
        run.cancel()
        with pytest.raises(asyncio.CancelledError):
            await run
        assert any("终止层1" in line for line in ctx.lines), ctx.lines
        assert await _wsl_marker_process_count() == 0
    finally:
        await wsl._capture(f"pkill -f 'sleep {_SLEEP_MARKER[:-1]}[0]'; true", timeout=15)


@pytest.mark.skipif(not _LINUX_HOST, reason="仅 Linux 宿主：Windows 上第三层是 wsl --terminate")
async def test_linux_layer3_sweep_clears_chain_like_processes():
    """Linux 宿主上没有 wsl --terminate 可用，第三层改为清掉链路同名进程。起一个假进程冒充
    mavsdk_io.py，验证名单里的括号写法确实匹配得到。链路在跑时跳过——不做误杀。"""
    try:
        await wsl.precheck_sitl()
    except wsl.WslError:
        pytest.skip("链路进程或 14540 端口在用，跳过清剿测试")
    fake = await asyncio.create_subprocess_exec(
        "bash", "-c", f"exec -a 'python3 mavsdk_io.py --s2r-{_SLEEP_MARKER}' sleep 60",
        stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
    lines: list[str] = []
    try:
        _rc, out = await wsl._capture(f"pgrep -f 'mavsdk_io.py --s2r-{_SLEEP_MARKER[:-1]}[0]' | wc -l", timeout=15)
        assert int(out.strip() or 0) >= 1
        await wsl._layer3(lines.append)
        assert any("终止层3" in line for line in lines), lines
        async with asyncio.timeout(10):
            assert await fake.wait() == -9
    finally:
        if fake.returncode is None:
            fake.kill()
            await fake.wait()


async def _assert_external_cancel_kills_windows_process_tree(monkeypatch, start_command) -> None:
    started = asyncio.Event()
    original_start = win.WinProcess.start

    async def start(self) -> None:
        await original_start(self)
        started.set()

    monkeypatch.setattr(win.WinProcess, "start", start)
    ctx = _Ctx()
    run = asyncio.create_task(start_command(ctx))
    try:
        await asyncio.wait_for(started.wait(), timeout=20)
        assert await _marker_process_count() >= 1
        run.cancel()
        with pytest.raises(asyncio.CancelledError):
            await run
        assert any(win.tree_kill_label() in line for line in ctx.lines), ctx.lines
        assert await _marker_process_count() == 0
    finally:
        await _kill_marker_processes()  # 断言失败时不把子进程留在开发机上


def _sleep_command() -> list[str]:
    """一条命令行里带标记的长睡进程：Windows 是 powershell，Linux 宿主是 bash 带一座孙进程。

    Linux 上故意让 sleep 成为 bash 的子进程（& wait）：只杀 bash 本身会留下孤儿 sleep，
    断言的 0 个因此能区分「杀整棵树」和「只杀直属进程」。"""
    if _LINUX_HOST:
        return ["bash", "-c", f"sleep {_SLEEP_MARKER} & wait"]
    return ["powershell", "-NoProfile", "-Command", f"Start-Sleep -Seconds {_SLEEP_MARKER}"]


async def test_external_cancel_still_kills_windows_process_tree(monkeypatch):
    await _assert_external_cancel_kills_windows_process_tree(
        monkeypatch, lambda ctx: win.run_command(ctx, _sleep_command(), timeout_s=120))


async def test_external_cancel_still_kills_stage_process_tree(monkeypatch):
    """scene_reconstruct 的阶段驱动与 run_command 同构，取消分支同样要终止进程树。"""
    from pathlib import Path

    from app.runners.scene_reconstruct import ReconConfig, StageRunner, _ThrottledSink

    def start_command(ctx):
        sink = _ThrottledSink(ctx, "stage", 0.0, 1.0)
        cfg = ReconConfig(dataset="d", mode="sfm", image_dir=Path("."), calibration_dir=None,
                          scan_eval_dir=None, workspace=Path("."))
        return StageRunner(ctx, cfg)._drive(_sleep_command(), sink, 120)

    await _assert_external_cancel_kills_windows_process_tree(monkeypatch, start_command)


async def test_trace_bridge_stops_tail_when_cancelled(monkeypatch):
    """实时 trace 桥被取消时也要停掉 WSL 里的 tail -F，否则进程留下。"""
    import app.runners.trace_bridge as trace_bridge

    stopped: list[bool] = []
    started = asyncio.Event()

    class FakeTail:
        def __init__(self, path, line_sink):
            pass

        async def start(self):
            started.set()

        async def stop(self, log):
            stopped.append(True)

    monkeypatch.setattr(wsl, "WslTail", FakeTail)
    bridge = asyncio.create_task(trace_bridge.run_wsl_tail_bridge(
        "task", "/tmp/trace.csv", lambda line: None, stop=asyncio.Event(), hub=None))
    await asyncio.wait_for(started.wait(), timeout=5)
    bridge.cancel()
    with pytest.raises(asyncio.CancelledError):
        await bridge
    assert stopped == [True]
