"""WSL trace 链路共享骨架（m2b/m3 同构流程：清零实时文件 → 尾随桥 → 跑脚本 → 索引证据）。

脚本路径统一由 settings 推导（project_root_wsl），不写死 /mnt/c（换机即断）。
"""
import asyncio
import contextlib
import shlex
import time
from pathlib import Path

from app.core.config import get_settings
from app.runners import wsl
from app.runners.trace_bridge import index_dir_artifacts, run_wsl_tail_bridge, wsl_home_path
from app.services.orchestrator import RunnerContext


def script_wsl_path(script_rel: str) -> str:
    return f"{get_settings().project_root_wsl}/{script_rel}"


async def run_wsl_trace_chain(
    ctx: RunnerContext,
    *,
    script_rel: str,
    env_assignments: list[str],
    script_args: list[str],
    live_trace: str,
    parse_line,
    evidence_subdir: str,
    timeout_s: float,
    log_head: str,
    pos_offset: tuple[float, float, float] | None = None,
    spawn_enu: tuple[float, float, float] | None = None,
    on_world_pos=None,
) -> None:
    s = get_settings()
    script_cmd = f"env {' '.join(env_assignments)} {script_wsl_path(script_rel)}" if env_assignments else script_wsl_path(script_rel)
    if script_args:
        script_cmd += " " + " ".join(shlex.quote(a) for a in script_args)

    await wsl.truncate_remote(wsl_home_path(live_trace))
    await ctx.log(log_head)
    started = time.time()

    from app.main import app_state

    bridge_stop = asyncio.Event()

    async def bridge() -> None:
        await run_wsl_tail_bridge(
            ctx.task_id,
            wsl_home_path(live_trace),
            parse_line,
            stop=bridge_stop,
            hub=app_state.telemetry_hub,
            pos_offset=pos_offset,
            spawn_enu=spawn_enu,
            on_world_pos=on_world_pos,
        )

    bridge_task = asyncio.create_task(bridge())
    failed = False
    try:
        await wsl.run_streaming(ctx, script_cmd, [], precheck=True, check=False, timeout_s=timeout_s)
    except Exception:
        failed = True
        raise
    finally:
        bridge_stop.set()
        with contextlib.suppress(asyncio.CancelledError):
            await bridge_task
        if failed:
            # 票60:failsafe 中止(exit 42)等失败路径,脚本已回拷证据——照常索引,
            # 否则 failed 任务在监控回放 404(冻结 trace 看不到)。索引失败不吞原异常。
            try:
                ev = Path(s.project_root_win) / ".scratch" / "evidence" / evidence_subdir
                await index_dir_artifacts(ctx, ev, since_epoch=started - 10)
            except Exception as exc:  # noqa: BLE001
                await ctx.log(f"失败路径证据索引异常: {exc}", level="warning")

    await ctx.log("链路脚本正常结束，索引证据产物…")
    ev = Path(s.project_root_win) / ".scratch" / "evidence" / evidence_subdir
    count = await index_dir_artifacts(ctx, ev, since_epoch=started - 10)
    await ctx.log(f"证据索引完成：{count} 个文件（.scratch/evidence/{evidence_subdir}/）", level="success")
