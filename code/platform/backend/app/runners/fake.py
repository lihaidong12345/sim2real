"""假任务 runner（M0′ 冒烟验收用）：分阶段日志 + 进度推进，支持 fail/时长参数。

真实链路 runner（wsl/win/网关代理）M1′ 落位，见票据 08 Answer。
"""
from app.services.orchestrator import RunnerContext, TaskCancelledError


async def run_fake_task(ctx: RunnerContext) -> None:
    steps = int(ctx.params.get("steps", 6))
    step_seconds = float(ctx.params.get("step_seconds", 1.2))
    should_fail = bool(ctx.params.get("fail", False))

    await ctx.log(f"假任务启动：steps={steps}, step_seconds={step_seconds}s")
    for i in range(1, steps + 1):
        await ctx.log(f"阶段 {i}/{steps}：模拟工作负荷中…")
        if i == 1:
            await ctx.log("提示：本任务为 M0′ 冒烟假任务，不驱动任何真实链路", level="warning")
        await ctx.sleep(step_seconds)
        if ctx.cancelled:
            raise TaskCancelledError
        await ctx.progress(round(i / steps * 100, 1), stage=f"阶段 {i}/{steps}")

    if should_fail:
        await ctx.log("参数指定 fail=true，模拟执行失败", level="error")
        raise RuntimeError("假任务按参数要求失败（fail=true）")

    await ctx.log("假任务完成", level="success")
