"""M4 网关任务 rollout 采集 runner（票88 刀4）：包装 code/m4/collect_ckpts.py。

前端「跑 8 ckpt 采集」→ kind=m4_collect 任务 → 逐 ckpt 走网关闭环（deploy→task→回流→落盘）
→ code/m4/rollouts/<run>/ckpt_*/ 可回放（/api/m4/rollouts 直接消费）。
资源令牌 gpu（与 m4 训练互斥——网关端口 8420 同一设备侧，避免并发踩踏）。
"""
import time
from pathlib import Path

from app.core import host
from app.core.config import get_settings
from app.runners.win import run_command
from app.services.orchestrator import RunnerContext

COLLECT_REL = Path("code") / "m4" / "collect_ckpts.py"
VENV_REL = Path("code") / ".venv"


async def run_m4_collect(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    run = str(ctx.params.get("run", "runs/m4_ppo_v1"))
    rt = float(ctx.params.get("rt_factor", 8.0))
    duration = float(ctx.params.get("duration_s", 20.0))
    if "gpu" not in ctx.resource_tokens:
        raise ValueError("m4_collect 需要 gpu 资源令牌（网关 8420 与训练互斥）")
    py = host.venv_python(root / VENV_REL)
    script = root / COLLECT_REL
    if not py.is_file():
        raise FileNotFoundError(f"训练 venv python 不存在: {py}")
    if not script.is_file():
        raise FileNotFoundError(f"采集脚本不存在: {script}")

    await ctx.log(f"8 ckpt 采集启动：run={run} rt_factor={rt} duration_s={duration}")
    started = time.time()
    argv = [str(py), str(script), "--run", run, "--rt", str(rt), "--duration", str(duration)]
    rc = await run_command(ctx, argv, timeout_s=1200)
    if rc != 0:
        raise RuntimeError(f"collect_ckpts.py 退出码 {rc}")
    await ctx.log(f"采集完成（{time.time() - started:.0f}s），rollouts 已落盘可回放", level="success")
