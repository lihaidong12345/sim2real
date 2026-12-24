"""M4F 故障注入闭环 runner（票据 23：统一走平台自持 m4f_ext 脚本，v1 脚本不再被平台调用）。

case 池 = gps/motor/battery(v1 基线等价) + mag/baro/rc_loss/battery_rtl(扩展) + all(7 连跑)。
票43 场景泛化：params.scene = 平台重建场景 → 世界换场景世界 + 出生=flight_plan 安全选址
（落地 0.2m）+ 航线换 plan 环航×2 圈（--plan 剖面缩放），注入/failsafe 机制不变；
证据按用例落 .scratch/evidence/m4f_scene_<case>/（走廊模式仍为 m4f_ext_<case>）。
trace.csv 注入期间持续写入（NTFS），尾随新写的 trace 发布遥测。资源令牌：gz-14540。
"""
import asyncio
import contextlib
import shlex
import time
from pathlib import Path

from app.core.config import get_settings, win_to_wsl_path
from app.runners import wsl
from app.runners.trace_chain import script_wsl_path
from app.runners.scene_support import stamp_evidence, validate_scene_dir
from app.runners.trace_bridge import parse_ned_line, run_live_trace_bridge
from app.services.orchestrator import RunnerContext

BASE_CASES = ("gps", "motor", "battery", "mag", "baro", "rc_loss", "battery_rtl")
CASES = (*BASE_CASES, "all")
M4F_EXT_SCRIPT_REL = "code/platform/backend/app/runners/assets/m4f_ext/run_m4f_ext.sh"
SCENE_EV_PREFIX = "m4f_scene"


async def run_m4f(ctx: RunnerContext) -> None:
    case = str(ctx.params.get("case", "all")).strip().lower()
    if case not in CASES:
        raise ValueError(f"case 须为 {'|'.join(CASES)}，收到 {case}")
    if "gz-14540" not in ctx.resource_tokens:
        raise ValueError("M4F 需要 gz-14540 资源令牌（SITL 实例互斥）")
    scene = str(ctx.params.get("scene", "")).strip()

    env = []
    # 票45:证据前缀每跑唯一(m4f_ext-<ts> / m4f_scene-<ts>),用例目录 <prefix>_<case> 不再跨跑覆盖
    ev_prefix = stamp_evidence(SCENE_EV_PREFIX if scene else "m4f_ext")
    if scene:
        s0 = get_settings()
        scene_dir = validate_scene_dir(scene, Path(s0.project_root_win))
        env = [
            f"M4F_SCENE={scene}",
            f"M4F_SCENE_SRC={win_to_wsl_path(str(scene_dir))}",
        ]
    env.insert(0, f"M4F_EV_PREFIX={ev_prefix}")

    script_cmd = f"{script_wsl_path(M4F_EXT_SCRIPT_REL)} {shlex.quote(case)}"
    script_cmd = f"env {' '.join(env)} {script_cmd}" if env else script_cmd
    n_cases = len(BASE_CASES) if case == "all" else 1
    timeout_s = 600 * n_cases + 900
    await ctx.log(
        f"M4F 故障注入启动：case={case}" + (f" × 场景 {scene}（plan 环航剖面）" if scene else "（走廊空世界）")
        + f"（看门狗 {timeout_s:.0f}s）")
    started = time.time()

    from app.main import app_state

    bridge_stop = asyncio.Event()
    ev_root = Path(get_settings().project_root_win) / ".scratch" / "evidence"

    async def bridge() -> None:
        # 注入飞行 trace 由 fly_fault_case_ext.py 直接写 NTFS：发现本轮新写的 <prefix>_*/trace.csv 尾随
        while not bridge_stop.is_set():
            candidates = [
                p
                for p in ev_root.glob(f"{ev_prefix}_*/trace.csv")
                if p.stat().st_mtime >= started - 5
            ]
            if candidates:
                trace = max(candidates, key=lambda p: p.stat().st_mtime)
                await run_live_trace_bridge(
                    ctx.task_id,
                    trace,
                    parse_ned_line,
                    since_epoch=started,
                    stop=bridge_stop,
                    hub=app_state.telemetry_hub,
                )
                return
            try:
                await asyncio.wait_for(bridge_stop.wait(), timeout=2.0)
                return
            except asyncio.TimeoutError:
                continue

    bridge_task = asyncio.create_task(bridge())
    try:
        await wsl.run_streaming(ctx, script_cmd, [], precheck=True, check=False, timeout_s=timeout_s)
    finally:
        bridge_stop.set()
        with contextlib.suppress(asyncio.CancelledError):
            await bridge_task

    await ctx.log("链路脚本正常结束，索引证据产物…")
    from app.runners.trace_bridge import index_dir_artifacts

    tags = [f"{ev_prefix}_{c}" for c in BASE_CASES] if case == "all" else [f"{ev_prefix}_{case}"]
    count = 0
    for tag in tags:
        count += await index_dir_artifacts(ctx, ev_root / tag, since_epoch=started - 10)
    await ctx.log(f"证据索引完成：{count} 个文件（{', '.join(tags)}）", level="success")
