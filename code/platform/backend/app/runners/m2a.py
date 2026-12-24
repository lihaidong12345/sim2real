"""M2a 无人机闭环链路 runner。

走廊模式（缺省，v1 一字不改）：包装 v1 `scripts/linux/run_m2a.sh`——N 轮「航点优化 →
Gazebo+PX4 SITL 下发执行 → ulog/轨迹回流 → 指标 → 参数修正」，证据目录沿用 v1 约定
`.scratch/evidence/m2a_loop/`，平台只做索引不搬移（票据 08）。

场景模式（票43，params.scene=平台重建场景）：包装平台自持 `m2a_scene_flight.sh`
（M3 m3_scene_flight.sh 同模式）——flight_plan 环航点策略档位搜索（baseline/fast/slow），
执行/指标复用 v1 run_mission.py+metrics.py（LLA mission 与世界系覆盖，场景无关），
证据 → `.scratch/evidence/m2a_scene/`（trace 直写 NTFS，遥测桥同源尾随）。

资源令牌：gz-14540（SITL 互斥，风险预案 1/7）。运行期间尾随 `*_trace.csv`
（票据 07 遥测桥 tail 主通道）：解析→GPS→ENU→进程内 Hub。
"""
import asyncio
import contextlib
import time
from pathlib import Path

from app.core.config import get_settings
from app.runners import wsl
from app.runners.scene_support import stamp_evidence, validate_scene_dir
from app.services.orchestrator import RunnerContext
from app.services.telemetry_bridge import EnuProjector, parse_trace_line, tail_file

EVIDENCE_SUBDIR = "m2a_loop"
SCENE_EVIDENCE_SUBDIR = "m2a_scene"
SCENE_SCRIPT_REL = "code/platform/backend/app/runners/assets/m2a_scene_flight.sh"
MAX_ARTIFACTS = 50


async def run_m2a(ctx: RunnerContext) -> None:
    s = get_settings()
    n = int(ctx.params.get("iterations", 1))
    if not 1 <= n <= 5:
        raise ValueError(f"迭代轮数须在 1-5，收到 {n}")
    if "gz-14540" not in ctx.resource_tokens:
        raise ValueError("M2a 需要 gz-14540 资源令牌（SITL 实例互斥）")
    scene = str(ctx.params.get("scene", "")).strip()

    # 遥测桥：尾随 trace（票据 07 主通道），与链路脚本并行。
    # 证据目录：走廊= v1 约定 m2a_loop（v1 脚本写死,只读不动）；场景= 基名+时间戳每跑唯一（票45）
    from app.main import app_state

    bridge_stop = asyncio.Event()
    ev_name = stamp_evidence(SCENE_EVIDENCE_SUBDIR) if scene else EVIDENCE_SUBDIR
    ev_dir = Path(s.project_root_win) / ".scratch" / "evidence" / ev_name

    async def bridge() -> None:
        await run_trace_bridge(
            ctx.task_id, ev_dir, since_epoch=started - 5, stop=bridge_stop,
            hub=app_state.telemetry_hub,
        )

    started = time.time()
    bridge_task = asyncio.create_task(bridge())
    try:
        if not scene:
            script = f"{s.project_root_wsl}/scripts/linux/run_m2a.sh"
            timeout_s = 600 * n + 600  # 每轮 mission timeout 600s + 起动/指标/修正开销
            await ctx.log(f"M2a 闭环启动：{n} 轮（看门狗上限 {timeout_s:.0f}s）")
            await wsl.run_streaming(ctx, script, [str(n)], precheck=True, timeout_s=timeout_s)
        else:
            from app.core.config import win_to_wsl_path

            scene_dir = validate_scene_dir(scene, Path(s.project_root_win))
            timeout_s = 700 * n + 900  # 每轮 mission timeout 300s + gz/px4 起动 + 指标/修正
            await ctx.log(
                f"M2a 场景闭环启动：scene={scene}，{n} 轮环航策略档位搜索"
                f"（看门狗上限 {timeout_s:.0f}s）")
            script_cmd = (
                f"env M2A_EV_NAME={ev_name} M2A_SCENE={scene} "
                f"M2A_SCENE_SRC={win_to_wsl_path(str(scene_dir))} "
                f"{s.project_root_wsl}/{SCENE_SCRIPT_REL} {n}")
            # check=False:script_cmd 是 env 复合命令,存在性检查只对纯脚本路径有意义
            # (票56 实锤:check=True 把整串当路径,场景分支必 422 级失败——票43 直跑未踩到)
            await wsl.run_streaming(ctx, script_cmd, [], precheck=True, check=False,
                                    timeout_s=timeout_s)
    finally:
        bridge_stop.set()
        with contextlib.suppress(asyncio.CancelledError):
            await bridge_task

    await ctx.log("链路脚本正常结束，索引证据产物…")
    count = await index_artifacts(ctx, ev_dir, since_epoch=started - 10)
    await ctx.log(
        f"证据索引完成：{count} 个文件（{ev_dir.relative_to(Path(s.project_root_win))}/，平台索引不搬移）",
        level="success",
    )


async def run_trace_bridge(
    task_id, ev_dir: Path, *, since_epoch: float, stop: asyncio.Event, hub
) -> None:
    """发现本次运行新写的 *_trace.csv 并尾随发布遥测（10-50Hz 源频，推最新节流）。"""
    trace: Path | None = None
    while not stop.is_set() and trace is None:
        if ev_dir.is_dir():
            candidates = [p for p in ev_dir.glob("*_trace.csv") if p.stat().st_mtime >= since_epoch]
            if candidates:
                trace = max(candidates, key=lambda p: p.stat().st_mtime)
                break
        try:
            await asyncio.wait_for(stop.wait(), timeout=1.0)
        except asyncio.TimeoutError:
            pass
    if trace is None:
        return

    projector: EnuProjector | None = None

    async def on_line(line: str) -> None:
        nonlocal projector
        parsed = parse_trace_line(line)
        if parsed is None:
            return
        if projector is None:
            projector = EnuProjector(parsed["lat"], parsed["lon"], parsed["alt"])
        pos = projector.project(parsed["lat"], parsed["lon"], parsed["alt"])
        hub.publish(
            str(task_id),
            {
                "t": parsed["t"],
                "kind": "drone",
                "pos": pos,
                "phase": parsed["phase"],
                "raw": {"lat": parsed["lat"], "lon": parsed["lon"], "alt": parsed["alt"]},
            },
        )

    await tail_file(trace, on_line, stop)


async def index_artifacts(ctx: RunnerContext, ev_dir: Path, *, since_epoch: float) -> int:
    """把本次运行新写/改写的证据文件登记进 task_artifacts（mtime 过滤，平台不搬移）。"""
    if not ev_dir.is_dir():
        await ctx.log(f"未找到证据目录：{ev_dir}", level="warning")
        return 0
    root = Path(get_settings().project_root_win)
    rel_dir = ev_dir.relative_to(root)
    fresh = sorted(
        (p for p in ev_dir.iterdir() if p.is_file() and p.stat().st_mtime >= since_epoch),
        key=lambda p: p.stat().st_mtime,
    )
    for p in fresh[:MAX_ARTIFACTS]:
        await ctx.artifact(str(rel_dir / p.name).replace("\\", "/"), p.stat().st_size)
    if len(fresh) > MAX_ARTIFACTS:
        await ctx.log(f"产物超过 {MAX_ARTIFACTS} 个，仅索引最早 {MAX_ARTIFACTS} 个", level="warning")
    return len(fresh)
