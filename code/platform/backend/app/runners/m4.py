"""M4 机器狗训练 runner：双 profile（票据 22）。

- default：包装 v1 `scripts/win/run_m4.ps1`（Windows 原生，v1 一字不改）——冒烟 → 训练 →
  通过率评估 → Mock 网关闭环 → 证据归档；尾随 code/m4/runs/m4_ppo_v1/progress.csv。
- velocity：平台自持训练包 `app/runners/assets/m4_platform/`（票据 22 拍板：三维指令 exp 跟踪
  奖励 + narrow 窄梁 + 低摩擦档，B2/Go2 双机器人）——train_velocity.py → eval_command_sweep.py →
  自持网关副本 gateway_velocity.py + 客户端闭环；策略注册进 policies 表。

资源令牌：gpu（训练互斥）。取消 = 强杀进程树（win.py）。

Linux 宿主上两个 profile 换成同参数名的 bash 包装脚本（app/runners/assets/ 下），步骤与
PowerShell 版逐一对应；中间同样留一层包装（uvicorn → bash → python）。
"""
import asyncio
import base64
import json
import time
from pathlib import Path

from app.core import runtime
from app.core.config import get_settings
from app.runners.win import run_command
from app.services.orchestrator import RunnerContext
from app.services.train_metrics import watch_train_metrics

SCRIPT_REL = Path("scripts") / "win" / "run_m4.ps1"
# Linux 宿主：v1 没有 run_m4.ps1 的 bash 版，用平台自持的对应脚本（v1 的 scripts/ 目录零改动）
LINUX_SCRIPT_REL = Path("code") / "platform" / "backend" / "app" / "runners" / "assets" / "m4_default.sh"
RUN_DIR_REL = Path("code") / "m4" / "runs" / "m4_ppo_v1"
# 平台自持训练包（票据 22）：脚本目录与运行产物目录
M4P_REL = Path("code") / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
M4P_RUNS_REL = M4P_REL / "runs"
# 吞吐（步/s）：v1 实测 3370（m4_dog_v1 train_meta）；velocity 实测 ~2900（票据 22 批1 smoke_vel_b2）
THROUGHPUT = {"default": 3370.0, "velocity": 2900.0}

_train_cfg_mod = None


def _train_cfg():
    """importlib 加载 m4_platform/train_cfg.py 做任务参数前置校验（票 111）。
    该模块纯 stdlib，miniconda 后端可加载；与训练侧共用同一权威解析，校验口径单一来源。"""
    global _train_cfg_mod
    if _train_cfg_mod is None:
        import importlib.util

        p = Path(get_settings().project_root_win) / M4P_REL / "train_cfg.py"
        spec = importlib.util.spec_from_file_location("m4p_train_cfg", p)
        assert spec and spec.loader, f"train_cfg.py 无法加载: {p}"
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        _train_cfg_mod = mod
    return _train_cfg_mod


async def run_m4(ctx: RunnerContext) -> None:
    profile = str(ctx.params.get("profile", "default"))
    if profile == "velocity":
        await _run_velocity(ctx)
    else:
        await _run_default(ctx)


def _wrapper_script(win_rel: Path, linux_rel: Path, root: Path) -> tuple[Path, list[str]]:
    """挑出当前宿主的包装脚本，并给出它的派生前缀。

    bash 版沿用 PowerShell 版的参数名，后面的 argv 两个平台共用。中间这层包装不能省：
    uvicorn 直接父进程下 multiprocessing spawn 会整树死锁（2026-09-12 排障实锤）。
    """
    if runtime.is_native_linux_host():
        script = root / linux_rel
        return script, ["bash", str(script)]
    script = root / win_rel
    return script, ["powershell", "-ExecutionPolicy", "Bypass", "-File", str(script)]


def _start_train_metrics(ctx: RunnerContext, csv_path: Path) -> tuple[asyncio.Event, asyncio.Task]:
    """票 113.1：训练遥测 1Hz 采样循环（TelemetryHub 进程内发布，不落 outbox）。

    与 _tail_progress 并行：后者 10s 供 task.progress；本循环 1Hz 供
    /ws/tasks/{id}/telemetry 的 kind=train_metrics 样本（reward/步频/跌倒计数/跟踪 RMS）。
    """
    from app.main import app_state

    hub = app_state.telemetry_hub
    stop = asyncio.Event()
    if hub is None:  # 防御：hub 随 lifespan 构造，runner 期恒在场；缺位=静默无流不拖垮训练
        return stop, asyncio.create_task(asyncio.sleep(0))
    task = asyncio.create_task(watch_train_metrics(str(ctx.task_id), csv_path, hub, stop))
    return stop, task


async def _run_default(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    steps = int(ctx.params.get("steps", 400_000))
    if not 50_000 <= steps <= 4_200_000:
        raise ValueError(f"训练步数须在 5 万-420 万，收到 {steps}")
    workers = int(ctx.params.get("workers", 8))
    if not 1 <= workers <= 16:
        raise ValueError(f"并行环境数须在 1-16，收到 {workers}")
    skip_train = bool(ctx.params.get("skip_train", False))
    evidence_name = str(ctx.params.get("evidence_name", "m4_dog_v1")).strip() or "m4_dog_v1"
    if "gpu" not in ctx.resource_tokens:
        raise ValueError("M4 训练需要 gpu 资源令牌（训练互斥）")

    script, prefix = _wrapper_script(SCRIPT_REL, LINUX_SCRIPT_REL, root)
    argv = [
        *prefix,
        "-Steps",
        str(steps),
        "-Workers",
        str(workers),
        "-EvidenceName",
        evidence_name,
    ]
    if skip_train:
        argv.append("-SkipTrain")

    timeout_s = 1800 + steps // 50  # 经验上界：4M 步 ≈ 数小时；400k ≈ 1-2h 内
    await ctx.log(
        f"M4 训练闭环启动（profile=default · v1 闭环）：steps={steps} workers={workers}"
        + ("（复用已训模型，跳过训练）" if skip_train else "")
        + f"（看门狗 {timeout_s:.0f}s）"
    )
    started = time.time()

    progress_task = asyncio.create_task(
        _tail_progress(ctx, root / RUN_DIR_REL / "progress.csv", steps, THROUGHPUT["default"]))
    # 票 113.1：训练遥测 1Hz 流（运行期才有；v1 旧 5 列 CSV → reward/步频/跌倒计数=None 如实降级）
    metrics_stop, metrics_task = _start_train_metrics(ctx, root / RUN_DIR_REL / "progress.csv")
    try:
        rc = await run_command(ctx, argv, timeout_s=timeout_s)
    finally:
        progress_task.cancel()
        metrics_stop.set()
        metrics_task.cancel()
    if rc != 0:
        raise RuntimeError(f"{script.name} 退出码 {rc}")

    await ctx.log("训练闭环完成，注册策略并索引证据…")
    await refresh_policies()
    await _index_evidence(ctx, root, evidence_name, started)


async def _run_velocity(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    robot = str(ctx.params.get("robot", "b2"))
    if robot not in ("b2", "go2"):
        raise ValueError(f"robot 须为 b2/go2，收到 {robot!r}")
    steps = int(ctx.params.get("steps", 600_000))
    if not 50_000 <= steps <= 4_200_000:
        raise ValueError(f"训练步数须在 5 万-420 万，收到 {steps}")
    workers = int(ctx.params.get("workers", 8))
    if not 1 <= workers <= 16:
        raise ValueError(f"并行环境数须在 1-16，收到 {workers}")
    skip_train = bool(ctx.params.get("skip_train", False))
    evidence_name = str(ctx.params.get("evidence_name", f"m4_vel_{robot}")).strip() or f"m4_vel_{robot}"
    if "gpu" not in ctx.resource_tokens:
        raise ValueError("M4 训练需要 gpu 资源令牌（训练互斥）")

    # 票 111：seed + 训练配置（feature_probs/reward/dr/learning_rate/net）前置校验 → base64 透传
    # （net = 策略隐层宽度，票 130 候选③；parse_cfg 未知键拒绝，此处白名单只做透传过滤）
    seed = ctx.params.get("seed", 0)
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ValueError(f"seed 须为整数，收到 {seed!r}")
    if not 0 <= seed <= 2_147_483_647:
        raise ValueError(f"seed 须在 0-2^31-1，收到 {seed}")
    cfg_raw = {k: ctx.params[k] for k in ("feature_probs", "reward", "dr", "learning_rate", "net")
               if ctx.params.get(k) is not None}
    try:
        cfg = _train_cfg().parse_cfg(cfg_raw)
    except (TypeError, ValueError) as e:
        raise ValueError(f"训练配置校验失败：{e}") from e

    run_dir = root / M4P_RUNS_REL / f"m4_vel_{robot}_v1"
    script, prefix = _wrapper_script(M4P_REL / "run_velocity.ps1", M4P_REL / "run_velocity.sh", root)
    if not script.is_file():
        raise FileNotFoundError(f"velocity 闭环脚本不存在: {script}")
    timeout_s = 1800 + steps // 50

    await ctx.log(
        f"M4 训练闭环启动（profile=velocity · 票据22 指令化）：robot={robot} steps={steps} workers={workers} seed={seed}"
        + ("（复用已训模型，跳过训练）" if skip_train else "")
        + (f" cfg={json.dumps(cfg, ensure_ascii=False)}" if cfg_raw else "")
        + f"（看门狗 {timeout_s:.0f}s）"
    )
    started = time.time()

    argv = [
        *prefix,
        "-Robot", robot, "-Steps", str(steps), "-Workers", str(workers),
        "-EvidenceName", evidence_name, "-Seed", str(seed),
    ]
    if cfg_raw:
        # base64 载荷：无空格无引号，避开 PS5.1 原生参数引号转义坑（JSON 直传实锤会碎）
        cfg_b64 = base64.b64encode(json.dumps(cfg, ensure_ascii=False).encode("utf-8")).decode("ascii")
        argv += ["-CfgB64", cfg_b64]
    if skip_train:
        argv.append("-SkipTrain")

    # 执行形态镜像 v1 default profile：uvicorn → powershell（run_velocity.ps1）→ python
    # （2026-09-12 排障：uvicorn 直接父进程下 multiprocessing spawn 全树死锁，回退 ps1 包装层；
    # Linux 宿主上中间这层是 bash，见 _wrapper_script）
    progress_task = asyncio.create_task(
        _tail_progress(ctx, run_dir / "progress.csv", steps, THROUGHPUT["velocity"]))
    # 票 113.1：训练遥测 1Hz 流（velocity 9 列 CSV → reward/步频/跌倒计数/跟踪 RMS 全可得）
    metrics_stop, metrics_task = _start_train_metrics(ctx, run_dir / "progress.csv")
    try:
        rc = await run_command(ctx, argv, timeout_s=timeout_s)
    finally:
        progress_task.cancel()
        metrics_stop.set()
        metrics_task.cancel()
    if rc != 0:
        raise RuntimeError(f"{script.name} 退出码 {rc}")

    await ctx.log("训练闭环完成，注册策略并索引证据…")
    await refresh_policies()
    await _index_evidence(ctx, root, evidence_name, started)


async def _index_evidence(ctx: RunnerContext, root: Path, evidence_name: str, started: float) -> None:
    from app.runners.trace_bridge import index_dir_artifacts

    ev = root / ".scratch" / "evidence" / evidence_name
    count = await index_dir_artifacts(ctx, ev, since_epoch=started - 10, limit=80)
    await ctx.log(f"证据索引完成：{count} 个文件（.scratch/evidence/{evidence_name}/）", level="success")


async def refresh_policies() -> None:
    """m4 成功后刷新 policies 表（runner 内独立会话）。"""
    from app.main import app_state

    assert app_state.session_factory is not None
    from app.services.catalog_seed import ensure_policies

    async with app_state.session_factory() as session:
        await ensure_policies(session)


async def _tail_progress(ctx: RunnerContext, csv_path: Path, steps: int, rate: float) -> None:
    """周期读 progress.csv 最后一行 → task.progress + 指标日志（文件缺席时静默）。"""
    last_ep = -1
    while True:
        await asyncio.sleep(10)
        try:
            lines = csv_path.read_text(encoding="utf-8", errors="replace").strip().splitlines()
        except OSError:
            continue
        if len(lines) < 2:
            continue
        header = lines[0].split(",")
        row = lines[-1].split(",")
        if len(row) != len(header):
            continue
        rec = dict(zip(header, row))
        try:
            ep = int(float(rec.get("episodes", "0")))
            t_s = float(rec.get("t_s", "0"))
            succ = float(rec.get("success_rate", "0"))
            fall = float(rec.get("fall_rate", "0"))
            prog = float(rec.get("mean_progress", "0"))
        except ValueError:
            continue
        if ep != last_ep:
            last_ep = ep
            expected_s = max(steps / rate, 1.0)
            frac = min(t_s / expected_s, 1.0)
            await ctx.progress(round(frac * 100, 1), stage="训练中")
            if ep % 10 == 0:
                await ctx.log(
                    f"[train] ep={ep} success={succ:.0%} fall={fall:.0%} progress={prog:.2f} t={t_s:.0f}s"
                )
