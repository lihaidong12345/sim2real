"""票90 刀2:YOLO11-seg 缺陷分割微调 runner(本机 GPU,backend venv 自身跑 train_yolo.py)。

数据集 = 合成缺陷渲染(defect_render.py --dataset → make_yolo_dataset.py 转换,可复现);
曲线 = 训练脚本写 progress.csv(m4stats 曲线口径别名),仿真监控页零改动复用;
产物 = weights/best.pt 登记 task_artifacts。资源令牌:gpu(训练互斥)。取消 = 强杀进程树(win.py)。
"""
import asyncio
import sys
from pathlib import Path

from app.core.config import get_settings
from app.runners.win import run_command
from app.services.defects import defect_service
from app.services.orchestrator import RunnerContext

RUNS_REL = Path("code") / "yolo" / "runs"
TRAIN_SCRIPT_REL = Path("tools") / "defect_render" / "train_yolo.py"


async def run_yolo_finetune(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    if "gpu" not in ctx.resource_tokens:
        raise ValueError("YOLO 微调需要 gpu 资源令牌(训练互斥)")
    epochs = int(ctx.params.get("epochs", 40))
    if not 5 <= epochs <= 300:
        raise ValueError(f"epochs 须在 5-300,收到 {epochs}")
    dataset = str(ctx.params.get("dataset", "")).strip()
    if not dataset:
        raise ValueError("缺 dataset 参数(合成缺陷 YOLO 数据集目录,含 data.yaml)")
    data = Path(dataset)
    if not data.is_absolute():
        data = root / dataset
    if not (data / "data.yaml").is_file():
        raise ValueError(f"数据集无效:{data}(缺 data.yaml)——先跑 defect_render --dataset + make_yolo_dataset")
    run_dir = root / RUNS_REL / str(ctx.task_id)
    argv = [
        sys.executable,
        str(root / TRAIN_SCRIPT_REL),
        "--data", str(data),
        "--out", str(run_dir),
        "--epochs", str(epochs),
    ]
    await ctx.log(f"[yolo] 微调启动 epochs={epochs} data={data} run={run_dir}")
    tail = asyncio.create_task(_tail_progress(ctx, run_dir / "progress.csv", epochs))
    try:
        await run_command(ctx, argv, timeout_s=3600 * 6)
    finally:
        tail.cancel()
    best = run_dir / "weights" / "best.pt"
    if best.is_file():
        await ctx.artifact(str(best), best.stat().st_size, kind="weights")
    progress_csv = run_dir / "progress.csv"
    if progress_csv.is_file():
        await ctx.artifact(str(progress_csv), progress_csv.stat().st_size, kind="metrics")
    # 票92:训练完即以新权重刷新缺陷报告——此前报告只认「编辑器手点检出」的缓存,
    # 用户训完看不到报告(best.pt 按 run mtime 已是 _latest_weights,检测缓存按场景重建)。
    # 尽力而为:单场景失败只记日志,不影响任务本身 done。
    if best.is_file():
        await ctx.log("[yolo] 训练完成——以新权重刷新缺陷报告(defect_demo 场景)…")
        try:
            results = await asyncio.to_thread(defect_service.refresh_ready_scenes, root)
            for scene, r in results.items():
                if r["ok"]:
                    await ctx.log(f"[yolo] 缺陷报告已刷新:{scene} 模型={r['model']} totals={r['totals']}")
                else:
                    await ctx.log(f"[yolo] 缺陷报告刷新失败:{scene}:{r['reason']}")
        except Exception as exc:  # noqa: BLE001 — 报告刷新尽力而为,不拖垮已完成的训练任务
            await ctx.log(f"[yolo] 缺陷报告刷新失败:{exc}")


async def _tail_progress(ctx: RunnerContext, csv_path: Path, epochs: int) -> None:
    """周期读 progress.csv 最后一行 → task.progress + 每 5 epoch 指标日志(文件缺席时静默)。"""
    last = -1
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
            ep = int(float(rec.get("epoch", "-1")))
            mAP50 = float(rec.get("mean_progress", "0"))
            loss = float(rec.get("loss", "0"))
        except ValueError:
            continue
        if ep != last and ep >= 0:
            last = ep
            await ctx.progress(round(min(ep + 1, epochs) / epochs * 100, 1), stage="训练中")
            if (ep + 1) % 5 == 0:
                await ctx.log(f"[yolo] epoch {ep + 1}/{epochs} mAP50={mAP50:.3f} loss={loss:.3f}")
