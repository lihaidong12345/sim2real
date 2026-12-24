"""场景转换 runner：datasets/replica/<scene>/mesh.ply → 浏览器 glb（场景管理「一键转换」）。

复用 v1 `code/m3/process_mesh.py` 脚本入口（v1 一字不改，代码分离约束；其产物
visual.glb 与 v1 M3 导入同源）。输出两处：
  - assets/scenes/replica_<scene>/visual.glb（平台重建资产区）
  - frontend/public/assets/replica/<scene>.glb（前端场景预览直读，scene_registry 会发现）
无 GPU 依赖（open3d CPU），无需资源令牌；hotel_0 47MB ply 约 1-3 分钟。
"""
import asyncio
import shutil
import time
from pathlib import Path

from app.core import host
from app.core.config import get_settings
from app.runners.win import run_command
from app.services.frontend_assets import sync_public_to_dist
from app.services.orchestrator import RunnerContext

V1_VENV = Path("code") / ".venv"
V1_PROCESS_MESH = Path("code") / "m3" / "process_mesh.py"


async def run_scene_convert(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    scene = str(ctx.params.get("scene", "")).strip()
    if not scene or not scene.replace("_", "").isalnum():
        raise ValueError(f"scene 参数非法：{scene!r}（Replica 场景目录名，如 hotel_0）")
    ply = root / "datasets" / "replica" / scene / "mesh.ply"
    outdir = root / "assets" / "scenes" / f"replica_{scene}"
    if not ply.is_file():
        raise ValueError(f"源网格不存在：{ply}")
    v1_python = host.venv_python(root / V1_VENV)
    if not v1_python.is_file():
        raise ValueError(f"v1 venv python 不存在：{v1_python}（process_mesh 依赖 open3d）")

    outdir.mkdir(parents=True, exist_ok=True)
    argv = [
        str(v1_python),
        str(root / V1_PROCESS_MESH),
        str(ply),
        "--outdir",
        str(outdir),
    ]
    timeout_s = 1800
    await ctx.log(f"场景转换启动：{ply.name} → {outdir.name}/visual.glb（v1 process_mesh.py，v1 代码只读复用）")
    started = time.time()
    await ctx.progress(5.0, stage="网格处理")
    progress_task = asyncio.create_task(_fake_progress(ctx, started))
    try:
        rc = await run_command(ctx, argv, timeout_s=timeout_s)
    finally:
        progress_task.cancel()
    if rc != 0:
        raise RuntimeError(f"process_mesh.py 退出码 {rc}")

    glb_src = next(
        (p for p in (outdir / "visual.glb", outdir / "meshes" / "visual.glb") if p.is_file()),
        None,
    )
    if glb_src is None:
        raise RuntimeError(f"转换完成但未找到 visual.glb（查找 {outdir} 根与 meshes/ 子目录）")
    pub = root / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
    pub.mkdir(parents=True, exist_ok=True)
    glb_pub = pub / f"{scene}.glb"
    shutil.copyfile(glb_src, glb_pub)
    try:
        glb_dist = await asyncio.to_thread(sync_public_to_dist, root, glb_pub)
        dist_note = "dist 副本已同步" if glb_dist else "dist 未构建,跳过副本同步"
    except OSError as exc:  # 收尾辅助:同步失败不回滚已完成的转换
        dist_note = f"dist 副本同步失败:{exc}"
    await ctx.artifact(f"assets/scenes/{outdir.name}/visual.glb".replace("\\", "/"), glb_src.stat().st_size)
    await ctx.artifact(
        f"code/platform/frontend/public/assets/replica/{scene}.glb".replace("\\", "/"),
        glb_pub.stat().st_size,
    )
    # 刷新 scene_assets：新 glb 令 Replica <scene> 行转 ready
    from app.main import app_state
    from app.services.scene_registry import sync_scene_assets

    async with app_state.session_factory() as session:
        rows = await sync_scene_assets(session)
        hit = next((r for r in rows if r.name == f"Replica {scene}"), None)
        status = hit.status if hit else "?"
    dist_note = "dist 副本已同步" if glb_dist else "dist 未构建，跳过副本同步"
    await ctx.log(
        f"转换完成：前端资产 {glb_pub.name}（{glb_pub.stat().st_size // 1024 // 1024}MB，{dist_note}），场景状态 {status}",
        level="success",
    )


async def _fake_progress(ctx: RunnerContext, started: float) -> None:
    """process_mesh 无进度输出：按时间缓慢推进的假进度条（仅 UI 反馈，不承诺精度）。"""
    while True:
        await asyncio.sleep(5)
        elapsed = time.time() - started
        await ctx.progress(min(5.0 + elapsed / 30.0, 90.0), stage="网格处理")
