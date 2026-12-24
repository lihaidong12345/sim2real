"""scene_import runner(票据 21;票据 24 扩展 replica 直连模式):网格来源 → 平台场景资产 + 自动入库。

两种输入源:
  - 默认 workspace:assets/reconstruct/<workspace>/(票据 20 scene_reconstruct 产物,COLMAP 重建)
  - source=replica:datasets/replica/<scene>/mesh.ply 直连(Replica 顶点色网格,票据 24;
    减面 → 全网格 CoACD 凸包 → Gazebo model/world,替换 v1 C16 盒包络)

输出 assets/scenes/<scene_name>/(带色 glb / Gazebo model+world / flight_plan)+ 前端 public
glb 副本,完成调 sync_scene_assets 入库 → 场景库 ready、3D 预览可点。
轻任务:无资源令牌(CPU,后端 venv numpy/scipy/trimesh/coacd,cKDTree 上色秒级;replica 模式
CoACD 分钟级)。构建逻辑在 scripts/scene_import_build.py(纯函数可单测),本 runner 负责参数校验/
进度/产物登记/注册同步。
"""
import asyncio
import json
import re
import shutil
from dataclasses import dataclass
from pathlib import Path

from app.core.config import get_settings
from app.services.frontend_assets import sync_public_to_dist
from app.services.orchestrator import RunnerContext

WORKSPACE_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")
REPLICA_SCENE_RE = re.compile(r"^[a-z0-9_]+$")

# 票45 环型标签(日志用):envelope 包络内环 / rooftop 屋顶上方环 / orbit 大环绕行兜底 / indoor 室内包络环
RING_KIND_LABELS = {
    "exterior": "封闭体外包络环",
    "envelope": "包络内环",
    "rooftop": "屋顶环",
    "orbit": "大环绕行",
    "indoor": "室内包络环",
}


@dataclass
class ImportConfig:
    workspace_name: str
    workspace: Path
    scene_name: str
    scene_dir: Path
    dataset: str
    recon_task: str
    source: str = "workspace"  # workspace | replica | mesh(票115:回流裸网格全链)
    mesh_ply: Path | None = None  # replica/mesh 模式输入(mesh 模式接受 glb/gltf/obj/ply/stl)
    decimate_faces: int = 150_000
    coacd_threshold: float = 0.05
    visual_mesh: Path | None = None  # 票44:纹理网格(workspace 相对路径),覆盖顶点色 glb


def _parse_visual_mesh(params: dict, workspace: Path) -> Path | None:
    """票44 visual_mesh:纹理网格路径(workspace 相对或绝对),存在性校验。"""
    raw = str(params.get("visual_mesh", "")).strip()
    if not raw:
        return None
    p = Path(raw)
    if not p.is_absolute():
        p = workspace / p
    if not p.is_file():
        raise ValueError(f"visual_mesh 纹理网格不存在:{p}(workspace 相对路径,如 dense/visual_textured.glb)")
    return p


def validate_params(params: dict, root: Path) -> ImportConfig:
    """纯参数校验(单测直测):输入源/工作区名/产物存在性/场景名。"""
    source = str(params.get("source", "workspace")).strip().lower() or "workspace"

    if source == "mesh":
        # 票115:回流裸网格(glb/gltf/obj/ply/stl)全链——scene_convert 产物/外部上传共用入口
        mesh_raw = str(params.get("mesh_path", "")).strip()
        if not mesh_raw:
            raise ValueError("mesh 模式缺 mesh_path 参数(项目根相对或绝对路径)")
        mesh_path = Path(mesh_raw)
        if not mesh_path.is_absolute():
            mesh_path = root / mesh_path
        if not mesh_path.is_file():
            raise ValueError(f"网格文件缺失:{mesh_path}")
        if mesh_path.suffix.lower() not in (".glb", ".gltf", ".obj", ".ply", ".stl"):
            raise ValueError(f"网格格式不支持:{mesh_path.suffix}(glb/gltf/obj/ply/stl)")
        scene_name = str(params.get("scene_name", "")).strip()
        if not scene_name:
            stem = re.sub(r"[^a-z0-9_-]", "_", mesh_path.stem.lower()).strip("_-")
            stem = re.sub(r"_+", "_", stem) or "imported"
            scene_name = stem if re.match(r"^[a-z]", stem) else f"mesh_{stem}"
        if not re.match(r"^[a-z][a-z0-9_-]*$", scene_name):
            raise ValueError(f"scene_name 非法:{scene_name!r}(小写字母开头,仅小写字母/数字/下划线/连字符)")
        decimate_faces = int(params.get("decimate_faces", 150_000))
        if not 50_000 <= decimate_faces <= 500_000:
            raise ValueError(f"decimate_faces 须在 50000-500000,收到 {decimate_faces}")
        coacd_threshold = float(params.get("coacd_threshold", 0.05))
        if not 0.01 <= coacd_threshold <= 0.5:
            raise ValueError(f"coacd_threshold 须在 0.01-0.5,收到 {coacd_threshold}")
        return ImportConfig(
            workspace_name=f"mesh-{scene_name}",
            workspace=mesh_path.parent,
            scene_name=scene_name,
            scene_dir=root / "assets" / "scenes" / scene_name,
            dataset="backflow",
            recon_task="mesh_direct",
            source="mesh",
            mesh_ply=mesh_path,
            decimate_faces=decimate_faces,
            coacd_threshold=coacd_threshold,
        )

    if source == "replica":
        replica_scene = str(params.get("replica_scene", "")).strip()
        if not replica_scene or not REPLICA_SCENE_RE.match(replica_scene):
            raise ValueError(
                f"replica_scene 参数非法:{replica_scene!r}(datasets/replica/ 下场景目录名,如 office_0)")
        mesh_ply = root / "datasets" / "replica" / replica_scene / "mesh.ply"
        if not mesh_ply.is_file():
            raise ValueError(f"Replica 网格缺失:{mesh_ply}(datasets/replica/<scene>/mesh.ply)")
        scene_name = str(params.get("scene_name", "")).strip() or f"replica_{replica_scene}"
        if not re.match(r"^[a-z][a-z0-9_-]*$", scene_name):
            raise ValueError(f"scene_name 非法:{scene_name!r}(小写字母开头,仅小写字母/数字/下划线/连字符)")
        decimate_faces = int(params.get("decimate_faces", 150_000))
        if not 50_000 <= decimate_faces <= 500_000:
            raise ValueError(f"decimate_faces 须在 50000-500000,收到 {decimate_faces}")
        coacd_threshold = float(params.get("coacd_threshold", 0.05))
        if not 0.01 <= coacd_threshold <= 0.5:
            raise ValueError(f"coacd_threshold 须在 0.01-0.5,收到 {coacd_threshold}")
        return ImportConfig(
            workspace_name=f"replica-{replica_scene}",
            workspace=mesh_ply.parent,
            scene_name=scene_name,
            scene_dir=root / "assets" / "scenes" / scene_name,
            dataset=f"replica/{replica_scene}",
            recon_task="direct",
            source="replica",
            mesh_ply=mesh_ply,
            decimate_faces=decimate_faces,
            coacd_threshold=coacd_threshold,
        )

    if source != "workspace":
        raise ValueError(f"source 参数非法:{source!r}(workspace / replica)")

    workspace_name = str(params.get("workspace", "")).strip()
    if not workspace_name or not WORKSPACE_RE.match(workspace_name):
        raise ValueError(f"workspace 参数非法:{workspace_name!r}(assets/reconstruct/ 下工作区名,如 courtyard-b5a385e3)")
    workspace = root / "assets" / "reconstruct" / workspace_name
    simplified = workspace / "dense" / "meshed-poisson-simplified.ply"
    if not simplified.is_file():
        raise ValueError(f"重建产物缺失:{simplified}(workspace 取 scene_reconstruct 任务的 assets/reconstruct 工作区)")
    if not (workspace / "dense" / "collision").is_dir():
        raise ValueError(f"CoACD 碰撞 chunk 目录缺失:{workspace / 'dense' / 'collision'}")

    scene_name = str(params.get("scene_name", "")).strip()
    if not scene_name:
        scene_name = workspace_name.split("-")[0].replace(".", "_") + "_recon"
    if not re.match(r"^[a-z][a-z0-9_-]*$", scene_name):
        raise ValueError(f"scene_name 非法:{scene_name!r}(小写字母开头,仅小写字母/数字/下划线/连字符)")

    report_path = workspace / "report.json"
    dataset, recon_task = workspace_name.split("-")[0], workspace_name
    if report_path.is_file():
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
            dataset = str(report.get("dataset") or dataset)
            recon_task = str(report.get("_task_id") or workspace_name)
        except json.JSONDecodeError:
            pass

    return ImportConfig(
        workspace_name=workspace_name,
        workspace=workspace,
        scene_name=scene_name,
        scene_dir=root / "assets" / "scenes" / scene_name,
        dataset=dataset,
        recon_task=recon_task,
        visual_mesh=_parse_visual_mesh(params, workspace),
    )


async def run_scene_import(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    cfg = validate_params(dict(ctx.params), root)

    await ctx.log(f"场景入库启动:{cfg.workspace_name} → assets/scenes/{cfg.scene_name}(轻任务,无资源令牌)")
    if cfg.scene_dir.exists():
        await ctx.log(f"目标目录已存在,重建覆盖:{cfg.scene_dir}", level="warning")
        shutil.rmtree(cfg.scene_dir)

    from scripts import scene_import_build as build

    steps: list[str] = []

    def _progress(stage: str, note: str) -> None:
        steps.append(f"[{stage}] {note}")  # 线程内只收集,完成后统一落日志(诚实粗粒度)

    if cfg.source in ("replica", "mesh"):
        def _build() -> dict:
            kwargs = {}
            if cfg.source == "mesh":
                # 票115:回流网格的来源标注覆盖 Replica 专属文案(血缘/meta 可辨)
                kwargs = {
                    "dataset_label": "backflow",
                    "source_kind": "backflow_mesh",
                    "source_blurb": f"数据回流网格全链入库（票 115）。数据源 {cfg.mesh_ply.name}（减面/CoACD/结构壳/航线）。",
                }
            return build.build_scene_replica(
                cfg.mesh_ply, cfg.scene_dir, cfg.scene_name,
                decimate_faces=cfg.decimate_faces,
                coacd_threshold=cfg.coacd_threshold,
                progress=_progress,
                **kwargs,
            )
    else:
        def _build() -> dict:
            return build.build_scene(cfg.workspace, cfg.scene_dir, cfg.scene_name, cfg.dataset, cfg.recon_task,
                                     visual_mesh=cfg.visual_mesh)

    # 构建整体一次 to_thread(同步 trimesh/cKDTree/coacd,秒-分钟级);进度为诚实粗粒度
    await ctx.progress(5.0, stage="build")
    report = await asyncio.to_thread(_build)
    await ctx.progress(85.0, stage="build")
    for line in steps:
        await ctx.log(line)

    meta = report["meta"]
    kind_label = RING_KIND_LABELS.get(meta["flight"].get("ring_kind", ""), "?")
    await ctx.log(
        f"构建完成:{meta['mesh_faces']} 面 / {meta['collision_chunks']} 碰撞 chunk / "
        f"环[{kind_label}] r={meta['flight']['ring_radius_m']}m z={meta['flight']['ring_height_m']}m "
        f"(净空 {meta['flight']['min_ring_clearance_m']}m)", level="success"
    )

    # 前端 public 副本(3D 预览直读,scene_convert 同款通道)
    pub = root / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
    pub.mkdir(parents=True, exist_ok=True)
    glb_src = cfg.scene_dir / "visual.glb"
    glb_pub = pub / f"{cfg.scene_name}.glb"
    shutil.copyfile(glb_src, glb_pub)

    def rel(p: Path) -> str:
        return str(p.resolve().relative_to(root)).replace("\\", "/")

    # 后端 /assets 挂 frontend/dist(票38):运行期只写 public 会 404,这里增量补 dist 副本
    try:
        glb_dist = await asyncio.to_thread(sync_public_to_dist, root, glb_pub)
        dist_note = (
            f"前端 dist 副本已同步:{rel(glb_dist)}" if glb_dist
            else "前端 dist 未构建,跳过副本同步(后端 :8421 预览需先 npm run build)"
        )
        dist_level = "info" if glb_dist else "warning"
    except OSError as exc:  # 收尾辅助:文件锁/权限失败不拖垮已完成的入库
        dist_note, dist_level = f"前端 dist 副本同步失败:{exc}", "warning"
    await ctx.log(dist_note, level=dist_level)

    await ctx.artifact(rel(glb_src), glb_src.stat().st_size)
    await ctx.artifact(rel(glb_pub), glb_pub.stat().st_size)
    for name in ("model/model.sdf", "model/model.config", "flight_plan.json", "meta.json"):
        p = cfg.scene_dir / name
        if p.is_file():
            await ctx.artifact(rel(p), p.stat().st_size)
    if cfg.source in ("replica", "mesh"):
        coacd_report = cfg.scene_dir / "model" / "meshes" / "collision" / "coacd_report.json"
        if coacd_report.is_file():
            await ctx.artifact(rel(coacd_report), coacd_report.stat().st_size)
    world = cfg.scene_dir / "worlds" / f"{cfg.scene_name}.sdf"
    await ctx.artifact(rel(world), world.stat().st_size)

    from app.main import app_state
    from app.services.scene_registry import sync_scene_assets

    await ctx.progress(95.0, stage="register")
    async with app_state.session_factory() as session:
        rows = await sync_scene_assets(session)
        hit = next((r for r in rows if r.name == cfg.scene_name), None)
        status = hit.status if hit else "?"
    await ctx.progress(100.0, stage="done")
    await ctx.log(
        f"场景入库完成:{cfg.scene_name}(状态 {status});前端预览 /assets/replica/{cfg.scene_name}.glb;"
        f"飞行验收 = M3 任务 scene={cfg.scene_name}", level="success"
    )
