"""场景资产注册：datasets 只读扫描 + assets/scenes 平台资产 + 程序化内置 → scene_assets 表同步。

三入口（票据 08 拍板）：本地注册（datasets 只读引用）/ 程序化（内置电力走廊）/ 已重建资产
（assets/scenes 与 frontend public glb）。COLMAP 重建管线 P1，Raw 数据集登记 status=raw。
同步幂等：按 name upsert；被平台重建条目取代的 local Replica 副本迁出保留字段后清理（票据 29）。
"""
from pathlib import Path

from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.core.config import get_settings
from app.models import SceneAsset

# 前端渲染器类型：corridor=程序化电力走廊（three scenes/platform.ts）
# replica=glb 实景（three scenes/replica.ts，按包围盒自适应）；external=原始数据集未重建
PROCEDURAL_CORRIDOR = "电力走廊（程序化）"


def project_root() -> Path:
    return Path(get_settings().project_root_win)


def _replica_glb(scene: str) -> str | None:
    """前端可直接加载的 glb（public/assets/replica/）；无则 None（待 scene_convert 转换）。

    票据 32：旧版 visual.glb 已删（被 replica_office_0 等平台重建产物取代）。
    """
    pub = project_root() / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
    cand = f"{scene}.glb"
    if (pub / cand).is_file():
        return f"/assets/replica/{cand}"
    return None


def _reconstructed_scene_names() -> set[str]:
    """assets/scenes/ 下平台重建产物的目录名（票据 29：local Replica 引用被其取代）。"""
    base = project_root() / "assets" / "scenes"
    if not base.is_dir():
        return set()
    return {p.name for p in base.iterdir() if p.is_dir()}


def _is_superseded(scene_base: str, recon_names: set[str]) -> bool:
    """datasets/replica/<base> 是否已有同内容的平台重建条目（replica_<base> 等）。"""
    return any(n == scene_base or n.endswith(f"_{scene_base}") for n in recon_names)


def scan_replica_datasets() -> list[dict]:
    """datasets/replica/<scene>/mesh.ply → 注册条目（只读引用，不搬移）。

    票据 29：同名内容的平台重建条目（assets/scenes/）已存在时不再注册 local 副本，
    场景库只保留一份；仍在库中的旧 local 行由 sync_scene_assets 迁移保留字段后清理。
    """
    out: list[dict] = []
    replica = project_root() / "datasets" / "replica"
    if not replica.is_dir():
        return out
    recon_names = _reconstructed_scene_names()
    for scene_dir in sorted(p for p in replica.iterdir() if p.is_dir()):
        if _is_superseded(scene_dir.name, recon_names):
            continue
        ply = scene_dir / "mesh.ply"
        if not ply.is_file():
            continue
        glb = _replica_glb(scene_dir.name)
        out.append(
            {
                "name": f"Replica {scene_dir.name}",
                "source": "local",
                "path": f"datasets/replica/{scene_dir.name}",
                "status": "ready" if glb else "raw",
                "meta": {
                    "renderer": "replica" if glb else "external",
                    "glb": glb,
                    "mesh_ply": str(ply),
                    "mesh_bytes": ply.stat().st_size,
                    "category": "indoor",
                },
            }
        )
    return out


def scan_raw_datasets() -> list[dict]:
    """Real2Sim 原始数据集（ETH3D/BlendedMVS/south-building）：登记不重建（P1 管线）。"""
    out: list[dict] = []
    ds = project_root() / "datasets"
    labels = {
        "courtyard_dslr_undistorted.7z": "ETH3D courtyard（多视影像，含标定）",
        "multi_view_training_dslr_scan_eval.7z": "ETH3D multi-view（含激光真值定尺度）",
        "south-building.zip": "COLMAP south-building 示例",
        "blendedmvs": "BlendedMVS 数据集",
        # 已解压目录（票据 20 解压校验后）——scene_reconstruct 的 dataset 参数取目录名
        "courtyard": ("ETH3D courtyard 已解压（38 图+已知位姿标定）", "reconstruction_input"),
        "south-building": ("COLMAP south-building 已解压（128 图）", "reconstruction_input"),
        "courtyard_scan_eval": ("ETH3D courtyard 激光真值（对标用）", "reconstruction_gt"),
    }
    for name, label in labels.items():
        p = ds / name
        if not p.exists():
            continue
        size = sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) if p.is_dir() else p.stat().st_size
        category = "reconstruction_input"
        if isinstance(label, tuple):
            label, category = label
        out.append(
            {
                "name": label,
                "source": "local",
                "path": f"datasets/{name}",
                "status": "raw",
                "meta": {"renderer": "external", "bytes": size, "category": category},
            }
        )
    return out


def _splat_only_ready(scene_dir: Path) -> bool:
    """票51 纯 splat 场景准入:无 glb,但 meta.json 声明 splat 且 public ksplat 副本可达。

    无 public 副本不注册(直引 assets/scenes 会 404 成死场景,与 splat 注入口径一致)。
    """
    sidecar = scene_dir / "meta.json"
    if not sidecar.is_file():
        return False
    try:
        import json

        extra = json.loads(sidecar.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        return False
    if not isinstance(extra.get("splat"), dict):
        return False
    ksplat_pub = project_root() / "code" / "platform" / "frontend" / "public" / "assets" / "replica" / f"{scene_dir.name}.ksplat"
    return ksplat_pub.is_file()


def scan_platform_scenes() -> list[dict]:
    """assets/scenes/<name>/（平台重建产物，scene_convert/scene_import runner 输出）。

    glb URL 优先指向前端 public 副本（/assets/replica/<name>.glb，dev/prod 都可达）；
    assets/scenes 本身无静态挂载，直接引用会 404。meta.json（scene_import 产物）
    并入 meta 基座字段（bbox/飞行建议/碰撞方案等）。
    票51：无 glb 的纯 splat 场景（meta.splat + public ksplat 可达）同样注册，
    前端走 meshless 路径（meta.glb=null）。
    """
    out: list[dict] = []
    base = project_root() / "assets" / "scenes"
    if not base.is_dir():
        return out
    for scene_dir in sorted(p for p in base.iterdir() if p.is_dir()):
        glb = next((g for g in scene_dir.glob("*.glb")), None)
        if glb is None and not _splat_only_ready(scene_dir):
            continue
        # 票115（票 101 §3）：可飞=全链产物齐（flight_plan + model.sdf + 碰撞）；
        # 只有 visual.glb 的半成品（如 scene_convert 死端产物）如实标 partial，不得 ready。
        flyable = (
            (scene_dir / "flight_plan.json").is_file()
            and (scene_dir / "model" / "model.sdf").is_file()
            and any((scene_dir / "model" / "meshes" / "collision").glob("*.obj"))
        )
        status = "ready" if flyable else "partial"
        meta = {
            "renderer": "replica",
            "glb": None,
            "category": "reconstructed",
        }
        if glb is not None:
            pub = project_root() / "code" / "platform" / "frontend" / "public" / "assets" / "replica" / f"{scene_dir.name}.glb"
            meta["glb"] = f"/assets/replica/{scene_dir.name}.glb" if pub.is_file() else f"/assets/scenes/{scene_dir.name}/{glb.name}"
            meta["glb_bytes"] = glb.stat().st_size
        # 票131：视觉地基（apron 网格，与碰撞地面同源）——只有 public 副本可达才下发
        # （assets/scenes 无静态挂载；由 scripts/ground_apron_visual.py 生成）
        ground_pub = (
            project_root() / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
            / f"{scene_dir.name}_ground.glb"
        )
        if ground_pub.is_file():
            meta["ground"] = f"/assets/replica/{scene_dir.name}_ground.glb"
        # 票120：flight_plan.json 在盘标志（场景库「登记下发」按钮判定用；additive）
        meta["flight_plan"] = (scene_dir / "flight_plan.json").is_file()
        sidecar = scene_dir / "meta.json"
        if sidecar.is_file():
            try:
                import json

                extra = json.loads(sidecar.read_text(encoding="utf-8"))
                for k, v in extra.items():
                    meta.setdefault(k, v)
            except (json.JSONDecodeError, OSError):
                pass
        # 票49：splat 呈现资产（ksplat）——meta.splat 存在且 public 副本可达才注入最终 url
        # （assets/scenes 无静态挂载直引会 404，故与 glb 不同：无副本时整个字段剔除而非回退）
        if isinstance(meta.get("splat"), dict):
            ksplat_pub = (
                project_root() / "code" / "platform" / "frontend" / "public" / "assets" / "replica" / f"{scene_dir.name}.ksplat"
            )
            if ksplat_pub.is_file():
                meta["splat"] = {**meta["splat"], "url": f"/assets/replica/{scene_dir.name}.ksplat"}
            else:
                meta.pop("splat")
        out.append(
            {
                "name": scene_dir.name,
                "source": "reconstructed",
                "path": f"assets/scenes/{scene_dir.name}",
                "status": status,
                "meta": meta,
            }
        )
    return out


def builtin_entries() -> list[dict]:
    return [
        {
            "name": PROCEDURAL_CORRIDOR,
            "source": "procedural",
            "path": None,
            "status": "ready",
            "meta": {"renderer": "corridor", "category": "procedural", "length_m": 240},
        }
    ]


def scan_all() -> list[dict]:
    return [*builtin_entries(), *scan_replica_datasets(), *scan_platform_scenes(), *scan_raw_datasets()]


# 人工/Agent 写入的 meta 字段（M4′ GLM①② + 票据 26 ③入库产物）：同步时保留，不被扫描值覆盖。
# 票120：deploys（flight_plan 下发登记）同属人工写入，一并保留——否则列表刷新即抹登记。
PRESERVED_META_KEYS = ("ai_annotation", "material_bindings", "quality_report", "deploys")


async def sync_scene_assets(session: AsyncSession) -> list[SceneAsset]:
    """扫描结果幂等 upsert 进 scene_assets（按 name）；返回全量行。

    meta 合并策略：文件系统扫描值刷新基座字段，PRESERVED_META_KEYS 中的人工字段
    （AI 语义标注入库 / 材质绑定）原样保留——否则每次列表刷新都会抹掉标注（M4′ 实飞实锤）。
    票据 29：不再注册的 local Replica 副本（被平台重建条目取代）先把保留字段迁入
    重建条目（不覆盖已有值），再删除旧行——否则 GLM① 语义标注会随旧行一起滞留/丢失。
    """
    existing = (await session.scalars(select(SceneAsset))).all()
    by_name = {r.name: r for r in existing}
    scan_items = scan_all()
    for item in scan_items:
        row = by_name.get(item["name"])
        if row is None:
            session.add(
                SceneAsset(
                    name=item["name"],
                    source=item["source"],
                    path=item["path"],
                    status=item["status"],
                    meta=item["meta"],
                )
            )
        else:
            preserved = {
                k: v for k, v in (row.meta or {}).items() if k in PRESERVED_META_KEYS
            }
            row.status = item["status"]
            row.meta = {**item["meta"], **preserved}
            row.path = item["path"]
            row.source = item["source"]

    rows = list((await session.scalars(select(SceneAsset).order_by(SceneAsset.created_at))).all())
    # 票据 32：扫描不再覆盖的行（目录被移走/产物删除）标 missing 而非滞留 ready——
    # 不删行（标注保留），目录恢复后 upsert 自动回 ready
    scanned_names = {item["name"] for item in scan_items}
    for row in rows:
        if row.name not in scanned_names and row.status != "missing":
            row.status = "missing"
    recon_names = _reconstructed_scene_names()
    for row in rows:
        if row.source != "local" or (row.meta or {}).get("renderer") != "replica":
            continue
        base = row.name.removeprefix("Replica ").strip()
        if not _is_superseded(base, recon_names):
            continue
        target = next(
            (r for r in rows if r.source == "reconstructed" and (r.name == base or r.name.endswith(f"_{base}"))),
            None,
        )
        if target is not None:
            merged = dict(target.meta or {})
            for k in PRESERVED_META_KEYS:
                if k in (row.meta or {}) and k not in merged:
                    merged[k] = row.meta[k]
            target.meta = merged
        await session.delete(row)
    await session.commit()
    return list((await session.scalars(select(SceneAsset).order_by(SceneAsset.created_at))).all())
