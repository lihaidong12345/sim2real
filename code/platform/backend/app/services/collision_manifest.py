"""票50 碰撞体叠加图层服务:assets/scenes/<scene>/model/meshes/collision/ 清单与文件下发。

分类口径与 scene_import_build.py 一致:保留块 = part_*.obj + shell_*.obj(SDF 引用),
停用块 = airfiller_*.obj(导入时改名停用的空气填充块,不在仿真但文件在盘,C33 ev18
假线索根源——图层红色可视化为排障直接生产力)。纯文件系统操作不碰 PG;文件名与
场景名双重校验 + resolve 封闭,防目录穿越(同 evidence 服务口径)。
"""
import json
import re
from pathlib import Path

from app.runners.scene_support import SCENE_NAME_RE
from app.services import scene_registry

_OBJ_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]*\.obj$")


def collision_root(scene_id: str) -> Path:
    if not SCENE_NAME_RE.match(scene_id or ""):
        raise ValueError(f"scene 参数非法:{scene_id!r}(scene_import 入库的场景名,如 replica_hotel_0)")
    return (scene_registry.project_root() / "assets" / "scenes" / scene_id
            / "model" / "meshes" / "collision").resolve()


def _kind(name: str) -> str:
    return "airfiller" if name.startswith("airfiller_") else "kept"


def _load_report(root: Path) -> dict | None:
    """票52 CoACD 报告联动:collision 目录侧车 coacd_report.json 摘要(缺文件/损坏→None 不阻塞)。"""
    p = root / "coacd_report.json"
    if not p.is_file():
        return None
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(data, dict):
        return None
    aff = data.get("air_filler_filter") or {}
    return {
        "parts": data.get("parts"),
        "kept": aff.get("kept"),
        "dropped": aff.get("dropped"),
        "dropped_volume_m3": aff.get("dropped_volume_m3"),
        "shell_hulls": len(data.get("shell_hulls") or []),
    }


def list_chunks(scene_id: str) -> dict:
    """碰撞块清单:名称/分类/下载 url/大小(前端开关打开才按 url 拉取)。"""
    root = collision_root(scene_id)
    if not root.is_dir():
        raise LookupError(f"场景无碰撞几何目录: {scene_id}")
    chunks = []
    for p in sorted(root.glob("*.obj")):
        chunks.append({
            "name": p.name,
            "kind": _kind(p.name),
            "url": f"/api/scenes/{scene_id}/collision-file?name={p.name}",
            "size": p.stat().st_size,
        })
    kept = sum(1 for c in chunks if c["kind"] == "kept")
    return {
        "scene": scene_id,
        "chunks": chunks,
        "counts": {"kept": kept, "airfiller": len(chunks) - kept, "total": len(chunks)},
        "report": _load_report(root),
    }


def file_path(scene_id: str, name: str) -> Path:
    """单块 obj 路径(文件下发用):名合法 + resolve 后仍封闭在 collision 目录内。"""
    if not _OBJ_NAME_RE.match(name or ""):
        raise ValueError(f"文件名非法:{name!r}")
    root = collision_root(scene_id)
    p = (root / name).resolve()
    if root not in p.parents:
        raise ValueError("路径越出碰撞目录")
    if not p.is_file():
        raise LookupError(f"碰撞网格不存在: {name}")
    return p
