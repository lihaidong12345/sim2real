"""票 216 · 场景先验地图资产 REST(assets/maps/<scene>/<map_id>/ 版本化管理面)。

契约(票 215 定案 5):目录内 voxels.npz(int16 体素索引 + origin/voxel 元数据)+
meta.json(pose_source=sim_truth 强制/雷达档位/点数/md5/真值轨迹);可再生产物不入库
(gitignore 同 assets/scenes 口径);多版本共存;列表/读取/删除。
读取支持 ?res=<m> 降采样(巡检先验层用 0.20m 轻量档);点负载 = b64 int16 cm
(与既有点云传输同形,前端一套解码)。
平台侧直接读盘实现——backend 进程不 import m4_platform 包(跨 venv 耦合规避,
services/patrol.list_patrol_profiles 同口径);numpy 后端 venv 在册(validate_spawn 同源)。
"""
import base64
import json
import re
import shutil

import numpy as np
from fastapi import APIRouter, HTTPException

from app.services.mapping import maps_root

router = APIRouter(prefix="/api/maps", tags=["maps"])

_NAME_RE = re.compile(r"^[A-Za-z0-9_\-]+$")  # scene/map_id 路径注入防呆(资产目录名口径)


def _check_name(name: str, tag: str) -> str:
    if not _NAME_RE.match(name):
        raise HTTPException(400, f"{tag} 名非法(仅字母数字下划线连字符): {name!r}")
    return name


def _voxel_dedup(pts: np.ndarray, voxel: float) -> np.ndarray:
    """体素去重(每体素留首点;与 lidar3d.voxel_dedup 同式——平台侧独立实现)。"""
    if pts.shape[0] == 0:
        return pts
    inv = np.float32(1.0 / voxel)
    idx = np.floor(pts * inv).astype(np.int64)
    bias = np.int64(1 << 19)
    keys = ((idx[:, 0] + bias) << 40) | ((idx[:, 1] + bias) << 20) | (idx[:, 2] + bias)
    _, first = np.unique(keys, return_index=True)
    return pts[first]


@router.get("")
async def list_maps(scene: str | None = None):
    """先验地图清单(meta.json 摘要;新→旧;?scene= 过滤单场景)。"""
    base = maps_root()
    out = []
    if base.is_dir():
        scenes = ([_check_name(scene, "scene")] if scene
                  else sorted(d.name for d in base.iterdir() if d.is_dir()))
        for sc in scenes:
            sdir = base / sc
            if not sdir.is_dir():
                continue
            for md in sorted(sdir.iterdir(), reverse=True):
                mj = md / "meta.json"
                if not mj.is_file():
                    continue
                try:
                    meta = json.loads(mj.read_text(encoding="utf-8"))
                except (json.JSONDecodeError, OSError):
                    continue
                out.append({"scene": sc, "map_id": md.name,
                            "n_points": meta.get("n_points"), "voxel": meta.get("voxel"),
                            "pose_source": meta.get("pose_source"),
                            "created_at": meta.get("created_at"),
                            "lidar3d": meta.get("lidar3d"),
                            "n_scans": meta.get("n_scans"),
                            "coverage_m2_est": meta.get("coverage_m2_est")})
    return {"maps": out}


@router.get("/{scene}/{map_id}")
async def get_map(scene: str, map_id: str, res: float | None = None):
    """单先验地图全量(meta + 点云 b64 int16 cm;?res=0.20 = 巡检先验层轻量降采样)。"""
    _check_name(scene, "scene")
    _check_name(map_id, "map_id")
    if res is not None and not (0.02 <= res <= 1.0):
        raise HTTPException(400, f"res ∈ 0.02..1.0,收到 {res}")
    npz = maps_root() / scene / map_id / "voxels.npz"
    if not npz.is_file():
        raise HTTPException(404, f"先验地图不存在: {scene}/{map_id}")
    z = np.load(npz, allow_pickle=False)
    idx = z["idx"].astype(np.float64)
    origin = z["origin"].astype(np.float64)
    voxel = float(z["voxel"])
    pts = origin[None, :] + (idx + 0.5) * voxel
    downsampled = None
    if res and res > voxel:
        pts = _voxel_dedup(pts.astype(np.float32), float(res))
        downsampled = float(res)
    cm = np.clip(np.round(pts.astype(np.float64) * 100.0), -32767, 32767).astype(np.int16)
    meta = {}
    mj = npz.parent / "meta.json"
    if mj.is_file():
        try:
            meta = json.loads(mj.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            meta = {}
    return {"scene": scene, "map_id": map_id, "n": int(cm.shape[0]), "unit": "cm_int16",
            "voxel": voxel, "downsample_res": downsampled,
            "points_b64": base64.b64encode(cm.tobytes()).decode("ascii"),
            "pose_source": meta.get("pose_source", "sim_truth"), "meta": meta}


@router.get("/{scene}/{map_id}/traversability")
async def get_map_traversability(scene: str, map_id: str, rebuild: bool = False):
    """票 218（票 217 定案 1）：读取或按需生成 2.5D 可通行性代价图（traversability.npz 边车）。"""
    _check_name(scene, "scene")
    _check_name(map_id, "map_id")
    from app.services.nav_map import get_traversability_payload

    try:
        return get_traversability_payload(scene, map_id, force_rebuild=rebuild)
    except FileNotFoundError:
        raise HTTPException(404, f"先验地图不存在: {scene}/{map_id}")
    except ValueError as e:
        raise HTTPException(400, str(e))


@router.delete("/{scene}/{map_id}")
async def delete_map(scene: str, map_id: str):
    _check_name(scene, "scene")
    _check_name(map_id, "map_id")
    out_dir = maps_root() / scene / map_id
    if not out_dir.is_dir():
        raise HTTPException(404, f"先验地图不存在: {scene}/{map_id}")
    shutil.rmtree(out_dir)
    return {"ok": True, "deleted": f"{scene}/{map_id}"}
