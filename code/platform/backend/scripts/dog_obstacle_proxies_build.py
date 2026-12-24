# 场景低障碍 proxy 推导脚本（离线一次性，产物 = assets/scenes/<scene>/dog_obstacles.json）。
#
# 背景（用户实测 2026-12-02）：hautefort 正面广场绿篱/花坛/柱座/栏杆被 cull_ground_hulls
# 连同铺装一并剔出物理+扫描世界（CoACD 把障碍与地面合并成同批凸包，块粒度不可拆）——
# 狗直接穿过。本脚本从「visual.obj 表面 − ground_terrain 双源地形 > delta_th」的地形差分
# 掩码推导紧凑障碍复合体 OBB proxy；保留凸包（建筑等未剔除结构）足迹整域扣减防重复。
# 注入链 = dog cfg "obstacle_proxies": true → scene_l0.build_scene 自动并入票 218 obstacles
# 通道（物理碰撞 + group1 雷达可见 + 前端渲染）；规划侧 overlay 见 nav_map/plan_custom_range_v4。
#
# 用法（backend venv）：
#   python -I scripts/dog_obstacle_proxies_build.py --scene hautefort [--dry-run] [--out PATH]
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

_BACKEND = Path(__file__).resolve().parents[1]
_ROOT = _BACKEND.parents[1]
sys.stdout.reconfigure(encoding="utf-8")
sys.path.insert(0, str(_ROOT))
sys.path.insert(0, str(_BACKEND / "app" / "runners" / "assets" / "m4_platform"))

from obstacle_proxies import PROXY_FILENAME, PROXY_SCHEMA, ProxyParams, derive_proxies  # noqa: E402
from scene_l0 import collision_obj_paths, cull_ground_hulls, load_ground_terrain, scenes_root  # noqa: E402


def load_obj(p: Path) -> tuple[np.ndarray, np.ndarray]:
    vs, fs = [], []
    with open(p, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                t = line.split()
                vs.append((float(t[1]), float(t[2]), float(t[3])))
            elif line.startswith("f "):
                t = line.split()
                fs.append([int(tok.split("/")[0]) - 1 for tok in t[1:4]])
    return np.asarray(vs, dtype=np.float64), np.asarray(fs, dtype=int)


def build(scene: str, dry_run: bool = False, out: Path | None = None) -> dict:
    t0 = time.perf_counter()
    sdir = scenes_root() / scene
    visual_path = sdir / "model" / "meshes" / "visual.obj"
    if not visual_path.is_file():
        raise FileNotFoundError(f"场景 {scene!r} 缺 model/meshes/visual.obj（差分主源）")
    gt = load_ground_terrain(scene)

    vxyz, vfaces = load_obj(visual_path)
    print(f"[{scene}] visual.obj: {len(vxyz)} verts / {len(vfaces)} faces")

    # 保留凸包（未剔除碰撞件）足迹扣减源：cull 判定同 scene_l0 单源口径
    objs = collision_obj_paths(scene)
    _, culled_names = cull_ground_hulls(objs, gt)
    culled_set = set(culled_names)
    kept_parts = [p for p in objs if p.stem not in culled_set]
    kxyz_all, kfaces_all, off = [], [], 0
    for p in kept_parts:
        kv, kf = load_obj(p)
        if len(kv):
            kxyz_all.append(kv)
            kfaces_all.append(kf + off)
            off += len(kv)
    keep_xyz = np.concatenate(kxyz_all) if kxyz_all else np.zeros((0, 3))
    keep_faces = np.concatenate(kfaces_all) if kfaces_all else np.zeros((0, 3), dtype=int)
    print(f"[{scene}] 保留凸包 {len(kept_parts)}/{len(objs)}（足迹整域扣减防建筑重复 proxy）")

    params = ProxyParams()
    proxies, report = derive_proxies(
        vxyz, vfaces, keep_xyz, keep_faces,
        gt["heights"], float(gt["lo"][0]), float(gt["lo"][1]),
        float(gt["res"]), float(gt["z_max"]), params=params)
    elapsed = time.perf_counter() - t0

    print(f"[{scene}] 差分格 {report['delta_cells']} / 连通域 {report['n_components']} "
          f"→ proxy {report['n_proxies']} 件（跳过大结构 {len(report['skipped_large'])}）"
          f" {elapsed:.1f}s")
    for i, ob in enumerate(proxies):
        print(f"  #{i + 1:<2} c=({ob['pos'][0]:7.2f},{ob['pos'][1]:7.2f}) "
              f"size=({ob['size'][0]:4.2f}×{ob['size'][1]:4.2f}×{ob['size'][2]:4.2f}m) "
              f"yaw={ob['yaw_deg']:6.1f}° area={ob['area_m2']:5.2f}m² peak=+{ob['peak_m']:.2f}m")
    if report["skipped_large"]:
        for s in report["skipped_large"]:
            print(f"  [skip] c=({s['center'][0]},{s['center'][1]}) long_side={s['long_side_m']}m "
                  f"area={s['area_m2']}m²（>max_side_m，建筑残余/误检）")

    doc = {
        "schema": PROXY_SCHEMA,
        "scene": scene,
        "frame": "scene_local_enu_zup(x=east,y=north,z=up)",
        "params": report["params"],
        "grid": report["grid"],
        "delta_cells": report["delta_cells"],
        "n_components": report["n_components"],
        "skipped_large": report["skipped_large"],
        "obstacles": proxies,
        "note": ("场景低障碍 proxy（地形差分自动推导）：cull_ground_hulls 在摄影测量场景把"
                 "坐在铺装上的低障碍与铺装合并剔除，狗直接穿过——proxy 经票 218 obstacles 通道"
                 "补回物理碰撞+雷达可见。再生成：python -I scripts/dog_obstacle_proxies_build.py "
                 f"--scene {scene}"),
    }
    if dry_run:
        print("[dry-run] 不落盘")
        return doc
    out_path = out or (sdir / PROXY_FILENAME)
    out_path.write_text(json.dumps(doc, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[saved] {out_path}")
    return doc


def main() -> int:
    ap = argparse.ArgumentParser(description="场景低障碍 proxy 推导（地形差分→OBB 路障资产）")
    ap.add_argument("--scene", required=True)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    build(args.scene, dry_run=args.dry_run,
          out=Path(args.out) if args.out else None)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
