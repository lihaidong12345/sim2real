# 票 177 刀 2 · CoACD 凸包分解 + 场景包草稿(prereg §4 步 7 / §3 门判产物;
# backend venv:coacd/trimesh,real2sim_coacd.decompose_to_objs 进程内同款,
# threshold 0.05 = 票 20 先例)。
# 输入 = COLMAP mesh_simplifier 产物(meshed-poisson-simplified.ply,真机 CoACD 同位)。
# 场景包草稿布局对齐 v2 票 20(assets/scenes/<scene>/…):model/meshes/collision/
# part_*.obj + coacd_report.json + visual mesh + meta 草稿;草稿仅落 .scratch,
# 不写 assets/scenes(零产品改动)。
# 用法: code/platform/backend/.venv/Scripts/python.exe -I -X utf8 tools/scan_pipeline/coacd_pack.py(票 177 刀 2;t176_coacd 收编) \
#         --mesh <simplified.ply> --out-dir <dir> [--pkg-dir <dir>] [--visual <poisson.ply>]
import argparse
from pathlib import Path
import json
import os
import shutil
import sys
import time

REPO = Path(__file__).resolve().parents[2]
BK = os.path.join(REPO, "code", "platform", "backend")
SCR = REPO / ".scratch" / "scripts" / "t176"
THRESHOLD = 0.05
sys.path.insert(0, str(BK))
sys.path.insert(0, str(SCR))

from scripts.real2sim_coacd import decompose_to_objs  # noqa: E402
import trimesh  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mesh", required=True, help="CoACD 输入(simplified mesh ply)")
    ap.add_argument("--out-dir", required=True, help="collision 输出目录(part_*.obj)")
    ap.add_argument("--pkg-dir", default=None, help="场景包草稿目录(可选)")
    ap.add_argument("--visual", default=None, help="visual mesh(poisson ply,可选)")
    ap.add_argument("--scene-name", default="scan_scene_draft")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    t0 = time.perf_counter()
    mesh = trimesh.load(args.mesh, force="mesh", process=False)
    print(f"[t176] 输入 mesh:{len(mesh.vertices)} 顶点 / {len(mesh.faces)} 面", flush=True)
    report = decompose_to_objs(mesh, args.out_dir, threshold=THRESHOLD)
    report["wall_s"] = round(time.perf_counter() - t0, 1)

    if args.pkg_dir:
        col = os.path.join(args.pkg_dir, "model", "meshes", "collision")
        os.makedirs(col, exist_ok=True)
        n = 0
        for f in sorted(os.listdir(args.out_dir)):
            if f.startswith("part_") and f.endswith(".obj"):
                shutil.copy2(os.path.join(args.out_dir, f), os.path.join(col, f))
                n += 1
        shutil.copy2(os.path.join(args.out_dir, "coacd_report.json"),
                     os.path.join(col, "coacd_report.json"))
        if args.visual and os.path.isfile(args.visual):
            os.makedirs(args.pkg_dir, exist_ok=True)
            shutil.copy2(args.visual, os.path.join(args.pkg_dir, "visual.ply"))
        lo = mesh.vertices.min(axis=0).round(3).tolist()
        hi = mesh.vertices.max(axis=0).round(3).tolist()
        meta = {
            "scene": args.scene_name,
            "kind": "t176 probe draft(仿真扫描→资产生成管线草稿,非产品场景;probe-only)",
            "pre_registered_ref": "t176_prereg.md §3/§4",
            "pipeline": "mj_ray 48x720 dense sweep → COLMAP poisson_mesher(depth 11, trim 默认)"
                        " → COLMAP mesh_simplifier(100k faces) → CoACD(threshold 0.05)",
            "visual_source": "COLMAP poisson mesh(无纹理/无顶点色——离线扫描云无颜色,草稿以 ply 承载)",
            "collision_solution": "CoACD 凸包分解(真机 real2sim_coacd 同款,threshold 0.05)",
            "coacd_threshold": THRESHOLD,
            "collision_chunks": n,
            "mesh_vertices": int(len(mesh.vertices)),
            "mesh_faces": int(len(mesh.faces)),
            "bbox_local_m": {"min": lo, "max": hi},
            "frame": "scene_local_enu_zup(与 assets/scenes/hautefort 同帧)",
            "license_note": "几何源自仿真扫描;GT 场景 Hautefort city hall CC BY 4.0 (3DA - Loïs PUIG)",
        }
        with open(os.path.join(args.pkg_dir, "meta.json"), "w", encoding="utf-8") as f:
            json.dump(meta, f, ensure_ascii=False, indent=1)
        print(f"[t176] 场景包草稿:{args.pkg_dir}(collision {n} 块 + meta.json + visual.ply)", flush=True)

    print(json.dumps(report, ensure_ascii=False, indent=1), flush=True)


if __name__ == "__main__":
    main()
