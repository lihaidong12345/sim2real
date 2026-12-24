"""CoACD 凸包分解包装(票据 20,P1-④ 方案落地)。

输入网格 → CoACD 分块 → part_XXX.obj + coacd_report.json。
用后端 venv python 跑(依赖 trimesh/coacd,numpy)。调用方:runners/scene_reconstruct.py
(子进程 CLI)与 scene_import_build.build_scene_replica(进程内,票据 24 replica 直连)。
CoACD: MIT,论文 arXiv:2205.02961(票据 04 核实,质量/速度优于 V-HACD)。
"""
import argparse
import json
import time
from pathlib import Path

import coacd
import numpy as np
import trimesh


def decompose_to_objs(mesh: trimesh.Trimesh, out_dir: Path, threshold: float = 0.05) -> dict:
    """CoACD 分解并导出 part_XXX.obj(进程内入口,票据 24)。

    OBJ 写法线(vn)——dartsim CustomMeshShape 对「法线数 0 != 顶点数」的 submesh 直接
    ignore → 碰撞体为空(票据 21 实飞 segfault 实证),故在导出源头上触发法线计算。
    """
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    coacd.set_log_level("warning")

    verts = np.asarray(mesh.vertices, dtype=np.float32)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    print(f"[coacd] 输入:{len(verts)} 顶点 / {len(faces)} 面,阈值 {threshold}", flush=True)

    parts = coacd.run_coacd(coacd.Mesh(verts, faces), threshold=threshold)
    n = 0
    for item in parts:
        # coacd 1.x 返回 [vertices, faces] 数组对;兼容 Mesh 对象形态
        if isinstance(item, (tuple, list)):
            pv, pf = item[0], item[1]
        else:
            pv, pf = item.vertices, item.faces
        tm = trimesh.Trimesh(
            np.asarray(pv, dtype=np.float64),
            np.asarray(pf, dtype=np.int64),
            process=False,
        )
        _ = tm.vertex_normals  # 触发法线计算与缓存 → OBJ 导出含 vn(dartsim 要求)
        tm.export(out / f"part_{n:03d}.obj")
        n += 1

    report = {
        "input": str(getattr(mesh, "metadata", {}).get("source", "in-memory")),
        "threshold": threshold,
        "in_vertices": int(len(verts)),
        "in_faces": int(len(faces)),
        "parts": n,
        "timings_s": round(time.time() - t0, 1),
    }
    (out / "coacd_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(f"[coacd] 完成:{n} 个凸包块,耗时 {report['timings_s']}s", flush=True)
    return report


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", required=True, help="输入网格(ply/obj)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--threshold", type=float, default=0.05, help="CoACD 分解阈值(0.01-1,越小块越多)")
    args = ap.parse_args()

    mesh = trimesh.load(args.input, force="mesh", process=False)
    mesh.metadata["source"] = args.input
    decompose_to_objs(mesh, Path(args.out_dir), threshold=args.threshold)


if __name__ == "__main__":
    main()
