# 票 177 刀 2 · 点云→mesh 重建(prereg §4 冻结口径 + 修订 2;m4 venv:open3d 法线 + COLMAP)。
# 链:原始 PLY →(可选测距噪声)→ 统计离群去除(20,2.0)→ 全量(修订 2:无体素预去重
#     ——0.02m 去重触发 COLMAP trim=10 空网格,弃用)→ 法线估计(knn=30,逐点朝向自身
#     扫描原点)→ COLMAP 同格式 PLY(带 rgb=128)→ poisson_mesher depth 11(trim 默认
#     =真机)→ mesh_simplifier →10 万面。
# 用法: code/.venv/Scripts/python.exe -I -X utf8 tools/scan_pipeline/recon_mesh.py(票 177 刀 2;t176_recon 收编) \
#         --cloud <cloud_raw.ply> --frames <frames.npz> --out-dir <dir> [--noise-sigma 0.0]
import argparse
from pathlib import Path
import json
import os
import subprocess
import time

import numpy as np

COLMAP = str(Path(__file__).resolve().parents[2] / "tools" / "bin" / "colmap.exe")
VOXEL = 0.02
CAP_POINTS = 4_000_000
OUTLIER_KNN = 20
OUTLIER_STD = 2.0
NORMAL_KNN = 30
POISSON_DEPTH = 11
SIMPLIFY_FACES = 100_000


def read_ply_binary_xyz(path):
    """自写 binary_little_endian float x/y/z PLY 读取(sweep 落盘同格式)。"""
    with open(path, "rb") as f:
        hdr = []
        while True:
            line = f.readline().decode("ascii", "ignore").strip()
            hdr.append(line)
            if line == "end_header":
                break
        n = int(next(l.split()[-1] for l in hdr if l.startswith("element vertex")))
        data = f.read(n * 3 * 4)
    pts = np.frombuffer(data, dtype="<f4").reshape(n, 3)
    return pts.astype(np.float64)


def write_ply_pts(path, pts, normals):
    """COLMAP 同格式 binary PLY:x/y/z/nx/ny/nz float32 + rgb uchar=128。"""
    n = len(pts)
    dt = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                   ("nx", "<f4"), ("ny", "<f4"), ("nz", "<f4"),
                   ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    arr = np.empty(n, dtype=dt)
    arr["x"], arr["y"], arr["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    arr["nx"], arr["ny"], arr["nz"] = normals[:, 0], normals[:, 1], normals[:, 2]
    arr["red"] = arr["green"] = arr["blue"] = 128
    with open(path, "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n
                 + "".join(f"property float {p}\n" for p in ("x", "y", "z", "nx", "ny", "nz"))
                 + "".join(f"property uchar {p}\n" for p in ("red", "green", "blue"))
                 + "end_header\n").encode("ascii"))
        f.write(arr.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cloud", required=True)
    ap.add_argument("--frames", required=True, help="sweep frames.npz(逐点扫描原点来源)")
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--noise-sigma", type=float, default=0.0, help="测距噪声档 σ m(0=主档)")
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)
    t_all = time.perf_counter()
    log = {"pre_registered_ref": "t176_prereg.md §4", "args": vars(args), "timings_s": {}}

    # 1. 读云 + 逐点扫描原点(帧序拼接 ⇒ repeat 与云序一致)
    import open3d as o3d
    P = read_ply_binary_xyz(args.cloud)
    fr = np.load(args.frames)
    origins = np.repeat(fr["origins"].astype(np.float64), fr["n_hits"], axis=0)
    assert len(origins) == len(P), f"原点数 {len(origins)} != 点数 {len(P)}"

    # 2. 噪声档:沿射线方向 N(0,σ) 测距噪声(prereg §2/§5)
    if args.noise_sigma > 0:
        rng = np.random.default_rng(20261105)
        d = P - origins
        r = np.linalg.norm(d, axis=1, keepdims=True)
        r_noisy = np.maximum(r + rng.normal(0.0, args.noise_sigma, r.shape), 0.0)
        P = origins + d / np.maximum(r, 1e-12) * r_noisy
        log["noise"] = {"sigma_m": args.noise_sigma, "seed": 20261105}

    # 3. 统计离群去除
    t0 = time.perf_counter()
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    _, keep_idx = pcd.remove_statistical_outlier(nb_neighbors=OUTLIER_KNN, std_ratio=OUTLIER_STD)
    keep_idx = np.asarray(keep_idx, dtype=np.int64)
    log["n_raw"] = int(len(read_ply_binary_xyz(args.cloud)))
    P, origins = P[keep_idx], origins[keep_idx]
    log["timings_s"]["outlier_removal"] = round(time.perf_counter() - t0, 1)
    log["n_after_outlier"] = int(len(P))

    # 4. 全量直进(修订 2:无体素预去重;0.02m 去重触发 COLMAP trim=10 空网格)
    log["n_for_recon"] = int(len(P))

    # 5. 法线 + 朝向自身扫描原点
    t0 = time.perf_counter()
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamKNN(knn=NORMAL_KNN))
    N = np.asarray(pcd.normals)
    to_cam = origins - P
    to_cam /= np.maximum(np.linalg.norm(to_cam, axis=1, keepdims=True), 1e-12)
    flip = (N * to_cam).sum(axis=1) < 0
    N[flip] *= -1.0
    log["timings_s"]["normals"] = round(time.perf_counter() - t0, 1)

    cloud_ply = os.path.join(args.out_dir, "cloud_for_recon.ply")
    write_ply_pts(cloud_ply, P, N)
    log["cloud_for_recon"] = cloud_ply

    # 6. COLMAP poisson_mesher depth 11
    poisson = os.path.join(args.out_dir, "meshed-poisson.ply")
    t0 = time.perf_counter()
    r1 = subprocess.run([COLMAP, "poisson_mesher", "--input_path", cloud_ply,
                         "--output_path", poisson, "--PoissonMeshing.depth", str(POISSON_DEPTH)],
                        capture_output=True, text=True)
    log["timings_s"]["poisson"] = round(time.perf_counter() - t0, 1)
    log["poisson_exit"] = r1.returncode
    if r1.returncode != 0:
        log["poisson_stderr_tail"] = r1.stderr[-800:]

    # 7. COLMAP mesh_simplifier → 10 万面
    simplified = os.path.join(args.out_dir, "meshed-poisson-simplified.ply")
    log["simplify_exit"] = None
    if os.path.isfile(poisson) and os.path.getsize(poisson) > 0:
        faces = _ply_face_count(poisson)
        ratio = min(1.0, SIMPLIFY_FACES / faces) if faces else 0.1
        t0 = time.perf_counter()
        r2 = subprocess.run([COLMAP, "mesh_simplifier", "--input_path", poisson,
                             "--output_path", simplified,
                             "--MeshSimplification.target_face_ratio", f"{ratio:.6g}"],
                            capture_output=True, text=True)
        log["timings_s"]["simplify"] = round(time.perf_counter() - t0, 1)
        log["simplify_exit"] = r2.returncode
        log["poisson_faces"] = faces
        log["simplify_ratio"] = round(ratio, 6)
        if r2.returncode != 0:
            log["simplify_stderr_tail"] = r2.stderr[-800:]
    log["wall_s"] = round(time.perf_counter() - t_all, 1)
    with open(os.path.join(args.out_dir, "recon_log.json"), "w", encoding="utf-8") as f:
        json.dump(log, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: log[k] for k in ("n_raw", "n_after_outlier", "n_for_recon",
                                          "poisson_exit", "poisson_faces", "simplify_exit",
                                          "wall_s")}, ensure_ascii=False, indent=1))


def _ply_face_count(path):
    with open(path, "rb") as f:
        while True:
            line = f.readline().decode("ascii", "ignore").strip()
            if line.startswith("element face"):
                return int(line.split()[-1])
            if line == "end_header":
                return 0


if __name__ == "__main__":
    main()
