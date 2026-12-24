"""sfm 任意系重建产物 → 竖轴对齐 + 米制推定缩放(票据 44;手工链,可再现)。

背景:south-building 是 COLMAP 官方示例包(ETH3D 同楼,非基准集),**无公开标定/激光 GT**
——known_poses 路线客观不存在。本脚本对 fused.ply 做结构级自算:
  1. 体素降采样 → RANSAC 平面(建筑墙面/楼板为大平面);
  2. 法线反极性聚类,主两族非平行簇叉积 = 重力方向(两墙面族公共垂直向),
     以「近平行于 g 的平面簇支撑量」选最优对(屋顶/楼板加权威;
  3. 符号:墙体簇质心高于最低水平面 → g 指向屋顶;
  4. g→+Z 后水平主轴(PCA)旋到 X(建筑长轴≈东);
  5. 缩放 = 目标高度 / 对齐后 z 向高度。目标高度来自可见层数推定(非标定,±20% 量级口径,
     票 44 验收「尺度接近真实米制(GT 对标或量级可辨)」取量级档)。
输出 JSON:{R(3x3 行主序), scale, 变换约定 p' = scale * (R @ p)} + 平面簇证据。
纯 numpy/scipy(后端 venv),PLY 读取复用 scene_import_build.read_binary_ply_points。
"""
import argparse
import json
from pathlib import Path

import numpy as np

from scripts.scene_import_build import read_binary_ply_points


def voxel_downsample(xyz: np.ndarray, voxel: float) -> np.ndarray:
    """体网格降采样:每体素保 1 点(首现),返回索引。"""
    grid = np.floor(xyz / voxel).astype(np.int64)
    _, first = np.unique(grid, axis=0, return_index=True)
    return np.sort(first)


def detect_planes(xyz: np.ndarray, eps: float, rng: np.random.Generator,
                  n_planes: int = 12, trials: int = 400, min_frac: float = 0.005) -> list[dict]:
    """迭代 RANSAC 平面:每次取内点最多的平面并移除其内点。返回 [{normal, d, idx}]。"""
    remaining = np.arange(len(xyz))
    planes = []
    for _ in range(n_planes):
        if len(remaining) < max(100, int(len(xyz) * min_frac)):
            break
        pts = xyz[remaining]
        best_inliers = None
        for _ in range(trials):
            i, j, k = rng.choice(len(pts), 3, replace=False)
            n = np.cross(pts[j] - pts[i], pts[k] - pts[i])
            norm = np.linalg.norm(n)
            if norm < 1e-9:
                continue
            n = n / norm
            inl = np.abs((pts - pts[i]) @ n) < eps
            if best_inliers is None or inl.sum() > best_inliers.sum():
                best_n, best_inliers = n, inl
        if best_inliers is None or best_inliers.sum() < max(50, int(len(xyz) * min_frac)):
            break
        idx = remaining[best_inliers]
        centroid = xyz[idx].mean(axis=0)
        planes.append({"normal": best_n, "d": float(best_n @ centroid), "idx": idx})
        remaining = remaining[~best_inliers]
    return planes


def cluster_normals(planes: list[dict], cos_tol: float = np.cos(np.radians(15.0))) -> list[dict]:
    """法线反极性贪心聚类(内点数降序)。返回 [{normal(代表向), idx, weight}]。"""
    clusters: list[dict] = []
    for p in sorted(planes, key=lambda q: -len(q["idx"])):
        for c in clusters:
            if abs(float(c["normal"] @ p["normal"])) >= cos_tol:
                c["idx"] = np.concatenate([c["idx"], p["idx"]])
                # 代表向取与累计同侧,避免反极性稀释
                c["normal"] = c["normal"] + p["normal"] * (1.0 if c["normal"] @ p["normal"] >= 0 else -1.0)
                c["weight"] += len(p["idx"])
                break
        else:
            clusters.append({"normal": p["normal"].copy(), "idx": p["idx"].copy(), "weight": len(p["idx"])})
    for c in clusters:
        c["normal"] = c["normal"] / np.linalg.norm(c["normal"])
    return sorted(clusters, key=lambda c: -c["weight"])


def estimate_gravity(clusters: list[dict], total: int, planes: list[dict],
                     cos_tol: float = np.cos(np.radians(15.0))) -> np.ndarray:
    """重力方向 = 最优非平行簇对的叉积,按近平行簇(屋顶/楼板)内点量选对。极性不定(后按地/屋校正)。

    质量门(按最大单个平面占比,抗聚类合并干扰):< 8% → 无建筑级大平面
    (真实楼体铺装/屋顶单平面 15-20%,各向同性团块 ~2.5%),拒绝估计。
    """
    frac = max((len(p["idx"]) / total for p in planes), default=0.0)
    if len(clusters) < 2 or frac < 0.08:
        raise ValueError(f"平面簇不足({len(clusters)} 个,最大单平面占比 {frac:.1%}):"
                         "点云缺大平面结构,无法估重力")
    top = clusters[:5]
    best = None  # (support, g, pair)
    for i in range(len(top)):
        for j in range(i + 1, len(top)):
            ni, nj = top[i]["normal"], top[j]["normal"]
            g = np.cross(ni, nj)
            norm = np.linalg.norm(g)
            angle = np.degrees(np.arccos(np.clip(abs(ni @ nj), -1.0, 1.0)))
            if norm < 0.1 or not (20.0 <= angle <= 160.0):  # 近平行对叉积病态
                continue
            g = g / norm
            support = sum(c["weight"] for c in top if abs(float(c["normal"] @ g)) >= cos_tol)
            if best is None or support > best[0]:
                best = (support, g, (i, j))
    if best is None:
        raise ValueError("无非平行主平面簇对:建筑墙面/楼板结构不足")
    support, g, pair = best
    # 精化:与 g 近平行的簇法线按极性对齐后加权平均
    acc = np.zeros(3)
    for c in top:
        if abs(float(c["normal"] @ g)) >= cos_tol:
            acc += c["normal"] * (1.0 if c["normal"] @ g >= 0 else -1.0) * c["weight"]
    return acc / np.linalg.norm(acc)


def rotation_aligning(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """最小旋转矩阵:把单位向量 a 转到 b(Rodrigues)。"""
    v = np.cross(a, b)
    c = float(a @ b)
    if np.linalg.norm(v) < 1e-12:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])  # 反向:绕 x 翻 180°
    k = v / np.linalg.norm(v)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(np.arccos(np.clip(c, -1, 1))) * K + (1 - c) * (K @ K)


def estimate_similarity(xyz: np.ndarray, target_height_m: float, seed: int = 42,
                        sample_max: int = 250_000) -> dict:
    """全流程:返回 {R, scale, evidence}。变换约定 p' = scale * (R @ p)。"""
    rng = np.random.default_rng(seed)
    diag = float(np.linalg.norm(np.ptp(xyz, axis=0)))
    voxel = diag / 300.0
    if len(xyz) > sample_max:
        xyz = xyz[rng.choice(len(xyz), sample_max, replace=False)]
    sub = xyz[voxel_downsample(xyz, voxel)]
    eps = voxel * 1.5
    planes = detect_planes(sub, eps, rng)
    clusters = cluster_normals(planes)
    g = estimate_gravity(clusters, total=len(sub), planes=planes)

    R_g = rotation_aligning(g, np.array([0.0, 0.0, 1.0]))
    rot = xyz @ R_g.T
    # 水平主轴(PCA)旋到 X:建筑长轴≈东,方位角对齐仅影响 E/N 语义美化
    xy = rot[:, :2] - rot[:, :2].mean(axis=0)
    sxx, syy, sxy = (xy * xy).sum(axis=0)[0], (xy * xy).sum(axis=0)[1], (xy[:, 0] * xy[:, 1]).sum()
    theta = 0.5 * np.arctan2(2.0 * sxy, sxx - syy)
    c, s = np.cos(theta), np.sin(theta)
    R_z = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])  # -θ
    R = R_z @ R_g

    aligned = xyz @ R.T
    height_model = None
    # 极性校正(平面级 + 不对称性):最大水平面 = 地面(铺装面积恒大于屋顶),
    # 全点云质心须在地面之上(g 指向屋顶),否则翻转。反极性合并簇不可用于此判。
    cos15 = np.cos(np.radians(15.0))
    horiz = [p for p in planes if abs(float(p["normal"] @ g)) >= cos15]
    flipped = False
    if horiz:
        def _h(p: dict) -> float:
            return float(xyz[p["idx"]].mean(axis=0) @ g)

        def _area(p: dict) -> float:
            rel = xyz[p["idx"]] - xyz[p["idx"]].mean(axis=0)
            axes = rel - np.outer(rel @ p["normal"], p["normal"])
            return float(np.sqrt((axes**2).sum(axis=1).max()) ** 2)  # 内点横向跨度² ~ 面积

        ground = max(horiz, key=_area)
        center_all = float(xyz.mean(axis=0) @ g)
        if center_all < _h(ground):  # 质心在「地面」之下 → g 指向地下
            g = -g
            R = R @ np.diag([1.0, -1.0, -1.0])  # 绕 X 翻 180°:Z 反向,保右手
            aligned = xyz @ R.T
            flipped = True
        h_ground = _h(ground)
        area_ground = _area(ground)
        roof_hs = [_h(p) for p in horiz if _area(p) >= 0.25 * area_ground and _h(p) > h_ground + eps]
        if roof_hs:
            height_model = max(roof_hs) - h_ground  # 屋顶大平面-地面(树冠碎片被面积门槛滤除)
    if height_model is None or height_model <= 0:
        z_lo, z_hi = np.percentile(aligned[:, 2], 2), np.percentile(aligned[:, 2], 98)
        height_model = float(z_hi - z_lo)
    scale = float(target_height_m / height_model)

    return {
        "R": [[round(float(v), 8) for v in row] for row in R],
        "scale": round(scale, 6),
        "evidence": {
            "points_input": int(len(xyz)),
            "voxel_model_units": round(voxel, 5),
            "planes_found": len(planes),
            "gravity_polarity_flipped": flipped,
            "height_model_units": round(height_model, 4),
            "target_height_m": target_height_m,
            "aligned_extent_m": [round(float(v), 2) for v in
                                 (np.ptp(aligned, axis=0) * scale)],
        },
    }


def load_transform(report: dict) -> tuple[np.ndarray, float]:
    """JSON → (R, scale),校验形状/正交性。"""
    R = np.asarray(report["R"], dtype=np.float64)
    scale = float(report["scale"])
    if R.shape != (3, 3) or not np.allclose(R @ R.T, np.eye(3), atol=1e-5) or scale <= 0:
        raise ValueError("变换非法:R 须 3x3 正交,scale 须为正")
    return R, scale


def main() -> None:
    ap = argparse.ArgumentParser(description="竖轴对齐+米制推定缩放参数估计(票 44)")
    ap.add_argument("--fused", required=True, help="COLMAP stereo_fusion fused.ply")
    ap.add_argument("--out", required=True, help="输出 JSON 路径")
    ap.add_argument("--target-height-m", type=float, default=16.0,
                    help="推定目标高度(米);默认 16=南楼 4 主层+坡顶阁楼量级口径")
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    xyz, rgb = read_binary_ply_points(Path(args.fused))
    if xyz is None or len(xyz) == 0:
        raise SystemExit(f"fused.ply 无顶点:{args.fused}")
    result = estimate_similarity(xyz, args.target_height_m, seed=args.seed)
    result["fused"] = str(args.fused).replace("\\", "/")
    result["n_points_total"] = int(len(xyz))
    Path(args.out).write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    ev = result["evidence"]
    print(f"重力对齐参数已写 {args.out}")
    print(f"  平面簇 {ev['planes_found']} 个,尺度 = {result['scale']:.4f}")
    print(f"  对齐后量级(米): {ev['aligned_extent_m']}(目标高 {ev['target_height_m']}m 推定)")


if __name__ == "__main__":
    main()
