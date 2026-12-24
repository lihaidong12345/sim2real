"""Mill19 三角化初始化点云(替代 random init,修 30k 训练糊团问题)。

背景:位姿已知且经 SIFT 两视图验证(相邻帧旋转差 <1°),数据集无 SfM 点云,
random init 200k 在 ±1.43 立方内落于建筑表面者过稀,30k 训练收敛成糊团
(train PSNR 13.8)。本脚本用相邻帧(stride 8)SIFT 匹配 + 已知位姿三角化,
生成真实几何的初始化点云,写回 sparse/0/points3D.bin,训练改 init_type=sfm。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_sfm_init.py
输入: datasets/mill19-colmap/{sparse/0,images_4} + datasets/building-pixsfm
输出: datasets/mill19-colmap/sparse/0/points3D.bin(覆盖哑点)
      datasets/mill19-colmap/sfm_init_preview.npy(调试图)
"""
import concurrent.futures
import json
import os
import struct
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mill19_to_colmap import DATA_FACTOR, OUT, ROOT, load_all, convert_cameras  # noqa: E402

IMG4 = os.path.join(OUT, f"images_{DATA_FACTOR}")
STRIDE = 8
SIFT_NFEAT = 3000
RANSAC_THR_NORM = 0.001  # 归一化坐标(≈0.75px@f4)
REPROJ_MAX_PX = 1.0      # factor-4 像素
MIN_ANGLE_DEG = 1.0      # 三角化基线角下限
VOXEL = 0.004            # 归一化系体素去重(≈0.9m)
MAX_POINTS = 600_000


def K4_matrix():
    return np.array([[2981.55126953125, 0, 2304.0], [0, 2981.55126953125, 1728.0], [0, 0, 1]]) / DATA_FACTOR


def process_pair(task):
    """一对帧:SIFT 匹配 → 用已知位姿三角化 → 过滤。返回 (N,6) [xyz rgb err]。"""
    name_a, name_b, w2c_a, w2c_b = task
    K = K4_matrix()
    P1 = K @ w2c_a[:3]
    P2 = K @ w2c_b[:3]
    sift = cv2.SIFT_create(nfeatures=SIFT_NFEAT)
    color_a = cv2.imread(os.path.join(IMG4, name_a + ".png"), cv2.IMREAD_COLOR)
    color_b = cv2.imread(os.path.join(IMG4, name_b + ".png"), cv2.IMREAD_COLOR)
    if color_a is None or color_b is None:
        return np.zeros((0, 7))
    ia = cv2.cvtColor(color_a, cv2.COLOR_BGR2GRAY)
    ib = cv2.cvtColor(color_b, cv2.COLOR_BGR2GRAY)
    ca, da = sift.detectAndCompute(ia, None)
    cb, db = sift.detectAndCompute(ib, None)
    if da is None or db is None or len(ca) < 50:
        return np.zeros((0, 7))
    bf = cv2.BFMatcher()
    good = [m for m, n in bf.knnMatch(da, db, k=2) if m.distance < 0.75 * n.distance]
    if len(good) < 50:
        return np.zeros((0, 7))
    p1 = np.float32([ca[m.queryIdx].pt for m in good])
    p2 = np.float32([cb[m.trainIdx].pt for m in good])

    # 紧 RANSAC 剔除误匹配(注意 findEssentialMat threshold 是归一化坐标单位)
    Ki = np.linalg.inv(K)
    n1 = (Ki @ np.c_[p1, np.ones(len(p1))].T).T
    n1 = n1[:, :2] / n1[:, 2:3]
    n2 = (Ki @ np.c_[p2, np.ones(len(p2))].T).T
    n2 = n2[:, :2] / n2[:, 2:3]
    _, mask = cv2.findEssentialMat(n1, n2, 1.0, (0, 0), cv2.RANSAC, 0.999, threshold=0.001)
    inl = mask.ravel() > 0
    if inl.sum() < 50:
        return np.zeros((0, 7))
    p1, p2 = p1[inl], p2[inl]

    X_h = cv2.triangulatePoints(P1, P2, p1.T, p2.T)
    X = (X_h[:3] / X_h[3]).T
    # 深度(两机位)与重投影误差
    d1 = (w2c_a[:3] @ np.c_[X, np.ones(len(X))].T).T[:, 2]
    d2 = (w2c_b[:3] @ np.c_[X, np.ones(len(X))].T).T[:, 2]
    proj1 = (P1 @ np.c_[X, np.ones(len(X))].T).T
    proj2 = (P2 @ np.c_[X, np.ones(len(X))].T).T
    e1 = np.linalg.norm(proj1[:, :2] / proj1[:, 2:3] - p1, axis=1)
    e2 = np.linalg.norm(proj2[:, :2] / proj2[:, 2:3] - p2, axis=1)
    # 基线角
    ray1 = X - w2c_a[:3, 3]
    ray2 = X - w2c_b[:3, 3]
    cosang = (ray1 * ray2).sum(1) / (np.linalg.norm(ray1, axis=1) * np.linalg.norm(ray2, axis=1) + 1e-12)
    ang = np.degrees(np.arccos(np.clip(cosang, -1, 1)))

    ok = (d1 > 0) & (d2 > 0) & (e1 < REPROJ_MAX_PX) & (e2 < REPROJ_MAX_PX) & (ang > MIN_ANGLE_DEG)
    if not ok.any():
        return np.zeros((0, 7))
    Xo = X[ok]
    eo = np.maximum(e1[ok], e2[ok])[:, None]
    # 颜色取 A 图特征点(BGR→RGB)
    ui = np.round(p1[ok]).astype(int)
    h, w = ia.shape
    ui[:, 0] = np.clip(ui[:, 0], 0, w - 1)
    ui[:, 1] = np.clip(ui[:, 1], 0, h - 1)
    bgr = color_a[ui[:, 1], ui[:, 0]].astype(np.float64)
    rgb = bgr[:, ::-1]
    out = np.c_[Xo, rgb, eo]
    return out


def main():
    t0 = time.time()
    names, c2ws_metric, K, size, dists, scale = load_all()
    c2ws_cv, _, _ = convert_cameras(c2ws_metric)
    train_names = [n for n in names if int(n) % 97 != 0]
    name_to_c2w = {n: c2ws_cv[i] for i, n in enumerate(names)}

    pairs = []
    for j in range(len(train_names) - STRIDE):
        a, b = train_names[j], train_names[j + STRIDE]
        if int(b) - int(a) != STRIDE:
            continue  # 跨 val 缺口不配对
        w2c_a = np.linalg.inv(np.vstack([name_to_c2w[a], [0, 0, 0, 1]]))
        w2c_b = np.linalg.inv(np.vstack([name_to_c2w[b], [0, 0, 0, 1]]))
        pairs.append((a, b, w2c_a, w2c_b))
    print(f"[1] 配对 {len(pairs)} 对(stride={STRIDE}, 帧间隔 97 的 val 断口已跳过)")

    all_pts = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=8) as pool:
        for i, pts in enumerate(pool.map(process_pair, pairs, chunksize=8)):
            all_pts.append(pts)
            if (i + 1) % 200 == 0:
                got = sum(len(p) for p in all_pts)
                print(f"  {i + 1}/{len(pairs)} 对,累计 {got} 点")
    raw = np.vstack([p for p in all_pts if len(p)])
    print(f"[2] 三角化原始点 {len(raw)} (过滤: 重投影<{REPROJ_MAX_PX}px@f4, 角度>{MIN_ANGLE_DEG}°, 双正深度), "
          f"耗时 {time.time() - t0:.0f}s")

    # 体素去重: 按误差升序遍历,每体素保留误差最小者
    order = np.argsort(raw[:, 6])
    keys_sorted = np.floor(raw[order, :3] / VOXEL).astype(np.int64)
    _, keep = np.unique(keys_sorted, axis=0, return_index=True)
    pts = raw[order][keep]
    if len(pts) > MAX_POINTS:
        sel = np.random.RandomState(0).choice(len(pts), MAX_POINTS, replace=False)
        pts = pts[sel]
    print(f"[3] 体素去重(voxel={VOXEL})→ {len(pts)} 点;范围 "
          f"x[{pts[:,0].min():.2f},{pts[:,0].max():.2f}] y[{pts[:,1].min():.2f},{pts[:,1].max():.2f}] "
          f"z[{pts[:,2].min():.2f},{pts[:,2].max():.2f}]")

    sparse = os.path.join(OUT, "sparse", "0")
    with open(os.path.join(sparse, "points3D.bin"), "wb") as f:
        f.write(struct.pack("<Q", len(pts)))
        for pid, (x, y, z, r, g, b, _e) in enumerate(pts, start=1):
            f.write(struct.pack("<Q3d3BdQ", pid, x, y, z,
                                int(np.clip(r, 0, 255)), int(np.clip(g, 0, 255)), int(np.clip(b, 0, 255)),
                                1.0, 0))
    np.save(os.path.join(OUT, "sfm_init_preview.npy"), pts[:, :6])
    print(f"[4] points3D.bin 已写 {os.path.getsize(os.path.join(sparse, 'points3D.bin')) // 1024}KB, "
          f"总耗时 {time.time() - t0:.0f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
