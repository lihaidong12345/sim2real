"""Mill19 平移恢复:已知旋转(实测可靠)+ KLT 极线方向约束 → LS 解相机中心。

背景:building-pixsfm 元数据位姿多视角不自洽(KLT 真实对应点上 E Sampson 1-10px,
自由 F 0.05px;旋转与图像吻合 0.33°,轨迹内部平滑)——元数据平移与旋转不匹配,
且与转换链无关(刚性变换不变量)。本脚本固定旋转,用相邻+跨步帧对的 KLT 跟踪
(双向一致 + 紧 F-RANSAC)提取极点方向约束 (c_i-c_j) ∥ R_j^T·e2,以 cross 积
二次型线性 LS 解全部相机中心;先验锚定标度/规范,留出对(stride 16)验证。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_fix_translation.py
输出: datasets/mill19-colmap/sparse/0/{images.bin,points3D.bin}(位姿修正+重三角化)
      datasets/mill19-colmap/poses_fixed.npz + meta.json 增补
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
from mill19_to_colmap import (DATA_FACTOR, OUT, ROOT, convert_cameras,  # noqa: E402
                              load_all, write_colmap_binary)
from mill19_sfm_init import MAX_POINTS, VOXEL, process_pair  # noqa: E402

STRIDES = {1: 1, 8: 1, 32: 1, 128: 4}   # stride -> anchor 抽样步距
VERIFY_STRIDE = 16
PRIOR_EPS_LIST = [1e-5, 1e-4, 1e-3]     # × 平均权重,扫参用留出集选


def klt_pair(task):
    """一对帧:KLT 双向一致跟踪 → 紧 F-RANSAC → 归一化系极点方向 + 内点数。
    返回 (a, b, u_world(未定号), weight, n1_inl, n2_inl)。"""
    a, b, R_j = task
    K4 = np.array([[2981.55126953125, 0, 2304.0], [0, 2981.55126953125, 1728.0], [0, 0, 1]]) / DATA_FACTOR
    Ki = np.linalg.inv(K4)
    IMG4 = os.path.join(OUT, f"images_{DATA_FACTOR}")
    ia = cv2.cvtColor(cv2.imread(os.path.join(IMG4, a + ".png")), cv2.COLOR_BGR2GRAY)
    ib = cv2.cvtColor(cv2.imread(os.path.join(IMG4, b + ".png")), cv2.COLOR_BGR2GRAY)
    if ia is None or ib is None:
        return None
    p0 = cv2.goodFeaturesToTrack(ia, 2500, 0.01, 7, blockSize=7)
    if p0 is None:
        return None
    p1, st, _ = cv2.calcOpticalFlowPyrLK(ia, ib, p0, None, winSize=(31, 5), maxLevel=4,
                                         criteria=(cv2.TM_CCOEFF_NORMED, 30, 0.01))
    p0b, st2, _ = cv2.calcOpticalFlowPyrLK(ib, ia, p1, None, winSize=(31, 5), maxLevel=4,
                                           criteria=(cv2.TM_CCOEFF_NORMED, 30, 0.01))
    ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm(p0 - p0b, axis=2).ravel() < 0.7)
    q1 = p0[ok].reshape(-1, 2)
    q2 = p1[ok].reshape(-1, 2)
    if len(q1) < 80:
        return None
    n1 = (Ki @ np.c_[q1, np.ones(len(q1))].T).T
    n1 = n1[:, :2] / n1[:, 2:3]
    n2 = (Ki @ np.c_[q2, np.ones(len(q2))].T).T
    n2 = n2[:, :2] / n2[:, 2:3]
    F, mask = cv2.findFundamentalMat(n1, n2, cv2.RANSAC, 0.001, 0.999)
    if F is None or mask is None or mask.sum() < 60:
        return None
    inl = mask.ravel() > 0
    _, _, vt = np.linalg.svd(F)
    e2 = vt[-1]
    e2 = e2 / np.linalg.norm(e2)
    u_world = R_j @ e2  # (c_a - c_b) 的世界方向(未定号);c2w: 相机系→世界系
    return (a, b, u_world, float(inl.sum()), n1[inl], n2[inl])


def solve_centers(names, c2ws_init, constraints, prior_eps):
    """cross 积方向约束 LS: min Σ w||(c_i-c_j)×u||² + εΣ||c_i-c_i^init||²,c_0 固定。"""
    N = len(names)
    idx = {n: i for i, n in enumerate(names)}
    W_list = []
    for a, b, u, w in constraints:
        i, j = idx[a], idx[b]
        K3 = w * (np.eye(3) - np.outer(u, u))
        W_list.append((i, j, K3))
    w_bar = np.mean([w for _, _, _, w in constraints])
    eps = prior_eps * w_bar
    M = np.zeros((3 * N, 3 * N))
    for i, j, K3 in W_list:
        M[3 * i:3 * i + 3, 3 * i:3 * i + 3] += K3
        M[3 * j:3 * j + 3, 3 * j:3 * j + 3] += K3
        M[3 * i:3 * i + 3, 3 * j:3 * j + 3] -= K3
        M[3 * j:3 * j + 3, 3 * i:3 * i + 3] -= K3
    rhs = np.zeros(3 * N)
    C_init = c2ws_init[:, :3, 3]
    for i in range(1, N):
        M[3 * i:3 * i + 3, 3 * i:3 * i + 3] += eps * np.eye(3)
        rhs[3 * i:3 * i + 3] += eps * C_init[i]
    # 规范固定: c_0 = init
    M[:3, :] = 0
    M[:, :3] = 0
    M[:3, :3] = np.eye(3)
    rhs[:3] = C_init[0]
    C = np.linalg.solve(M, rhs).reshape(N, 3)
    return C


def main():
    t0 = time.time()
    names, c2ws_metric, K, size, dists, scale = load_all()
    c2ws_init, _, _ = convert_cameras(c2ws_metric)
    R_all = {n: c2ws_init[i][:3, :3] for i, n in enumerate(names)}
    C_init = c2ws_init[:, :3, 3].copy()
    print(f"[1] 位姿 {len(names)}, 先验中心载入")

    # 配对(全 1940 连续索引,跨 val 断口跳过)
    ints = np.array([int(n) for n in names])
    pairs = []
    for stride, anchor_step in STRIDES.items():
        for k in range(0, len(names) - stride, anchor_step):
            a, b = names[k], names[k + stride]
            if ints[k + stride] - ints[k] != stride:
                continue
            pairs.append((a, b, R_all[b]))
    verify_pairs = [(a, b, R_all[b]) for a, b in
                    [(names[k], names[k + VERIFY_STRIDE]) for k in range(0, len(names) - VERIFY_STRIDE, 11)]
                    if ints[k + VERIFY_STRIDE] - ints[k] == VERIFY_STRIDE]
    print(f"[2] 约束对 {len(pairs)}(strides {list(STRIDES)}),留出验证对 {len(verify_pairs)}(stride {VERIFY_STRIDE})")

    with concurrent.futures.ProcessPoolExecutor(max_workers=8) as pool:
        results = [r for r in pool.map(klt_pair, pairs, chunksize=4) if r is not None]
        v_results = [r for r in pool.map(klt_pair, verify_pairs, chunksize=4) if r is not None]
    print(f"[3] KLT 完成: 约束 {len(results)} 对,留出 {len(v_results)} 对,耗时 {time.time() - t0:.0f}s")

    def sampson_of(c2ws, res):
        errs = []
        for a, b, _, _, n1, n2 in res:
            R1, R2 = c2ws[idx[a]][:3, :3], c2ws[idx[b]][:3, :3]
            c1, c2 = c2ws[idx[a]][:3, 3], c2ws[idx[b]][:3, 3]
            R21 = R2 @ R1.T
            t21 = R2 @ (c1 - c2)
            t21 = t21 / np.linalg.norm(t21)
            E = np.array([[0, -t21[2], t21[1]], [t21[2], 0, -t21[0]], [-t21[1], t21[0], 0]]) @ R21
            p1h = np.c_[n1, np.ones(len(n1))]
            p2h = np.c_[n2, np.ones(len(n2))]
            l1 = (E @ p1h.T).T
            l2 = (E.T @ p2h.T).T
            s = np.abs((p2h * l1).sum(1)) / np.sqrt(l1[:, 0] ** 2 + l1[:, 1] ** 2 + l2[:, 0] ** 2 + l2[:, 1] ** 2 + 1e-12)
            errs.append(np.median(s) * 745)
        return np.array(errs)

    idx = {n: i for i, n in enumerate(names)}
    before = sampson_of(c2ws_init, v_results)
    print(f"[4] 修正前留出 Sampson: 中位 {np.median(before):.2f}px p90 {np.percentile(before, 90):.2f}px")

    best = None
    for eps in PRIOR_EPS_LIST:
        C_try = C_init.copy()
        for it in range(2):  # 两轮定号+求解
            cons = []
            for a, b, u, w, _, _ in results:
                d = C_try[idx[a]] - C_try[idx[b]]
                sgn = 1.0 if d @ u >= 0 else -1.0
                cons.append((a, b, sgn * u, w))
            C_try = solve_centers(names, c2ws_init, cons, eps)
        c2ws_try = c2ws_init.copy()
        c2ws_try[:, :3, 3] = C_try
        errs = sampson_of(c2ws_try, v_results)
        drift = np.linalg.norm(C_try - C_init, axis=1)
        print(f"    eps={eps:g}: 留出 Sampson 中位 {np.median(errs):.2f}px p90 {np.percentile(errs, 90):.2f}px | "
              f"中心位移 中位 {np.median(drift) * 225:.1f}m p90 {np.percentile(drift, 90) * 225:.1f}m")
        if best is None or np.median(errs) < best[0]:
            best = (np.median(errs), eps, c2ws_try, errs)
    med, eps_best, c2ws_fixed, errs = best
    print(f"[5] 选定 eps={eps_best:g}: 留出 Sampson 中位 {med:.2f}px(修正前 {np.median(before):.2f}px)")
    if med >= np.median(before):
        print("!! 修正未改善,中止不写盘")
        return 1

    # 写修正位姿
    write_colmap_binary(OUT, names, c2ws_fixed, K, size)
    np.savez(os.path.join(OUT, "poses_fixed.npz"), names=np.array(names), c2ws=c2ws_fixed)

    # 用修正位姿重三角化初始化点云
    names_sorted = names
    train_names = [n for n in names_sorted if int(n) % 97 != 0]
    name_to_c2w = {n: c2ws_fixed[i] for i, n in enumerate(names_sorted)}
    pairs_t = []
    for j in range(len(train_names) - 8):
        a, b = train_names[j], train_names[j + 8]
        if int(b) - int(a) != 8:
            continue
        w2c_a = np.linalg.inv(np.vstack([name_to_c2w[a], [0, 0, 0, 1]]))
        w2c_b = np.linalg.inv(np.vstack([name_to_c2w[b], [0, 0, 0, 1]]))
        pairs_t.append((a, b, w2c_a, w2c_b))
    with concurrent.futures.ProcessPoolExecutor(max_workers=8) as pool:
        all_pts = [p for p in pool.map(process_pair, pairs_t, chunksize=8) if len(p)]
    raw = np.vstack(all_pts)
    order = np.argsort(raw[:, 6])
    keys_sorted = np.floor(raw[order, :3] / VOXEL).astype(np.int64)
    _, keep = np.unique(keys_sorted, axis=0, return_index=True)
    pts = raw[order][keep]
    if len(pts) > MAX_POINTS:
        sel = np.random.RandomState(0).choice(len(pts), MAX_POINTS, replace=False)
        pts = pts[sel]
    print(f"[6] 重三角化 {len(raw)} 原始点 → 去重 {len(pts)};范围 "
          f"x[{pts[:,0].min():.2f},{pts[:,0].max():.2f}] y[{pts[:,1].min():.2f},{pts[:,1].max():.2f}] "
          f"z[{pts[:,2].min():.2f},{pts[:,2].max():.2f}]")
    sparse = os.path.join(OUT, "sparse", "0")
    with open(os.path.join(sparse, "points3D.bin"), "wb") as f:
        f.write(struct.pack("<Q", len(pts)))
        for pid, (x, y, z, r, g, b, _e) in enumerate(pts, start=1):
            f.write(struct.pack("<Q3d3BdQ", pid, x, y, z,
                                int(np.clip(r, 0, 255)), int(np.clip(g, 0, 255)), int(np.clip(b, 0, 255)), 1.0, 0))

    with open(os.path.join(OUT, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    meta["translation_recovery"] = {
        "why": "数据集元数据平移与旋转多视角不自洽(KLT 实证),旋转可信故仅重解中心",
        "method": "KLT 双向一致跟踪 + 紧 F-RANSAC 极点方向约束 (c_i-c_j)∥R_j^T e2,cross 积 LS + 先验锚定",
        "pairs": f"strides {sorted(STRIDES)} 共 {len(results)} 对;留出 stride {VERIFY_STRIDE} {len(v_results)} 对",
        "prior_eps": eps_best,
        "holdout_sampson_px": {"before_median": float(np.median(before)), "after_median": float(med),
                               "after_p90": float(np.percentile(errs, 90))},
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    with open(os.path.join(OUT, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print(f"[7] 已写修正 images.bin/points3D.bin/poses_fixed.npz/meta.json。总耗时 {time.time() - t0:.0f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
