"""COLMAP 建图结果 → Mill19 训练包后处理(Windows venv,无 pycolmap 依赖)。

链路:colmap model_converter 出 TXT(规避旧 pycolmap 读不动 COLMAP 4.2 二进制的风险)
→ 解析并修正(图名 png→jpg、SIMPLE_RADIAL→PINHOLE、K×4 回写全分辨率)
→ KLT 终审门禁(双向一致跟踪点上 Sampson 极距)
→ 写训练 sparse/0(cameras/images/points3D 二进制,格式同 mill19_to_colmap)。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_colmap_postprocess.py
  默认审计 colmap_ws/sparse_global/0 并写训练包;审计其他模型(如增量 mapper 产物):
  ... mill19_colmap_postprocess.py --model colmap_ws/sparse_incr/0 \
      --txt colmap_ws/sparse_incr_txt --out <训练包sparse目录> [--no-write]
"""
from pathlib import Path
import argparse
import os
import struct
import subprocess
import sys

import cv2
import numpy as np

WS = str(Path(__file__).resolve().parents[2] / "datasets/mill19-colmap/colmap_ws")
TRAIN = str(Path(__file__).resolve().parents[2] / "datasets/mill19-colmap")
IMG4 = os.path.join(TRAIN, "images_4")
COLMAP = str(Path(__file__).resolve().parents[2] / "tools/bin/colmap.exe")
DATA_FACTOR = 4
KLT_SAMPSON_GATE_PX = 1.5


def rot_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        qw, qx, qy, qz = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] >= R[1, 1] and R[0, 0] >= R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw, qx, qy, qz = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] >= R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw, qx, qy, qz = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw, qx, qy, qz = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([qw, qx, qy, qz])
    return q / np.linalg.norm(q)


def parse_txt(txt_dir):
    cams = {}
    with open(os.path.join(txt_dir, "cameras.txt"), encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            d = line.split()
            cams[int(d[0])] = (d[1], int(d[2]), int(d[3]), list(map(float, d[4:])))
    imgs = {}
    with open(os.path.join(txt_dir, "images.txt"), encoding="utf-8") as f:
        lines = [l.strip() for l in f if l.strip() and not l.startswith("#")]
    for i in range(0, len(lines), 2):
        d = lines[i].split()
        iid = int(d[0])
        q = np.array(list(map(float, d[1:5])))
        t = np.array(list(map(float, d[5:8])))
        cid = int(d[8])
        name = d[9][:-4]  # 去 .png
        imgs[name] = {"q": q, "t": t, "camera_id": cid}
    pts, colors = [], []
    with open(os.path.join(txt_dir, "points3D.txt"), encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            d = line.split()
            pts.append(list(map(float, d[1:4])))
            colors.append(list(map(int, d[4:7])))
    return cams, imgs, np.array(pts), np.array(colors, dtype=np.uint8)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=None, help="COLMAP 模型目录(二进制),默认 sparse_global/0")
    ap.add_argument("--txt", default=None, help="model_converter TXT 输出目录,默认 colmap_ws/sparse_txt")
    ap.add_argument("--out", default=None, help="训练 sparse 输出目录,默认 <TRAIN>/sparse")
    ap.add_argument("--gate", type=float, default=KLT_SAMPSON_GATE_PX)
    ap.add_argument("--no-write", action="store_true", help="只跑 KLT 终审,不写训练包")
    args = ap.parse_args()

    sparse_bin = args.model or os.path.join(WS, "sparse_global", "0")
    if not os.path.isdir(sparse_bin):
        sparse_bin = os.path.join(WS, "sparse", "0")
    if not os.path.isdir(sparse_bin):
        print("无 sparse_global/0 与 sparse/0")
        return 1
    txt_dir = args.txt or os.path.join(WS, "sparse_txt")
    if not os.path.exists(os.path.join(txt_dir, "images.txt")):
        os.makedirs(txt_dir, exist_ok=True)
        subprocess.run([COLMAP, "model_converter", "--input_path", sparse_bin,
                        "--output_path", txt_dir, "--output_type", "TXT"],
                       check=True, capture_output=True)
    cams, imgs, points, colors = parse_txt(txt_dir)
    model, W, H, params = next(iter(cams.values()))
    print(f"[1] 模型 {sparse_bin}: {len(imgs)} 图, {len(points)} 点, 相机 {model} {W}x{H} params={params}")
    assert model == "SIMPLE_RADIAL", model
    f, cx, cy, k1 = params
    print(f"    自标定 f={f:.2f} cx={cx:.1f} cy={cy:.1f} k1={k1:.5f}")
    if abs(k1) > 0.05:
        print(f"!! k1={k1:.4f} 偏大(图应已去畸变),先检查")
        return 1

    # KLT 终审
    K4 = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
    Ki = np.linalg.inv(K4)

    def sampson(E, p1, p2):
        p1h = np.c_[p1, np.ones(len(p1))]
        p2h = np.c_[p2, np.ones(len(p2))]
        l1 = (E @ p1h.T).T
        l2 = (E.T @ p2h.T).T
        return np.abs((p2h * l1).sum(1)) / np.sqrt(
            l1[:, 0] ** 2 + l1[:, 1] ** 2 + l2[:, 0] ** 2 + l2[:, 1] ** 2 + 1e-12)

    c2w_of = {}
    for name, d in imgs.items():
        qw, qx, qy, qz = d["q"] / np.linalg.norm(d["q"])
        R = np.eye(3) + 2 * np.array((
            (-qy * qy - qz * qz, qx * qy - qz * qw, qx * qz + qy * qw),
            (qx * qy + qz * qw, -qx * qx - qz * qz, qy * qz - qx * qw),
            (qx * qz - qy * qw, qy * qz + qx * qw, -qx * qx - qy * qy)))
        # COLMAP images.txt 存 w2c(q,t);c2w = inv
        c2w = np.eye(4)
        c2w[:3, :3] = R.T
        c2w[:3, 3] = -R.T @ d["t"]
        c2w_of[name] = c2w
    sorted_names = sorted(c2w_of)
    ints = {n: int(n) for n in sorted_names}

    def w2c(n):
        return np.linalg.inv(c2w_of[n])

    errs = []
    for k in range(0, len(sorted_names) - 16, max(1, len(sorted_names) // 30)):
        for st in (1, 8):
            a, b = sorted_names[k], sorted_names[k + st]
            if abs(ints[b] - ints[a]) != st:
                continue
            ia = cv2.cvtColor(cv2.imread(os.path.join(IMG4, a + ".png")), cv2.COLOR_BGR2GRAY)
            ib = cv2.cvtColor(cv2.imread(os.path.join(IMG4, b + ".png")), cv2.COLOR_BGR2GRAY)
            p0 = cv2.goodFeaturesToTrack(ia, 2000, 0.01, 7, blockSize=7)
            if p0 is None:
                continue
            p1, stt, _ = cv2.calcOpticalFlowPyrLK(ia, ib, p0, None, winSize=(31, 5), maxLevel=4,
                                                  criteria=(cv2.TM_CCOEFF_NORMED, 30, 0.01))
            p0b, stt2, _ = cv2.calcOpticalFlowPyrLK(ib, ia, p1, None, winSize=(31, 5), maxLevel=4,
                                                    criteria=(cv2.TM_CCOEFF_NORMED, 30, 0.01))
            ok = (stt.ravel() == 1) & (stt2.ravel() == 1) & (np.linalg.norm(p0 - p0b, axis=2).ravel() < 0.7)
            q1 = p0[ok].reshape(-1, 2)
            q2 = p1[ok].reshape(-1, 2)
            if len(q1) < 80:
                continue
            n1 = (Ki @ np.c_[q1, np.ones(len(q1))].T).T
            n1 = n1[:, :2] / n1[:, 2:3]
            n2 = (Ki @ np.c_[q2, np.ones(len(q2))].T).T
            n2 = n2[:, :2] / n2[:, 2:3]
            c1, c2 = c2w_of[a], c2w_of[b]
            # x2 = R_c2ᵀ R_c1 x1 + R_c2ᵀ(c1-c2)(由 x_cam=R_c2wᵀ(x_w-c) 推导;
            # 曾误写 R_c2 R_c1ᵀ 转置版→E 系统性错→审计假报 3-5px,2026-09-21 修正)
            R21 = c2[:3, :3].T @ c1[:3, :3]
            t21 = c2[:3, :3].T @ (c1[:3, 3] - c2[:3, 3])
            t21 = t21 / np.linalg.norm(t21)
            E = np.array([[0, -t21[2], t21[1]], [t21[2], 0, -t21[0]], [-t21[1], t21[0], 0]]) @ R21
            E_cv, mask = cv2.findEssentialMat(n1, n2, 1.0, (0, 0), cv2.RANSAC, 0.999, threshold=0.001)
            inl = mask.ravel() > 0
            errs.append(np.median(sampson(E, n1[inl], n2[inl])) * f)
    errs = np.array(errs)
    med = float(np.median(errs))
    print(f"[2] KLT 终审({len(errs)} 对): 该模型 Sampson 中位 {med:.2f}px "
          f"p90 {np.percentile(errs, 90):.2f}px(元数据位姿曾 1-10px)")
    if args.no_write:
        print("[3] --no-write,仅审计不写训练包")
        return 0
    if med > args.gate:
        print(f"! 超门禁 {args.gate}px(仅提示,继续写包;是否采用看渲染裁判)")

    # 写训练 sparse/0(PINHOLE, 全分辨率 K)
    out = args.out or os.path.join(TRAIN, "sparse")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "cameras.bin"), "wb") as fo:
        fo.write(struct.pack("<Q", 1))
        fo.write(struct.pack("<IiQQ", 1, 1, W * DATA_FACTOR, H * DATA_FACTOR))
        fo.write(struct.pack("<4d", f * DATA_FACTOR, f * DATA_FACTOR, cx * DATA_FACTOR, cy * DATA_FACTOR))
    with open(os.path.join(out, "images.bin"), "wb") as fo:
        fo.write(struct.pack("<Q", len(imgs)))
        for i, name in enumerate(sorted_names, start=1):
            d = imgs[name]
            q = d["q"] / np.linalg.norm(d["q"])
            fo.write(struct.pack("<I4d3dI", i, *q, *d["t"], 1))
            fo.write(name.encode("ascii") + b".jpg\x00")
            fo.write(struct.pack("<Q", 0))
    with open(os.path.join(out, "points3D.bin"), "wb") as fo:
        fo.write(struct.pack("<Q", len(points)))
        for pid in range(len(points)):
            fo.write(struct.pack("<Q3d3BdQ", pid + 1, *points[pid],
                                 int(colors[pid][0]), int(colors[pid][1]), int(colors[pid][2]), 1.0, 0))
    print(f"[3] 已写 {out}: cameras/images/points3D({len(points)} 个真实 SfM 点)")
    print("    下一步: WSL 训练目录换 sparse → init_type=sfm 重训")
    return 0


if __name__ == "__main__":
    sys.exit(main())
