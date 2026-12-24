"""Mill19 KLT 审计对的噪声地板测定(票51 候选 d 前置判定,2026-09-21)。

同 mill19_colmap_postprocess 的审计口径(36 对,stride 1/8,KLT 双向一致),
每对额外算两个自由模型对照:
  - free E(findEssentialMat 紧 RANSAC,归一化坐标):纯对应几何,无位姿假设;
  - free F(findFundamentalMat,像素坐标):同上,交叉验证。
判读:free 中位 << 模型中位 ⇒ 3.22px 是真位姿误差,位姿精修(d)有空间;
      free 中位 ≈ 模型中位 ⇒ 对应点自身不一致(RS/漂移),任何位姿集都过不了门。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_klt_noisefloor.py <sparse模型目录>
"""
from pathlib import Path
import os
import subprocess
import sys

import cv2
import numpy as np

WS = str(Path(__file__).resolve().parents[2] / "datasets/mill19-colmap/colmap_ws")
IMG4 = str(Path(__file__).resolve().parents[2] / "datasets/mill19-colmap/images_4")
COLMAP = str(Path(__file__).resolve().parents[2] / "tools/bin/colmap.exe")


def sampson(F, p1, p2):
    p1h = np.c_[p1, np.ones(len(p1))]
    p2h = np.c_[p2, np.ones(len(p2))]
    l1 = (F @ p1h.T).T
    l2 = (F.T @ p2h.T).T
    return np.abs((p2h * l1).sum(1)) / np.sqrt(
        l1[:, 0] ** 2 + l1[:, 1] ** 2 + l2[:, 0] ** 2 + l2[:, 1] ** 2 + 1e-12)


def parse_txt(txt_dir):
    with open(os.path.join(txt_dir, "cameras.txt"), encoding="utf-8") as f:
        for line in f:
            if line.strip() and not line.startswith("#"):
                d = line.split()
                f_, cx, cy, k1 = map(float, d[4:])
    imgs = {}
    with open(os.path.join(txt_dir, "images.txt"), encoding="utf-8") as f:
        lines = [l.strip() for l in f if l.strip() and not l.startswith("#")]
    for i in range(0, len(lines), 2):
        d = lines[i].split()
        imgs[d[9][:-4]] = (np.array(list(map(float, d[1:5]))), np.array(list(map(float, d[5:8]))))
    return f_, cx, cy, imgs


def main():
    model = sys.argv[1] if len(sys.argv) > 1 else os.path.join(WS, "sparse_global", "0")
    txt = sys.argv[2] if len(sys.argv) > 2 else os.path.join(WS, "sparse_txt")
    if not os.path.exists(os.path.join(txt, "images.txt")):
        os.makedirs(txt, exist_ok=True)
        subprocess.run([COLMAP, "model_converter", "--input_path", model,
                        "--output_path", txt, "--output_type", "TXT"], check=True, capture_output=True)
    f, cx, cy, imgs = parse_txt(txt)
    K4 = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1]])
    Ki = np.linalg.inv(K4)

    def quat_R(q):
        q = q / np.linalg.norm(q)
        w, x, y, z = q
        return np.array([
            [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
            [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
            [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y]])

    names = sorted(imgs)
    ints = {n: int(n) for n in names}
    rows = []
    for k in range(0, len(names) - 16, max(1, len(names) // 30)):
        for st in (1, 8):
            a, b = names[k], names[k + st]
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
            q1, q2 = p0[ok].reshape(-1, 2), p1[ok].reshape(-1, 2)
            if len(q1) < 80:
                continue
            n1 = (Ki @ np.c_[q1, np.ones(len(q1))].T).T
            n1 = (n1[:, :2] / n1[:, 2:3]).astype(np.float64)
            n2 = (Ki @ np.c_[q2, np.ones(len(q2))].T).T
            n2 = (n2[:, :2] / n2[:, 2:3]).astype(np.float64)

            qa, ta = imgs[a]
            qb, tb = imgs[b]
            R21 = quat_R(qb) @ quat_R(qa).T
            t21 = quat_R(qb) @ (quat_R(qa).T @ (-ta) - quat_R(qb).T @ (-tb))
            t21 = t21 / np.linalg.norm(t21)
            E_mod = np.array([[0, -t21[2], t21[1]], [t21[2], 0, -t21[0]], [-t21[1], t21[0], 0]]) @ R21

            E_cv, mE = cv2.findEssentialMat(n1, n2, 1.0, (0, 0), cv2.RANSAC, 0.999, threshold=0.001)
            iE = mE.ravel() > 0
            F_cv, mF = cv2.findFundamentalMat(q1, q2, cv2.USAC_MAGSAC, 1.0, 0.999, 10000)
            iF = mF.ravel() > 0
            rows.append({
                "pair": f"{a}+{st}",
                "n": int(iE.sum()),
                "model": float(np.median(sampson(E_mod, n1[iE], n2[iE])) * f),
                "freeE": float(np.median(sampson(E_cv, n1[iE], n2[iE])) * f),
                "freeF": float(np.median(sampson(F_cv, q1[iF], q2[iF]))),
            })
            print(f"  {rows[-1]['pair']}: model {rows[-1]['model']:.2f}px | freeE {rows[-1]['freeE']:.2f}px | "
                  f"freeF {rows[-1]['freeF']:.2f}px (n={rows[-1]['n']})")

    med = {k: float(np.median([r[k] for r in rows])) for k in ("model", "freeE", "freeF")}
    print(f"\n[汇总 {len(rows)} 对] Sampson 中位: 模型位姿 {med['model']:.2f}px | "
          f"自由E {med['freeE']:.2f}px | 自由F {med['freeF']:.2f}px(像素)")
    print("判读: 自由 << 模型 ⇒ 位姿误差可修;自由 ≈ 模型 ⇒ 对应点噪声地板,位姿精修无空间")
    return 0


if __name__ == "__main__":
    sys.exit(main())
