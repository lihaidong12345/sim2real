"""票49 条1b:tilt-*.png 竖直棱线屏面倾角测量(cv2 Hough) v2。
水平相机(el≈0, roll=0, up=(0,1,0)实测)下世界竖直线投影严格竖直;楼体棱线若整体同角倾斜=模型真倾斜。
自动 ROI:与背景灰色的颜色距离场取最大连通域(楼体),只在楼内 Hough,避开 UI 缝线/台座网格/树冠外围。
用法: code/.venv/Scripts/python.exe tools/smoke/analyze_tilt.py <png...> [--view-frac 0.52]
  --view-frac: 双视口 canvas 左侧 3D 视图占宽比例(右为 FPV),楼只在左侧找
"""
import sys
from pathlib import Path

import cv2
import numpy as np


def find_building_roi(bgr: np.ndarray, view_frac: float):
    h, w = bgr.shape[:2]
    vw = int(w * view_frac)
    view = bgr[:, :vw]
    # 背景色 = 视图边缘中值(天空/台座灰)
    border = np.concatenate([view[:5].reshape(-1, 3), view[:, -5:].reshape(-1, 3), view[:, :5].reshape(-1, 3)])
    bg = np.median(border, axis=0)
    dist = np.linalg.norm(view.astype(np.float64) - bg, axis=2)
    mask = (dist > 28).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask, 8)
    if n < 2:
        return None
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    x, y, bw, bh = stats[k, cv2.CC_STAT_LEFT], stats[k, cv2.CC_STAT_TOP], stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT]
    return (max(0, x - 8), max(0, y - 8), min(vw, x + bw + 8), min(view.shape[0], y + bh + 8)), int(stats[k, cv2.CC_STAT_AREA])


def measure_box(bgr: np.ndarray, box):
    x0, y0, x1, y1 = box
    gray = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (3, 3), 0)
    edges = cv2.Canny(blur, 25, 75)
    lines = cv2.HoughLinesP(edges, 1, np.pi / 720, threshold=35, minLineLength=40, maxLineGap=10)
    vert, horz = [], []
    if lines is None:
        return vert, horz
    for l in np.asarray(lines).reshape(-1, 4):
        xa, ya, xb2, yb2 = map(float, l)
        if ya >= yb2:
            xb, yb, xt, yt = xa, ya, xb2, yb2
        else:
            xb, yb, xt, yt = xb2, yb2, xa, ya
        if yb - yt < 1e-3:
            continue
        ang = np.degrees(np.arctan2(xt - xb, yb - yt))  # 竖线族:0=竖直,+ =顶向右倒
        length = float(np.hypot(xt - xb, yb - yt))
        rec = (ang, length, (xb + xt) / 2 + x0, yb - yt)
        if abs(ang) <= 15:
            vert.append(rec)
        elif abs(ang) >= 75:
            beta = np.sign(ang) * (90 - abs(ang))  # 横线族:+ =右端高;纯旋转下 tilt = -β
            horz.append((beta, length, (xb + xt) / 2 + x0, xt - xb))
    return vert, horz


def family_stats(recs, key=0):
    if not recs:
        return "无"
    a = np.array([r[key] for r in recs])
    ln = np.array([r[1] for r in recs])
    med = float(np.median(a))
    near = np.abs(a - med) <= 3.0
    wm = float((a[near] * ln[near]).sum() / ln[near].sum()) if near.any() else float("nan")
    return f"中位 {med:+.2f}° ±3°加权 {wm:+.2f}° (n={int(near.sum())}/{len(a)})"


def main():
    args = sys.argv[1:]
    boxes = {}
    if "--boxes" in args:
        i = args.index("--boxes")
        spec = args[i + 1]  # 形如 "W:225,280,430,470;S:235,140,545,440"
        del args[i:i + 2]
        for item in spec.split(";"):
            name, coords = item.split(":")
            boxes[name] = tuple(int(v) for v in coords.split(","))
    for p in args:
        path = Path(p)
        bgr = cv2.imread(str(path))
        key = path.stem.split("-", 1)[1]
        box = boxes.get(key)
        if box is None:
            print(f"{path.name}: 无 --box 定义,跳过")
            continue
        vert, horz = measure_box(bgr, box)
        print(f"{path.name} box={box}")
        print(f"    竖线族: {family_stats(vert)}")
        print(f"    横线族: {family_stats(horz)} (tilt=-β)")
        for tag, recs in (("v", vert), ("h", horz)):
            for ang, ln, xc, span in sorted(recs, key=lambda r: -r[1])[:6]:
                print(f"      {tag} len={ln:5.0f} α={ang:+6.2f}° x={xc:6.0f} span={span:4.0f}")


if __name__ == "__main__":
    main()
