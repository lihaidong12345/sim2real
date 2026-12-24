# 票90 刀2:合成缺陷渲染数据集 → YOLO11-seg 训练格式。
# 输入 = defect_render.py --dataset 产出的 dataset/(RGB+mask+dataset_manifest.json);
# 输出 = yolo_seg/{images,labels}/{train,val} + data.yaml(ultralytics seg 规范:
#         标签行 = cls x1 y1 x2 y2 ... 归一化多边形,无 bbox——ultralytics 由多边形自导)。
# mask→多边形:票91 刀6 多实例=逐实例 emission 配色(defect_render MASK_PALETTE 按图内序),
# 按实例序取色阈值 → cv2.findContours → approxPolyDP 简化(≥3 点,面积下限滤噪)。
# 跑法:code/platform/backend/.venv/Scripts/python.exe tools/defect_render/make_yolo_dataset.py \
#         --dataset .scratch/tmp/t90b/dataset --out .scratch/tmp/t90b/yolo_seg
import argparse
import json
import random
import shutil
from pathlib import Path

import cv2
import numpy as np

CLASSES = {"crack": 0, "spall": 1, "seepage": 2}
PALETTE = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
           (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0)]  # 与 defect_render.MASK_PALETTE 同序(RGB)
MIN_AREA_FRAC = 0.00008  # 面积下限(占整图比)滤噪点
EPS_PERIM = 0.004        # 多边形简化率(周长比例)
COLOR_TOL = 0.35         # 逐通道取色容差(emission 1 样本=通道值即调色板色)


def mask_to_polygons(img: np.ndarray, color, cls_idx: int, w: int, h: int):
    c = np.array(color, np.float32)
    solid = (np.abs(img.astype(np.float32) / 255.0 - c) < COLOR_TOL).all(axis=2).astype(np.uint8)
    contours, _ = cv2.findContours(solid, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    for cn in contours:
        if cv2.contourArea(cn) < MIN_AREA_FRAC * w * h:
            continue
        eps = EPS_PERIM * cv2.arcLength(cn, True)
        ap = cv2.approxPolyDP(cn, eps, True).reshape(-1, 2)
        if len(ap) < 3:
            continue
        pts = " ".join(f"{x / w:.5f} {y / h:.5f}" for x, y in ap)
        polys.append(f"{cls_idx} {pts}")
    return polys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True, help="defect_render --dataset 产出目录")
    ap.add_argument("--out", required=True)
    ap.add_argument("--val-frac", type=float, default=0.15)
    args = ap.parse_args()

    ddir = Path(args.dataset)
    manifest = json.loads((ddir / "dataset_manifest.json").read_text(encoding="utf-8"))
    out = Path(args.out).resolve()
    if out.exists():
        shutil.rmtree(out)
    for sub in ("images/train", "images/val", "labels/train", "labels/val"):
        (out / sub).mkdir(parents=True, exist_ok=True)

    items = manifest["images"]
    sample = items[0]
    h, w = cv2.imread(str(ddir / sample["mask"]), cv2.IMREAD_COLOR).shape[:2]

    rng = random.Random(9090)
    rng.shuffle(items)
    n_val = max(1, int(len(items) * args.val_frac))
    n_labels = 0
    for i, item in enumerate(items):
        split = "val" if i < n_val else "train"
        stem = Path(item["rgb"]).stem
        shutil.copy(ddir / item["rgb"], out / "images" / split / f"{stem}.png")
        mask_img = cv2.imread(str(ddir / item["mask"]), cv2.IMREAD_COLOR)  # BGR
        mask_rgb = mask_img[:, :, ::-1]
        lines = []
        for k, inst in enumerate(item["instances"]):
            lines += mask_to_polygons(mask_rgb, PALETTE[k % len(PALETTE)], CLASSES[inst["type"]], w, h)
        (out / "labels" / split / f"{stem}.txt").write_text(("\n".join(lines) + "\n") if lines else "", encoding="utf-8")
        n_labels += len(lines)

    yaml = f"path: {out.as_posix()}\ntrain: images/train\nval: images/val\nnames:\n  0: crack\n  1: spall\n  2: seepage\n"
    (out / "data.yaml").write_text(yaml, encoding="utf-8")
    print(f"[yolo] {len(items)} 图(train={len(items) - n_val} val={n_val}),多边形 {n_labels} 条 → {out}")


if __name__ == "__main__":
    main()
