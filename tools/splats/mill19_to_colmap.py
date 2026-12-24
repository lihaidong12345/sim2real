"""Mill 19 Building (building-pixsfm) 位姿 → gsplat simple_trainer COLMAP 路线转换。

Mega-NeRF 数据格式(.pt metadata, 归一化位姿)→ COLMAP 二进制 sparse 模型 + images_4 降采样图。
训练配置: normalize_world_space=false(本脚本已预归一化并落盘变换矩阵)、init_type=random、
test_every=97(合并 1940 张后精确复现官方 train/val 划分)。

坐标系约定(经官方 ray_utils.py + 实拍图实证,2026-09-19):
  - metadata c2w 旋转为 OpenGL 相机系(列 = right, up, backward),相机沿 -R[:,2] 看;
  - drb 轴系: +x = 竖直向下(相机巡航面 x≈0,建筑/地面在 +x 侧;调研10「x=up」符号有误),
    地面平面 y-z;y-z 内相机跨幅 ×225 后 ≈261m×438m;
  - COLMAP 相机系为 OpenCV(+z 前、+y 下),转换需右乘 diag(1,-1,-1)。

变换链(全部落盘 meta.json,可逆):
  1. 平移 ×pose_scale_factor(225) → 米制 drb(OpenGL 相机系不变);
  2. 轴置换 M(drb→zup,右手系):z_up = -x_drb,x = -y_drb,y = z_drb;
  3. 相机质心居中 + 1/max_radius 缩放 → 相机位于单位球内;
  4. 右乘 F=diag(1,-1,-1)(OpenGL→OpenCV 相机系)→ w2c 反演 → qvec/tvec。
normalize_world_space=true 不可用的原因:其 T2/T3 依赖 points3D,本数据集无 SfM 点云,
合成哑点会使对齐随机且变换不落盘(票48 教训)。

已知近似(记录于 meta.json):distortion=[k1≈-0.0014,0,0,0] 忽略,PINHOLE 直出:
4608 宽角点最大 ~4px,÷4 后 ~1px;origin_drb 未用(仅相对几何参与训练)。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_to_colmap.py
输出: datasets/mill19-colmap/{sparse/0/*.bin, images_4/*.png, meta.json}
"""
from pathlib import Path
import concurrent.futures
import json
import os
import struct
import sys
import time

import numpy as np
import torch
from PIL import Image

ROOT = str(Path(__file__).resolve().parents[2] / "datasets/building-pixsfm")
OUT = str(Path(__file__).resolve().parents[2] / "datasets/mill19-colmap")
DATA_FACTOR = 4

# drb→zup 轴置换: z_up=-x_drb(+x 是向下), x=-y_drb, y=z_drb;行列式 +1(右手系保持)
M_DRB_TO_ZUP = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]])
# OpenGL 相机系(right,up,backward)→ OpenCV 相机系(right,down,forward)
F_OGL_TO_CV = np.diag([1.0, -1.0, -1.0]).astype(np.float64)


def quat_to_rot(q):
    """pycolmap/rotation.py Quaternion.ToR 原式(标准 Hamilton),用于自校验。"""
    qw, qx, qy, qz = q
    return np.eye(3) + 2 * np.array((
        (-qy * qy - qz * qz, qx * qy - qz * qw, qx * qz + qy * qw),
        (qx * qy + qz * qw, -qx * qx - qz * qz, qy * qz - qx * qw),
        (qx * qz - qy * qw, qy * qz + qx * qw, -qx * qx - qy * qy)))


def rot_to_quat(R):
    """旋转矩阵→四元数(w,x,y,z),Shepperd 分支法。"""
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


def load_all():
    """读全部 metadata → (names, c2w_metric, K, size, distortions)。平移×scale,轴系/相机系未动。"""
    coord = torch.load(f"{ROOT}/coordinates.pt", map_location="cpu", weights_only=False)
    scale = float(coord["pose_scale_factor"])
    names, c2ws, Ks, sizes, dists = [], [], [], [], []
    for split in ("train", "val"):
        mds = sorted(os.listdir(f"{ROOT}/{split}/metadata"))
        imgs = sorted(os.listdir(f"{ROOT}/{split}/rgbs"))
        assert [m[:-3] for m in mds] == [i[:-4] for i in imgs], f"{split} metadata/rgbs 名不配对"
        for m in mds:
            md = torch.load(f"{ROOT}/{split}/metadata/{m}", map_location="cpu", weights_only=False)
            c2w = md["c2w"].numpy().astype(np.float64)
            assert c2w.shape == (3, 4)
            c2w = c2w.copy()
            c2w[:3, 3] *= scale
            names.append(m[:-3])
            c2ws.append(c2w)
            Ks.append(md["intrinsics"].numpy().astype(np.float64))
            sizes.append((int(md["W"]), int(md["H"])))
            dists.append(md["distortion"].numpy().astype(np.float64))
    Ks = np.array(Ks)
    sizes = np.array(sizes)
    dists = np.array(dists)
    assert np.ptp(Ks, axis=0).max() < 1e-2, f"内参不恒定: {np.ptp(Ks, axis=0)}"
    assert (sizes == sizes[0]).all(), "分辨率不一致"
    order = np.argsort(np.array(names))  # 全局按名排序(6 位零填充=数值序)
    return [names[i] for i in order], np.array(c2ws)[order], Ks[0], sizes[0], dists, scale


def convert_cameras(c2ws_metric):
    """drb 米制(OpenGL 相机系)→ zup 归一化(OpenCV 相机系)的 c2w 数组 + 变换记录。"""
    n = len(c2ws_metric)
    c2ws_zup = np.empty_like(c2ws_metric)
    for i in range(n):
        R, t = c2ws_metric[i][:3, :3], c2ws_metric[i][:3, 3]
        c2ws_zup[i][:3, :3] = M_DRB_TO_ZUP @ R
        c2ws_zup[i][:3, 3] = M_DRB_TO_ZUP @ t

    centers = c2ws_zup[:, :3, 3]
    c = centers.mean(axis=0)
    radius = np.linalg.norm(centers - c, axis=1)
    s = 1.0 / radius.max()
    c2ws_zup[:, :3, 3] = (centers - c) * s

    # p_norm = s*(M@p_drb_metric - c),组合成 4×4(p_drb_metric 已含 ×225)
    W = np.eye(4)
    W[:3, :3] = s * M_DRB_TO_ZUP
    W[:3, 3] = -s * c
    Winv = np.eye(4)
    Winv[:3, :3] = M_DRB_TO_ZUP.T / s
    # 逆变换平移项:W 平移 = -s*c ⇒ 逆平移 = Mᵀc(米制)。曾误写 /s 致平移 ×223
    # (旋转/尺度部分正确;训练不受影响——仅用相对几何;对齐链须用正确版,
    #  2026-09-22 实锤:|meta 落盘逆 − inv(W)|max=178.7)
    Winv[:3, 3] = M_DRB_TO_ZUP.T @ c

    # OpenGL→OpenCV 相机系(右乘 F),得到 COLMAP 语义的 c2w
    F4 = np.eye(4)
    F4[:3, :3] = F_OGL_TO_CV
    c2ws_cv = c2ws_zup @ F4
    return c2ws_cv, c2ws_zup, {
        "M_drb_to_zup": M_DRB_TO_ZUP.tolist(),
        "F_ogl_to_cv": F_OGL_TO_CV.tolist(),
        "center_zup_metric": c.tolist(),
        "scale": s,
        "W_drb_metric_to_normalized": W.tolist(),
        "W_normalized_to_drb_metric": Winv.tolist(),
    }


def write_colmap_binary(out_dir, names, c2ws_cv, K, size):
    """写 COLMAP 二进制 sparse/0。格式对齐 pycolmap scene_manager 加载器(t48 实证兼容)。"""
    W, H = int(size[0]), int(size[1])
    fx, fy, cx, cy = K
    sparse = os.path.join(out_dir, "sparse", "0")
    os.makedirs(sparse, exist_ok=True)

    # cameras.bin: 1 台 PINHOLE(model_id=1),原分辨率原内参(Parser 会 /factor)
    with open(os.path.join(sparse, "cameras.bin"), "wb") as f:
        f.write(struct.pack("<Q", 1))
        f.write(struct.pack("<IiQQ", 1, 1, W, H))
        f.write(struct.pack("<4d", fx, fy, cx, cy))

    # images.bin: qvec_tqw + 名称以 \x00 结尾(无长度前缀,pycolmap 读取方式)+ 零 points2D
    # 名称须与 images/ 目录文件名一致(Parser 以此映射到 images_4)
    with open(os.path.join(sparse, "images.bin"), "wb") as f:
        f.write(struct.pack("<Q", len(names)))
        for i, (name, c2w) in enumerate(zip(names, c2ws_cv), start=1):
            w2c = np.linalg.inv(np.vstack([c2w, [0, 0, 0, 1]]))
            R, t = w2c[:3, :3], w2c[:3, 3]
            orth = np.abs(R @ R.T - np.eye(3)).max()
            assert orth < 1e-4, f"{name} 旋转正交性偏差 {orth}(float32 源数据本底)"
            q = rot_to_quat(R)
            err = np.abs(quat_to_rot(q) - R).max()
            assert err < 1e-5, f"{name} 四元数回转误差 {err}"
            f.write(struct.pack("<I4d3dI", i, *q, *t, 1))
            f.write(f"{name}.jpg".encode("ascii") + b"\x00")
            f.write(struct.pack("<Q", 0))

    # points3D.bin: z=0 平面哑点阵,track 空。random init + normalize=false 下不参与训练,
    # 仅保证 SceneManager.load_points3D 非空、绕开主轴对齐路径(已关)。
    with open(os.path.join(sparse, "points3D.bin"), "wb") as f:
        xs = np.linspace(-1.5, 1.5, 15)
        pts = [(x, y, 0.0) for y in xs for x in xs]
        f.write(struct.pack("<Q", len(pts)))
        for pid, (x, y, z) in enumerate(pts, start=1):
            f.write(struct.pack("<Q3d3BdQ", pid, x, y, z, 128, 128, 128, 1.0, 0))
    return sparse


def resize_one(task):
    src, dst = task
    img = Image.open(src).convert("RGB")
    w, h = img.size
    resample = getattr(Image, "BICUBIC", None) or Image.Resampling.BICUBIC
    img = img.resize((round(w / DATA_FACTOR), round(h / DATA_FACTOR)), resample)
    img.save(dst, "PNG")
    return dst


def main():
    t0 = time.time()
    os.makedirs(OUT, exist_ok=True)
    names, c2ws_metric, K, size, dists, scale = load_all()
    n = len(names)
    print(f"[1] metadata {n} 张, K={K}, size={size}, scale={scale}, "
          f"distortion 范围={dists.min(0)}..{dists.max(0)}")

    c2ws_cv, c2ws_zup, xform = convert_cameras(c2ws_metric)

    # 实证一致性与几何画像(OpenGL 语义:look=-R[:,2], up=+R[:,1])
    look = -c2ws_zup[:, :3, 2]
    up = c2ws_zup[:, :3, 1]
    centers = c2ws_zup[:, :3, 3]
    elev = np.degrees(np.arcsin(np.clip(look[:, 2], -1, 1)))  # 仰角,负=向下看
    print(f"[2] zup 几何: 相机 z(高度)范围 [{centers[:,2].min():.2f},{centers[:,2].max():.2f}] "
          f"(归一化后);仰角 p5={np.percentile(elev,5):.1f}° med={np.median(elev):.1f}° "
          f"p95={np.percentile(elev,95):.1f}°(负=向下)")
    assert (up[:, 2] > 0.3).mean() > 0.99, "相机 up 分量异常,轴系约定可能错"
    assert (elev < -10).mean() > 0.95, "多数相机不向下看,轴系约定可能错"
    r = np.linalg.norm(centers, axis=1)
    print(f"[3] 归一化: 相机半径 max={r.max():.4f} mean={r.mean():.4f}")

    sparse = write_colmap_binary(OUT, names, c2ws_cv, K, size)
    print(f"[4] sparse/0 已写: {sorted(os.listdir(sparse))}")

    # images_4: 与 gsplat _resize_image_folder 同法(PIL BICUBIC),预生成免训练期重缩放
    img4 = os.path.join(OUT, f"images_{DATA_FACTOR}")
    os.makedirs(img4, exist_ok=True)
    tasks = []
    for name in names:
        split = "val" if int(name) % 97 == 0 else "train"
        tasks.append((f"{ROOT}/{split}/rgbs/{name}.jpg", f"{img4}/{name}.png"))
    done = sum(os.path.isfile(t[1]) for t in tasks)
    if done < len(tasks):
        with concurrent.futures.ProcessPoolExecutor(max_workers=8) as pool:
            for i, _ in enumerate(pool.map(resize_one, [t for t in tasks if not os.path.isfile(t[1])])):
                if (i + 1) % 200 == 0:
                    print(f"  resize {i + 1}")
    sizes4 = {os.path.getsize(t[1]) for t in tasks}
    print(f"[5] images_4 {len(tasks)} 张(缓存命中 {done}),单张字节范围 {min(sizes4)}..{max(sizes4)}")

    meta = {
        "dataset": "Mill 19 Building (CMU building-pixsfm)",
        "created": time.strftime("%Y-%m-%d %H:%M:%S"),
        "generator": "tools/splats/mill19_to_colmap.py",
        "num_images": n,
        "split_rule": "index % 97 != 0 = train(1920 张); index % 97 == 0 = val(20 张,与官方 val 一致)",
        "test_every": 97,
        "data_factor": DATA_FACTOR,
        "image_size_original": [int(size[0]), int(size[1])],
        "image_size_factor4": [int(size[0]) // DATA_FACTOR, int(size[1]) // DATA_FACTOR],
        "intrinsics_original_fx_fy_cx_cy": K.tolist(),
        "camera_model": "PINHOLE(distortion k1≈-0.0014 忽略,4608 宽角点 ~4px,÷4 后 ~1px)",
        "pose_scale_factor": scale,
        "origin_drb_note": "未使用(训练仅依赖相对几何;绝对原点见数据集 coordinates.pt)",
        "axes": {
            "drb": "+x=竖直向下(相机巡航面 x≈0,建筑在 +x 侧),地面平面 y-z;c2w 旋转为 OpenGL 相机系(列=right,up,backward),相机沿 -R[:,2] 看",
            "normalized": "z=up,相机质心在原点、位于单位球内;c2w 已转 OpenCV 相机系(+z 前)",
        },
        "normalization": xform,
        "camera_centers_range_normalized": {
            "x": [float(centers[:, 0].min()), float(centers[:, 0].max())],
            "y": [float(centers[:, 1].min()), float(centers[:, 1].max())],
            "z": [float(centers[:, 2].min()), float(centers[:, 2].max())],
        },
        "elevation_deg_stats": {
            "p5": float(np.percentile(elev, 5)), "median": float(np.median(elev)),
            "p95": float(np.percentile(elev, 95)),
            "note": "负=向下看;全量相机云台锁定约 -45° 下视(实测 p5..p95 仅跨 1.6°)",
        },
    }
    with open(os.path.join(OUT, "meta.json"), "w", encoding="utf-8") as f:
        json.dump(meta, f, ensure_ascii=False, indent=2)
    print(f"[6] meta.json 已写。总耗时 {time.time() - t0:.1f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
