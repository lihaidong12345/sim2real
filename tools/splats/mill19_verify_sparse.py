"""Mill19 COLMAP 训练包校验(WSL, t48-venv 运行,须先完成训练目录拼装)。

用训练同款加载链(pycolmap SceneManager → datasets.colmap.Parser/Dataset)全链路验证:
模型可读、划分正确、图像可载、K/尺寸自洽、几何画像与转换脚本一致。
用法: ~/t48-venv/bin/python tools/splats/mill19_verify_sparse.py
"""
import sys

sys.path.insert(0, "/home/dev/t48/gsplat-examples")

import numpy as np  # noqa: E402

DATA_DIR = "/home/dev/t48/mill19-3dgs"


def main() -> int:
    from pycolmap import SceneManager

    from datasets.colmap import Dataset, Parser

    print("[1] SceneManager 直读 sparse/0")
    mgr = SceneManager(f"{DATA_DIR}/sparse/0/")
    mgr.load_cameras()
    mgr.load_images()
    mgr.load_points3D()
    cam = next(iter(mgr.cameras.values()))
    print(f"    cameras={len(mgr.cameras)} images={len(mgr.images)} "
          f"points3D={len(mgr.points3D)} camera={cam}")
    assert len(mgr.cameras) == 1 and cam.camera_type == 1, "应为单台 PINHOLE"
    assert len(mgr.images) == 1940, "应有 1940 个位姿"

    print("[2] 训练同款 Parser(factor=4, normalize=False, test_every=97)")
    parser = Parser(data_dir=DATA_DIR, factor=4, normalize=False, test_every=97)
    n = len(parser.image_names)
    n_train = sum(1 for i in range(n) if i % 97 != 0)
    print(f"    images={n} train={n_train} val={n - n_train} "
          f"scene_scale={parser.scene_scale:.4f}")
    assert n == 1940 and n_train == 1920
    print(f"    K(÷4)={np.round(parser.Ks_dict[1], 2).tolist()} "
          f"imsize={parser.imsize_dict[1]}")
    assert parser.imsize_dict[1] == (1152, 864)

    print("[3] Dataset 载图(train/val 各一)")
    ds_train = Dataset(parser, split="train")
    ds_val = Dataset(parser, split="val")
    d = ds_train[0]
    print(f"    train[0] image={tuple(d['image'].shape)} K={np.round(d['K'],1).tolist()}")
    assert d["image"].shape == (864, 1152, 3)
    v = ds_val[0]
    print(f"    val[0] image={tuple(v['image'].shape)}")

    print("[4] 几何画像(z-up, 相机巡航面 z≈0, 云台锁定下视;模型已是 OpenCV 相机系)")
    c2w = parser.camtoworlds
    look = c2w[:, :3, 2]        # OpenCV: 相机沿 +z 看
    up = -c2w[:, :3, 1]         # OpenCV: +y 朝下,up = -y 列
    print(f"    cam z 范围 [{c2w[:, 2, 3].min():.3f},{c2w[:, 2, 3].max():.3f}] "
          f"look_z 中位 {np.median(look[:, 2]):.3f}(应≈-0.71) "
          f"up_z 最小 {up[:, 2].min():.3f}(应≈cos(46°)≈0.69)")
    assert abs(np.median(look[:, 2]) + 0.7071) < 0.02
    assert up[:, 2].min() > 0.65

    print("[5] 三维一致性: 沿光轴前点应近像心,后点应在像外")
    K = parser.Ks_dict[1]
    c2w0 = c2w[0]
    cam_c = c2w0[:3, 3]
    look0 = c2w0[:3, 2] / np.linalg.norm(c2w0[:3, 2])
    for name, pt in (("光轴前", cam_c + 50.0 * look0), ("光轴后", cam_c - 50.0 * look0)):
        w2c = np.linalg.inv(c2w0)
        pc = (w2c[:3, :3] @ pt + w2c[:3, 3])
        uv = K @ pc
        u, vv = uv[0] / uv[2], uv[1] / uv[2]
        print(f"    {name}点投影 u={u:8.1f} v={vv:8.1f} 深度={pc[2]:.1f}")
        if name == "光轴前":
            assert pc[2] > 0 and 0 <= u < 1152 and 0 <= vv < 864, "光轴前点应在首帧像内"
        else:
            assert pc[2] < 0, "光轴后点应在相机背后"

    print("VERIFY PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
