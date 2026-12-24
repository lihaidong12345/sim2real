"""Mill19 images_2 预生成(票51 提精度组合拳第一项:data_factor 2 = 2304×1728)。

与 mill19_to_colmap 的 images_4 同法(PIL BICUBIC ÷factor,与 gsplat
_resize_image_folder 一致),factor=2。缓存命中:已存在的文件跳过。

用法: code/.venv/Scripts/python.exe tools/splats/mill19_gen_images2.py
输出: datasets/mill19-colmap/images_2/*.png(1940 张,约 6.4GB)
"""
import concurrent.futures
import os
import sys
import time

from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mill19_to_colmap import OUT, ROOT, load_all  # noqa: E402

FACTOR = 2


def resize_one(task):
    src, dst = task
    img = Image.open(src).convert("RGB")
    w, h = img.size
    resample = getattr(Image, "BICUBIC", None) or Image.Resampling.BICUBIC
    img = img.resize((round(w / FACTOR), round(h / FACTOR)), resample)
    img.save(dst, "PNG")
    return dst


def main():
    t0 = time.time()
    names, *_ = load_all()
    img2 = os.path.join(OUT, f"images_{FACTOR}")
    os.makedirs(img2, exist_ok=True)
    tasks = [(f"{ROOT}/{'val' if int(n) % 97 == 0 else 'train'}/rgbs/{n}.jpg", f"{img2}/{n}.png")
             for n in names]
    done = sum(os.path.isfile(t[1]) for t in tasks)
    todo = [t for t in tasks if not os.path.isfile(t[1])]
    print(f"[1] {len(tasks)} 张,缓存命中 {done},待生成 {len(todo)}")
    if todo:
        with concurrent.futures.ProcessPoolExecutor(max_workers=8) as pool:
            for i, _ in enumerate(pool.map(resize_one, todo, chunksize=8)):
                if (i + 1) % 200 == 0:
                    print(f"  resize {i + 1}/{len(todo)} {time.time() - t0:.0f}s")
    total = sum(os.path.getsize(t[1]) for t in tasks)
    print(f"[2] images_2 就绪 {len(tasks)} 张,共 {total / 2**30:.1f} GB,耗时 {time.time() - t0:.0f}s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
