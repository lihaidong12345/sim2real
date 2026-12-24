"""Mill19 训练 judge(WSL, t48-venv):载 ckpt 渲染 train 视角,GT|渲染并排出证。

val 侧对照由 simple_trainer eval 自动产出(runs/mill19-f4/renders/val_step*_*.png);
本脚本补 train 视角(拟合质量上限检查)并汇总指标。渲染参数与训练 eval 同参
(sh_degree=3, classic 光栅化, backgrounds=None)。
用法: ~/t48-venv/bin/python tools/splats/mill19_judge.py [ckpt路径] [--ntrain 8]
输出: .scratch/evidence/mill19-judge/{train-*.png, summary.json}
"""
from pathlib import Path
import json
import os
import sys

sys.path.insert(0, "/home/dev/t48/gsplat-examples")

import numpy as np  # noqa: E402
import torch  # noqa: E402
import torch.nn.functional as F  # noqa: E402

DATA_DIR = "/home/dev/t48/mill19-3dgs"
DEFAULT_CKPT = "/home/dev/t48/runs/mill19-f4/ckpts/ckpt_29999_rank0.pt"
OUT = str(Path(__file__).resolve().parents[2] / ".scratch/evidence/mill19-judge")


def main() -> int:
    ckpt_path = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else DEFAULT_CKPT
    n_train = 8
    if "--ntrain" in sys.argv:
        n_train = int(sys.argv[sys.argv.index("--ntrain") + 1])
    factor = 4
    if "--factor" in sys.argv:
        factor = int(sys.argv[sys.argv.index("--factor") + 1])
    split = "train"
    if "--split" in sys.argv:
        split = sys.argv[sys.argv.index("--split") + 1]

    import imageio.v2 as imageio

    from datasets.colmap import Dataset, Parser
    from gsplat.rendering import rasterization
    from torchmetrics.image import PeakSignalNoiseRatio, StructuralSimilarityIndexMeasure
    from torchmetrics.image.lpip import LearnedPerceptualImagePatchSimilarity

    device = "cuda:0"
    parser = Parser(data_dir=DATA_DIR, factor=factor, normalize=False, test_every=97)
    ds = Dataset(parser, split=split)

    ckpt = torch.load(ckpt_path, map_location="cpu", weights_only=False)
    splats = {k: v.to(device) for k, v in ckpt["splats"].items()}
    step = ckpt.get("step", "?")
    print(f"ckpt={ckpt_path} step={step} num_GS={len(splats['means'])}")

    psnr_fn = PeakSignalNoiseRatio(data_range=1.0).to(device)
    ssim_fn = StructuralSimilarityIndexMeasure(data_range=1.0).to(device)
    lpips_fn = LearnedPerceptualImagePatchSimilarity(normalize=True).to(device)

    os.makedirs(OUT, exist_ok=True)
    rng = np.random.RandomState(0)
    picks = sorted(rng.choice(len(ds), size=min(n_train, len(ds)), replace=False).tolist())
    rows = []
    for idx in picks:
        d = ds[idx]
        camtoworlds = d["camtoworld"].float().to(device)[None]
        Ks = d["K"].float().to(device)[None]
        pixels = d["image"].float().to(device)[None] / 255.0
        h, w = pixels.shape[1:3]
        with torch.no_grad():
            colors, alphas, _ = rasterization(
                means=splats["means"],
                quats=splats["quats"],
                scales=torch.exp(splats["scales"]),        # ckpt 存 log-scale(同训练管线)
                opacities=torch.sigmoid(splats["opacities"]),  # ckpt 存 logits(同训练管线)
                colors=torch.cat([splats["sh0"], splats["shN"]], 1),
                viewmats=torch.linalg.inv(camtoworlds),
                Ks=Ks,
                width=w,
                height=h,
                sh_degree=3,
                near_plane=0.01,
                far_plane=1e10,
                rasterize_mode="classic",
            )
        colors = torch.clamp(colors, 0.0, 1.0)
        p = psnr_fn(colors.permute(0, 3, 1, 2), pixels.permute(0, 3, 1, 2)).item()
        s = ssim_fn(colors.permute(0, 3, 1, 2), pixels.permute(0, 3, 1, 2)).item()
        l = lpips_fn(colors.permute(0, 3, 1, 2), pixels.permute(0, 3, 1, 2)).item()
        name = os.path.basename(parser.image_paths[idx])
        canvas = torch.cat([pixels, colors], dim=2).squeeze(0).cpu().numpy()
        imageio.imwrite(f"{OUT}/{split}-{name.replace('.png', '')}.png",
                        (canvas * 255).astype(np.uint8))
        rows.append({"image": name, "psnr": round(p, 2), "ssim": round(s, 4), "lpips": round(l, 4)})
        print(f"  {split} {name}: PSNR {p:.2f} SSIM {s:.4f} LPIPS {l:.4f}")

    summary = {"ckpt": ckpt_path, "step": step, "num_GS": int(len(splats["means"])), "split": split,
               "views": rows,
               "mean": {k: round(float(np.mean([r[k] for r in rows])), 4)
                        for k in ("psnr", "ssim", "lpips")}}
    with open(f"{OUT}/summary.json", "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    print(f"mean {split}: PSNR {summary['mean']['psnr']} SSIM {summary['mean']['ssim']} "
          f"LPIPS {summary['mean']['lpips']} → {OUT}/summary.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
