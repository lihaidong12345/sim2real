"""票51 执行单4:Mill19 出货 PLY 数据画像(裁剪/过滤参数以数据实测先行,禁照搬南楼数值)。

坐标链(2026-09-22 定案):训练 PLY = COLMAP global mapper 世界系(gauge 任意),
**不是** meta.json 归一化系——先按 frame_global_to_meta.json(1940 相机中心 Umeyama
配准,tools/splats/mill19_frame_register.py,残差 0.0006 meta units/轨道面 0.84° 双自检)
映射回 meta 归一化系(z-up、相机质心原点、1 单位=223m),再 /scale+center 到 zup 米制:
  p_meta = s_reg * (R_reg @ p_ply) + t_reg;  p_zup = p_meta / s_meta + c_meta

产出(.scratch/tmp/mill19-profile/):终端统计表 + profile_topdown.png + profile_height.png。

用法:code/.venv/Scripts/python.exe tools/splats/mill19_ply_profile.py
"""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_PLY = ROOT / ".scratch/evidence/mill19-judge/splats_step29999_colmap_mcmc.ply"
META = ROOT / "datasets/mill19-colmap/meta.json"
OUT = ROOT / ".scratch/tmp/mill19-profile"

SH_C0 = 0.28209479177387814  # SH0 DC → RGB 标准系数


def read_inria_ply(path: Path):
    with open(path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        lines = header.decode().splitlines()
        nverts = int(next(l for l in lines if l.startswith("element vertex")).split()[-1])
        props = [l.split()[-1] for l in lines if l.startswith("property float")]
    dt = np.dtype([(p, "<f4") for p in props])
    return np.fromfile(path, dtype=dt, count=nverts, offset=len(header)), props


def pct(a, qs=(0.01, 0.05, 0.25, 0.5, 0.75, 0.9, 0.99, 0.999)):
    return {q: float(np.quantile(a, q)) for q in qs}


def fmt_pct(name, a, scale=1.0):
    p = pct(a)
    body = "  ".join(f"p{q:g}={v * scale:9.3f}" for q, v in p.items())
    print(f"  {name:<12} {body}")


def main() -> int:
    import json

    if not SRC_PLY.is_file():
        print(f"PLY 不存在:{SRC_PLY}")
        return 1
    meta = json.loads(META.read_text(encoding="utf-8"))
    norm = meta["normalization"]
    s_meta = float(norm["scale"])
    c = np.array(norm["center_zup_metric"])
    reg = json.loads((ROOT / "datasets/mill19-colmap/frame_global_to_meta.json").read_text(encoding="utf-8"))
    s_reg, R_reg, t_reg = float(reg["scale"]), np.array(reg["R"]), np.array(reg["t"])

    print(f"== PLY {SRC_PLY.name} ({SRC_PLY.stat().st_size / 1e6:.0f} MB),1 PLY 单位={s_reg / s_meta:.2f}m ==")
    M_UNIT = s_reg / s_meta  # PLY 单位→米

    data, props = read_inria_ply(SRC_PLY)
    n = len(data)
    x, y, z = data["x"].astype(np.float64), data["y"].astype(np.float64), data["z"].astype(np.float64)
    scl = np.exp(np.stack([data["scale_0"], data["scale_1"], data["scale_2"]], 1).astype(np.float64)).max(1) * M_UNIT
    opac = 1.0 / (1.0 + np.exp(-data["opacity"].astype(np.float64)))
    r = np.clip(0.5 + SH_C0 * data["f_dc_0"].astype(np.float64), 0, 1)
    g = np.clip(0.5 + SH_C0 * data["f_dc_1"].astype(np.float64), 0, 1)
    b = np.clip(0.5 + SH_C0 * data["f_dc_2"].astype(np.float64), 0, 1)
    mx = np.maximum(np.maximum(r, g), b)
    sat = (mx - np.minimum(np.minimum(r, g), b)) / (mx + 1e-6)

    print(f"\n== splats n={n} ==")
    print("-- 尺度 exp 域(米)--")
    fmt_pct("scale", scl)
    print("-- 透明度 sigmoid 域 --")
    fmt_pct("opacity", opac)
    print("-- 亮度 max(r,g,b) --")
    fmt_pct("bright", mx)
    print("-- 饱和度 --")
    fmt_pct("sat", sat)

    # → zup 米制:p_meta = s_reg*(R_reg@p_ply)+t_reg;p_zup = p_meta/s_meta + c
    P = np.stack([x, y, z], 1)
    Z = (s_reg * (P @ R_reg.T) + t_reg) / s_meta + c  # zup 米制:x/y 水平, z 垂直(向上)
    print("\n== zup 米制位置(米;相机质心≈原点,±3m 内)==")
    for i, ax in enumerate("xyz"):
        fmt_pct(f"{ax}", Z[:, i])
    print(f"  水平半径 r_xy:p50={np.quantile(np.hypot(Z[:, 0], Z[:, 1]), 0.5):.1f} "
          f"p90={np.quantile(np.hypot(Z[:, 0], Z[:, 1]), 0.9):.1f} "
          f"p99={np.quantile(np.hypot(Z[:, 0], Z[:, 1]), 0.99):.1f} max={np.hypot(Z[:, 0], Z[:, 1]).max():.1f}")

    # 高度直方图(1m bins,只看[-30,150]窗;极值 junk 不进 bins)——地面/楼顶定界
    print("\n== 高度分布(1m bins,计数值=千 splats)==")
    zmin, zmax = float(Z[:, 2].min()), float(Z[:, 2].max())
    lo, hi = max(np.floor(zmin), -30.0), min(np.ceil(zmax), 150.0)
    bins = np.arange(lo, hi + 1, 1.0)
    hist, edges = np.histogram(np.clip(Z[:, 2], bins[0], bins[-1]), bins=bins)
    peak = int(hist.argmax())
    for i in range(len(hist)):
        bar = "#" * int(hist[i] / max(hist.max(), 1) * 60)
        mark = " ←峰" if i == peak else ""
        if hist[i] > 0:
            print(f"  z={edges[i]:6.0f}..{edges[i+1]:6.0f} {hist[i]/1000:7.1f}k {bar}{mark}")

    # 大 splat 空间分布(雾/floater 候选)
    big = scl > np.quantile(scl, 0.99)
    print(f"\n== 大 splat(scl>p99={np.quantile(scl, 0.99):.2f}m)n={big.sum()} ==")
    print(f"  高度: p50={np.quantile(Z[big, 2], 0.5):.1f} p10={np.quantile(Z[big, 2], 0.1):.1f} p90={np.quantile(Z[big, 2], 0.9):.1f}")
    print(f"  亮度: p50={np.quantile(mx[big], 0.5):.3f}  低透明占比={(opac[big] < 0.5).mean() * 100:.0f}%")

    # 透明度/尺度联合:junk 候选量化(供配方定阈值)
    low_opac = opac < 0.5
    print(f"\n== 透明度<0.5 占比 {(low_opac).mean() * 100:.1f}%;其中 scl>1m {(low_opac & (scl > 1)).mean() * 100:.1f}% of all ==")

    # 俯视网格图(3 联:x-y 计数 / 均尺度 / 均亮度)
    OUT.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lim = np.quantile(np.hypot(Z[:, 0], Z[:, 1]), 0.995) * 1.1
    cell = 2.0  # 米
    gx = np.clip(((Z[:, 0] + lim) / (2 * lim) * 256).astype(int), 0, 255)
    gy = np.clip(((Z[:, 1] + lim) / (2 * lim) * 256).astype(int), 0, 255)
    cnt = np.bincount(gx * 256 + gy, minlength=256 * 256).reshape(256, 256).astype(float)
    ssum = np.bincount(gx * 256 + gy, weights=scl * 223, minlength=256 * 256).reshape(256, 256)
    bsum = np.bincount(gx * 256 + gy, weights=mx, minlength=256 * 256).reshape(256, 256)
    with np.errstate(invalid="ignore", divide="ignore"):
        mean_s = np.where(cnt > 0, ssum / np.maximum(cnt, 1), np.nan)
        mean_b = np.where(cnt > 0, bsum / np.maximum(cnt, 1), np.nan)
    fig, axes = plt.subplots(1, 3, figsize=(21, 6.4))
    extent = [-lim, lim, -lim, lim]
    for ax, img, title in (
        (axes[0], np.log10(cnt + 1), f"log10 count/cell({cell:.0f}m)"),
        (axes[1], mean_s, "mean scale (m)"),
        (axes[2], mean_b, "mean brightness"),
    ):
        im = ax.imshow(img.T, origin="lower", extent=extent, cmap="viridis")
        fig.colorbar(im, ax=ax, shrink=0.8)
        ax.set_title(title)
        ax.set_xlabel("x east m")
        ax.set_ylabel("y north m")
    fig.suptitle(f"Mill19 splats topdown n={n} (z-up metric)")
    fig.tight_layout()
    fig.savefig(OUT / "profile_topdown.png", dpi=110)

    fig2, ax = plt.subplots(1, 2, figsize=(14, 6))
    ax[0].hist(Z[:, 2], bins=200, range=(max(zmin, -20), min(zmax, 140)), log=True)
    ax[0].axvline(0, color="r", ls="--", lw=0.8)
    ax[0].set_xlabel("z up (m)")
    ax[0].set_title("height histogram (log)")
    hb = ax[1].hist2d(Z[:, 0], Z[:, 2], bins=256, range=[[-lim, lim], [max(zmin, -20), min(zmax, 140)]], norm=matplotlib.colors.LogNorm(), cmap="viridis")
    fig2.colorbar(hb[3], ax=ax[1], shrink=0.8)
    ax[1].set_xlabel("x east m")
    ax[1].set_ylabel("z up m")
    ax[1].set_title("side view (x-z)")
    fig2.tight_layout()
    fig2.savefig(OUT / "profile_height.png", dpi=110)
    print(f"\n图已出:{OUT}/profile_topdown.png profile_height.png")
    return 0


if __name__ == "__main__":
    sys.exit(main())
