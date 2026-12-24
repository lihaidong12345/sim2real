"""票51 执行单6(对齐):COLMAP global 系 → meta 归一化系相似变换配准。

背景(2026-09-22 实证):训练用 sparse/0 是 COLMAP 4.2 global mapper 重算产物,其世界系
由 mapper 自定(gauge 任意),**不是** meta.json 的归一化系(旧证据:meta 记录相机 z 向
±0.0145 平面轨道;sparse/0 实测相机 z 向 ±0.66)。训练 PLY(sfm init + no_normalize)
继承 COLMAP global 系 ⇒ meta 变换链不能直接套,需先配准。

方法:1940 台相机在两模型中一一同名对应,Umeyama(带尺度、无反射)求 s·R·p+t。
定案依据:残差应达 BA 精度级(COLMAP units 下 <<0.01);轨道平面法线映射后应指 ±z
(归一化系 z=up)——两项自检不过则口径存疑,禁止下游使用。

产出 datasets/mill19-colmap/frame_global_to_meta.json:
  {scale, R(3x3), t(3), residual_median, plane_normal_check_deg}
下游:p_meta_norm = scale * (R @ p_global) + t;再按 meta.json normalization 链到米制。

用法:code/.venv/Scripts/python.exe tools/splats/mill19_frame_register.py [--save]
"""

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WS = ROOT / "datasets/mill19-colmap/colmap_ws"
GLOBAL_TXT = WS / "sparse_txt/images.txt"
META_TXT = WS / "sparse_meta_txt/images.txt"
OUT_JSON = ROOT / "datasets/mill19-colmap/frame_global_to_meta.json"


def read_images_txt(path: Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """COLMAP images.txt:每图两行,首行 IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME。"""
    out: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    lines = [l for l in path.read_text().splitlines() if not l.strip().startswith("#")]
    for i in range(0, len(lines) - 1, 2):
        f = lines[i].split()
        q = np.array([float(v) for v in f[1:5]])
        t = np.array([float(v) for v in f[5:8]])
        stem = Path(f[9]).stem  # global=000000.png / meta=000000.jpg,按索引主干对齐
        out[stem] = (q, t)
    return out


def quat_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def centers_world(images: dict, convention: str) -> tuple[list[str], np.ndarray]:
    """COLMAP 语义 q,t 为 world→camera:中心 = -R^T t;'c2w' 变体:中心 = t。"""
    names: list[str] = []
    C = []
    for name, (q, t) in images.items():
        names.append(name)
        C.append(t if convention == "c2w" else quat_to_R(q).T @ (-t))
    return names, np.array(C)


def umeyama(src: np.ndarray, dst: np.ndarray) -> tuple[float, np.ndarray, np.ndarray]:
    """dst ≈ s * R @ src + t(无反射)。返回 (s, R, t)。"""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    cs, cd = src - mu_s, dst - mu_d
    cov = cd.T @ cs / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    R = U @ S @ Vt
    var = (cs ** 2).sum() / len(src)
    s = np.trace(np.diag(D) @ S) / var
    t = mu_d - s * R @ mu_s
    return float(s), R, t


def main() -> int:
    g = read_images_txt(GLOBAL_TXT)
    m = read_images_txt(META_TXT)
    common = sorted(set(g) & set(m))
    if len(common) < 1900:
        print(f"同名相机仅 {len(common)}/1940,口径存疑")
        return 1
    best = None
    for conv in ("w2c", "c2w"):
        _, Cm = centers_world({k: m[k] for k in common}, conv)
        _, Cg = centers_world({k: g[k] for k in common}, "w2c")
        s, R, t = umeyama(Cg, Cm)
        res = np.linalg.norm(Cm - (s * (Cg @ R.T) + t), axis=1)
        print(f"meta 中心口径={conv}: Umeyama s={s:.6f} 残差中位={np.median(res):.6f} p99={np.quantile(res, 0.99):.6f} (meta units)")
        if best is None or np.median(res) < best[0]:
            best = (np.median(res), conv, s, R, t, res)
    res_med, conv, s, R, t, res = best
    # 实证(2026-09-22):转换器写的是标准 COLMAP w2c(q,t;中心=-Rᵀt),meta w2c 口径
    # 残差 0.0006 meta units(≈0.13m,BA 级)且轨道面法线自检过;c2w 口径残差 0.52 应拒。
    if conv != "w2c" or res_med > 0.01:
        print(f"判读:最优口径={conv} 残差={res_med:.6f} —— 需 w2c 且 <0.01,自检失败")
        return 1

    # 自检2:轨道平面法线(global 系)映射后应指 meta ±z
    _, Cg = centers_world({k: g[k] for k in common}, "w2c")
    ctr = Cg - Cg.mean(0)
    _, _, Vt = np.linalg.svd(ctr, full_matrices=False)
    n = Vt[-1]
    n_meta = R @ n
    ang = float(np.degrees(np.arccos(min(1.0, abs(n_meta[2])))))
    print(f"自检2:轨道面法线→meta 系后与 z 夹角 = {ang:.3f}°(应 <1°)")
    if ang > 2.0:
        print("轨道面不水平,自检失败")
        return 1

    print(
        f"\n定案:meta_norm = {s:.6f} * R @ global + t;残差中位 {res_med:.6f} meta units"
        f"(1 meta unit={1 / float(json.loads((ROOT / 'datasets/mill19-colmap/meta.json').read_text(encoding='utf-8'))['normalization']['scale']):.1f} m)"
    )
    if "--save" in sys.argv:
        OUT_JSON.write_text(
            json.dumps(
                {
                    "note": "COLMAP global(sparse/0=训练PLY系) → meta 归一化系;1940 相机中心 Umeyama 配准;"
                    "下游链 p_zup_metric = (s*R@p+t)/scale_meta + center_zup_metric,见 meta.json normalization",
                    "convention_meta_centers": conv,
                    "residual_median": float(res_med),
                    "residual_p99": float(np.quantile(res, 0.99)),
                    "orbit_plane_check_deg": ang,
                    "scale": s,
                    "R": R.tolist(),
                    "t": t.tolist(),
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        print(f"已写 {OUT_JSON}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
