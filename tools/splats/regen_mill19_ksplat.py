"""票51 执行单4-6:Mill19 出货资产 regen(训练 PLY → 空间裁剪 → create-ksplat → 前端资产 + 场景 meta)。

链路(承 regen_south_ksplat 模式,数值全部按本场景数据画像实测,禁照搬南楼):
  1. 坐标链:训练 PLY = COLMAP global 系(gauge 任意)→ frame_global_to_meta.json
     (1940 相机中心 Umeyama,mill19_frame_register.py 产物,残差 0.0006 meta units)
     → meta 归一化系 → /scale+center 到 zup 米制;1 PLY 单位 = s_reg/s_meta = 36.38m。
  2. 数据画像(mill19_ply_profile.py):地面 z≈-41.3m(相机 AGL 41m)、楼体高 ~25m、
     致密区 r<350m、训练画面无天空;高空/地下/远场大尺度暗淡 splat = junk。
  3. 裁剪过滤(平台系:y=0 地面,建筑主轴对齐 +x):
     竖窗 [-4, 28]m(下剔地下 junk;上=楼顶线+2m,实心近场密集带顶 26m,26m~相机平面
       只有孤立 ghost——原 41.5 松边界是空中伪影源)、
     水平 r≤200m(票53 刀3B 用户拍板:远场 apron 由天空+地面 Mesh/PBR 接管)、scale 帽 15m(p99=5.2)、opacity 下限 0.03
     (中位 0.155,MCMC 低透明基线,南楼 0.10 会砍 30% 不可照搬)、大 splat 删雾(>5m 且暗淡/惨白)、
     空中伪影三连(2026-09-23 用户验收反馈,.scratch/tmp/mill19-floater-census.py 对质
       出货实测):z 收顶 + 孤立 floater(体素 2m support≤8;楼体墙面 p5=61 极密、空中
       极疏,判别度近满)+ 楼周半空稀疏簇(r≥150 且 h>6 且 support≤24)。
  4. 对齐:平台系解析映射(无 mesh,ICP 基准不适用):地面归零 + 建筑质心原点 +
     PCA 主轴对齐 +x,全部从数据现算,合成单个 4×4 行主序入 meta.splat.align.matrix
     (前端 meshless 路径 modelMatrix=I,full=align·LIB_DATA_COMP,与南楼同构,
      库 -90°X 约定取消关系须经水平相机终审复验)。
  5. create-ksplat(level1/SH0,字节确定性)→ public + evidence 副本;场景 meta.json
     (assets/scenes/mill19_building/)含 bbox_local_m/view_dir_splat/center。

用法:code/.venv/Scripts/python.exe tools/splats/regen_mill19_ksplat.py
前置:node 在 PATH;tools/splats/ksplat-conv/ 工作区(bootstrap 同南楼)。
"""

import json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_PLY = ROOT / ".scratch/evidence/mill19-judge/splats_step29999_colmap_mcmc.ply"
REG_JSON = ROOT / "datasets/mill19-colmap/frame_global_to_meta.json"
DATASET_META = ROOT / "datasets/mill19-colmap/meta.json"
CONV = ROOT / "tools/splats/ksplat-conv"
PUB = ROOT / "code/platform/frontend/public/assets/replica/mill19_building.ksplat"
SCENE_DIR = ROOT / "assets/scenes/mill19_building"
EVIDENCE = ROOT / ".scratch/evidence/mill19-judge/mill19_building.ksplat"

SH_C0 = 0.28209479177387814

# —— 裁剪/过滤参数(平台系,米;画像依据见模块 docstring) ——
R_MAX = 200.0        # 水平半径(绕建筑质心);票53 刀3B 用户拍板 350→200:apron 交真地面接管
Z_MIN_AGL = -4.0     # 地面以下 4m(地下 junk 余量)
Z_MAX_AGL = 28.0     # 楼顶线+2m:实心(opac>0.5)近场密集带顶 26m(census 实测),之上必 ghost
SCALE_MAX = 15.0     # exp 域硬帽(米;p99=5.2,p99.9=27.9 → 只削巨型雾团)
OPAC_MIN = 0.03      # sigmoid 域(MCMC 全体低透明,南楼 0.10 不可照搬)
WHITE = {"scale_min": 5.0, "sat_max": 0.12, "bright_max": 0.96, "opac_max": 0.5}  # 大 splat 删雾
# —— 空中伪影三连(census 2026-09-23 实测;support=体素 3×3×3 邻域 splat 计数,含自身) ——
ISO_CELL = 2.0       # 体素边长:楼体墙面 support p5=61(极密),空中 p25≈1(极疏)
ISO_K_GLOBAL = 8     # 全局孤立 floater(孤立点/短链),census 实测 7,654
ISO_K_AIR = 24       # 楼周半空稀疏簇:r≥AIR_R 且 h>AIR_H_MIN,census 实测 3,528
AIR_R = 150.0
AIR_H_MIN = 6.0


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


def voxel_support(Pp: np.ndarray, cell: float) -> np.ndarray:
    """每点 3×3×3 体素邻域(±cell 米)内 splat 计数(含自身);楼体密/空中疏的 floater 判据。"""
    ijk = np.floor(Pp / cell).astype(np.int64)
    ijk -= ijk.min(0)
    dims = ijk.max(0) + 1
    key = (ijk[:, 0] * dims[1] + ijk[:, 1]) * dims[2] + ijk[:, 2]
    uniq, cnt = np.unique(key, return_counts=True)
    sup = np.zeros(len(Pp), np.int32)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            for dz in (-1, 0, 1):
                nb = key + ((dx * dims[1] + dy) * dims[2] + dz)
                pos = np.clip(np.searchsorted(uniq, nb), 0, len(uniq) - 1)
                sup += np.where(uniq[pos] == nb, cnt[pos], 0)
    return sup


def bootstrap_conv() -> None:
    """自举 ksplat-conv 工作区(同 regen_south_ksplat)。"""
    gs_src = ROOT / "code/platform/frontend/node_modules/@mkkellogg/gaussian-splats-3d/build/gaussian-splats-3d.module.js"
    three_dir = ROOT / "code/platform/frontend/node_modules/three/build"
    dst_lib = CONV / "build"
    ok = (dst_lib / "gaussian-splats-3d.module.js").is_file() and (dst_lib / "demo/lib/three.module.js").is_file()
    if not ok:
        dst_lib.mkdir(parents=True, exist_ok=True)
        (dst_lib / "demo/lib").mkdir(parents=True, exist_ok=True)
        shutil.copyfile(gs_src, dst_lib / "gaussian-splats-3d.module.js")
        shutil.copyfile(three_dir / "three.module.js", dst_lib / "demo/lib/three.module.js")
        shutil.copyfile(three_dir / "three.core.js", dst_lib / "demo/lib/three.core.js")
    shim = CONV / "node_modules/three"
    if not (shim / "package.json").is_file():
        shim.mkdir(parents=True, exist_ok=True)
        (shim / "package.json").write_text(
            json.dumps({"name": "three", "version": "0.180.0", "type": "module", "main": "three.module.js",
                        "exports": {".": "./three.module.js"}}))
        shutil.copyfile(three_dir / "three.module.js", shim / "three.module.js")
        shutil.copyfile(three_dir / "three.core.js", shim / "three.core.js")


def main() -> int:
    if not SRC_PLY.is_file() or not REG_JSON.is_file():
        print("PLY 或配准 json 不存在(先跑 mill19_frame_register.py --save)")
        return 1
    bootstrap_conv()

    meta = json.loads(DATASET_META.read_text(encoding="utf-8"))
    nm = meta["normalization"]
    s_meta = float(nm["scale"])
    c_meta = np.array(nm["center_zup_metric"])
    reg = json.loads(REG_JSON.read_text(encoding="utf-8"))
    s_reg, R_reg, t_reg = float(reg["scale"]), np.array(reg["R"]), np.array(reg["t"])
    m_unit = s_reg / s_meta
    print(f"坐标链:1 PLY 单位 = {m_unit:.2f}m;配准残差 {reg['residual_median']:.6f} meta units,轨道面 {reg['orbit_plane_check_deg']:.2f}°")

    data, props = read_inria_ply(SRC_PLY)
    n = len(data)
    P = np.stack([data["x"], data["y"], data["z"]], 1).astype(np.float64)
    Zm = (s_reg * (P @ R_reg.T) + t_reg) / s_meta + c_meta  # zup 米制
    x, y, zg = Zm[:, 0], Zm[:, 1], Zm[:, 2]
    r_xy = np.hypot(x, y)
    scl = np.exp(np.stack([data["scale_0"], data["scale_1"], data["scale_2"]], 1).astype(np.float64)).max(1) * m_unit
    opac = 1.0 / (1.0 + np.exp(-data["opacity"].astype(np.float64)))
    rr = np.clip(0.5 + SH_C0 * data["f_dc_0"].astype(np.float64), 0, 1)
    gg = np.clip(0.5 + SH_C0 * data["f_dc_1"].astype(np.float64), 0, 1)
    bb = np.clip(0.5 + SH_C0 * data["f_dc_2"].astype(np.float64), 0, 1)
    mx = np.maximum(np.maximum(rr, gg), bb)
    sat = (mx - np.minimum(np.minimum(rr, gg), bb)) / (mx + 1e-6)

    # 地面 z:近场 1m 直方图峰值(r<300,z∈[-60,-30])
    hist, edges = np.histogram(zg[(r_xy < 300) & (zg > -60) & (zg < -30)], bins=np.arange(-60, -29, 1.0))
    gz = float(edges[int(hist.argmax())] + 0.5)
    print(f"地面 z = {gz:.1f}m(峰值 bin;相机 AGL ≈ {-gz:.1f}m)")

    # 建筑主轴/质心:楼体 splats(离地 4m 起、楼顶 4m 止——贴地带杂物会带偏轴,
    #  axis-check.png 三带对照:gz+2 带 -86.7°/轴比1.89 偏,gz+4..+22 带 -70°/2.6 贴合)PCA
    bmask = (r_xy < 250) & (zg > gz + 4) & (zg < gz + 22)
    pts = np.stack([x[bmask], y[bmask]], 1)
    mu = pts.mean(0)
    _, sv, vt = np.linalg.svd(pts - mu, full_matrices=False)
    ax = vt[0]
    if ax[0] < 0:
        ax = -ax
    theta = float(np.degrees(np.arctan2(ax[1], ax[0])))
    print(f"建筑主轴方位 {theta:.1f}°(轴比 {sv[0] / sv[1]:.2f}),质心=({mu[0]:.0f},{mu[1]:.0f})m,楼体 splats={int(bmask.sum())}")

    # 平台系:y=z−gz(地面0),水平绕质心旋转 −θ(主轴→+x)
    cth, sth = np.cos(np.radians(-theta)), np.sin(np.radians(-theta))
    px = (x - mu[0]) * cth - (y - mu[1]) * sth
    py = (x - mu[0]) * sth + (y - mu[1]) * cth
    py_up = zg - gz

    r_c = np.hypot(px, py)  # 票53 刀3B:绕建筑质心的水平半径(旧 r_xy 绕地图原点,与注释/口径不符)
    keep = (
        (r_c <= R_MAX)
        & (py_up >= Z_MIN_AGL) & (py_up <= Z_MAX_AGL)
        & (opac >= OPAC_MIN)
        & (scl <= SCALE_MAX)
    )
    n_step = keep.sum()
    is_fog = (scl > WHITE["scale_min"]) & ((sat < WHITE["sat_max"]) | (mx > WHITE["bright_max"])) & (opac < WHITE["opac_max"])
    keep &= ~is_fog
    # 空中伪影三连(在窗内存活集上现算 support):孤立 floater + 楼周半空稀疏簇
    idx = np.nonzero(keep)[0]
    sup = voxel_support(np.stack([px[idx], py[idx], py_up[idx]], 1), ISO_CELL)
    iso_g = sup <= ISO_K_GLOBAL
    iso_a = (np.hypot(px[idx], py[idx]) >= AIR_R) & (py_up[idx] > AIR_H_MIN) & (sup <= ISO_K_AIR)
    iso = iso_g | iso_a
    keep[idx[iso]] = False
    print(f"裁剪:{n} → 窗口/帽 {n_step}({n_step / n * 100:.1f}%)→ 删大splat雾 {int((n_step & is_fog).sum())}"
          f"→ 删孤立floater {int(iso_g.sum())}+半空稀疏簇 {int((iso_a & ~iso_g).sum())}"
          f" → 终 {int(keep.sum())}({keep.mean() * 100:.1f}%),ksplat 预计 {int(keep.sum()) * 24 / 1e6:.0f}MB")
    if keep.sum() < 500000:
        print("存活过少,参数存疑,拒产出")
        return 1

    # 对齐矩阵(splat PLY → 平台系,行主序 4×4)。完整链:
    #   p_metric = (s_reg·R_reg@p + t_reg)/s_meta + c_meta
    #   p_plat   = Perp @ Rz(−θ) @ (p_metric − [cx,cy,gz]);Rz 出(主轴,次轴,向上),Perp 换成
    #              three.js Y-up 平台序(主轴,向上,次轴)
    # ⇒ A = m_unit·Perp@Rz@R_reg(各行范数均=m_unit),b = Perp@Rz@(t_reg/s_meta + c_meta − shift)
    Rz = np.array([[cth, -sth, 0.0], [sth, cth, 0.0], [0.0, 0.0, 1.0]])
    Perp = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])
    m_unit = s_reg / s_meta
    A = m_unit * (Perp @ Rz @ R_reg)
    b = Perp @ Rz @ (t_reg / s_meta + c_meta - np.array([mu[0], mu[1], gz]))
    # 数值自检:平台坐标必须逐位等于 px/py/py_up(真实链),防矩阵拼装与链脱节(单位/轴序错位曾实锤)
    P_plat_mat = P @ A.T + b
    assert np.abs(P_plat_mat[:, 0] - px).max() < 1e-9, "对齐矩阵 x 分量与链不一致"
    assert np.abs(P_plat_mat[:, 1] - py_up).max() < 1e-9, "对齐矩阵 y 分量与链不一致"
    assert np.abs(P_plat_mat[:, 2] - py).max() < 1e-9, "对齐矩阵 z 分量与链不一致"

    sub = data[keep]
    bx0, bx1 = float(px[keep].min()), float(px[keep].max())
    bz0, bz1 = float(py[keep].min()), float(py[keep].max())
    by0, by1 = float(py_up[keep].min()), float(py_up[keep].max())
    print(f"平台 bbox:x[{bx0:.0f},{bx1:.0f}] y[{by0:.1f},{by1:.1f}] z[{bz0:.0f},{bz1:.0f}](m,主轴系)")

    crop_ply = CONV / "mill19-crop.ply"
    hdr = ["ply", "format binary_little_endian 1.0", f"element vertex {len(sub)}"]
    hdr += [f"property float {p}" for p in props] + ["end_header"]
    with open(crop_ply, "wb") as f:
        f.write(("\n".join(hdr) + "\n").encode())
        f.write(sub.tobytes())

    out_ksplat = CONV / "mill19-crop.ksplat"
    rc = subprocess.call(
        ["node", "create-ksplat.js", "mill19-crop.ply", "mill19-crop.ksplat", "1", "1", "0,0,0", "5.0", "256", "0"],
        cwd=CONV,
    )
    if rc != 0 or not out_ksplat.is_file():
        print("create-ksplat 失败(查 node 与 ksplat-conv 工作区)")
        return 1
    PUB.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(out_ksplat, PUB)
    EVIDENCE.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(out_ksplat, EVIDENCE)
    print(f"产物:{PUB}({PUB.stat().st_size / 1e6:.1f}MB)+ evidence 副本")

    # orbit 目标(建筑质心,离地 12m)splat 系坐标
    c_splat = np.linalg.inv(A) @ (np.array([0.0, 12.0, 0.0]) - b)
    # view_dir_splat:垂直主轴的立面法线。无人机环拍 360°,均值视线≈0 不可用;
    # 取平台系 (0,0,−1)(主厂房在 −across 侧,axis-check.png)逆映射到 splat 系
    A_rot = A / m_unit  # 对齐矩阵旋转部分(去尺度)
    view_splat_h = A_rot.T @ np.array([0.0, 0.0, -1.0])
    view_splat_h /= np.linalg.norm(view_splat_h)
    print(f"view_dir_splat(主轴垂直立面法线)=({view_splat_h[0]:.3f},{view_splat_h[1]:.3f},{view_splat_h[2]:.3f})")
    # 4×4 行主序(南楼同约定:平移在 index 3/7/11,前端 fromArray 后 .transpose())
    M4 = np.eye(4)
    M4[:3, :3] = A
    M4[:3, 3] = b

    SCENE_DIR.mkdir(parents=True, exist_ok=True)
    scene_meta = {
        "scene": "mill19_building",
        "dataset": "Mill 19 Building (CMU building-pixsfm)",
        "created": __import__("datetime").datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "generator": "tools/splats/regen_mill19_ksplat.py",
        "category": "outdoor",
        "note": "票51 纯 splat 场景(无 mesh):渲染=splat,bbox/取景按 meta.splat 派生;"
                "对齐=相机中心 Umeyama 配准链解析映射(无 ICP 基准),水平相机终审复验 LIB_DATA_COMP 取消关系",
        "bbox_platform_m": {
            "note": "平台系(y-up 米制,已含 align):x=建筑主轴,z=次轴,y=地面0;meshless 前端据此建 stage/取景",
            "min": [round(bx0, 1), round(by0, 1), round(bz0, 1)],
            "max": [round(bx1, 1), round(by1, 1), round(bz1, 1)],
            "dims": [round(bx1 - bx0, 1), round(by1 - by0, 1), round(bz1 - bz0, 1)],
        },
        "splat": {
            "url": "mill19_building.ksplat",
            "align": {
                "matrix": [round(float(v), 8) for v in M4.flatten()],
                "note": "splat(COLMAP global 系)→ 平台系(y-up 米制,地面 y=0,建筑主轴 +x,质心原点):"
                        "1940 相机中心 Umeyama(global→meta 归一化)× meta 米制链 + 地面归零/PCA 主轴取向;"
                        "前端 meshless full=modelMatrix(I)·align·LIB_DATA_COMP,行主序须 .transpose()",
            },
            "center": [round(float(v), 4) for v in c_splat],
            "view_dir_splat": [round(float(v), 4) for v in view_splat_h],
            "sh_degree": 0,
            "bbox": {
                "note": "平台系(y-up 米制,已含 align);meshless 前端 stage/取景/手感按此派生",
                "min": [round(bx0, 1), round(by0, 1), round(bz0, 1)],
                "max": [round(bx1, 1), round(by1, 1), round(bz1, 1)],
            },
        },
    }
    (SCENE_DIR / "meta.json").write_text(json.dumps(scene_meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"场景 meta:{SCENE_DIR / 'meta.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
