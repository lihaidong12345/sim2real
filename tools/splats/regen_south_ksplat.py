"""票49：south_building_recon.ksplat 再生脚本（训练产物 → 空间裁剪 → create-ksplat → 前端资产）。

链路（t48 训练产物 splats_step29999.ply 为 INRIA 59 属性变体）：
  1. numpy 空间裁剪：楼核 bbox + scale 硬帽 + 大 splat 删白（雾=天空色，保绿树冠）
     + GLB 空间 z 窗口（票49 验收修复：底界剔地下 junk 留坡地草=项7；顶界清理屋顶区=项4）；
  2. node create-ksplat（GaussianSplats3D 官方工具，ksplat-conv/ 独立工作区，level1/SH0）；
  3. 产物落 public/assets/replica/south_building_recon.ksplat（gitignore，可再生）。

裁剪/过滤参数来自票49 gate 攻坚实证（evidence t48-3dgs-pilot README-t49-gate.md）+ 2026-09-19
验收修复分析（roof-analyze.py / roof-analyze2.py：檐口 z≈18.5-19.5、山墙顶 22.6、
当前出货版底面 z=4.28 而台座 0 → 悬浮观感；z>19.5 尾部=大尺度白 spike/灰斑/暗块 junk）。
屋顶口径（用户拍板）：**不要求建出屋顶**，屋顶处/边缘的碎片和阴影清干净即可。
  --roof flat     檐口线以上全剔（最干净，默认）
  --roof pediment 硬顶抬到山墙顶 + 檐上带属性门控（保山墙，去白 spike/灰斑/暗块）
改参数后重跑即可重新出资产。

用法：code/.venv/Scripts/python.exe tools/splats/regen_south_ksplat.py [--roof flat|pediment]
前置：WSL 侧训练产物 ~/t48/runs/south-f2/splats_step29999.ply（Windows 副本见 evidence）；
     node 在 PATH；tools/splats/ksplat-conv/ 工作区（three 0.180 + GaussianSplats3D 0.4.7）。
"""

import json as _json
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_PLY = ROOT / ".scratch/evidence/t48-3dgs-pilot/splats_step29999.ply"
CONV = ROOT / "tools/splats/ksplat-conv"
PUB = ROOT / "code/platform/frontend/public/assets/replica/south_building_recon.ksplat"

# —— 裁剪/过滤参数（splat 归一化系，Y-up；实证定界见票49） ——
# 票49 条1a（悬空）：水平框放宽到包住下山坡草地（低带草 x 实测 [-26.8,23.4] 超 mesh footprint ±20.27，
# 旧框把坡草切掉致楼+草地岛悬浮 ~4m）；z 负向数据只到 -3.1，放宽后该侧自然缺、如实呈现。
# 外圈雾风险由 base 大splat删白 + v2 属性过滤（树冠白斑/低带白浊/绿邻域占比）压制，改后必 orbit 扫描复验。
BOX = {"x": (-1.35, 1.15), "z": (-0.48, 0.48)}  # 水平 footprint（splat 空间 x/z 轴）；竖向改用 GLB z 窗口
SCALE_MAX = 0.10   # exp 域硬帽（p99=0.02；0.3≈半楼高会放雾）
OPAC_MIN = 0.10    # sigmoid 域
WHITE = {"sat_max": 0.22, "bright_max": 0.92, "scale_min": 0.02}  # 大 splat 删白阈值

# —— GLB 空间竖向窗口（票49 验收修复，经 M_FINAL 变换后判定；glb z=0 是台座/地面） ——
Z_GLB_MIN = 0.4    # 底界：剔台座之下地下 junk、保留随坡落到台座的草地（项7「底部悬空」）
ROOF_MODES = {
    # 项4 屋顶清理（用户拍板：不建屋顶，屋顶处/边缘碎片+阴影清干净）
    # flat：檐口线（z≈18.5-19.5，实测量众数带）以上全剔 → 干净平顶
    "flat": {"z_max": 19.2},
    # pediment：硬顶抬到山墙顶下（22.6 实测），檐上带（>19.2）属性门控保山墙实体、
    # 剔白 spike（scale 0.010-0.012/bright>0.9）、灰斑（sat<0.05）、暗块（bright<0.12）、
    # 楼 footprint 之外漂浮 junk（roof-analyze2 y≈-12 平面网格实锤）
    "pediment": {
        "z_max": 21.6, "eaves": 19.2,
        "scale_max": 0.0065, "bright_min": 0.12, "bright_max": 0.85, "sat_min": 0.05,
        "footprint": {"x": 16.5, "y": 9.5},
    },
    # v2（验收二轮定稿）：分区切顶+定向剔 floater——
    #   ①主切面 19.6（檐口上，东端山墙三角 19-19.5 保全）；
    #   ②柱廊带（proj 12.5-15.8，立面法线方向距离）抬到 21.3：保柱头/檐部/WN 墙角
    #     （mesh 实证该带真实结构顶 21.5；19.2 一刀曾误删=验收二轮项5「柱子少了/墙角没了」）；
    #   ③proj>15.8 且 z>18 硬剔：mesh 该区 0 顶点=纯 floater 区（验收二轮标注的檐上暗色刺）；
    #   ④檐带(z>18.5) footprint(|x|>17.5|>9.5) 外剔（前院 y≈-12 漂浮 junk）；
    #   ⑤楼体盒外树冠白斑（bright>0.75/sat<0.18/scale<0.0035/z>8）剔（树丛白色光点）；
    #   ⑥低带(z<6) 白浊 splat（bright>0.72/sat<0.35，FPV 白色包围=近场雾斑）剔。
    "v2": {
        "z_max": 19.6, "portico": {"proj": (12.5, 15.8), "z_max": 21.3},
        "front_void": {"proj_min": 15.8, "z_min": 18.0},
        "band_footprint": {"x": 17.5, "y": 9.5, "z_min": 18.5},
        "box": {"x": 16.2, "y": 8.8},
        "tree_white": {"bright": 0.75, "sat": 0.18, "scale": 0.0035, "z": 8},
        "low_white": {"bright": 0.72, "sat": 0.35, "z": 6},
    },
}

# —— M_FINAL：splat 系(COLMAP 归一化,Y-up) -> glb 局部顶点系(Z-up)，行主序（票49 刚体 ICP 产物，
#    与 meta.splat.align.matrix 同一定稿；meanNN 0.27m / median 0.16m）。资产字节无关，改对齐才需动。 ——
M_FINAL_ROWMAJOR = [
    20.97810404, 1.82819538, 0.19125612, -2.38106675,
    0.57280298, -4.4196472, -20.581505, 3.34481582,
    -1.74664666, 20.50814827, -4.45250553, 11.06872678,
    0.0, 0.0, 0.0, 1.0,
]

# 训练相机平均水平方向（正立面朝外法线，splat 系方向向量；与 meta.splat.view_dir_splat 同一定稿）
VIEW_DIR_SPLAT = [-0.959, 0.0, -0.283]


def read_inria_ply(path: Path):
    with open(path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        lines = header.decode().splitlines()
        nverts = int(next(l for l in lines if l.startswith("element vertex")).split()[-1])
        props = [l.split()[-1] for l in lines if l.startswith("property float")]
    dt = np.dtype([(p, "<f4") for p in props])
    return np.fromfile(path, dtype=dt, count=nverts, offset=len(header)), props, dt


def bootstrap_conv() -> None:
    """自举：ksplat-conv 工作区库副本缺失时从 frontend/node_modules 拷建（build/node_modules 不入 git）。"""
    import json as _json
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
            _json.dumps({"name": "three", "version": "0.180.0", "type": "module", "main": "three.module.js",
                         "exports": {".": "./three.module.js"}}))
        shutil.copyfile(three_dir / "three.module.js", shim / "three.module.js")
        shutil.copyfile(three_dir / "three.core.js", shim / "three.core.js")


def ensure_meta_splat() -> None:
    """自愈：assets/scenes meta.json 被 runner 再生会丢 splat 字段（assets/scenes 不入 git），缺失时按定稿补写。"""
    meta_path = ROOT / "assets/scenes/south_building_recon/meta.json"
    if not meta_path.is_file():
        return
    meta = _json.loads(meta_path.read_text(encoding="utf-8"))
    if isinstance(meta.get("splat"), dict):
        return
    meta["splat"] = {
        "url": "south_building_recon.ksplat",  # 相对占位；scene_registry 扫描时改写为 /assets/replica/ 绝对 url
        "align": {
            "matrix": M_FINAL_ROWMAJOR,
            "note": "splat(COLMAP归一化系,Y-up) -> glb局部顶点系(Z-up): 票49 刚体ICP对mesh顶点, meanNN 0.27m/median 0.16m; 前端渲染须再乘库补偿 RotX(-90°)(replica.ts LIB_DATA_COMP, GaussianSplats3D 对 ksplat 数据内部叠 -90°X, 不补偿则楼侧躺90°)",
        },
        "center": [0.08, 0.10, 0.13],
        "view_dir_splat": [-0.959, 0.0, -0.283],
        "sh_degree": 0,
        "note": "票49 定稿常量,再生资产后由此自愈回写; 前端使用时行主序须 .transpose()",
    }
    meta_path.write_text(_json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print("meta.json 缺 splat 字段，已按票49 定稿自愈回写")


def main() -> int:
    roof_mode = "v2"
    if "--roof" in sys.argv:
        i = sys.argv.index("--roof")
        if i + 1 < len(sys.argv) and sys.argv[i + 1] in ROOF_MODES:
            roof_mode = sys.argv[i + 1]
    if not SRC_PLY.is_file():
        print(f"训练产物副本不存在：{SRC_PLY}")
        return 1
    bootstrap_conv()
    ensure_meta_splat()
    data, props, dt = read_inria_ply(SRC_PLY)
    x, y, z = (data["x"].astype(np.float64), data["y"].astype(np.float64), data["z"].astype(np.float64))
    scl = np.exp(np.stack([data["scale_0"], data["scale_1"], data["scale_2"]], 1).astype(np.float64)).max(1)
    opac = 1.0 / (1.0 + np.exp(-data["opacity"].astype(np.float64)))
    r = 0.5 + 0.281574 * data["f_dc_0"].astype(np.float64)
    g = 0.5 + 0.281574 * data["f_dc_1"].astype(np.float64)
    b = 0.5 + 0.281574 * data["f_dc_2"].astype(np.float64)
    sat = (np.maximum(np.maximum(r, g), b) - np.minimum(np.minimum(r, g), b)) / (np.maximum(np.maximum(r, g), b) + 1e-6)
    mx = np.maximum(np.maximum(r, g), b)
    is_white = (scl > WHITE["scale_min"]) & ((sat < WHITE["sat_max"]) | (mx > WHITE["bright_max"]))
    base = (
        (x > BOX["x"][0]) & (x < BOX["x"][1]) & (z > BOX["z"][0]) & (z < BOX["z"][1])
        & (opac >= OPAC_MIN) & (scl <= SCALE_MAX) & ~is_white
    )
    # GLB 空间竖向窗口：z=台座0 之下剔（地下 junk），顶界按屋顶口径
    M = np.array(M_FINAL_ROWMAJOR, dtype=np.float64).reshape(4, 4)
    gx, gy, gz = (M @ np.stack([x, y, z, np.ones_like(x)]))[:3]
    roof = ROOF_MODES[roof_mode]
    vwin = (gz >= Z_GLB_MIN) & (gz <= roof["z_max"])
    keep = base & vwin
    n_vwin = int(keep.sum())
    if roof_mode == "pediment":
        # 檐上带（>eaves）只留楼 footprint 内的「实体感」splat：小尺度、不太亮不太暗、有饱和度
        band = gz > roof["eaves"]
        ok_band = (
            (np.abs(gx) <= roof["footprint"]["x"]) & (np.abs(gy) <= roof["footprint"]["y"])
            & (scl <= roof["scale_max"]) & (mx >= roof["bright_min"]) & (mx <= roof["bright_max"]) & (sat >= roof["sat_min"])
        )
        keep &= ~band | ok_band
    elif roof_mode == "v2":
        # 立面法线水平方位（方向向量只经旋转；与前端 extractRotation 修正同口径）
        dirH = M[:3, :3] @ np.array(VIEW_DIR_SPLAT, dtype=np.float64)
        dirH[2] = 0
        dirH /= np.linalg.norm(dirH)
        proj = (gx - M[0, 3]) * dirH[0] + (gy - M[1, 3]) * dirH[1]
        p0, p1 = roof["portico"]["proj"]
        portico = (proj >= p0) & (proj <= p1)
        # ②柱廊带抬顶（保柱头/檐部/墙角）；其余主切面
        keep &= (gz <= roof["z_max"]) | (portico & (gz <= roof["portico"]["z_max"]))
        n_ceiling = int(keep.sum())
        # ③立面悬空前缘硬剔（mesh 实证 0 结构）
        keep &= ~((proj > roof["front_void"]["proj_min"]) & (gz > roof["front_void"]["z_min"]))
        n_void = int(keep.sum())
        # ④檐带 footprint 外剔
        bp = roof["band_footprint"]
        keep &= ~((gz > bp["z_min"]) & ((np.abs(gx) > bp["x"]) | (np.abs(gy) > bp["y"])))
        n_band = int(keep.sum())
        # ⑤楼体盒外树冠白斑
        tw = roof["tree_white"]
        inside_box = (np.abs(gx) <= roof["box"]["x"]) & (np.abs(gy) <= roof["box"]["y"])
        keep &= ~(~inside_box & (gz > tw["z"]) & (mx > tw["bright"]) & (sat < tw["sat"]) & (scl < tw["scale"]))
        n_tree = int(keep.sum())
        # ⑥低带白浊（FPV 白色包围）
        lw = roof["low_white"]
        keep &= ~((gz < lw["z"]) & (mx > lw["bright"]) & (sat < lw["sat"]))
        # ⑦树冠白斑：白 splat 的 27 体素(1.5m)邻域以绿植为主（绿占比≥0.75 且绿数≥50）→ 叶隙光斑剔。
        #   只看绿计数会殃及全场景（草地让 43 万白候选全中=资产砍半的教训）；占比判定下墙面体素
        #   含大量砖/石/窗非绿 splat，占比低 → 贴楼窗框/石饰自然豁免
        green = (g >= np.maximum(r, b)) & (sat > 0.25) & (opac > 0.3) & (gz > 3)
        vox = np.clip(np.floor(np.stack([gx, gy, gz]) / 1.5).astype(np.int64) + 32, 0, 64)
        vkey = (vox[0] * 65 + vox[1]) * 65 + vox[2]
        gcount = np.bincount(vkey[green], minlength=65 ** 3)
        tcount = np.bincount(vkey[base], minlength=65 ** 3)
        ga = np.zeros(len(data), dtype=np.int64)
        ta = np.zeros(len(data), dtype=np.int64)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    vk = np.clip(((vox[0] + dx) * 65 + (vox[1] + dy)) * 65 + (vox[2] + dz), 0, 65 ** 3 - 1)
                    ga += gcount[vk]
                    ta += tcount[vk]
        cand = (mx > 0.6) & (sat < 0.35) & (gz > 6) & (scl < 0.006)
        gratio = ga / np.maximum(ta, 1)
        for th, gt in ((0.6, 30), (0.75, 50), (0.85, 80)):
            print(f"  树冠白斑 ratio>={th}&green>={gt}: {int((cand & (ga >= gt) & (gratio >= th)).sum())}")
        keep &= ~(cand & (ga >= 50) & (gratio >= 0.75))
    sub = data[keep]
    print(f"裁剪[{roof_mode}]：{len(data)} -> base {int(base.sum())} -> 竖窗 {n_vwin} -> 终 {keep.sum()} splats（{keep.mean() * 100:.1f}%）")
    print(f"  GLB z 窗口 [{Z_GLB_MIN}, {roof['z_max']}]m；剔除竖窗外 {int(base.sum() - n_vwin)}（底 {int((base & (gz < Z_GLB_MIN)).sum())} / 顶 {int((base & (gz > roof['z_max'])).sum())}）")

    crop_ply = CONV / "south-crop.ply"
    hdr = ["ply", "format binary_little_endian 1.0", f"element vertex {len(sub)}"]
    hdr += [f"property float {p}" for p in props] + ["end_header"]
    with open(crop_ply, "wb") as f:
        f.write(("\n".join(hdr) + "\n").encode())
        f.write(sub.tobytes())

    out_ksplat = CONV / "south-crop.ksplat"
    rc = subprocess.call(
        ["node", "create-ksplat.js", "south-crop.ply", "south-crop.ksplat", "1", "1", "0,0,0", "5.0", "256", "0"],
        cwd=CONV,
    )
    if rc != 0 or not out_ksplat.is_file():
        print("create-ksplat 失败（查 node 与 ksplat-conv 工作区）")
        return 1
    shutil.copyfile(out_ksplat, PUB)
    print(f"产物：{PUB}（{PUB.stat().st_size / 1e6:.1f} MB）")
    print("对齐矩阵无需变动（meta.splat.align 与资产字节无关）。浏览器强刷验证。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
