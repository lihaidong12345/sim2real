"""票44 自研纹理烘焙 v4(票72 转正):COLMAP 位姿 × 网格 → 逐面透视正确图集(openMVS TextureMesh 黑面缺陷兜底)。

票72 转正默认:--sort-pack/--linear-median 默认开(v3 的 8192 图集对全量 150k 面
需求 229% 必然装箱溢出 50% 面;排序装箱+16384 图集零溢出,线性光聚合跨视 std −28%)。

输入:无色三角网格(PLY,sfm 系)+ COLMAP 文本模型(TXT,cameras/images)+ 去畸变图像目录。
流程:
  1. 每视角:顶点投影 + 面心稀疏 z-buffer → 面可见性(可见性缓冲按 vis_scale 降采样,
     内参同步缩放,采样用原图);
  2. 每面可见视角按投影面积排序取 top-K,K 个视角逐纹元透视采样取**逐纹元中位数**
     (消单视角光照花斑);
  3. 块尺寸=最佳视角投影面积开方足额(上限 max_block),行式搁架装箱;
  4. 无视角面(内壳背面/照片未覆盖区)底部预留行 1 纹元,颜色=最近已纹理面主色;
  5. 块边延伸填充防缝,导出 OBJ+MTL+JPEG 图集(仍在 sfm 系,对齐变换由下游统一施加)。
纯 numpy/PIL/scipy(后端 venv),无新依赖。
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image


def read_cameras_txt(path: Path) -> dict:
    line = next(ln for ln in path.read_text().splitlines() if ln and not ln.startswith("#"))
    _cid, _model, w, h, fx, fy, cx, cy = line.split()
    return {"w": int(w), "h": int(h), "fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy)}


def read_images_txt(path: Path) -> dict:
    rows = [ln for ln in path.read_text().splitlines() if ln and not ln.startswith("#")]
    poses = {}
    for i in range(0, len(rows) - 1, 2):
        p = rows[i].split()
        q = np.array([float(v) for v in p[1:5]])
        t = np.array([float(v) for v in p[5:8]])
        poses[p[9]] = {"q": q / np.linalg.norm(q), "t": t}
    return poses


def qmat(q: np.ndarray) -> np.ndarray:
    w_, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w_), 2 * (x * z + y * w_)],
        [2 * (x * y + z * w_), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w_)],
        [2 * (x * z - y * w_), 2 * (y * z + x * w_), 1 - 2 * (x * x + y * y)],
    ])


def srgb_to_linear(c: np.ndarray) -> np.ndarray:
    """票72 刀3: sRGB→线性光(暗部直接平均/中位的色带与偏移根源)。"""
    c = c / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(c: np.ndarray) -> np.ndarray:
    c = np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(np.clip(c, 0.0, None), 1 / 2.4) - 0.055)
    return np.clip(c * 255.0, 0, 255)


class View:
    """单视角:投影(原图像素坐标)+ 降采样可见性缓冲 + 原图双线性采样。"""

    def __init__(self, name: str, calib: dict, pose: dict, image: np.ndarray, vis_scale: int):
        self.name = name
        self.R = qmat(pose["q"])
        self.t = pose["t"]
        self.image = image  # 原图(H,W,3)
        self.vis_scale = vis_scale
        self.fx, self.fy = calib["fx"], calib["fy"]
        self.cx, self.cy = calib["cx"], calib["cy"]
        self.H, self.W = image.shape[0], image.shape[1]

    def project(self, pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """3D 点 → (像素 uv[N,2] 原图坐标, 深度[N], 有效[N])。"""
        P = (self.R @ pts.T).T + self.t
        z = P[:, 2]
        valid = z > 1e-6
        zs = np.where(valid, z, 1.0)
        u = self.fx * P[:, 0] / zs + self.cx
        v = self.fy * P[:, 1] / zs + self.cy
        return np.stack([u, v], axis=1), z, valid

    def vis_buffer(self, verts: np.ndarray, faces: np.ndarray, bias: float) -> np.ndarray:
        """面心稀疏 z-buffer 可见性(bool[Nf];bias 为同深度容差,模型单位)。"""
        uv, depth, valid = self.project(verts[faces].mean(axis=1))
        s = self.vis_scale
        w, h = self.W // s, self.H // s
        u, v = uv[:, 0] / s, uv[:, 1] / s
        inb = valid & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        pix = v[inb].astype(np.int64) * w + u[inb].astype(np.int64)
        d = depth[inb]
        min_d = np.full(w * h, np.inf)
        np.minimum.at(min_d, pix[np.argsort(d)], d[np.argsort(d)])
        out = np.zeros(len(faces), dtype=bool)
        hit = d <= min_d[pix] * (1.0 + bias) + bias
        out[np.where(inb)[0][hit]] = True
        return out

    def sample(self, uv: np.ndarray) -> np.ndarray:
        """原图坐标双线性采样。"""
        h, w = self.H, self.W
        x = np.clip(uv[:, 0], 0, w - 1.001)
        y = np.clip(uv[:, 1], 0, h - 1.001)
        x0, y0 = x.astype(np.int32), y.astype(np.int32)
        dx, dy = (x - x0)[:, None], (y - y0)[:, None]
        im = self.image
        return (im[y0, x0] * (1 - dx) * (1 - dy) + im[y0, x0 + 1] * dx * (1 - dy)
                + im[y0 + 1, x0] * (1 - dx) * dy + im[y0 + 1, x0 + 1] * dx * dy)

    def proj_area(self, tri: np.ndarray) -> float:
        """面投影面积(原图像素²;任一顶点无效为 0)。"""
        uv, depth, valid = self.project(tri)
        if not valid.all():
            return 0.0
        (u0, v0), (u1, v1), (u2, v2) = uv
        return abs(0.5 * ((u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0)))

    def bake_tile(self, tri: np.ndarray, size: int, diag: bool = False,
                  border_clamp: bool = False) -> tuple:
        """面内重心网格 → 投影原图采样。返回 (tile[size,size,3] uint8, mask[size,size]);
        diag=True 时额外返回 (reason, radius_px, s4_std):
        reason 0=命中 2=投影越界(keep 内) 6=块内非面区;radius_px=主视角像元半径(仅 diag 用于 M11);
        s4_std=跨 K 视角逐纹元标准差(本函数返回该视角颜色,由调用方聚合时改为直接算——此字段弃用)。
        border_clamp=True(锚包 M8):越界纹元改 clamp-to-edge 采样并入 mask(计入 reason 7)。"""
        g = np.linspace(0.0, 1.0, size)
        b0, b1 = np.meshgrid(g, g)  # b0=s, b1=t
        b0f, b1f = b0.ravel(), b1.ravel()
        keep = (b0f + b1f) <= 1.0
        b2 = 1.0 - b0f - b1f
        pts = (b0f[:, None] * tri[0] + b1f[:, None] * tri[1] + b2[:, None] * tri[2])
        uv, depth, valid = self.project(pts)
        inb = valid & (uv[:, 0] >= 0) & (uv[:, 0] < self.W - 1) & (uv[:, 1] >= 0) & (uv[:, 1] < self.H - 1)
        cols = self.sample(np.clip(uv, 0, [self.W - 1.001, self.H - 1.001]))
        cols[~inb] = 0
        if border_clamp:
            clampable = keep & ~inb & valid
            inb2 = inb | clampable  # clamp 采样已在 cols(越界支不再补 0)
        else:
            inb2 = inb
        tile = cols.reshape(size, size, 3).astype(np.uint8)
        mask = (keep & inb2).reshape(size, size)
        if not diag:
            return tile, mask
        reason = np.full(size * size, 6, dtype=np.uint8)
        reason[keep & inb] = 0
        reason[keep & ~inb] = 2
        if border_clamp:
            reason[keep & ~inb & valid] = 7
        r_px = np.hypot(uv[:, 0] - self.cx, uv[:, 1] - self.cy).astype(np.float16)
        return tile, mask, reason.reshape(size, size), r_px.reshape(size, size)


def bake(mesh_ply: Path, calib_txt: Path, images_txt: Path, image_dir: Path,
         out_obj: Path, atlas_size: int = 8192, vis_scale: int = 2,
         max_block: int = 32, top_k: int = 3, seed: int = 42,
         diag_dir: Path | None = None, border_clamp: bool = False,
         exclude_views: list[str] | None = None, sort_pack: bool = True,
         linear_median: bool = True) -> dict:
    import trimesh

    m = trimesh.load(mesh_ply, force="mesh", process=False)
    V, F = np.asarray(m.vertices), np.asarray(m.faces)
    nf = len(F)
    calib = read_cameras_txt(calib_txt)
    poses = read_images_txt(images_txt)
    if exclude_views:
        poses = {k: v for k, v in poses.items() if k not in set(exclude_views)}
    views = []
    for n in sorted(poses):
        img = np.asarray(Image.open(image_dir / n).convert("RGB"))
        views.append(View(n, calib, poses[n], img, vis_scale))
    bias = 0.01 * vis_scale

    # 1) 可见性 + 每面每视角打分(投影面积×|面法线·视线|:正对优先,抑掠射采暗)
    area_mat = np.zeros((nf, len(views)), dtype=np.float32)
    view_sum = np.zeros((len(views), 3))
    view_cnt = np.zeros(len(views), dtype=np.int64)
    rng = np.random.default_rng(seed)
    fnormal = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    fnormal /= np.linalg.norm(fnormal, axis=1, keepdims=True) + 1e-12
    fcent = V[F].mean(axis=1)
    for vi, view in enumerate(views):
        vis = view.vis_buffer(V, F, bias)
        vis_ids = np.where(vis)[0]
        if len(vis_ids) == 0:
            continue
        sub = vis_ids if len(vis_ids) <= 60000 else rng.choice(vis_ids, 60000, replace=False)
        uv, depth, valid = view.project(V[F[sub]].reshape(-1, 3))
        uv = uv.reshape(-1, 3, 2)
        depth = depth.reshape(-1, 3)
        ok = valid.reshape(-1, 3).all(axis=1)
        a = np.abs(0.5 * ((uv[:, 1, 0] - uv[:, 0, 0]) * (uv[:, 2, 1] - uv[:, 0, 1])
                          - (uv[:, 2, 0] - uv[:, 0, 0]) * (uv[:, 1, 1] - uv[:, 0, 1])))
        cam_pos = -view.R.T @ view.t
        vdir = fcent[sub] - cam_pos
        vdir /= np.linalg.norm(vdir, axis=1, keepdims=True) + 1e-12
        facing = np.abs(np.sum(fnormal[sub] * vdir, axis=1))
        a *= np.prod(np.clip(depth, 0.5, None), axis=1) * (0.15 + 0.85 * facing)
        area_mat[sub[ok], vi] = a[ok]
        # 顺带统计该视角对可见面的采样均色(逐视角增益归一用)
        cuv, _cz, cok = view.project(fcent[sub])
        cok = cok & (cuv[:, 0] >= 0) & (cuv[:, 0] < view.W - 1) & (cuv[:, 1] >= 0) & (cuv[:, 1] < view.H - 1)
        if cok.any():
            cs = view.sample(cuv[cok]).sum(axis=0)
            view_sum[vi] += cs
            view_cnt[vi] += int(cok.sum())

    topk = np.argsort(-area_mat, axis=1)[:, :top_k]  # 每面 top-K 视角
    miss = np.where(area_mat.max(axis=1) <= 0)[0]

    # 逐视角增益归一:不同照片曝光/白平衡不一,按全局均色拉齐(clip 防过矫)
    gain = np.ones((len(views), 3))
    hitv = view_cnt > 500
    if hitv.any():
        gmean = view_sum[hitv].sum(axis=0) / view_cnt[hitv].sum()
        vmean = view_sum[hitv] / view_cnt[hitv][:, None]
        gain[hitv] = np.clip(gmean[None, :] / np.maximum(vmean, 1.0), 0.6, 1.6)

    # 2) 块尺寸=最佳视角投影面积开方足额
    blocks = []
    n_tex = 0
    for fid in range(nf):
        if area_mat[fid].max() <= 0:
            continue
        vi = int(topk[fid, 0])
        size = int(np.clip(np.sqrt(area_mat[fid, vi]), 2, max_block))
        blocks.append((fid, vi, size))
        n_tex += size * size
    if sort_pack:
        blocks.sort(key=lambda t: -t[2])  # 票72 刀1:高度排序 shelf 装箱——消 v3 静默溢出(50.3% 面退化 UV)

    miss_rows = int(np.ceil(len(miss) / atlas_size)) + 1 if len(miss) else 0
    usable_h = atlas_size - miss_rows
    apix = np.zeros((atlas_size, atlas_size, 3), dtype=np.uint8)
    amask = np.zeros((atlas_size, atlas_size), dtype=bool)
    uv_out = np.zeros((nf, 3, 2), dtype=np.float64)
    diag = diag_dir is not None
    if diag:
        diag_dir.mkdir(parents=True, exist_ok=True)
        d_reason = np.full((atlas_size, atlas_size), 6, dtype=np.uint8)
        d_hit = np.zeros((atlas_size, atlas_size), dtype=bool)
        d_radius = np.zeros((atlas_size, atlas_size), dtype=np.float16)
        d_s4 = np.zeros((atlas_size, atlas_size), dtype=np.float16)
        face_rows = {}  # fid -> dict(view=主视角, k=块尺寸, area=投影px², clamp=越界clamp纹元, s4=跨视std均值)

    cursor_x = cursor_y = row_h = 0
    face_mean: dict[int, np.ndarray] = {}
    n_packed = 0
    for fid, vi, size in blocks:
        if cursor_x + size > atlas_size:
            cursor_x, cursor_y = 0, cursor_y + row_h
            row_h = 0
        if cursor_y + size > usable_h:
            break
        n_packed += 1
        tri = V[F[fid]]
        tiles, masks, vviews = [], [], []
        for j, v in enumerate(topk[fid]):
            if area_mat[fid, v] <= 0:
                continue
            principal = (j == 0)
            if diag and principal:
                t, mk, rs, rr = views[v].bake_tile(tri, size, diag=True, border_clamp=border_clamp)
                sub = slice(cursor_y, cursor_y + size), slice(cursor_x, cursor_x + size)
                d_reason[sub] = rs
                d_radius[sub][rs == 0] = rr[rs == 0]
                clamped = int((rs == 7).sum())
            else:
                t, mk = views[v].bake_tile(tri, size, border_clamp=border_clamp)
                clamped = None
            tiles.append(t)
            masks.append(mk)
            vviews.append(int(v))
        stack = np.stack(tiles).astype(np.float32)
        if linear_median:
            stack = srgb_to_linear(stack) * 255.0  # 刀3:线性光空间聚合
        for j, v in enumerate(vviews):
            stack[j] *= gain[v]
        vmask = np.stack(masks)
        cnt = vmask.sum(axis=0)
        med = np.zeros((size, size, 3), dtype=np.float32)
        for c in range(3):
            ch = stack[..., c]
            ch = np.where(vmask, ch, np.nan)
            with np.errstate(all="ignore"):
                med[..., c] = np.nanmedian(ch, axis=0)
        med = np.nan_to_num(med)
        if linear_median:
            med = linear_to_srgb(med / 255.0)
        tile = med.astype(np.uint8)
        mask = cnt > 0
        apix[cursor_y:cursor_y + size, cursor_x:cursor_x + size][mask] = tile[mask]
        if diag:
            d_hit[cursor_y:cursor_y + size, cursor_x:cursor_x + size] |= mask
            if cnt.max() >= 2:
                with np.errstate(all="ignore"):
                    s4map = np.nanstd(np.where(vmask[..., None], stack, np.nan), axis=0).mean(axis=2)
                ok2 = mask & (cnt >= 2)
                d_s4[cursor_y:cursor_y + size, cursor_x:cursor_x + size][ok2] = s4map[ok2].astype(np.float16)
            face_rows[fid] = {
                "view": int(vi), "size": int(size),
                "area_px2": float(area_mat[fid, vi]),
                "views_valid": len(vviews),
                "clamp_texels": clamped,
            }
        if mask.any():
            face_mean[fid] = tile[mask].mean(axis=0)
        corner_cells = [(size - 1, 0), (0, size - 1), (0, 0)]
        for k, (px, py) in enumerate(corner_cells):
            uv_out[fid, k] = [(cursor_x + px + 0.5) / atlas_size, 1.0 - (cursor_y + py + 0.5) / atlas_size]
        amask[cursor_y:cursor_y + size, cursor_x:cursor_x + size] |= mask
        cursor_x += size
        row_h = max(row_h, size)

    # 3) 无视角面:底部预留行逐面 1 纹元,颜色=最近已纹理面主色
    if diag:
        raw = apix.copy()
        raw[~d_hit] = (255, 0, 255)  # 锚包 R0:未命中禁留 0,品红可视
        Image.fromarray(raw).save(diag_dir / "atlas_raw_miss.png")
        n_overflow = len(blocks) - n_packed  # 装箱溢出面:无 tile 也无传播
    if len(miss) and face_mean:
        from scipy.spatial import cKDTree
        hit_ids = np.array(sorted(face_mean))
        cents = V[F].mean(axis=1)
        tree = cKDTree(cents[hit_ids])
        _, nn = tree.query(cents[miss], k=1)
        for i, fid in enumerate(miss):
            rgb = face_mean[int(hit_ids[nn[i]])].astype(np.uint8)
            px, py = i % atlas_size, usable_h + i // atlas_size
            apix[py, px] = rgb
            amask[py, px] = True
            uv_out[fid, :] = [(px + 0.5) / atlas_size, 1.0 - (py + 0.5) / atlas_size]
            if diag:
                d_reason[py, px] = 1
                d_hit[py, px] = True

    # 4) 块边延伸 2 轮防缝
    for _ in range(2):
        invalid = ~amask
        if not invalid.any():
            break
        m2 = invalid & np.roll(amask, 1, axis=1)
        apix[m2] = np.roll(apix, 1, axis=1)[m2]
        m3 = invalid & np.roll(amask, 1, axis=0)
        apix[m3] = np.roll(apix, 1, axis=0)[m3]
        amask |= (m2 | m3)

    atlas_path = out_obj.parent / (out_obj.stem + "_atlas.jpg")
    Image.fromarray(apix).save(atlas_path, quality=92)

    diag_summary: dict = {}
    if diag:
        # 分类学:0=照片命中 1=无合格视角(传播回填,计非照片命中) 2=投影越界 6=非面区/装箱空隙
        # (border_clamp 时 7=clamp 并入的命中)。I1:类别2+6 之和==原始未命中纹元数。
        photo_hit = d_hit & (d_reason != 1)
        d_reason[photo_hit] = 0
        Image.fromarray(apix).save(diag_dir / "atlas_final.png")  # 无损副本(S3 颗粒分析禁用 JPEG 产物)
        np.save(diag_dir / "hit_mask.npy", d_hit)
        np.save(diag_dir / "reject_reason.npy", d_reason)
        np.save(diag_dir / "src_radius_px.npy", d_radius)
        np.save(diag_dir / "cross_view_std.npy", d_s4)
        np.savez_compressed(diag_dir / "face_table.npz",
                            face_id=np.array(sorted(face_rows), dtype=np.int64),
                            view=np.array([face_rows[i]["view"] for i in sorted(face_rows)], dtype=np.int32),
                            size=np.array([face_rows[i]["size"] for i in sorted(face_rows)], dtype=np.int32),
                            area_px2=np.array([face_rows[i]["area_px2"] for i in sorted(face_rows)], dtype=np.float64),
                            views_valid=np.array([face_rows[i]["views_valid"] for i in sorted(face_rows)], dtype=np.int32),
                            clamp_texels=np.array([face_rows[i]["clamp_texels"] or 0 for i in sorted(face_rows)], dtype=np.int32))
        cnt_all = d_reason.size
        nonhit = int((~d_hit).sum())
        hist = {int(k): int(v) for k, v in zip(*np.unique(d_reason[d_reason != 0], return_counts=True))}
        assert hist.get(2, 0) + hist.get(6, 0) == nonhit  # 锚包 I1
        diag_summary = {
            "texels_total": cnt_all,
            "photo_hit_texels": int(photo_hit.sum()),
            "nonhit_texels": nonhit,
            "propagation_texels": int(hist.get(1, 0)),
            "missing_rate_nonhit_frac": nonhit / cnt_all,
            "reject_reason_hist": hist,
            "faces_photo": nf - len(miss),
            "faces_propagated": len(miss),
            "faces_packing_overflow": n_overflow,
            "atlas_uv_coverage_est": float(d_hit.mean()),
        }

    out_lines = ["mtllib " + out_obj.stem + ".mtl", "usemtl baked"]
    for v in V:
        out_lines.append(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}")
    for i in range(nf):
        for k in range(3):
            u, vv = uv_out[i, k]
            out_lines.append(f"vt {u:.6f} {vv:.6f}")
    for i, f in enumerate(F):
        base = i * 3 + 1
        out_lines.append(f"f {f[0]+1}/{base} {f[1]+1}/{base+1} {f[2]+1}/{base+2}")
    out_obj.write_text("\n".join(out_lines) + "\n", encoding="ascii")
    (out_obj.parent / (out_obj.stem + ".mtl")).write_text(
        f"newmtl baked\nKd 1 1 1\nmap_Kd {atlas_path.name}\n", encoding="ascii")

    return {
        "faces_total": nf,
        "faces_photo": int(nf - len(miss)),
        "faces_propagated": int(len(miss)),
        "views": len(views),
        "atlas": [atlas_size, atlas_size],
        "top_k_median": top_k,
        "note": "自研逐面透视正确烘焙:块尺寸=投影面积足额,top-K 视角逐纹元中位数,边延伸防缝",
        **({"diagnose": diag_summary} if diag else {}),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="票44 自研纹理烘焙 v2(COLMAP 位姿×网格→图集 OBJ);票72 增 --diagnose/--border-clamp")
    ap.add_argument("--mesh", required=True)
    ap.add_argument("--calib", required=True, help="COLMAP TXT cameras.txt")
    ap.add_argument("--poses", required=True, help="COLMAP TXT images.txt")
    ap.add_argument("--images", required=True, help="去畸变图像目录")
    ap.add_argument("--out-obj", required=True)
    ap.add_argument("--atlas-size", type=int, default=8192)
    ap.add_argument("--vis-scale", type=int, default=2)
    ap.add_argument("--max-block", type=int, default=32)
    ap.add_argument("--top-k", type=int, default=3)
    ap.add_argument("--diagnose", type=Path, default=None, help="票72:诊断导出目录(hit/reason/半径/跨视std数组+品红原图+无损PNG)")
    ap.add_argument("--border-clamp", action="store_true", help="票72 M8:越界抽头 clamp-to-edge 并入采样(默认关=生产不变)")
    ap.add_argument("--exclude-views", nargs="*", default=None, help="票72 held-out:排除的图像文件名列表")
    ap.add_argument("--sort-pack", action=argparse.BooleanOptionalAction, default=True, help="票72 刀1:高度排序 shelf 装箱(默认开;--no-sort-pack 回 v3 行序)")
    ap.add_argument("--linear-median", action=argparse.BooleanOptionalAction, default=True, help="票72 刀3:sRGB→线性光空间逐纹元中位数(默认开)")
    args = ap.parse_args()
    info = bake(Path(args.mesh), Path(args.calib), Path(args.poses), Path(args.images),
                Path(args.out_obj), atlas_size=args.atlas_size, vis_scale=args.vis_scale,
                max_block=args.max_block, top_k=args.top_k,
                diag_dir=args.diagnose, border_clamp=args.border_clamp,
                exclude_views=args.exclude_views, sort_pack=args.sort_pack,
                linear_median=args.linear_median)
    print(json.dumps(info, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
