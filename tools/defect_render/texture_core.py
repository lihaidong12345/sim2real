"""票95 刀1:合成缺陷纹理核心(纯 numpy,bpy-free)——defect_render 与平台贴花 PNG
端点(api/defects.py)的**单源**。拆出动机:平台后端生成 three.js 贴花纹理必须与 YOLO
训练渲染同口径(同观感检出才对得上),而 defect_render 顶层 import bpy(Blender 专用)
后端不可导入;此处函数逐字节原样搬移,defect_render.py 改为 import 本模块(脚本直跑
兼容:同目录 sys.path 注入)。"""
import hashlib
import math

import numpy as np

TEX_RES = 512


def _blur(a: np.ndarray, k: int = 3) -> np.ndarray:
    """可分离盒滤波(k 奇数),reflect 边界。"""
    pad = k // 2
    ap = np.pad(a, ((pad, pad), (0, 0)), mode="edge")
    c = np.cumsum(ap, axis=0)
    a = (c[k - 1 :] - np.concatenate([np.zeros((1,) + a.shape[1:]), c[: -k]], axis=0)) / k
    ap = np.pad(a, ((0, 0), (pad, pad)), mode="edge")
    c = np.cumsum(ap, axis=1)
    return (c[:, k - 1 :] - np.concatenate([np.zeros((a.shape[0], 1)), c[:, :-k]], axis=1)) / k



def _draw_disk(a: np.ndarray, y: float, x: float, r: float, v: float):
    """alpha 通道 max 合成圆盘(裂纹描画用)。"""
    h, w = a.shape
    y0, y1 = max(0, int(y - r)), min(h, int(y + r) + 1)
    x0, x1 = max(0, int(x - r)), min(w, int(x + r) + 1)
    if y0 >= y1 or x0 >= x1:
        return
    yy, xx = np.mgrid[y0:y1, x0:x1]
    d = np.hypot(yy - y, xx - x)
    np.maximum(a[y0:y1, x0:x1], np.where(d <= r, v, 0.0), out=a[y0:y1, x0:x1])



def gen_texture(kind: str, seed: int) -> np.ndarray:
    """→ (res,res,4) float32 RGBA,透明底。行 0=图顶(numpy 惯例);进 bpy 时 flipud。"""
    rng = np.random.default_rng(seed)
    res = TEX_RES
    rgba = np.zeros((res, res, 4), np.float32)
    yy, xx = np.mgrid[0:res, 0:res].astype(np.float32)
    if kind == "crack":
        # 深色随机游走主枝+分枝,线宽沿程渐变;起点在上缘附近向下蜿蜒(重力感)

        def walk(a, x, y, ang, w, steps):
            while steps > 0 and -20 <= x < res + 20 and -20 <= y < res + 20:
                _draw_disk(a, y, x, w, 1.0)
                ang += rng.uniform(-0.22, 0.22)
                w = min(14.0, max(3.5, w + rng.uniform(-0.6, 0.35)))
                x += math.cos(ang) * 4
                y += math.sin(ang) * 4
                steps -= 1
                if rng.random() < 0.045 and w > 4.0:  # 分枝:换角细线短走
                    walk(a, x, y, ang + rng.choice([-1, 1]) * rng.uniform(0.6, 1.2), max(1.8, w * 0.45),
                         int(rng.uniform(15, 55)))

        alpha = np.zeros((res, res), np.float32)
        for b in range(3):
            walk(alpha, res * (0.25 + 0.25 * b) + rng.uniform(-40, 40), 10.0,
                 math.pi / 2 + rng.uniform(-0.4, 0.4), 7.0, int(res * rng.uniform(0.75, 1.0)))
        alpha = np.clip(_blur(alpha, 3) * 1.2, 0, 1)
        # 芯=近黑(阴影墙上也可辨),外圈=亮色剥边高光(双向对比,首靶实锤:暗芯贴暗墙不可见)
        halo = np.clip(_blur(alpha, 9) - alpha * 1.6, 0, 1)
        lum = 0.02 + 0.03 * rng.random((res, res)).astype(np.float32)
        chip = 0.30 + 0.08 * rng.random((res, res)).astype(np.float32)
        rgba[..., 0] = np.maximum(lum, chip * halo)
        rgba[..., 1] = np.maximum(lum, chip * halo * 0.94)
        rgba[..., 2] = np.maximum(lum, chip * halo * 0.86)
        rgba[..., 3] = np.clip(alpha + halo * 0.85, 0, 1)
    elif kind == "spall":
        # 斑驳剥落:平滑噪声阈值斑块;边缘暗环(风化缘),内部浅色+骨料点
        n = rng.random((res, res)).astype(np.float32)
        n = _blur(_blur(_blur(n, 9), 7), 5)
        thr = np.quantile(n, 0.72)  # 分位数取阈=覆盖率稳定 ~20%(噪声幅度随种子漂)
        mask = (n > thr).astype(np.float32)
        inner = _blur(mask, 7)
        mask_s = inner > 0.5
        rim = np.clip(inner - mask_s.astype(np.float32), 0, 1)
        alpha = np.clip(inner * 1.4, 0, 1)
        base = 0.42 + 0.10 * rng.random((res, res)).astype(np.float32)  # 浅色骨料面
        speck = (rng.random((res, res)) > 0.985).astype(np.float32) * 0.25
        rgba[..., 0] = (base + speck) * 1.02
        rgba[..., 1] = base * 0.97
        rgba[..., 2] = base * 0.9
        rgba[..., 0] -= rim * 0.22  # 暗环
        rgba[..., 1] -= rim * 0.2
        rgba[..., 2] -= rim * 0.18
        rgba[..., 3] = alpha
    elif kind == "seepage":
        # 渗水:锚点径向渐变+向下拖尾(湿渍深棕),边缘羽化。
        # 票91 刀5:暗贴暗不可见实锤(湿渍亮度 0.16-0.30 vs 苔石墙背景差 ≈2%,D3 掠射光
        # dot≈0.02 更雪上加霜)——仿裂缝双向对比,加两组高对比成分:
        # ①湿缘钙质白渍环(边界外圈,蒸发析盐=物理真实,仿 crack halo 画法);
        # ②湿斑内部亮风化竖纹(干湿交替泛白,被 a 门控不出界)。
        cx, cy = res * rng.uniform(0.3, 0.7), res * rng.uniform(0.2, 0.4)
        dy = (yy - cy) / (res * 0.62)
        dx = (xx - cx) / (res * 0.40)
        tail = np.where(yy > cy, 1.0 + (yy - cy) / res, 1.0)  # 向下拉长
        d = np.hypot(dx, dy / tail)
        a = np.clip(1.15 - d, 0, 1) ** 1.4
        streak = 0.75 + 0.25 * np.sin(xx * 0.11 + rng.uniform(0, 6))  # 竖向水痕条纹
        a = np.clip(a * streak, 0, 1)
        a = _blur(a, 5)
        wet = 0.16 + 0.14 * a
        # ①钙质白渍环:湿渍边界(阈值近零处)外一圈,亮白 0.75-0.95;模糊半径 15=环宽 ~8 纹素
        # (512 纹理贴 1.8×2.4m、画面里 ~100px 时环仍有 ~1.6px 可读——blur9 实测只剩 1px 太细)
        dil = _blur((a > 0.22).astype(np.float32), 15)
        ring = np.clip(dil - a * 1.9, 0, 1) ** 0.75
        # ②内部风化亮纹:高频竖纹的尖峰部分,门控在湿斑内侧
        veins = (np.sin(xx * 0.31 + rng.uniform(0, 6)) * 0.5 + 0.5) ** 4 * (a > 0.3)
        veins = _blur(veins.astype(np.float32), 3) * 0.75
        bright = np.clip(ring * 0.85 + veins, 0, 0.95)
        rgba[..., 0] = np.maximum(wet * 1.0, bright * 0.95)
        rgba[..., 1] = np.maximum(wet * 0.92, bright * 0.97)
        rgba[..., 2] = np.maximum(wet * 0.82, bright)
        rgba[..., 3] = np.clip(a + ring * 0.65, 0, 1)  # 环随 alpha 外扩=RGB/mask 同源
    else:
        raise ValueError(f"未知缺陷类型 {kind}")
    return rgba



def instance_seed(scene: str, iid: str) -> int:
    h = hashlib.md5(f"{scene}:{iid}".encode()).hexdigest()
    return int(h[:8], 16)

