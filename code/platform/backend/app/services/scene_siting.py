"""出生点选址深实现（票97/98）：碰撞下探 / 环测回退 / 坡度门——api 层薄壳调用。

项6/S3 自 api/catalog.py 下沉：射线/碰撞云/坡度数学是厚实现（trimesh 延迟加载、
刀A wrap 虚壳对质、nan 冠层帽），api 层只留「算地面 z → 坡度门 → 写 flight_plan/meta」
的编排壳。行为与拆分前逐字节等价（pytest test_t97/test_t56 守）。
"""
import json
import re
from pathlib import Path

SPAWN_DOMAIN_MARGIN_M = 6.0   # 作业域自动扩界余量(围栏必须含出生点)
SPAWN_CLAMP_M = 15.0          # 拖拽钳幅:bbox 外扩 15m,防拖出离谱值
GROUND_RING_NAN_CAP_M = 1.0   # 环测 nan 视觉列冠层帽:碰撞面 ≤ 中心视觉地+1.0m 才保留(票98 修复①)
SPAWN_MAX_TILT_DEG = 10.0     # 出生点地面坡度上限:落坡倾斜=PX4 预检拒解锁(实飞 ec80a35c 根因)


def read_json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, data: dict) -> None:
    path.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")


def _ring_origins(e: float, n: float) -> list[list[float]]:
    """环测射线原点:16 向 × r(0.5,1,1.5,2),z=30 与直下探同高。"""
    import math

    pts = []
    for r in (0.5, 1.0, 1.5, 2.0):
        for a in range(16):
            ang = 2.0 * math.pi * a / 16.0
            pts.append([e + r * math.cos(ang), n + r * math.sin(ang), 30.0])
    return pts


def _ray_down_first(col, origins: list[list[float]]):
    """逐射线正下方首中 z(无命中=nan)。"""
    import numpy as np

    loc, iray, _ = col.ray.intersects_location(origins, [[0.0, 0.0, -1.0]] * len(origins))
    out = np.full(len(origins), np.nan)
    if len(loc):
        z, r = loc[:, 2], iray
        order = np.lexsort((-z, r))
        r_s, z_s = r[order], z[order]
        first = np.ones(len(r_s), dtype=bool)
        first[1:] = r_s[1:] != r_s[:-1]
        out[r_s[first]] = z_s[first]
    return out


def load_collision_concat(scene_dir: Path):
    """SDF part_* 碰撞件合并网格(无 SDF/全坏=None)。`ground_z`/坡度校验共用。"""
    try:
        import trimesh  # 延迟导入:api 环境缺 trimesh 时保存仍可用(回退 0.2 档)
    except ImportError:
        return None
    sdf = scene_dir / "model" / "model.sdf"
    if not sdf.is_file():
        return None
    uris = re.findall(r"<uri>([^<]*collision/[^<]*)</uri>", sdf.read_text(encoding="utf-8", errors="replace"))
    names = sorted({u.replace("\\", "/").split("/")[-1] for u in uris})
    base = scene_dir / "model" / "meshes" / "collision"
    meshes = []
    for nm in names:
        p = base / nm
        if not p.is_file():
            continue
        try:
            m = trimesh.load(str(p), force="mesh")
        except Exception:
            continue
        if len(m.faces):
            meshes.append(m)
    if not meshes:
        return None
    return trimesh.util.concatenate(meshes)


def ground_tilt_deg(col, e: float, n: float, z_ref: float | None) -> float | None:
    """出生点地面坡度(度):±0.5m 十字四点有限差分梯度合角。

    逐射线取「≤z_ref+0.7 的最高命中」(z_ref=当地地面派生值)——头顶虚壳/叠层不参与
    坡度;z_ref=None 或任一方向该口径下无命中(洞区)= None(不阻塞保存,保守放行)。"""
    import numpy as np

    if z_ref is None:
        return None
    dirs = [[0.0, 0.0, -1.0]] * 4
    origins = [[e - 0.5, n, 30.0], [e + 0.5, n, 30.0], [e, n - 0.5, 30.0], [e, n + 0.5, 30.0]]
    loc, iray, _ = col.ray.intersects_location(origins, dirs)
    out = np.full(4, np.nan)
    if len(loc):
        keep = loc[:, 2] <= z_ref + 0.7
        z, r = loc[keep, 2], iray[keep]
        if len(z):
            order = np.lexsort((-z, r))
            r_s, z_s = r[order], z[order]
            first = np.ones(len(r_s), dtype=bool)
            first[1:] = r_s[1:] != r_s[:-1]
            out[r_s[first]] = z_s[first]
    if np.isnan(out).any():
        return None
    dz_de = (out[1] - out[0]) / 1.0
    dz_dn = (out[3] - out[2]) / 1.0
    import math

    return math.degrees(math.atan(math.hypot(dz_de, dz_dn)))


def ground_z(scene_dir: Path, e: float, n: float, col=None) -> float | None:
    """票97 追加③:出生点当地地面 z(碰撞 SDF part_* 集自上而下下探首中)。

    用户实测「从地面下方起飞」根因=落地出生档钉 0.2,而 kannonzaki 台地局部地面 2-4m
    (拖到 (69.2,-14.9) 处地面 4.01→机体生在台面下 3.8m)。返回 None=空洞/无网格/
    trimesh 缺失(调用方回退 world 面 0.2 档)。加载实测 ~1s(刀A 后 737 件),无需缓存。
    票97 追加⑦:直下无命中(重建洞区,如 (69.2,-14.9) 视觉/碰撞双洞)→ **环测回退**:
    碰撞环测逐点与视觉网格对质——碰撞面比正下方视觉地高 >0.7m=虚壳(洞缘悬空凸包),
    剔除后取中位;碰撞环全空/全虚 → 视觉环测中位;再空 → None。无视觉网格时环测
    不过滤直接取中位(保守折中)。
    票98 刀A:直下命中同口径对质——wrap 把树冠/洞缘包成连体盖,直下最高命中可以是
    高出视觉地数米的冠层壳(南草坪实测 4.47 vs 视觉 1.93),比视觉高 >0.7 视同虚壳,
    转环测回退(环测内同规则剔除)。"""
    import numpy as np

    if col is None:
        col = load_collision_concat(scene_dir)
    if col is None:
        return None
    origins = _ring_origins(e, n)
    vis = None
    vis_path = scene_dir / "model" / "meshes" / "visual.obj"
    if vis_path.is_file():
        try:
            import trimesh
            vis = trimesh.load(str(vis_path), force="mesh")
        except Exception:
            vis = None
    loc = np.atleast_2d(col.ray.intersects_location([[e, n, 30.0]], [[0.0, 0.0, -1.0]])[0])
    z_direct = float(loc[np.argmax(loc[:, 2]), 2]) if loc.size else None
    vz0 = _ray_down_first(vis, [[e, n, 30.0]]) if vis is not None else np.full(1, np.nan)
    if z_direct is not None:
        if not np.isnan(vz0[0]) and z_direct - vz0[0] > 0.7:
            z_direct = None  # 直下命中=冠层/桥接盖(刀A wrap 壳),对质剔除走环测
    if z_direct is None:
        # 空洞环测回退(追加⑦)
        cz = _ray_down_first(col, origins)
        vz = _ray_down_first(vis, origins) if vis is not None else np.full(len(origins), np.nan)
        # 票98 修复①(offset 0.1 重包)追加:重包后冠层壳物理化为真实碰撞面(视觉洞上
        # 不再悬浮,南草坪环列 2.3→4.4 实测),nan 视觉列旧「不过滤」口径会把冠顶带进
        # 中位(ground 2.31→3.80)。nan 列加冠层帽:碰撞面 ≤ 中心视觉地+1.0m 才保留
        # (洞上承托台面照旧;中心视觉也 nan=整片洞区,维持原不过滤)。
        nan_vis_ok = np.isnan(vz) & (np.isnan(vz0[0]) | (cz <= vz0[0] + GROUND_RING_NAN_CAP_M))
        keep = ~np.isnan(cz) & ((~np.isnan(vz) & (cz - vz <= 0.7)) | nan_vis_ok)
        if bool(np.any(keep)):
            return float(np.median(cz[keep]))
        if vis is not None:
            vz_ok = vz[~np.isnan(vz)]
            if vz_ok.size:
                return float(np.median(vz_ok))
        return None
    return z_direct
