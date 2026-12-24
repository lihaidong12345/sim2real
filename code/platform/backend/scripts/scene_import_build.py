"""scene_import 构建库（票据 21）：重建工作区 → 平台场景资产。

输入 assets/reconstruct/<workspace>/（票据 20 产物）：
  dense/meshed-poisson-simplified.ply  减面网格（无色，纯几何）
  dense/fused.ply                      融合点云（194 万点，带 RGB）
  dense/collision/part_*.obj           CoACD 凸包 chunk（票据 20 拍板：替换 v1 C16 盒包络）

输出 assets/scenes/<scene>/：
  visual.glb                顶点着色（fused 点云最近邻上色，scipy cKDTree）→ 浏览器 3D 预览
  model/model.sdf           Gazebo 模型：visual=OBJ 灰模（C16 实锤 assimp 拒载 glb）+ N 个 CoACD 碰撞 mesh
  model/meshes/…            visual.obj + collision/part_*.obj（同变换）
  worlds/<scene>.sdf        world（dartsim 默认引擎 + 地面兜底 + spherical_coordinates 同 v1）
  flight_plan.json          spawn + 8 点环航线建议（票45 按场景 bbox 三层自适应，
                            自由空间净空校验）+ 碰撞冒烟靶点
  meta.json                 场景元数据（scene_registry 合并入 scene_assets.meta）

坐标口径：ETH3D 米制世界系（激光 GT 背书 4.6cm）→ 场景系 = xy 居中、地板 z=0（v1 M3 同款），
即 Gazebo 世界系（Z-up）。x=东 / y=北为 PX4-gz 桥的既定映射（gt_metrics 实锤），航点 ENU 存储。
用后端 venv python 运行（numpy/scipy/trimesh）。
"""
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
import trimesh
from scipy import ndimage as _ndi
from scipy.spatial import cKDTree

# 票72:16384² 图集超过 PIL 默认 DecompressionBomb 上限(178M px),自产可信资产解除
from PIL import Image as _PILImage
_PILImage.MAX_IMAGE_PIXELS = None

# 直跑/单测两种入口都可达 backend 根(app 包)
_BACKEND = Path(__file__).resolve().parents[1]
if str(_BACKEND) not in sys.path:
    sys.path.insert(0, str(_BACKEND))

from app.runners.m3_frames import ring_waypoints  # noqa: E402

# 航线净空口径：最近邻用「网格顶点」近似表面（66k 顶点 / ~1200m² → 顶点间距 0.1-0.2m），
# 真表面距离可能更近，故阈值取 1.2m 保真实净空 ≥ ~1.0m
CLEARANCE_MIN_M = 1.2
RING_RADII_M = (6.0, 5.5, 5.0, 4.5, 4.0, 3.5, 3.0, 2.5)  # ③层大环绕行兜底档（票21 原样）
RING_HEIGHTS_M = (2.5, 3.0, 2.0, 3.5, 4.0)
SPAWN_Z_M = 1.5  # 场心上方出生(地面顶点净空 ≥1.2m 口径)
SPEED_MPS = 2.0
# --- 票85:候选点「地面存在性」判据(洞≠自由空间) ---
# 实锤(Kannonzaki 2026-09-30):场心 (0,0) 水平 r<6m 无任何顶点(摄影测量空洞),
# 顶点净空判据在洞里处处「达标」(spawn 净空 9.84m)——默认环悬在洞上=「航线在场景之外」。
# 判据=候选点水平 GROUND_EVIDENCE_RADIUS_M 内须有 z∈[GROUND_Z_MIN_M, 候选z] 的网格顶点
# (承载面证据),作用于 outdoor(spawn 候选+环心;环点已有净空/凸包校验)。
# 形态说明:票面原文「垂直向下射线命中网格」——精确射线对碎片化摄影测量网格失效
# (courtyard 已飞 spawn/南楼环 8 点射线全 0 命中,用户手落 kannonzaki 环心 (50,-10)
# 射线也不命中,最近低顶点横向 2.17m),邻域顶点证据是射线判据的碎片鲁棒形式;
# 实测分离度:四场景已飞候选最近低顶点 ≤4.79m,kannonzaki 场心 42.5m,半径 12 居中。
# 证据数下限:「面」而非「噪点」——kannonzaki 实测 (30,-8) 半径 12 内低带顶点仅 1
# (坡地散点,据此曾产出 r=1.5 玩具环),真实地面补丁 682-3754,四场景已飞候选
# 1464-57572;50 居中(合成 0.6m 细分网格洞沿带 ~100+)。
GROUND_EVIDENCE_RADIUS_M = 12.0
GROUND_Z_MIN_M = -0.5
GROUND_EVIDENCE_MIN_VERTS = 50
# 票45 环飞自适应：候选按场景 bbox 生成，搜索「最贴场景优先」三层——
# ① envelope 包络内环：净空 + AABB 内缩双判，半径上限=短半轴−包络内缩；
#   开阔场景（courtyard 26×23m）主档，r=6 首选不回退。
# ② rooftop 屋顶上方环：z=H+净空，半径 ≤ 短半轴+余量——实心紧凑场景（南楼
#   6.9×3.3×4.5m 楼，环内无自由空间）唯一贴场景的环是贴屋顶飞，替代旧 r=6 大环套楼。
# ③ orbit 大环绕行兜底：票21 固定档原样（无包络），①②均不可行时保持历史行为。
RING_RADIUS_CAP_M = 6.0        # ①②层半径上限（courtyard 口径不变）
RING_RADIUS_FLOOR_M = 1.0      # ①层半径下限（再小不成环）
ROOFTOP_RADIUS_MARGIN_M = 2.0  # ②层半径 ≤ 短半轴+此余量
ROOFTOP_MIN_HEIGHT_M = 2.0     # 场景高低于此不设屋顶环档
_PROBE_CLEARANCE = 0.9  # 靶点允许更近（本就要求穿墙）

# --- 票77:封闭体(shell)包络判定 ---
# 实锤(2026-09-29,南楼 scene 系):出生点 (0,0,1.5) 水平四向射线 0 命中(一层开放拱廊)、
# 向上 2 命中(楼板+经屋盖洞穿出,屋盖缺 55%)——射线奇偶投票在漏壳上六向全「偶」,
# 无法判壳内,弃;改用足印侵蚀核:高于出生带的结构 XY 投影 → 侵蚀(去树冠/裙边)→
# 含 bbox 中心连通域 → 主导性(两轴跨度≥50% bbox 且面积≥15%)→ 回胀成包络。
# 实测分离:courtyard 中心 2m 内无结构(核空,不触发,行为不变);南楼实墙全高
# (核占 bbox 26%,spawn/环 5/8 在核内,触发外移)。合成开阔院薄墙(0.2m)侵蚀即消失、
# 合成薄楼(3.29m 深)核跨度不足 50% —— 两者都不触发,票45 行为/测试口径原样。
SHELL_CELL_M = 0.25                  # 足印栅格分辨率
SHELL_EROSION_M = 1.5                # 侵蚀半径(树冠/裙边碎片尺寸量级之下)
SHELL_DOMINANT_SPAN_FRAC = 0.5       # 核两轴跨度 / bbox 同轴跨度
SHELL_DOMINANT_AREA_FRAC = 0.15      # 核面积 / bbox 面积
SHELL_SPAWN_BUFFER_M = 1.0           # 出生点在包络外再退让量(贴墙 1m 内不落点)
SHELL_TOP_MARGIN_M = 0.5             # 环点高于场景顶+此值 → 不受包络判(屋顶环豁免)
SHELL_EXTERIOR_MARGIN_M = 2.0        # 外包络环半径 = 包络外扩半径 + 此余量
SHELL_EXTERIOR_RADII_STEPS = 4       # 外包络环半径降档数(0.5m 步)
SHELL_MARCH_DIRS = ((0.0, -1.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0),
                    (0.7071, -0.7071), (0.7071, 0.7071), (-0.7071, -0.7071), (-0.7071, 0.7071))
_NAME_RE = re.compile(r"^[a-z][a-z0-9_-]*$")

# --- 票据 24:Replica 直连模式(室内档案)。Replica 网格顶点密度 ~2-4cm(百万级顶点),
# 顶点净空即真实表面净空;室内净空小,阈值/环半径/高度按室内户型收窄 ---
REPLICA_DECIMATE_FACES = 150_000  # CoACD 输入规模参照 courtyard(10 万面 116s/75 块)
# 0.5→0.3(票据 24 实锤:环点距墙架薄板 0.32m 被保守门槛拒;凸包含入才是碰撞硬判,
# 净空只防机体擦碰——0.3=机体半径 0.2+控制余量)
INDOOR_CLEARANCE_MIN_M = 0.3
# 高度档按房间净高自适应(0.27H-0.8H 全覆盖):office 实锤桌面整排显示器顶 ~2.12m,
# 「越桌」带 0.87m < 上下各 0.5m 净空所需 → 合规带因户型而异,交搜索而非手工指定
INDOOR_HEIGHT_FRACTIONS = (0.4, 0.33, 0.5, 0.67, 0.8, 0.27)
INDOOR_PROBE_CLEARANCE = 0.35  # 出生/进场点最低净空(机臂半径 ~0.3m)
INDOOR_PROBE_WINDOW_M = (1.0, 10.0)  # 室内首撞面距离窗(房间宽 3-5m)
SPEED_INDOOR_MPS = 1.0
# 包络约束(office_0/hotel_0 实飞实锤):净空度量不感知建筑包络,门口凹位净空达标但环跨出
# 室外,机体被墙/门框挡停。出生点与全环点须在网格 AABB 内缩 INDOOR_ENVELOPE_INSET_M 内。
INDOOR_ENVELOPE_INSET_M = 0.5
GROUND_SPAWN_MAX_Z = 0.35  # 落地出生落面高度上限(地板带,平壳保证水平)


def indoor_heights(mesh: trimesh.Trimesh) -> tuple[float, ...]:
    """按房间净高生成高度档(中低带优先,覆盖家具上方/桌下/近地带)。"""
    h = float(mesh.bounds[1][2] - mesh.bounds[0][2])
    return tuple(sorted({round(h * f, 2) for f in INDOOR_HEIGHT_FRACTIONS}, reverse=True))


def indoor_ring_radii(mesh: trimesh.Trimesh) -> tuple[float, ...]:
    """环半径档按房间自适应（票45）：上限=短半轴−包络内缩（封顶 2.0），0.1m 细步降到 0.3。

    旧固定档 2.0→0.5 步距偏粗，hotel/office 实测在 0.6/0.5 触底；可行半径由家具布局
    决定，细档只是多给搜索机会——净空/凸包/包络三重校验原样不变。"""
    lo, hi = mesh.bounds
    cap = float(min(2.0, min(float(hi[0] - lo[0]), float(hi[1] - lo[1])) / 2.0 - INDOOR_ENVELOPE_INSET_M))
    if cap < INDOOR_CLEARANCE_MIN_M:
        return (round(max(cap, 0.2), 2),)
    n = int(round((cap - INDOOR_CLEARANCE_MIN_M) / 0.1))
    return tuple(round(cap - 0.1 * i, 2) for i in range(n + 1))


# --- 贴面过滤(air-filler 剔除,票据 24 实锤) ---
# CoACD 不分材料侧:室内闭合墙面(墙+顶连续面)的分块凸包会吞掉房间空气(hotel 41 块总体积
# 82.9m³ ≈ 全楼内部空气;加细 resolution/threshold 无效,80.8m³),机体物理上无路可飞。
# 判据:凸包块体积点须「紧贴真实网格表面」(距原始表面 ≤ HUG_DIST_MAX_M 的占比 < HUG_FRAC_MIN)
# 且三轴皆大(> HUG_DROP_EXTENT_M,实锤二次修正:实心厚家具〔桌 1.44m 高〕内部离表面远,
# 纯 hug 判据会误杀 → 机体穿桌穿地;墙/地板/桌/衣柜至少一轴薄必保留,角填充块三轴皆大仍剔)。
# 物理(SDF)与规划/穿模检测用同一过滤后集合。
HUG_DIST_MAX_M = 0.15
HUG_FRAC_MIN = 0.5
HUG_SAMPLES = 400
# 判据 = 纯贴面占比(实锤终版:实心家具与墙顶包络块几何同构〔薄轴+低贴面〕,任何 extent
# 豁免都会永久保护包络块;office 0.5 档保家具,hotel 自调 0.9/0.95 结构级让位飞行)


def _hug_frac(hull: trimesh.Trimesh, surface_tree: cKDTree) -> float:
    """凸包体积点贴面占比(确定性:固定种子;薄块体积采样命中 <10 视为贴面)。"""
    from app.runners.m3_collision_margin import _inside_depths

    lo, hi = hull.bounds
    rng = np.random.default_rng(0)
    cand = rng.uniform(lo, hi, size=(HUG_SAMPLES * 6, 3))
    inside = cand[_inside_depths(cand, hull) > 0]
    if len(inside) < 10:
        return 1.0
    if len(inside) > HUG_SAMPLES:
        inside = inside[:HUG_SAMPLES]
    d, _ = surface_tree.query(inside, workers=-1)
    return float((d <= HUG_DIST_MAX_M).mean())


# 净空自调:逐级放宽,直到航线可行。0.9/0.95=结构级(墙/地/顶贴合碰撞,实心家具让位)——
# 实锤:实心家具与墙顶包络块几何不可分(同为薄轴+低贴面),场景堵到无航线时让位碰撞保飞行
HUG_FRAC_LEVELS = (0.5, 0.6, 0.7, 0.8, 0.9, 0.95)


SHELL_BAND_M = 0.2  # 结构壳板厚(实锤终版:解析薄板替代面分桶——面分桶对纯净平面几何必然
# 得零厚度平面〔dartsim 隧道穿透〕,对拼接连通分量得跨屋 fat 包,均不可用)


def build_shell_hulls(mesh: trimesh.Trimesh) -> dict[str, trimesh.Trimesh]:
    """结构壳:由网格 AABB 导出 6 块解析薄板(地板/顶/±x 墙/±y 墙,厚 SHELL_BAND_M)。

    墙/地/顶是碰撞正确性的底线,必须几何化保证;横向外扩 0.5m 盖住角部。
    墙上门洞会被板封住(单房间飞行可接受,如实记录)。
    """
    lo, hi = mesh.bounds
    ext = 0.5
    t = SHELL_BAND_M
    slabs = {
        "floor": ([lo[0] - ext, lo[1] - ext, lo[2] - t], [hi[0] + ext, hi[1] + ext, lo[2] + 0.05]),
        "ceiling": ([lo[0] - ext, lo[1] - ext, hi[2] - 0.05], [hi[0] + ext, hi[1] + ext, hi[2] + t]),
        "x_lo": ([lo[0] - t, lo[1] - ext, lo[2]], [lo[0] + 0.05, hi[1] + ext, hi[2]]),
        "x_hi": ([hi[0] - 0.05, lo[1] - ext, lo[2]], [hi[0] + t, hi[1] + ext, hi[2]]),
        "y_lo": ([lo[0] - ext, lo[1] - t, lo[2]], [hi[0] + ext, lo[1] + 0.05, hi[2]]),
        "y_hi": ([lo[0] - ext, hi[1] - 0.05, lo[2]], [hi[0] + ext, hi[1] + t, hi[2]]),
    }
    out: dict[str, trimesh.Trimesh] = {}
    for key, (a, b) in slabs.items():
        dims = [max(b[i] - a[i], 0.02) for i in range(3)]
        box = trimesh.creation.box(extents=dims)
        box.apply_translation([(a[i] + b[i]) / 2 for i in range(3)])
        out[key] = box
    return out


def filter_air_filler_chunks(coll_dir: Path, mesh: trimesh.Trimesh, frac_min: float = HUG_FRAC_LEVELS[0]) -> dict:
    """剔除吞空气的凸包块(改名 airfiller_* 停用,不删除——自调升档可继续收敛),返回过滤统计。"""
    surface_tree = surface_clearance_tree(mesh)
    kept, dropped, dropped_v = 0, 0, 0.0
    for p in sorted(Path(coll_dir).glob("part_*.obj")):
        m = trimesh.load(p, force="mesh", process=False)
        if _hug_frac(m, surface_tree) >= frac_min:
            kept += 1
        else:
            dropped_v += float(m.volume)
            p.rename(p.parent / f"airfiller_{p.name}")
            dropped += 1
    return {"kept": kept, "dropped": dropped, "dropped_volume_m3": round(dropped_v, 1),
            "hug_dist_max_m": HUG_DIST_MAX_M, "hug_frac_min": frac_min}


def validate_scene_name(name: str) -> str:
    if not name or not _NAME_RE.match(name):
        raise ValueError(f"scene_name 非法:{name!r}(小写字母开头,仅小写字母/数字/下划线/连字符)")
    return name


def read_binary_ply_points(path: Path) -> tuple[np.ndarray, np.ndarray | None]:
    """手读二进制 PLY 点云(xyz + 可选 rgb),不依赖 trimesh 点云路径(194 万点秒级)。

    返回 (xyz float64[N,3], rgb uint8[N,3] 或 None)。
    """
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"PLY 头不完整:{path}")
            text = line.decode("ascii", "ignore").strip()
            header.append(text)
            if text == "end_header":
                break
        if header[1] != "format binary_little_endian 1.0":
            raise ValueError(f"仅支持 binary_little_endian PLY:{path}")
        n_vertex = 0
        props: list[tuple[str, str]] = []  # (type, name)
        in_vertex = False
        for line in header:
            if line.startswith("element "):
                in_vertex = line.split()[1] == "vertex"
                if in_vertex:
                    n_vertex = int(line.split()[2])
            elif in_vertex and line.startswith("property "):
                parts = line.split()
                props.append((parts[1], parts[2]))
        fmt = {"float": ("f4", 4), "double": ("f8", 8), "uchar": ("u1", 1), "char": ("i1", 1),
               "ushort": ("u2", 2), "short": ("i2", 2), "uint": ("u4", 4), "int": ("i4", 4)}
        dtype_fields, names = [], []
        for ptype, pname in props:
            if ptype not in fmt:
                raise ValueError(f"PLY 属性类型不支持:{ptype}")
            names.append(pname)
            dtype_fields.append((pname, fmt[ptype][0]))
        rec = np.dtype(dtype_fields)
        buf = f.read(rec.itemsize * n_vertex)
        if len(buf) < rec.itemsize * n_vertex:
            raise ValueError(f"PLY 数据不足:{path}")
        data = np.frombuffer(buf, dtype=rec, count=n_vertex)
    xyz = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)
    rgb = None
    if {"red", "green", "blue"} <= set(names):
        rgb = np.stack([data["red"], data["green"], data["blue"]], axis=1)
    return xyz, rgb


def load_workspace(workspace: Path) -> dict:
    """读取重建工作区,返回 mesh(原系)/offset/fused 点云。"""
    simplified = workspace / "dense" / "meshed-poisson-simplified.ply"
    if not simplified.is_file():
        raise FileNotFoundError(f"减面网格缺失:{simplified}(scene_reconstruct 产物)")
    fused = workspace / "dense" / "fused.ply"
    mesh = trimesh.load(simplified, force="mesh", process=False)
    if len(mesh.faces) == 0:
        raise ValueError(f"网格无面:{simplified}")
    fused_xyz = fused_rgb = None
    if fused.is_file():
        try:
            fused_xyz, fused_rgb = read_binary_ply_points(fused)
        except ValueError as exc:
            print(f"[scene-import] fused.ply 跳过上色:{exc}")
    chunks_dir = workspace / "dense" / "collision"
    chunks = sorted(chunks_dir.glob("part_*.obj"))
    if not chunks:
        raise FileNotFoundError(f"CoACD 碰撞 chunk 缺失:{chunks_dir}")
    return {"mesh": mesh, "fused_xyz": fused_xyz, "fused_rgb": fused_rgb, "chunks": chunks}


def compute_frame(mesh: trimesh.Trimesh) -> np.ndarray:
    """场景系变换:xy 居中(bbox 中心)、地板 z=0(bbox min z)。返回平移向量 (dx,dy,dz)。"""
    lo, hi = mesh.bounds
    return np.array([-(lo[0] + hi[0]) / 2.0, -(lo[1] + hi[1]) / 2.0, -lo[2]])


def colorize(mesh: trimesh.Trimesh, fused_xyz: np.ndarray, fused_rgb: np.ndarray) -> np.ndarray:
    """fused 点云最近邻 → mesh 顶点色(uint8 [N,4] RGBA)。"""
    tree = cKDTree(fused_xyz)
    _, idx = tree.query(mesh.vertices, k=1, workers=-1)
    rgb = fused_rgb[idx]
    rgba = np.concatenate([rgb, np.full((len(rgb), 1), 255, dtype=rgb.dtype)], axis=1)
    return rgba


def gray_export(mesh: trimesh.Trimesh, obj_path: Path) -> int:
    """灰模 OBJ(Gazebo,C16:assimp 拒 glb)。OBJ 必须带法线(访问 vertex_normals 触发计算后才写 vn):
    dartsim CustomMeshShape 对「法线数 0 != 顶点数」的 submesh 直接 ignore → 碰撞体为空(实飞 segfault 实证)。
    """
    gray = mesh.copy()  # OBJ 不带顶点色(sdf material 提供灰度)
    gray.visual = trimesh.visual.ColorVisuals(gray)
    _ = gray.vertex_normals
    gray.export(obj_path)
    return obj_path.stat().st_size


def export_visual(mesh: trimesh.Trimesh, glb_path: Path, obj_path: Path, rgba: np.ndarray | None) -> dict:
    """visual.glb(带色,预览)+ visual.obj(灰模,Gazebo,C16:assimp 拒 glb)。

    注意:
    - trimesh 5.x:`mesh.visual.vertexcolors = rgba` 别名赋值静默失效,必须经 ColorVisuals
      构造器(单测回归覆盖);
    - OBJ 必须带法线(见 gray_export)。
    """
    colored = mesh.copy()
    if rgba is not None:
        colored.visual = trimesh.visual.ColorVisuals(mesh=colored, vertex_colors=rgba)
    colored.export(glb_path)
    obj_bytes = gray_export(mesh, obj_path)
    return {"glb_bytes": glb_path.stat().st_size, "obj_bytes": obj_bytes}


def transform_chunks(chunks: list[Path], out_dir: Path, offset: np.ndarray) -> int:
    """CoACD chunk 同变换(xy 居中/z 地板)后导出到场景 model/meshes/collision/。

    OBJ 写法线(vn)——dartsim 碰撞网格要求法线数=顶点数,否则 submesh 被 ignore(实飞实证)。
    """
    out_dir.mkdir(parents=True, exist_ok=True)
    for src in chunks:
        m = trimesh.load(src, force="mesh", process=False)
        m.apply_translation(offset)
        _ = m.vertex_normals
        m.export(out_dir / src.name)
    return len(chunks)


def build_model_sdf(model_name: str, chunks: list[str]) -> str:
    """Gazebo 模型:visual=OBJ 灰模 + N 个 CoACD 凸包 collision(dartsim+FCL,票据 20 拍板)。"""
    cols = "\n".join(
        f'      <collision name="coacd_{Path(c).stem}">\n'
        f"        <geometry><mesh><uri>meshes/collision/{c}</uri></mesh></geometry>\n"
        f"      </collision>"
        for c in chunks
    )
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{model_name}">
    <static>true</static>
    <link name="scene">
      <!-- 视觉:减面网格 OBJ 灰模(票据 21;C16 实锤 assimp 拒载 glb,彩色预览走浏览器 glb 通道) -->
      <visual name="visual">
        <geometry><mesh><uri>meshes/visual.obj</uri></mesh></geometry>
        <material>
          <ambient>0.6 0.6 0.6 1</ambient>
          <diffuse>0.7 0.7 0.7 1</diffuse>
        </material>
      </visual>
      <!-- 碰撞:CoACD 凸包分解 chunk 全量(票据 20 产物,替换 v1 C16 盒基元包络;dartsim+FCL) -->
{cols}
    </link>
  </model>
</sdf>
"""


def build_model_config(model_name: str, n_faces: int, n_chunks: int, dataset: str, recon_task: str,
                       blurb: str | None = None) -> str:
    if blurb is None:
        blurb = f"""实拍数据集 Real2Sim 重建场景（票据 21 scene_import）。数据集 {dataset}（ETH3D,米制,
    激光 GT 对标 p50 4.6cm）,重建任务 {recon_task}。"""
    return f"""<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.10">model.sdf</sdf>
  <author>
    <name>sim2real platform scene_import</name>
    <email>dev@localhost</email>
  </author>
  <description>
    {blurb}视觉 = 减面网格 OBJ（{n_faces} 面,灰模）,
    碰撞 = CoACD 凸包分解 {n_chunks} chunk。坐标 = 场景系（xy 居中、地板 z=0,即 Gazebo 世界系）。
  </description>
</model>
"""


def build_world_sdf(world_name: str, model_name: str) -> str:
    """world:物理引擎用默认(dartsim)。

    碰撞检测器实锤(gz-sim 8.15/gz-physics 7.6):dartsim 插件默认走 GzOdeCollisionDetector,
    且 gz-sim physics 系统不解析 <collision_detector> SDF 标签(二进制无此字符串,写之无效);
    C16 的崩溃前提是「单一 15 万面大网格」,CoACD 分块后的凸包 chunk 在 ODE 上稳定
    (无头冒烟 300 迭代 + 实飞三轮无崩)。前提 = OBJ 必须带法线(见 export_visual)。
    地面兜底 plane 防重建空洞坠穿;spherical_coordinates 同 v1(假 GPS 起算点,
    真值评估走 gz ground truth,C17 口径)。"""
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="{world_name}">
    <!-- 平台 Real2Sim 重建场景(票据 21):CoACD 凸包碰撞 + dartsim 默认引擎 -->
    <!-- C33/票39:本文件不得声明任何 <plugin> 系统——world 一旦显式声明系统,
         gz-sim 便跳过 GZ_SIM_SERVER_CONFIG_PATH(px4 server.config)的自动挂载,
         传感器系统(IMU/气压/磁力计/navsat/Sensors)全缺 → PX4 全感觉缺失(实锤:
         显式三系统版 spawn 后 accel/gyro/baro/compass 全 missing)。
         GT 位姿通道 = server.config 自动挂载的 SceneBroadcaster 的
         /world/<w>/dynamic_pose/info,c33_ev_inject.py 直订,无需任何 world 改动。 -->
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <latitude_deg>30.0</latitude_deg>
      <longitude_deg>114.0</longitude_deg>
      <elevation>50</elevation>
    </spherical_coordinates>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.45 0.5 0.55 1</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.3 -0.2 -0.9</direction>
    </light>

    <!-- 地面兜底:重建网格地面可能有孔洞,plane 在地板下 2cm 接住坠机 -->
    <model name="ground_plane">
      <static>true</static>
      <pose>0 0 -0.02 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>300 300</size></plane></geometry>
        </collision>
      </link>
    </model>

    <include>
      <uri>{model_name}</uri>
      <name>{model_name}</name>
      <pose>0 0 0 0 0 0</pose>
    </include>
  </world>
</sdf>
"""


def vertex_clearance(tree: cKDTree, points: np.ndarray) -> np.ndarray:
    return tree.query(points, k=1, workers=-1)[0]


def _ground_evidence_ok(mesh: trimesh.Trimesh, x: float, y: float, z_top: float,
                        xy_tree: cKDTree | None = None) -> bool:
    """票85:候选点地面存在性——水平 GROUND_EVIDENCE_RADIUS_M 内须有承载面证据:
    ≥GROUND_EVIDENCE_MIN_VERTS 个顶点 z ∈ [GROUND_Z_MIN_M, z_top](洞≠自由空间;
    空洞/高架结构/坡地散点不算地面)。"""
    v = np.asarray(mesh.vertices)
    if xy_tree is not None:
        ids = xy_tree.query_ball_point([x, y], GROUND_EVIDENCE_RADIUS_M)
        if len(ids) < GROUND_EVIDENCE_MIN_VERTS:
            return False
        z = v[ids, 2]
        return int(((z > GROUND_Z_MIN_M) & (z <= z_top)).sum()) >= GROUND_EVIDENCE_MIN_VERTS
    m = (v[:, 2] > GROUND_Z_MIN_M) & (v[:, 2] <= z_top)
    d2 = (v[m, 0] - x) ** 2 + (v[m, 1] - y) ** 2
    return int((d2 <= GROUND_EVIDENCE_RADIUS_M ** 2).sum()) >= GROUND_EVIDENCE_MIN_VERTS


# 室内净空后端(票据 24 实锤):quadric 减面在平坦区合并出大三角形(桌面/墙面顶点稀疏),
# 顶点 KDTree 会把「凸包内部」误判为净空 0.38m(office_0 出生点在桌顶下 0.125m,实飞卡死)。
# 室内档改用「表面采样 KDTree(3cm)」近似表面距离 + 凸包半空间精确含入判定双保险。
SURFACE_SAMPLE_PITCH_M = 0.03
SURFACE_SAMPLE_CAP = 500_000


def surface_clearance_tree(mesh: trimesh.Trimesh) -> cKDTree:
    """网格表面按 ~3cm 网格采样 → 净空 KDTree(采样误差 ≤ pitch/2)。"""
    n = int(np.clip(mesh.area / SURFACE_SAMPLE_PITCH_M**2, 1000, SURFACE_SAMPLE_CAP))
    pts, _ = trimesh.sample.sample_surface(mesh, n)
    return cKDTree(np.asarray(pts, dtype=np.float64))


# 航线档案:outdoor=重建开阔场景(courtyard,票据 21 原样);indoor=Replica 直连(票据 24)
_PROFILES = {
    "outdoor": {
        "clearance_min": CLEARANCE_MIN_M,
        "radii": RING_RADII_M,
        "heights": RING_HEIGHTS_M,
        "spawn_z_candidates": (SPAWN_Z_M,),
        "spawn_clearance": _PROBE_CLEARANCE,
        "spawn_search": "center_cross_2m",  # 场心 + 2m 十向
        "ring_center_search": "spawn_only",
        "clearance_backend": "vertex",  # 66k 顶点/1200m²,顶点间距 10-20cm,顶点近似够用
        "probe_window": (2.0, 14.0),
        "approach_back": 1.5,
        "speed_mps": SPEED_MPS,
    },
    "indoor": {
        "clearance_min": INDOOR_CLEARANCE_MIN_M,
        "radii": None,  # 运行期按房间短半轴自适应(indoor_ring_radii,票45)
        "heights": None,  # 运行期按房间净高自适应(build_flight_plan indoor 分支)
        "spawn_z_candidates": None,
        "spawn_clearance": INDOOR_PROBE_CLEARANCE,
        "spawn_search": "grid_0.5m",  # 场心起 0.5m 步进网格(户型小,十字跳 2m 会跳过净空位)
        "ring_center_search": "grid_0.5m",  # 环心可在 spawn 周围偏移(家具挡环,hotel_0 实测最佳环偏离 spawn 1.5m)
        "clearance_backend": "surface",  # 减面平坦区顶点稀疏 → 表面采样 + 凸包含入判定
        "probe_window": INDOOR_PROBE_WINDOW_M,
        "approach_back": 0.6,
        "speed_mps": SPEED_INDOOR_MPS,
    },
}


def _hull_inside_depth(points: np.ndarray, hulls) -> np.ndarray:
    """逐点对凸包集合的精确含入深度(半空间判);非凸 chunk 跳过;hulls 为 None 返回全 0。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if not hulls:
        return np.zeros(len(points))
    from app.runners.m3_collision_margin import _inside_depths

    depth = np.zeros(len(points))
    for m in hulls:
        if m.is_convex:
            depth = np.maximum(depth, _inside_depths(points, m))
    return depth


def _envelope_ok(points: np.ndarray, mesh: trimesh.Trimesh, inset: float) -> np.ndarray:
    """AABB 包络判定:点是否在网格包围盒内缩 inset 内(防门口/室外选址,实飞实锤)。"""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    lo, hi = mesh.bounds
    return np.all((points >= lo + inset) & (points <= hi - inset), axis=1)


def _radii_desc(cap: float, floor: float) -> list[float]:
    """cap→floor 0.5m 网格降序半径档（票45 候选生成；cap<floor 返回空）。

    cap 先向下对齐 0.5 网格(bbox 半轴不整),避免 3.645 这类碎半径入航线。"""
    cap = float(cap)
    cap = math.floor(cap / 0.5 + 1e-9) * 0.5
    if cap < floor:
        return []
    n = int(math.floor((cap - floor) / 0.5 + 1e-9))
    return [round(cap - 0.5 * k, 2) for k in range(n + 1)]


def _outdoor_ring_candidates(mesh: trimesh.Trimesh) -> list[tuple[float, float, str, bool]]:
    """outdoor 环候选「最贴场景优先」三层（票45；返回 (z, r, kind, 是否包络判)）。

    ① envelope 包络内环：高度档滤到 H−净空 以下，半径 min(6, 短半轴−0.5)→1.0 降序，
      AABB 内缩包络硬判（室内同款）——开阔场景（courtyard）主档，首选 (2.5, 6.0) 与
      旧行为一致（不回退），中小场景半径自动收缩且不再跨出场景。
    ② rooftop 屋顶上方环：z=H+净空（再 +0.5 备档），半径 min(6, 短半轴+2)→0.8 降序——
      实心紧凑场景（南楼）环内无自由空间，贴屋顶飞是唯一贴场景的环。
    ③ orbit 大环绕行兜底：票21 固定档原样（无包络），①②均不可行时保持历史行为。
    净空校验三层统一保留，层序即「环中心越贴场景越优先」。"""
    lo, hi = mesh.bounds
    half_min = float(min(hi[0] - lo[0], hi[1] - lo[1])) / 2.0
    height = float(hi[2] - lo[2])
    out: list[tuple[float, float, str, bool]] = []
    # 高度档滤到场景顶面以下即可(净空校验是真正的把关,顶面近处的稀疏顶点误判
    # 由阈值余量兜);全被滤掉(近平面场景)回退半高/出生高
    z_env = [z for z in RING_HEIGHTS_M if z <= height] or [max(SPAWN_Z_M, height / 2)]
    for z in z_env:
        for r in _radii_desc(min(RING_RADIUS_CAP_M, half_min - INDOOR_ENVELOPE_INSET_M),
                             RING_RADIUS_FLOOR_M):
            out.append((z, r, "envelope", True))
    if height >= ROOFTOP_MIN_HEIGHT_M:
        for z in (round(height + CLEARANCE_MIN_M, 2), round(height + CLEARANCE_MIN_M + 0.5, 2)):
            for r in _radii_desc(min(RING_RADIUS_CAP_M, half_min + ROOFTOP_RADIUS_MARGIN_M), 0.8):
                out.append((z, r, "rooftop", False))
    for z in RING_HEIGHTS_M:
        for r in RING_RADII_M:
            out.append((z, r, "orbit", False))
    return out


def _shell_envelope(mesh: trimesh.Trimesh, z_above: float):
    """票77:封闭体包络(封闭体主导场景的「楼体平面影子」)。

    高于 z_above 的三角形 XY 投影栅格化 → 侵蚀 SHELL_EROSION_M → 取含 bbox 中心的
    连通域 → 主导性达标(两轴跨度≥SHELL_DOMINANT_SPAN_FRAC×bbox 且面积≥
    SHELL_DOMINANT_AREA_FRAC×bbox)→ 回胀同半径成包络。
    返回 (envelope_mask, origin_xy, cell) 或 None(真开阔/薄结构场景,不触发任何限制)。
    地面板/开阔院薄墙侵蚀后不构成核;真实楼体实墙全高,核完整。"""
    verts = np.asarray(mesh.vertices)
    faces = np.asarray(mesh.faces)
    tri = verts[faces]
    tri = tri[tri[:, :, 2].max(axis=1) > z_above]
    if len(tri) == 0:
        return None
    us = np.linspace(0.0, 1.0, 7)
    pts = []
    for a in us:
        for b in us:
            if a + b <= 1.0:
                pts.append(tri[:, 0] + a * (tri[:, 1] - tri[:, 0]) + b * (tri[:, 2] - tri[:, 0]))
    P = np.concatenate(pts)
    lo = verts.min(axis=0)[:2]
    hi = verts.max(axis=0)[:2]
    nx = int(math.ceil((hi[0] - lo[0]) / SHELL_CELL_M)) + 1
    ny = int(math.ceil((hi[1] - lo[1]) / SHELL_CELL_M)) + 1
    iu = np.clip(((P[:, 0] - lo[0]) / SHELL_CELL_M).astype(int), 0, nx - 1)
    iv = np.clip(((P[:, 1] - lo[1]) / SHELL_CELL_M).astype(int), 0, ny - 1)
    mask = np.zeros((ny, nx), dtype=bool)
    mask[iv, iu] = True
    mask = _ndi.binary_closing(mask, structure=np.ones((3, 3)))
    it = max(int(round(SHELL_EROSION_M / SHELL_CELL_M)), 1)
    core = _ndi.binary_erosion(mask, structure=np.ones((3, 3)), iterations=it)
    lab, _n = _ndi.label(core)
    cx = (hi[0] + lo[0]) / 2.0
    cy = (hi[1] + lo[1]) / 2.0
    ci = min(max(int((cx - lo[0]) / SHELL_CELL_M), 0), nx - 1)
    cj = min(max(int((cy - lo[1]) / SHELL_CELL_M), 0), ny - 1)
    comp_id = lab[cj, ci]
    if comp_id == 0:
        return None
    comp = lab == comp_id
    ys, xs = np.where(comp)
    span_x = (xs.max() - xs.min() + 1) * SHELL_CELL_M
    span_y = (ys.max() - ys.min() + 1) * SHELL_CELL_M
    bbox_area = float(hi[0] - lo[0]) * float(hi[1] - lo[1])
    if (span_x < SHELL_DOMINANT_SPAN_FRAC * float(hi[0] - lo[0])
            or span_y < SHELL_DOMINANT_SPAN_FRAC * float(hi[1] - lo[1])
            or comp.sum() * SHELL_CELL_M ** 2 < SHELL_DOMINANT_AREA_FRAC * bbox_area):
        return None
    env = _ndi.binary_dilation(comp, structure=np.ones((3, 3)), iterations=it)
    return env, (float(lo[0]), float(lo[1])), SHELL_CELL_M


def _env_contains(env_ctx, pts: np.ndarray, z_top: float | None = None) -> np.ndarray:
    """点是否落在封闭体包络内(z_top 给出时,高于 z_top 的点豁免——屋顶上方环合法)。"""
    env, lo, cell = env_ctx
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    out = np.zeros(len(pts), dtype=bool)
    if z_top is not None:
        live = pts[:, 2] <= z_top
    else:
        live = np.ones(len(pts), dtype=bool)
    if not live.any():
        return out
    iu_f = (pts[live, 0] - lo[0]) / cell
    iv_f = (pts[live, 1] - lo[1]) / cell
    # 网格(=网格 bbox)之外必在包络外;不可 clip——钳到边界格会把包络外的点误判成内(票77 实测)
    inb = ((iu_f >= 0) & (iu_f <= env.shape[1] - 1)
           & (iv_f >= 0) & (iv_f <= env.shape[0] - 1))
    idx = np.where(live)[0]
    out[idx[inb]] = env[iv_f[inb].astype(int), iu_f[inb].astype(int)]
    return out


def _exterior_radii(env_ctx) -> list[float]:
    """票77 外包络环半径档:包络对场景中心(场景系原点,xy 居中)的最大延伸+余量,0.5m 步降档。"""
    env, lo, cell = env_ctx
    ys, xs = np.where(env)
    reach = 0.0
    for x, y in zip(xs, ys):
        px = lo[0] + x * cell
        py = lo[1] + y * cell
        reach = max(reach, math.hypot(px, py))
    r0 = math.ceil((reach + SHELL_EXTERIOR_MARGIN_M) / 0.5) * 0.5
    return [round(r0 - 0.5 * k, 2) for k in range(SHELL_EXTERIOR_RADII_STEPS)]


def _ring_waypoints_from(cx: float, cy: float, r: float, z: float,
                         start_xy: tuple[float, float]) -> list[tuple[float, float, float]]:
    """8 点环,起始方位对准 start_xy(票77:出生点在包络外,转场沿径向进出不斜穿包络)。"""
    ang = math.atan2(start_xy[1] - cy, start_xy[0] - cx)
    return [(cx + r * math.cos(ang + k * math.pi / 4), cy + r * math.sin(ang + k * math.pi / 4), z)
            for k in range(8)]


def _ring_centers(spawn: np.ndarray, profile: dict) -> list[tuple[float, float]]:
    """环心候选序列:outdoor=spawn 正上方(票据 21 口径);indoor=spawn 周围 0.5m 网格由近到远。

    hotel_0 实锤:spawn 处净空够悬停但环被家具挡,最佳环偏离 spawn 1.5m(净空 0.89 vs 0)。
    """
    if profile.get("ring_center_search") != "grid_0.5m":
        return [(float(spawn[0]), float(spawn[1]))]
    centers = [(float(spawn[0]), float(spawn[1]))]
    for s in (0.5, 1.0, 1.5, 2.0):
        for dx, dy in ((s, 0.0), (-s, 0.0), (0.0, s), (0.0, -s),
                       (s, s), (s, -s), (-s, s), (-s, -s)):
            centers.append((float(spawn[0] + dx), float(spawn[1] + dy)))
    return centers


def _iter_spawn_candidates(tree: cKDTree, profile: dict, hulls=None, mesh: trimesh.Trimesh | None = None,
                           spawn_env=None, ground_ok=None):
    """出生点:各候选高度按搜索策略找首个「净空达标、不在凸包内、AABB 包络内」的点。

    indoor(surface 后端)额外要求出生垂直柱无凸包(票据 24 实锤:出生点下方网格空隙被
    CoACD 桌体凸包填实,起飞擦碰/翻覆随机发生——环飞轮起飞段 50 擦碰点、wall_probe 轮
    起飞即翻覆)。柱采样 0.25m 步进,只做凸包含入判(净空不要求)。
    票77:spawn_env=(包络mask,origin,cell) 时,场心候选落在封闭体包络内即弃;
    十字搜索尽仍无落点 → 八向 1m 步进自场心外扩行进(封闭楼场景场心在楼内,
    2m 十字出不了楼,南楼实测 spawn 在包络核心深处)。
    票85:ground_ok=地面存在性判据(仅 vertex 后端传入)——十字(与外扩)尽仍无落点时
    (带洞场景洞径可远超十字臂长,Kannonzaki 场心 r<6m 无顶点)→ 全场 2m 栅格
    |offset| 升序补扫,判据同款。
    """
    z_cands = profile["spawn_z_candidates"]
    min_clear = profile["spawn_clearance"]
    envelope = profile["clearance_backend"] == "surface"

    def _probe(dx: float, dy: float, z: float) -> float | None:
        p = np.array([[dx, dy, z]], dtype=np.float64)
        d = float(vertex_clearance(tree, p)[0])
        if d < min_clear or _hull_inside_depth(p, hulls)[0]:
            return None
        if envelope and mesh is not None and not _envelope_ok(p, mesh, INDOOR_ENVELOPE_INSET_M)[0]:
            return None
        if ground_ok is not None and not ground_ok(dx, dy, z):
            return None
        return d

    def _column_clear(dx: float, dy: float, z: float) -> bool:
        if not envelope or not hulls:
            return True
        zs = np.arange(0.3, max(z - 0.1, 0.35), 0.25)  # 起点 0.3:地板/地垫块顶(≤0.2)之上,避免表面浮点判入
        if len(zs) == 0:
            return True
        col = np.stack([np.full_like(zs, dx), np.full_like(zs, dy), zs], axis=1)
        return not _hull_inside_depth(col, hulls).any()

    if profile["spawn_search"] == "center_cross_2m":
        for z in z_cands:
            d0 = _probe(0.0, 0.0, z)
            if d0 is not None and not (spawn_env and _env_contains(spawn_env, [[0.0, 0.0, z]])[0]):
                yield np.array([0.0, 0.0, z]), d0
            for dx, dy in ((2.0, 0.0), (-2.0, 0.0), (0.0, 2.0), (0.0, -2.0)):
                d = _probe(dx, dy, z)
                if d is not None and not (spawn_env and _env_contains(spawn_env, [[dx, dy, z]])[0]):
                    yield np.array([dx, dy, z]), d
        if spawn_env is not None:
            # 票77:封闭体场景,十字候选全在包络内 → 八向 1m 步进外扩行进,
            # 首个「净空达标+包络外(spawn_env 已含 SHELL_SPAWN_BUFFER_M 退让)」点胜出
            lo, hi = mesh.bounds
            reach = float(np.linalg.norm([hi[0] - lo[0], hi[1] - lo[1]]))
            for z in z_cands:
                for dx, dy in SHELL_MARCH_DIRS:
                    for step in range(1, int(reach) + 3):
                        px, py = dx * step, dy * step
                        d = _probe(px, py, z)
                        if d is None or _env_contains(spawn_env, [[px, py, z]])[0]:
                            continue
                        yield np.array([float(px), float(py), z]), d
                        return
        # 票85:十字(与封闭体外扩)尽仍无落点——带洞摄影测量场景的洞径可远超十字
        # 臂长(Kannonzaki 场心 r<6m 无顶点,十字 5 点全在洞里)→ 全场 2m 栅格
        # |offset| 升序补扫,判据同款(净空+凸包+包络+地面存在性)。
        if mesh is not None:
            lo, hi = mesh.bounds
            nx = int(((hi[0] - lo[0]) / 2.0) // 2.0)
            ny = int(((hi[1] - lo[1]) / 2.0) // 2.0)
            latt = [(ix * 2.0, iy * 2.0)
                    for ix in range(-nx, nx + 1) for iy in range(-ny, ny + 1)
                    if (ix, iy) != (0, 0)]
            latt.sort(key=lambda o: (math.hypot(*o), -o[0], -o[1]))
            for z in z_cands:
                for px, py in latt:
                    d = _probe(px, py, z)
                    if d is None or (spawn_env is not None
                                     and _env_contains(spawn_env, [[px, py, z]])[0]):
                        continue
                    yield np.array([px, py, z]), d
        return

    # grid_0.5m:按 |offset| 升序全场扫(室内户型,净空位可能在任意象限)
    offsets = [(0.0, 0.0)]
    steps = np.arange(0.5, 3.01, 0.5)
    for s in steps:
        for dx, dy in ((s, 0.0), (-s, 0.0), (0.0, s), (0.0, -s),
                       (s, s), (s, -s), (-s, s), (-s, -s)):
            offsets.append((dx, dy))
    for z in z_cands:
        for dx, dy in offsets:
            d = _probe(dx, dy, z)
            if d is not None and _column_clear(dx, dy, z):
                yield np.array([dx, dy, z]), d


def build_flight_plan(mesh: trimesh.Trimesh, offset: np.ndarray, profile_name: str = "outdoor",
                      hulls=None) -> dict:
    """自由空间分析 → spawn + 8 点环航线建议 + 碰撞冒烟靶点。

    环选型（票45 自适应）：候选按场景 bbox 生成、最贴场景优先——outdoor 三层
    （包络内环→屋顶上方环→大环绕行兜底，_outdoor_ring_candidates），indoor 高度/
    半径档按房间自适应。环心由近到远，层内半径从大到小，第一个全点净空达标的组合胜出。
    clearance_backend=vertex:网格顶点 KDTree 近似(courtyard 口径);
    =surface:表面采样 KDTree + 凸包半空间含入判定(spawn/环点硬判不在任何碰撞凸包内,
    wall_probe 靶点除外——靶点本就设计穿墙)。office_0 实飞实锤:减面平坦区(桌面)顶点
    稀疏,顶点近似把凸包内部误判净空 0.38m,出生点在桌顶下 0.125m 卡死,故室内必须 surface。
    """
    profile = _PROFILES[profile_name]
    if profile_name == "indoor":
        # 高度/半径档按房间自适应(净高分数档+短半轴细步半径,票24/45:家具布局各异,
        # 手工米数会在另一户型失效)
        profile = dict(profile)
        hs = indoor_heights(mesh)
        profile["heights"] = hs
        profile["spawn_z_candidates"] = hs
        profile["radii"] = indoor_ring_radii(mesh)
    # 票77:封闭体包络(仅 outdoor 档)。南楼类封闭楼壳:场心候选/环候选落包络内即弃,
    # 出生点八向外扩,环改外包络环绕行;courtyard 等真开阔场景 _shell_envelope 返回
    # None,以下分支全部旁路,行为与票45 完全一致。
    env_ctx = _shell_envelope(mesh, SPAWN_Z_M) if profile_name == "outdoor" else None
    spawn_env = None
    if env_ctx is not None:
        env_m, env_lo, env_cell = env_ctx
        spawn_env = (_ndi.binary_dilation(env_m, structure=np.ones((3, 3)),
                                          iterations=max(int(round(SHELL_SPAWN_BUFFER_M / env_cell)), 1)),
                     env_lo, env_cell)
    if profile["clearance_backend"] == "surface":
        tree = surface_clearance_tree(mesh)
    else:
        tree = cKDTree(mesh.vertices)
    min_clear = profile["clearance_min"]
    # 票85:地面存在性判据(仅 vertex/outdoor 后端;indoor 出生已有静息面 9 射线+
    # 环点凸包校验,不重复)。环心候选也过此判(外包络环心=场景中心,须查)。
    ground_ok = None
    ground_xy = ground_z = None
    if profile["clearance_backend"] == "vertex":
        v3 = np.asarray(mesh.vertices)
        ground_xy = cKDTree(np.ascontiguousarray(v3[:, :2]))
        ground_z = v3[:, 2]

        def ground_ok(x: float, y: float, z_top: float) -> bool:
            ids = ground_xy.query_ball_point([x, y], GROUND_EVIDENCE_RADIUS_M)
            if len(ids) < GROUND_EVIDENCE_MIN_VERTS:
                return False
            zz = ground_z[ids]
            return int(((zz > GROUND_Z_MIN_M) & (zz <= z_top)).sum()) >= GROUND_EVIDENCE_MIN_VERTS

    spawn = d_spawn = None
    rest_z = None
    if profile["clearance_backend"] == "surface":
        # 静息面以凸包集合为准;未传凸包(单测/旧调用)回退网格本身
        hull_mesh = (trimesh.util.concatenate([m for m in hulls if len(m.faces)])
                     if hulls else mesh)
    else:
        hull_mesh = None
    for cand, d_cand in _iter_spawn_candidates(tree, profile, hulls, mesh, spawn_env, ground_ok):
        if profile["clearance_backend"] != "surface":
            spawn, d_spawn = cand, d_cand
            break
        # 静息面以凸包集合为准(实锤:网格地面 0.06 vs 地板凸包顶 0.29/0.35,机体出生即楔死
        # 在包内,电机 745-840 大推力 vertical_movement=0;凸包边棱垫起的斜支撑 → hotel
        # roll 42-57° PX4 拒 arm)——5 射线十字对凸包下探,平面+朝上+地板带才算数
        gz = _rest_surface_on_hulls(hull_mesh, float(cand[0]), float(cand[1]), float(cand[2]))
        if gz is None or gz > GROUND_SPAWN_MAX_Z:
            continue
        rest_zs = np.arange(gz + 0.05, max(float(cand[2]) - 0.05, gz + 0.1), 0.1)
        rest_col = np.stack([np.full_like(rest_zs, float(cand[0])), np.full_like(rest_zs, float(cand[1])), rest_zs], axis=1)
        if _hull_inside_depth(rest_col, hulls).any():
            continue
        # 终闸:从出生高对凸包联合体再射一次,命中面须与静息面一致(实锤:(1,0) 处块面退化,
        # 半空间判说空、机体实际楔进块内——出生高下方首个命中必须就是静息面 ±0.03)
        probe_loc, _, _ = hull_mesh.ray.intersects_location(
            np.array([[float(cand[0]), float(cand[1]), float(cand[2]) - 0.02]], dtype=np.float64),
            np.array([[0.0, 0.0, -1.0]], dtype=np.float64), multiple_hits=True)
        below = probe_loc[probe_loc[:, 2] < float(cand[2]) - 0.05] if len(probe_loc) else np.empty((0, 3))
        if len(below) == 0 or abs(float(below[:, 2].max()) - gz) > 0.03:
            continue
        # 半空间↔射线冲突即拒(实锤:绕组坏的地板块,半空间读作空、机体实际楔入包内)
        if _hull_inside_depth(np.array([[float(cand[0]), float(cand[1]), gz + 0.1]], dtype=np.float64), hulls)[0] > 0:
            continue
        spawn, d_spawn, rest_z = cand, d_cand, gz
        break
    if spawn is None:
        raise ValueError("3m 网格内无「净空达标+地板带平坦静息面」的出生点,场景不可飞")

    def _route_samples(cx: float, cy: float, r: float, z: float, spawn: np.ndarray) -> np.ndarray:
        """全路径采样:环圈 0.25m 步进 + 出生→环心转场线(实锤:离散航点会漏掉航段切入凸包)。"""
        ang = np.linspace(0.0, 2.0 * np.pi, max(int(2 * np.pi * r / 0.25), 12), endpoint=False)
        circle = np.stack([cx + r * np.cos(ang), cy + r * np.sin(ang), np.full_like(ang, z)], axis=1)
        n_transit = max(int(np.linalg.norm([cx - spawn[0], cy - spawn[1], z - 0.3]) / 0.25), 4)
        t = np.linspace(0.0, 1.0, n_transit)
        transit = np.stack([spawn[0] + (cx - spawn[0]) * t,
                            spawn[1] + (cy - spawn[1]) * t,
                            0.3 + (z - 0.3) * t], axis=1)
        return np.vstack([circle, transit])

    candidates = (_outdoor_ring_candidates(mesh) if profile_name == "outdoor"
                  else [(z, r, "indoor", True)
                        for z in profile["heights"] for r in profile["radii"]])
    centers = _ring_centers(spawn, profile)
    shell_top = None
    if env_ctx is not None:
        # 票77:外包络环绕行优先——环心=场景中心(xy 居中即原点),半径=包络外扩降档,
        # 起始方位对准出生点(转场沿径向,不斜穿包络);原三层候选原样保留作后备,
        # 且全部候选统一过「包络外」判定(z 高于场景顶+余量的屋顶环豁免)。
        shell_top = float(mesh.bounds[1][2] + SHELL_TOP_MARGIN_M)
        ext_center = (float((mesh.bounds[0][0] + mesh.bounds[1][0]) / 2.0),
                      float((mesh.bounds[0][1] + mesh.bounds[1][1]) / 2.0))
        candidates = [(z, r, "exterior", False)
                      for z in RING_HEIGHTS_M for r in _exterior_radii(env_ctx)] + candidates
        centers = [ext_center] + list(centers)
    chosen = None
    for cx, cy in centers:
        for z, r, ring_kind, use_envelope in candidates:
            if ring_kind == "exterior":
                pts = np.array(_ring_waypoints_from(float(cx), float(cy), r, z,
                                                    (float(spawn[0]), float(spawn[1]))),
                               dtype=np.float64)
            else:
                pts = np.array(ring_waypoints(float(cx), float(cy), r, z), dtype=np.float64)
            dmin = float(vertex_clearance(tree, pts).min())
            if dmin < min_clear or _hull_inside_depth(pts, hulls).any():
                continue
            # 票85:环心地面存在性(outdoor;环悬洞上=「航线在场景之外」的根因。
            # spawn 同点候选已验,此处重查覆盖外包络环心=场景中心的情形)
            if ground_ok is not None and not ground_ok(float(cx), float(cy), z):
                continue
            if env_ctx is not None and _env_contains(env_ctx, pts, z_top=shell_top).any():
                continue
            if profile["clearance_backend"] == "surface":
                if not _envelope_ok(pts, mesh, INDOOR_ENVELOPE_INSET_M).all():
                    continue
                # 全路径凸包零含入(航段/转场也验,票据 24 实锤:hotel 环航段切入凸包 0.39m)
                if _hull_inside_depth(_route_samples(cx, cy, r, z, spawn), hulls).any():
                    continue
            elif use_envelope and not _envelope_ok(pts, mesh, INDOOR_ENVELOPE_INSET_M).all():
                continue
            chosen = (cx, cy, r, z, pts, dmin, ring_kind)
            break
        if chosen:
            break
    if chosen is None:
        raise ValueError(
            f"未找到净空 ≥{min_clear}m 的 8 点环(自适应候选已试尽:"
            + ("封闭体外包络环/" if env_ctx is not None else "")
            + "包络内环/屋顶环/大环绕行),场景过窄不可环飞")
    cx, cy, r, z, ring_pts, d_ring, ring_kind = chosen
    ring_center = np.array([cx, cy])

    probe = _pick_wall_probe(tree, mesh, ring_center, z, ring_pts[0], profile, hulls)

    plan = {
        "frame": "scene_local_enu_zup(x=east,y=north,z=up,地板 z=0,即 Gazebo 世界系)",
        "profile": profile_name,
        "spawn_enu": [round(float(v), 3) for v in spawn],
        "spawn_clearance_m": round(d_spawn, 2),
        "ring_center_enu": [round(float(v), 3) for v in ring_center],
        "ring_radius_m": r,
        "ring_height_m": z,
        "ring_kind": ring_kind,
        "waypoints_enu": [[round(float(a), 3), round(float(b), 3), round(float(c), 3)] for a, b, c in ring_pts],
        "min_ring_clearance_m": round(d_ring, 2),
        "clearance_method": (f"surface-sample({SURFACE_SAMPLE_PITCH_M}m)+hull-inside 硬判"
                             if profile["clearance_backend"] == "surface"
                             else f"vertex-KDTree 近似(阈值 {min_clear}m)"),
        "speed_mps": profile["speed_mps"],
        "wall_probe": probe,
    }
    if env_ctx is not None:
        env_m, env_lo, env_cell = env_ctx
        ys, xs = np.where(env_m)
        plan["shell_envelope_enu"] = [
            round(float(env_lo[0] + xs.min() * env_cell), 2),
            round(float(env_lo[1] + ys.min() * env_cell), 2),
            round(float(env_lo[0] + (xs.max() + 1) * env_cell), 2),
            round(float(env_lo[1] + (ys.max() + 1) * env_cell), 2),
        ]
    if profile_name == "indoor":
        # 落地出生(票据 24 实锤:空中出生自由落体后 boot 位置 ≠ 出生位姿,假原点让全部
        # 航点被解算到地下,电机低推力趴地)——静息面已按凸包集合验证(平坦+朝上+地板带)
        plan["gazebo_spawn_enu"] = [round(float(spawn[0]), 3), round(float(spawn[1]), 3),
                                    round((rest_z or 0.0) + 0.15, 3)]
    return plan


def _rest_surface_on_hulls(hull_mesh: trimesh.Trimesh | None, x: float, y: float, z: float) -> float | None:
    """对凸包集合联合体下探 5 射线十字(±0.25m=x500 机体足迹)求静息面。

    要求:5 射线全命中、高差 ≤0.06m、中心命中面法线朝上(nz≥0.95)。无联合体/不满足返回 None。
    """
    if hull_mesh is None or len(hull_mesh.faces) == 0:
        return None
    offs = ((0.0, 0.0), (0.25, 0.0), (-0.25, 0.0), (0.0, 0.25), (0.0, -0.25),
            (0.35, 0.0), (-0.35, 0.0), (0.0, 0.35), (0.0, -0.35))
    origins = np.array([[x + ox, y + oy, z - 0.05] for ox, oy in offs], dtype=np.float64)
    dirs = np.tile(np.array([[0.0, 0.0, -1.0]], dtype=np.float64), (len(offs), 1))
    loc, ray_idx, tri_idx = hull_mesh.ray.intersects_location(origins, dirs, multiple_hits=True)
    if len(loc) < len(offs):
        return None
    gz, nzs = [], []
    for ri in range(len(offs)):
        sel = (ray_idx == ri) & (loc[:, 2] < z - 0.05)
        if not sel.any():
            return None
        top = int(np.argmax(loc[sel, 2])) if sel.sum() > 1 else 0
        idx = np.flatnonzero(sel)[top]
        gz.append(float(loc[idx, 2]))
        nzs.append(float(hull_mesh.face_normals[tri_idx[idx]][2]))
    # 9 射线(±0.25 机足 + ±0.35 外圈)全部高差 ≤0.1:孤立平台/丘顶会滑落翻覆(office (1,0) 实锤
    # boot_ned 滑 0.53m、roll ±180);中心落面须朝上(nz≥0.95,斜支撑→hotel 倾斜 57° 实锤)
    if max(gz) - min(gz) > 0.1 or nzs[0] < 0.95:
        return None
    return max(gz)


def _pick_wall_probe(tree: cKDTree, mesh: trimesh.Trimesh, center: np.ndarray, z: float,
                     fallback_point: np.ndarray, profile: dict, hulls=None) -> dict | None:
    """碰撞冒烟靶点:环心水平 36 向找撞面,靶点 = 面内侧 +2m(指令穿墙,观察碰停)。

    同时给 approach_enu = 面内退 approach_back 米:飞行先到进场点再撞墙,
    避免从环点直飞靶点时斜穿障碍。surface 后端(室内)射线几何用表面采样点
    (减面平坦区顶点稀疏,顶点射线会漏墙),进场点须净空达标且不在凸包内。
    """
    win_lo, win_hi = profile["probe_window"]
    surface_backend = profile["clearance_backend"] == "surface"
    origin = np.array([center[0], center[1], z])
    geom = tree.data if surface_backend else mesh.vertices  # 射线走廊参考点
    dirs = np.stack([np.cos(np.linspace(0, 2 * math.pi, 36, endpoint=False)),
                     np.sin(np.linspace(0, 2 * math.pi, 36, endpoint=False)),
                     np.zeros(36)], axis=1)
    rel = geom - origin
    best = None
    for u in dirs:
        s = rel @ u  # 沿向投影
        perp = np.linalg.norm(rel - np.outer(s, u), axis=1)
        ahead = (s > 1.0) & (perp < 0.5)  # 射线走廊 1.0m 宽(起点距环心 1m,户外口径不变)
        if not ahead.any():
            continue
        s_min = float(s[ahead].min())
        if win_lo <= s_min <= win_hi:
            if best is None or s_min < best[1]:
                best = (u, s_min)
    if best is None:
        return None
    u, s_min = best
    approach = origin + u * max(s_min - profile["approach_back"], 0.5)

    def _approach_ok(p: np.ndarray) -> bool:
        return (float(vertex_clearance(tree, p[None, :])[0]) >= profile["spawn_clearance"]
                and not _hull_inside_depth(p[None, :], hulls)[0])

    if not _approach_ok(approach):
        # 进场点被占(室内家具):退到环心即认为可用走廊,再不行放弃该靶点
        approach = origin
        if not _approach_ok(approach):
            return None
    target = origin + u * (s_min + 2.0)
    return {
        "approach_enu": [round(float(v), 3) for v in approach],
        "target_enu": [round(float(v), 3) for v in target],
        "hit_distance_m": round(s_min, 2),
        "note": "指令点位于撞面内侧 2m(穿墙指令),用于 CoACD 碰撞冒烟:观察碰停/反弹,非验收门槛",
    }


def apply_ground_base(mesh: trimesh.Trimesh, textured_scene=None) -> np.ndarray | None:
    """票76续(用户对质翻案):坡地重建场景的地面基准修正。

    实锤(南楼,正交剖面 60-ortho-*.png):坡地场景全局 z_min=坡底碎片(缺照片侧的
    树/坡地,场地位斜坡),compute_frame 以它定地板 z=0 后,楼基整体悬空
    (包络内顶点 z p1≈3.97m)——回放草地/航线按 z=0 生成,整栋楼悬浮近一层楼高。
    判定与修正:outdoor 主导封闭体(票77 _shell_envelope)场景,以**高于出生带
    (SPAWN_Z_M)的楼体顶点 z 的 p1** 为墙根基准,整体平移使其落 0;坡底碎片与
    楼基座结构去负(被草地台遮挡)。
    校准实录:首版用「包络内全部顶点 p1」——南楼实测只保证 1% 顶点贴地(包络内
    含稀疏基座/碎片,主体墙根在 p1+2m 处形成大簇,38.7 万顶点从 p1+2.06 起),
    视觉残余 2m 悬空;改楼体主体低分位后墙根贴草。
    边界条件:与楼足印在 >1.5m 高度带投影连通的高碎片会拉低 p1(修正不足);
    南楼实测未触发(碎片低/树冠与楼体投影分离)。返回第二平移向量(已施加到
    mesh;调用方对 textured_scene 施加总 offset);非主导/贴地返回 None 零改动。
    """
    env = _shell_envelope(mesh, SPAWN_Z_M)
    if env is None:
        return None
    env_m, env_lo, env_cell = env
    sel = env_m[np.clip(((mesh.vertices[:, 1] - env_lo[1]) / env_cell).astype(int), 0, env_m.shape[0] - 1),
                np.clip(((mesh.vertices[:, 0] - env_lo[0]) / env_cell).astype(int), 0, env_m.shape[1] - 1)]
    z_env = np.asarray(mesh.vertices)[sel, 2]
    z_body = z_env[z_env > SPAWN_Z_M]
    if len(z_body) < 100:
        return None
    base = float(np.percentile(z_body, 1))
    below_frac = float((z_env < base).sum()) / len(z_env)
    if base < 1.0 or below_frac >= 0.05:
        # 悬空认定:墙根(base)下方只有稀疏基座/碎片(<5%)才平移;下方有实体
        # (≥5%,如自地面连续生长的普通楼)视为已落地,零改动(误移会把地面
        # 抬到楼体中部——office/courtyard 回归实录,2026-09-29)。
        return None
    drop = np.array([0.0, 0.0, -base])
    mesh.apply_translation(drop)
    if textured_scene is not None:
        for g in textured_scene.geometry.values():
            g.apply_translation(drop)
    return drop


def build_scene(workspace: Path, scene_dir: Path, scene_name: str, dataset: str, recon_task: str,
                visual_mesh: Path | None = None) -> dict:
    """全量构建(同步阻塞,runner 侧 asyncio.to_thread 调用)。返回 report dict。

    票44 visual_mesh:纹理网格(带 UV 图集,如 openMVS TextureMesh 产物 glb/obj),
    提供时替代「KDTree 顶点色」作为 visual.glb 来源;几何/碰撞/航线仍以 simplified.ply 为准。
    """
    ws = load_workspace(workspace)
    mesh: trimesh.Trimesh = ws["mesh"]
    offset = compute_frame(mesh)
    mesh.apply_translation(offset)
    # 票76续:坡地场景主导封闭体以楼基为地面(全局 z_min=坡底碎片),二次平移并入总 offset;
    # textured_scene 在下方按总 offset 一次平移,故此处不传
    ground_drop = apply_ground_base(mesh, textured_scene=None)  # textured_scene 尚未加载,先只动 mesh
    if ground_drop is not None:
        offset = offset + ground_drop

    rgba = None
    textured_scene = None
    if visual_mesh is not None:
        textured_scene = trimesh.load(visual_mesh, force="scene", process=False)
        if not textured_scene.geometry:
            raise ValueError(f"visual_mesh 无几何:{visual_mesh}")
        for g in textured_scene.geometry.values():
            g.apply_translation(offset)
    elif ws["fused_xyz"] is not None and ws["fused_rgb"] is not None:
        rgba = colorize(mesh, ws["fused_xyz"], ws["fused_rgb"])

    (scene_dir / "model" / "meshes" / "collision").mkdir(parents=True, exist_ok=True)
    (scene_dir / "worlds").mkdir(parents=True, exist_ok=True)

    if textured_scene is not None:
        textured_scene.export(scene_dir / "visual.glb")  # glTF 多材质纹理嵌入导出
        glb_bytes = (scene_dir / "visual.glb").stat().st_size
        _ = gray_export(mesh, scene_dir / "model" / "meshes" / "visual.obj")
        sizes = {"glb_bytes": glb_bytes, "obj_bytes": _}
    else:
        sizes = export_visual(mesh, scene_dir / "visual.glb", scene_dir / "model" / "meshes" / "visual.obj", rgba)
    n_chunks = transform_chunks(ws["chunks"], scene_dir / "model" / "meshes" / "collision", offset)
    chunk_names = [p.name for p in sorted((scene_dir / "model" / "meshes" / "collision").glob("part_*.obj"))]

    (scene_dir / "model" / "model.sdf").write_text(
        build_model_sdf(scene_name, chunk_names), encoding="utf-8")
    (scene_dir / "model" / "model.config").write_text(
        build_model_config(scene_name, len(mesh.faces), n_chunks, dataset, recon_task), encoding="utf-8")
    (scene_dir / "worlds" / f"{scene_name}.sdf").write_text(
        build_world_sdf(scene_name, scene_name), encoding="utf-8")

    plan = build_flight_plan(mesh, offset)
    plan["scene"] = scene_name
    lo, hi = mesh.bounds
    plan["bbox_local_m"] = {
        "min": [round(float(v), 2) for v in lo],
        "max": [round(float(v), 2) for v in hi],
        "dims": [round(float(a - b), 2) for a, b in zip(hi, lo)],
    }
    (scene_dir / "flight_plan.json").write_text(
        json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")

    lo, hi = mesh.bounds
    meta = {
        "scene": scene_name,
        "dataset": dataset,
        "recon_task": recon_task,
        "source_recon": str(workspace).replace("\\", "/"),
        "frame_offset": [round(float(v), 3) for v in offset],
        "ground_z_m": 0.0,  # 票76续:地面(可站立基准面)的场景 z。compute_frame/apply_ground_base
        # 已保证地面在 z=0——本字段是给前端的显式落地声明:坡地场景 glb 的 bbox min=坡底
        # 碎片(南楼 -3.54),按 min 落地会让楼悬浮;前端读到本字段按 0 落地,缺省(旧场景)
        # 回退 bbox min。
        "mesh_faces": int(len(mesh.faces)),
        "mesh_vertices": int(len(mesh.vertices)),
        "collision_chunks": n_chunks,
        "vertex_colored": rgba is not None,
        "visual_source": "texture" if textured_scene is not None else "vertex_color",
        "bbox_local_m": {"min": [round(float(v), 2) for v in lo], "max": [round(float(v), 2) for v in hi],
                         "dims": [round(float(a - b), 2) for a, b in zip(hi, lo)]},
        "flight": {k: plan[k] for k in ("spawn_enu", "ring_radius_m", "ring_height_m",
                       "min_ring_clearance_m", "ring_kind")},
        "collision_solution": "CoACD 凸包分解(dartsim+FCL),替换 v1 C16 盒基元包络",
    }
    if textured_scene is not None:
        meta["textured_faces"] = int(sum(len(g.faces) for g in textured_scene.geometry.values()))
    (scene_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    return {"meta": meta, "glb_bytes": sizes["glb_bytes"], "plan": plan}


# ================= 票据 24:Replica 直连模式 =================
# 数据源 datasets/replica/<scene>/mesh.ply(非 COLMAP 工作区):顶点自带 RGB+法线,Z-up 地板
# 不在 0(office_0 z∈[-1.17,1.82])→ 复用 compute_frame(xy 居中、地板 z=0)。
# 链路与 build_scene 同款:减面 → CoACD 凸包(全网格,家具=真实障碍)→ OBJ 灰模 visual +
# 凸包 collision model.sdf → dartsim world → indoor 档航线 → meta;替换 v1 C16 盒包络。


def load_replica_mesh(mesh_ply: Path) -> trimesh.Trimesh:
    """Replica mesh.ply 直读(trimesh,顶点色+法线原生保留),校验非空。"""
    if not mesh_ply.is_file():
        raise FileNotFoundError(f"Replica 网格缺失:{mesh_ply}")
    mesh = trimesh.load(mesh_ply, force="mesh", process=False)
    if len(mesh.faces) == 0:
        raise ValueError(f"Replica 网格无面:{mesh_ply}")
    return mesh


def decimate_mesh(mesh: trimesh.Trimesh, target_faces: int) -> tuple[trimesh.Trimesh, bool]:
    """二次误差减面到 target_faces(fast-simplification 后端)。

    trimesh 5.x 减面不迁移视觉属性(源码 todo 明示)→ 顶点色经「原始顶点最近邻」迁移
    (Replica 顶点色空间平滑,预览色近似足够;单测覆盖)。
    返回 (mesh, 是否发生了减面)。Replica 原始面数 59-110 万,CoACD 输入按 courtyard
    实证规模(10 万面 116s)收至 ~15 万。
    """
    if len(mesh.faces) <= target_faces:
        return mesh, False
    dec = mesh.simplify_quadric_decimation(face_count=int(target_faces))
    # fast-simplification 单轮可能停在中间档(hautefort 4M 面 41-mesh 合并源实测
    # 一轮 150k 目标只到 201k,二轮即达标)——迭代到目标或无进展(拓扑下限)。
    while int(len(dec.faces)) > target_faces:
        prev = int(len(dec.faces))
        dec = dec.simplify_quadric_decimation(face_count=int(target_faces))
        if int(len(dec.faces)) >= prev:
            break
    if len(dec.faces) == 0:
        raise ValueError("减面结果为空(目标面数过小?)")
    if mesh.visual.kind == "vertex":
        _, idx = cKDTree(mesh.vertices).query(dec.vertices, k=1, workers=-1)
        rgba = np.asarray(mesh.visual.vertex_colors, dtype=np.uint8)[idx]
        dec.visual = trimesh.visual.ColorVisuals(mesh=dec, vertex_colors=rgba)
    return dec, True


def _rgba_from_vertex_colors(mesh: trimesh.Trimesh) -> np.ndarray | None:
    """trimesh 顶点色 → [N,4] uint8 RGBA(无色返回 None,visual 走灰模)。"""
    vc = mesh.visual.vertex_colors if mesh.visual.kind == "vertex" else None
    return None if vc is None else np.asarray(vc, dtype=np.uint8)


def build_scene_replica(
    mesh_ply: Path,
    scene_dir: Path,
    scene_name: str,
    *,
    decimate_faces: int = REPLICA_DECIMATE_FACES,
    coacd_threshold: float = 0.05,
    progress=None,
    dataset_label: str | None = None,
    source_kind: str = "replica_direct",
    source_blurb: str | None = None,
) -> dict:
    """Replica mesh.ply → 平台场景资产(全量构建,同步阻塞,runner 侧 asyncio.to_thread 调用)。

    progress:可选回调 (stage: str, note: str) -> None,粗粒度步骤上报(线程内不能 await)。
    CoACD 在进程内跑(后端 venv 含 coacd;减面后 ~15 万面,分钟级)。
    票115:build 链对裸网格文件泛化——dataset_label/source_kind/source_blurb 可覆盖
    Replica 专属标注(回流 mesh 走 scene_import 的 mesh 模式),缺省保持原语义。
    """
    dataset = dataset_label or f"replica/{mesh_ply.parent.name}"

    def _step(stage: str, note: str) -> None:
        if progress is not None:
            progress(stage, note)

    _step("load", f"读取 Replica 网格:{mesh_ply.name}")
    mesh = load_replica_mesh(mesh_ply)
    original_faces = int(len(mesh.faces))

    _step("decimate", f"减面 {original_faces} → ≤{decimate_faces} 面")
    mesh, did_decimate = decimate_mesh(mesh, decimate_faces)

    offset = compute_frame(mesh)
    mesh.apply_translation(offset)

    _step("coacd", f"CoACD 凸包分解(全网格,阈值 {coacd_threshold},室内分钟级)")
    from scripts.real2sim_coacd import decompose_to_objs

    coll_dir = scene_dir / "model" / "meshes" / "collision"
    coll_dir.mkdir(parents=True, exist_ok=True)
    coacd_report = decompose_to_objs(mesh, coll_dir, threshold=coacd_threshold)

    # 结构壳碰撞(墙/地/顶几何化保证,票据 24 终版;墙上门洞被凸包封住,如实记录)
    _step("shell", "结构壳凸包(6 面分桶)")
    shell_hulls = build_shell_hulls(mesh)
    for key, h in shell_hulls.items():
        _ = h.vertex_normals
        h.export(coll_dir / f"shell_{key}.obj")
    shell_objs = sorted(coll_dir.glob("shell_*.obj"))

    # 贴面过滤 + 航线可行性自调(hotel 墙顶包络块 hug 0.3-0.5 逐级放宽到航线可飞;
    # 结构壳不参与过滤)。OBJ 停用改名而非删除,SDF/规划/穿模检测用同一存活集+壳。
    plan = None
    levels = []
    for frac_min in HUG_FRAC_LEVELS:
        _step("filter", f"凸包贴面过滤(frac_min={frac_min})")
        filter_report = filter_air_filler_chunks(coll_dir, mesh, frac_min=frac_min)
        levels.append({"frac_min": frac_min, **filter_report})
        hulls = [trimesh.load(p, force="mesh", process=False)
                 for p in sorted([*coll_dir.glob("part_*.obj"), *shell_objs])]
        try:
            plan = build_flight_plan(mesh, offset, profile_name="indoor", hulls=hulls)
            break
        except ValueError:
            plan = None
    coacd_report["air_filler_filter"] = levels[-1]
    coacd_report["air_filler_levels"] = levels
    coacd_report["shell_hulls"] = [p.name for p in shell_objs]
    (coll_dir / "coacd_report.json").write_text(
        json.dumps(coacd_report, ensure_ascii=False, indent=2), encoding="utf-8")
    if plan is None:
        raise ValueError("贴面过滤逐级放宽后仍无可飞航线(场景过堵)")

    rgba = _rgba_from_vertex_colors(mesh)
    _step("export", "导出 visual glb/obj + model.sdf + world + 航线")
    (scene_dir / "worlds").mkdir(parents=True, exist_ok=True)
    sizes = export_visual(mesh, scene_dir / "visual.glb", scene_dir / "model" / "meshes" / "visual.obj", rgba)

    chunk_names = [p.name for p in sorted([*coll_dir.glob("part_*.obj"), *coll_dir.glob("shell_*.obj")])]
    n_chunks = len(chunk_names)
    if n_chunks == 0:
        raise ValueError("CoACD 分解+贴面过滤后无碰撞 chunk,场景构建中止")

    (scene_dir / "model" / "model.sdf").write_text(
        build_model_sdf(scene_name, chunk_names), encoding="utf-8")
    if source_blurb is None:
        blurb = (f"Replica 直连场景（票据 24,替换 v1 C16 盒基元包络）。数据源 {mesh_ply.parent.name}/mesh.ply"
                 f"（顶点色网格,{original_faces} 面 → 减面 {len(mesh.faces)} 面）。")
    else:
        blurb = source_blurb
    (scene_dir / "model" / "model.config").write_text(
        build_model_config(
            scene_name, len(mesh.faces), n_chunks, dataset, "direct", blurb=blurb,
        ), encoding="utf-8")
    (scene_dir / "worlds" / f"{scene_name}.sdf").write_text(
        build_world_sdf(scene_name, scene_name), encoding="utf-8")

    plan["scene"] = scene_name
    lo, hi = mesh.bounds
    plan["bbox_local_m"] = {
        "min": [round(float(v), 2) for v in lo],
        "max": [round(float(v), 2) for v in hi],
        "dims": [round(float(a - b), 2) for a, b in zip(hi, lo)],
    }
    (scene_dir / "flight_plan.json").write_text(
        json.dumps(plan, ensure_ascii=False, indent=2), encoding="utf-8")

    meta = {
        "scene": scene_name,
        "dataset": dataset,
        "recon_task": "direct",
        "source_recon": str(mesh_ply).replace("\\", "/"),
        "source_kind": source_kind,
        "frame_offset": [round(float(v), 3) for v in offset],
        "ground_z_m": 0.0,  # 票76续:地面=场景 z0(Replica 房间地板),前端显式落地声明(同 outdoor)
        "mesh_faces_original": original_faces,
        "mesh_faces": int(len(mesh.faces)),
        "decimated": did_decimate,
        "decimate_faces": decimate_faces,
        "coacd_threshold": coacd_threshold,
        "coacd_timings_s": coacd_report["timings_s"],
        "coacd_parts_raw": coacd_report["parts"],
        "collision_filter": filter_report,
        "mesh_vertices": int(len(mesh.vertices)),
        "collision_chunks": n_chunks,
        "vertex_colored": rgba is not None,
        "bbox_local_m": {"min": [round(float(v), 2) for v in lo], "max": [round(float(v), 2) for v in hi],
                         "dims": [round(float(a - b), 2) for a, b in zip(hi, lo)]},
        "flight": {k: plan[k] for k in ("spawn_enu", "ring_radius_m", "ring_height_m",
                       "min_ring_clearance_m", "ring_kind")},
        "collision_solution": ("CoACD 凸包分解(全网格+贴面过滤剔除 air-filler,家具=真实障碍;dartsim+FCL),"
                               "替换 v1 C16 盒基元包络"),
    }
    (scene_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    return {"meta": meta, "glb_bytes": sizes["glb_bytes"], "plan": plan,
            "coacd_report": coacd_report}


def main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description="重建工作区 → 场景资产(CLI 调试入口)")
    ap.add_argument("--workspace", required=True)
    ap.add_argument("--scene-dir", required=True)
    ap.add_argument("--scene-name", required=True)
    ap.add_argument("--dataset", default="unknown")
    ap.add_argument("--recon-task", default="manual")
    args = ap.parse_args()
    report = build_scene(Path(args.workspace), Path(args.scene_dir), args.scene_name,
                         args.dataset, args.recon_task)
    print(json.dumps(report["meta"], ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
