# M4 平台自持训练包 · 场景 L0 适配层（票 117 刀 1）
# assets/scenes/<name>/ → MuJoCo 世界几何（worldbody 追加段），场景帧 = scene_local_enu_zup
# （z=0 地面，与 flight_plan.json 同帧，坐标直通 MuJoCo 世界系，不换算不旋转）。
# 两种表示（刀 1 决策门实测两案，票面留理由；默认 mode 由决策门结果定）：
#   mesh   —— CoACD 凸包 part_*.obj 逐个 mesh geom：全 3D 碰撞（墙/桌腿/门洞/悬挑都真实）。
#             排除 airfiller_*（meta.collision_filter 已滤的悬空填充件，与无人机碰撞链同口径）。
#   hfield —— 对同一套凸包模型 mj_ray 向下射线采样高度图（2.5D；elevation=data*Z 实证口径，
#             data[0,0]=(x=-x_half,y=-y_half)，行沿 y 升 / 列沿 x 升）。
# MuJoCo 全局 meshdir=robots/<key>/assets（b2.xml 内设定）→ 场景 OBJ 幂等拷入
# robots/<key>/assets/m4p_scene_<scene>/，mesh file 引用相对子路径（绝对 meshdir 会污染机器人自身 mesh）。
# 纯 stdlib+numpy（MJCF 字符串生成 / OBJ 扫描）；mujoco 只在 hfield 采样与探针函数内 import。
# 数据约定：assets/scenes/<scene>/dog_loop.json = {spawn_enu:[x,y,yaw], waypoints_enu:[[x,y],...],
# note}——新场景接入 = 放数据文件，零代码改动（缺失时 auto_spawn/auto_loop 兜底，须人工校验）。
import json
import os
import shutil
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
EXCLUDE_PREFIX = "airfiller_"   # meta.collision_filter.dropped 件（悬空填充），狗与无人机同口径排除
SYNC_MARKER = ".m4p_scene_sync_v1"
HFIELD_BASE = 0.001             # hfield size base 须为正（实证：不参与高程映射，elevation=data*Z）
# hfield 接触预判壳（复盘 B1 诊断）：与地形课程 terrain_hf.HF_MARGIN 同口径——0.2m 网格
# 接触切换不连续，1cm 预判壳让脚在距表面 1cm 内生成接触（t124gp 0.16→0.33m/s 且不摔）。
HFIELD_MARGIN = 0.01
# 地面探针（覆盖率/高度图/auto_spawn）排除件：天花板在头顶，与地面导航正交（室内场景从上向下
# 射线会先命中 shell_ceiling 污染高度图——office_0 实测 z=2.99）。碰撞世界不受此排除影响。
GROUND_RAY_EXCLUDE = ("shell_ceiling",)


def scenes_root() -> Path:
    """repo 根下 assets/scenes（从本包向上找）。"""
    for p in PKG_DIR.parents:
        cand = p / "assets" / "scenes"
        if cand.is_dir():
            return cand
    raise FileNotFoundError("未找到 assets/scenes（场景库缺失？）")


def list_scenes() -> list[str]:
    return sorted(d.name for d in scenes_root().iterdir()
                  if d.is_dir() and (d / "meta.json").is_file())


def load_meta(scene: str) -> dict:
    p = scenes_root() / scene / "meta.json"
    if not p.is_file():
        raise FileNotFoundError(f"场景 {scene!r} 无 meta.json，可选 {list_scenes()}")
    return json.loads(p.read_text(encoding="utf-8"))


def collision_obj_paths(scene: str) -> list[Path]:
    """碰撞凸包 OBJ（part_*.obj + shell_*，排除 airfiller_* 与 *.json 报告）。"""
    cdir = scenes_root() / scene / "model" / "meshes" / "collision"
    if not cdir.is_dir():
        raise FileNotFoundError(f"场景 {scene!r} 无 model/meshes/collision/")
    return sorted(p for p in cdir.glob("*.obj") if not p.name.startswith(EXCLUDE_PREFIX))


def ground_probe_objs(scene: str) -> list[Path]:
    """地面探针用凸包子集（另排 GROUND_RAY_EXCLUDE，如 shell_ceiling）。"""
    return [p for p in collision_obj_paths(scene)
            if not any(p.stem.startswith(x) for x in GROUND_RAY_EXCLUDE)]


# ---- 票 131 续刀 · 地面型凸包剔除（净空环方案①，用户拍板） ----
# 摄影测量壳体的 CoACD 凸包分解会把「地面碎片」独立成块：顶面高出双源 hfield 0.4~0.8m，
# 在入口带与 hfield 重复占位形成净空阻塞（0.5m 探针 34.7% 点被挡）。l0_ground=terrain
# 下 hfield 就是完整地面，这类凸包是坏几何（凸包鼓包）而非结构，剔除判据（handoff 拍板）：
#   min_z ≤ 地面+0.3  且  max_z ≤ 地面+1.2（贴地出生 + 低矮顶面 = 地面碎片）；
# 墙体 min_z 贴地但 max_z 远超 → 保留；悬挑/结构 → 不贴地 → 保留。
# 数据键：dog 配置 "cull_ground_hulls": true 显式启用（缺省 False = 不删任何碰撞件）。

CULL_MIN_MARGIN = 0.3   # 凸包 min_z 相对地面裕量（出生贴地）
CULL_MAX_MARGIN = 1.2   # 凸包 max_z 相对地面裕量（低矮顶面）


def obj_z_range(obj_path: Path) -> tuple[float, float]:
    """OBJ 顶点 z 范围（场景帧 z-up 直通 MuJoCo 世界系；纯 stdlib 行解析）。"""
    z_lo, z_hi = float("inf"), float("-inf")
    with open(obj_path, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("v "):
                z = float(line.split()[3])
                z_lo = min(z_lo, z)
                z_hi = max(z_hi, z)
    if z_lo > z_hi:
        raise ValueError(f"{obj_path.name} 无顶点")
    return z_lo, z_hi


def ground_z_at(gt: dict, x: float, y: float) -> float:
    """ground_terrain.npz 双值查询（最近格；域外 = 0，与兜底 plane 语义一致）。"""
    lo, hi, res = gt["lo"], gt["hi"], gt["res"]
    ix = int(np.clip(round((x - lo[0]) / res), 0, gt["ncol"] - 1))
    iy = int(np.clip(round((y - lo[1]) / res), 0, gt["nrow"] - 1))
    return float(gt["heights"][iy, ix] * gt["z_max"])


def cull_ground_hulls(objs: list[Path], gt: dict,
                      min_margin: float = CULL_MIN_MARGIN,
                      max_margin: float = CULL_MAX_MARGIN) -> tuple[list[Path], list[str]]:
    """剔除「地面型凸包」：返回 (保留列表, 剔除名单)。判据 = 质心 xy 处地面 g，
    min_z ≤ g+min_margin 且 max_z ≤ g+max_margin。"""
    kept, culled = [], []
    for p in objs:
        z_lo, z_hi = obj_z_range(p)
        xs = []
        with open(p, encoding="utf-8", errors="ignore") as f:
            for line in f:
                if line.startswith("v "):
                    t = line.split()
                    xs.append((float(t[1]), float(t[2])))
        cx = float(np.mean([v[0] for v in xs])) if xs else 0.0
        cy = float(np.mean([v[1] for v in xs])) if xs else 0.0
        g = ground_z_at(gt, cx, cy)
        if z_lo <= g + min_margin and z_hi <= g + max_margin:
            culled.append(p.stem)
        else:
            kept.append(p)
    return kept, culled


def load_dog_cfg(scene: str) -> dict | None:
    p = scenes_root() / scene / "dog_loop.json"
    return json.loads(p.read_text(encoding="utf-8")) if p.is_file() else None


def load_dog_obstacle_proxies(scene: str) -> list[dict]:
    """场景低障碍 proxy 资产 → 贴合碰撞箱组（dog_obstacles.json；缺文件 = 空列表）。

    背景（用户实测 2026-12-02）：cull_ground_hulls 在摄影测量场景上把「坐在铺装上的低障碍
    （绿篱/花坛/柱座/栏杆）」与铺装本体合并进同一批 CoACD 凸包一并剔除——块粒度不可拆，
    物理/扫描/规划三层同盲，狗直接穿过。proxy 由地形差分离线推导
    （scripts/dog_obstacle_proxies_build.py），经票 218 obstacles 通道注入：物理碰撞 +
    group1 雷达可见（先验图/局部避障天然捕获）+ 前端 3D 渲染。

    通道语义拆分（2026-12-02 用户拍板 Q1）：每件附 `source="scene"`（世界固有真值），
    与用户巡检注入路障（`source="user"`，票 217 缺省）严格分立——前端按 source 分流渲染，
    场景件不作实体箱呈现（工业惯例：碰撞代理不进主视口），仅贴地足迹 debug 层可开
    （`footprint_rects` 与规划致死区同口径的真实障碍单元矩形）。

    碰撞贴合（2026-12-03 用户拍板 Q4 升级）：单 OBB 包络对真实足迹凸出 0.3~1.45m
    （21/23 件，实勘）——物理/雷达看包络面、规划看 footprint 的口径差是 blocked 类
    问题的另一半根源。每件 proxy 依其 footprint 展开为贴合碰撞箱组
    （footprint_collision_boxes，行游程+贪心合并，箱面=单元 extent 零假墙）：
    物理/雷达/规划/前端四层单源化到 footprint。首箱继承原 label 与 footprint_rects，
    其余箱 label 加「·箱k」后缀（UI 分组语义）。
    """
    from obstacle_proxies import (
        PROXY_FILENAME,
        footprint_collision_boxes,
        footprint_world_rects,
        load_proxy_asset,
    )

    p = scenes_root() / scene / PROXY_FILENAME
    if not p.is_file():
        return []
    doc = load_proxy_asset(p)
    obs = normalize_obstacles(doc["obstacles"])
    grid = doc.get("grid")
    out: list[dict] = []
    for ob, raw in zip(obs, doc["obstacles"]):
        fp = raw.get("footprint") if isinstance(raw, dict) else None
        rects = None
        if grid and isinstance(fp, dict):
            rects = footprint_collision_boxes(fp, grid, float(ob["size"][2]))
        if not rects:
            # v1 资产（无 footprint/grid）→ 单 OBB 包络兜底（既有口径）
            ob["source"] = "scene"
            out.append(ob)
            continue
        for k, bx in enumerate(rects):
            entry = {
                **ob,
                "pos": list(bx["pos"]),
                "size": list(bx["size"]),
                "yaw_deg": 0.0,
                "source": "scene",
                "label": ob["label"] if k == 0 else f'{ob["label"]}·箱{k + 1}',
            }
            if k == 0:
                # 贴地足迹 debug 层渲染源随首箱下发（按 proxy 一份，避免逐箱重复画）
                entry["footprint_rects"] = footprint_world_rects(fp, grid)
            out.append(entry)
    return out


def load_dog_proxy_doc(scene: str) -> dict | None:
    """场景低障碍 proxy 资产原始 doc（含 derive grid 与逐件 footprint；规划 overlay 主口径用）。

    与 load_dog_obstacle_proxies 的差异：后者走 normalize（剥诊断字段，物理/XML 通道用）；
    本函数保留 footprint/grid 原文（v2；v1 资产无 footprint → 调用方退 OBB 兜底口径）。
    """
    from obstacle_proxies import PROXY_FILENAME, load_proxy_asset

    p = scenes_root() / scene / PROXY_FILENAME
    if not p.is_file():
        return None
    return load_proxy_asset(p)


def _scene_proxies_if_enabled(scene: str, cfg: dict | None) -> list[dict]:
    """dog cfg "obstacle_proxies": true 显式启用（缺省 False = 既有行为零变化）。"""
    if not (cfg or {}).get("obstacle_proxies"):
        return []
    proxies = load_dog_obstacle_proxies(scene)
    if proxies:
        print(f"[scene_l0] {scene}: 注入场景固有障碍贴合箱 {len(proxies)} 件"
              "（dog_obstacles.json footprint 展开；零包络假墙）", flush=True)
    return proxies


# 起巡前出生点对场景 proxy 物理箱面的最小净空（= 执行层前瞻带 r_local_replan_inflate 口径）。
# 依据（会话 20261202_224536）：front_plaza 旧预设点距 proxy 10 OBB 面 0.465m < DWA 带 0.56m
# → 开局全原语不可行 → blocked_wait 3.0s 终局；规划层 footprint overlay ±0.30m 出生豁免
# 不覆盖执行层 DWA/前瞻带——该无主地带由本闸门在起巡入口关死。
SPAWN_CLEAR_MIN_M = 0.65


def spawn_proxy_clearance(scene: str, x: float, y: float) -> tuple[float, str] | None:
    """出生点到场景低障碍 proxy OBB 包络面的最小距离与最近件 label。

    dog cfg "obstacle_proxies" 未启用或无资产 = None（其他场景零变化）。
    """
    cfg = load_dog_cfg(scene)
    if not (cfg or {}).get("obstacle_proxies"):
        return None
    proxies = load_dog_obstacle_proxies(scene)
    if not proxies:
        return None
    from obstacle_proxies import min_obb_surface_distance, obb_surface_distance

    x, y = float(x), float(y)
    d = min_obb_surface_distance(proxies, x, y)
    nearest = min(proxies, key=lambda ob: obb_surface_distance(ob, x, y))
    return d, str(nearest.get("label") or "场景障碍")


def load_ground_terrain(scene: str) -> dict:
    """128b 双源地形地面资产（assets/scenes/<scene>/ground_terrain.npz，构建脚本见票面）：
    视觉 min-z 观测主源 + 水密壳底桥接辅源 + 兜底 plane 语义，逐格 src 账面
    （1=观测 2=桥接 0=兜底，「视觉真实/碰撞近似」声明随 npz note 行）。"""
    p = scenes_root() / scene / "ground_terrain.npz"
    if not p.is_file():
        raise FileNotFoundError(
            f"场景 {scene!r} 无 ground_terrain.npz（l0_ground=terrain 需先构建地面资产，见票 128b）")
    z = np.load(p)
    for k in ("res", "lo", "hi", "nrow", "ncol", "z_max", "heights", "src"):
        if k not in z:
            raise ValueError(f"ground_terrain.npz 缺键 {k!r}（非 128b 口径资产？）")
    nrow, ncol = int(z["nrow"]), int(z["ncol"])
    if z["heights"].shape != (nrow, ncol) or z["src"].shape != (nrow, ncol):
        raise ValueError(f"ground_terrain.npz 网格形状与 nrow/ncol 不一致")
    return {"res": float(z["res"]), "lo": np.asarray(z["lo"], dtype=float),
            "hi": np.asarray(z["hi"], dtype=float), "nrow": nrow, "ncol": ncol,
            "z_max": float(z["z_max"]), "heights": z["heights"], "src": z["src"],
            "note": str(z["note"]) if "note" in z else ""}


def scene_bbox(scene: str) -> tuple[np.ndarray, np.ndarray]:
    bbox = load_meta(scene).get("bbox_local_m")
    if not bbox:
        raise ValueError(f"场景 {scene!r} meta 缺 bbox_local_m")
    return np.asarray(bbox["min"], dtype=float), np.asarray(bbox["max"], dtype=float)


def ensure_collision_copy(scene: str, robot_key: str) -> Path:
    """把场景 OBJ 幂等拷入 robots/<key>/assets/m4p_scene_<scene>/（meshdir 子路径引用）。
    同步标记记「文件名:字节数」——同名不同内容的场景（测试合成桩重建、场景数据更新）
    也触发重拷，防陈旧 mesh 被标记短路（t128a fake_scene 单面→闭立方体实锤）。"""
    dst = PKG_DIR / "robots" / robot_key / "assets" / f"m4p_scene_{scene}"
    marker = dst / SYNC_MARKER
    srcs = collision_obj_paths(scene)
    want = [f"{p.name}:{p.stat().st_size}" for p in srcs]
    if marker.is_file():
        listed = [line for line in marker.read_text(encoding="utf-8").splitlines() if line]
        if listed == want:
            return dst
    if dst.exists():
        shutil.rmtree(dst)
    dst.mkdir(parents=True)
    for p in srcs:
        shutil.copy2(p, dst / p.name)
    marker.write_text("\n".join(want) + "\n", encoding="utf-8")
    return dst


def mesh_xml(scene: str, objs: list[Path], ground_plane: bool, rgba="0.55 0.52 0.47 1"):
    """mesh 模式：返回 (asset 段内容, worldbody 段内容)——凸包为静态 geom（worldbody 子节点）。
    group 语义：1 = 地面导航可见（ground_z 射线掩码）、5 = 非地面几何（shell_ceiling 等，
    碰撞照常、地面射线不可见）；两 mode 的地面口径由此统一。"""
    asset = "\n".join(f'    <mesh name="m4p_{scene}_{i}" file="m4p_scene_{scene}/{p.name}"/>'
                      for i, p in enumerate(objs))
    geoms = "\n".join(
        f'    <geom name="m4p_{scene}_{i}" type="mesh" mesh="m4p_{scene}_{i}" '
        f'group="{5 if any(p.stem.startswith(x) for x in GROUND_RAY_EXCLUDE) else 1}" '
        f'contype="1" conaffinity="1" rgba="{rgba}"/>'
        for i, p in enumerate(objs))
    plane = '    <geom name="m4p_ground_plane" group="1" size="0 0 0.05" type="plane" rgba="0.35 0.4 0.45 1"/>\n' \
        if ground_plane else ""
    return asset, plane + geoms


# ---- 票 218（票 217 定案 4）：未建图静态路障统一注入（物理碰撞 + 3D 雷达 static_scene_cache 可见） ----
# 上限语义（2026-12-03 Q4 升级分账）：MAX_OBSTACLES=64 仍专指**用户路障**（票 217
# 注入语义，余量不变）；场景固有障碍按 footprint 展开为贴合箱组（23 件 → 175 箱），
# 单独走 SCENE_BOX_CAP 数量护栏（纯数量护栏，XML/物理成本随数量线性）。
OBSTACLE_TYPES = ("box", "cylinder")
MAX_OBSTACLES = 64
SCENE_BOX_CAP = 256


def normalize_obstacles(obstacles: list[dict] | None) -> list[dict]:
    """校验并规范化未建图静态路障列表。

    统一契约（票 217 定案 4）：
      [{"type": "box"|"cylinder", "pos": [x, y] (或 [x, y, z]),
        "size": [sx, sy, sz] (全宽/全长/全高 m; cylinder 亦兼容 [r, h]),
        "yaw_deg": 0.0, "label": "..."}]
    可选扩展（2026-12-02 通道语义拆分）：`source` ∈ {"scene","user"}（缺省 "user"；
    scene=场景固有障碍 proxy，前端分流渲染）；`footprint_rects`（scene 件贴地足迹
    矩形 [cx,cy,w,h]，仅前端 debug 层消费，缺省不携带）。
    """
    if not obstacles:
        return []
    if not isinstance(obstacles, list):
        raise ValueError("obstacles 须为列表")
    # 上限分账（2026-12-03）：用户路障走 MAX_OBSTACLES（票 217 语义余量不变）；
    # 场景固有障碍贴合箱组走 SCENE_BOX_CAP（数量随 footprint 行游程展开，护栏防失控）。
    n_user = sum(1 for o in obstacles
                 if isinstance(o, dict) and str(o.get("source") or "user") != "scene")
    n_scene = len(obstacles) - n_user
    if n_user > MAX_OBSTACLES:
        raise ValueError(f"用户路障数量上限 {MAX_OBSTACLES}，收到 {n_user}")
    if n_scene > SCENE_BOX_CAP:
        raise ValueError(f"场景固有障碍箱数上限 {SCENE_BOX_CAP}，收到 {n_scene}")
    out: list[dict] = []
    for i, raw in enumerate(obstacles):
        if not isinstance(raw, dict):
            raise ValueError(f"obstacles[{i}] 须为 dict")
        otype = str(raw.get("type", "box")).lower()
        if otype not in OBSTACLE_TYPES:
            raise ValueError(f"obstacles[{i}].type 须为 {OBSTACLE_TYPES}，收到 {otype!r}")
        pos = raw.get("pos")
        if not isinstance(pos, (list, tuple)) or len(pos) < 2:
            raise ValueError(f"obstacles[{i}].pos 须至少含 [x, y]")
        x, y = float(pos[0]), float(pos[1])
        z_explicit = float(pos[2]) if len(pos) >= 3 and pos[2] is not None else None
        size = raw.get("size")
        if not isinstance(size, (list, tuple)):
            raise ValueError(f"obstacles[{i}].size 须为列表")
        if otype == "box":
            if len(size) != 3:
                raise ValueError(f"obstacles[{i}] box.size 须为 [sx, sy, sz]")
            sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
        else:
            if len(size) == 2:
                # 兼容 [radius, height]
                r, sz = float(size[0]), float(size[1])
                sx = sy = 2.0 * r
            elif len(size) == 3:
                sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
            else:
                raise ValueError(f"obstacles[{i}] cylinder.size 须为 [sx, sy, sz] 或 [r, h]")
        if not (0.10 <= sx <= 30.0 and 0.10 <= sy <= 30.0 and 0.10 <= sz <= 10.0):
            raise ValueError(
                f"obstacles[{i}].size 越界（xy∈[0.1,30], z∈[0.1,10]），收到 {[sx, sy, sz]}"
            )
        yaw_deg = float(raw.get("yaw_deg", 0.0))
        # 通道语义（2026-12-02）：scene=场景固有障碍 proxy（世界真值）；user=巡检期注入路障。
        source = str(raw.get("source") or "user").lower()
        if source not in ("scene", "user"):
            raise ValueError(f"obstacles[{i}].source 须为 'scene'|'user'，收到 {source!r}")
        rects_raw = raw.get("footprint_rects")
        rects: list[list[float]] | None = None
        if rects_raw is not None:
            if not isinstance(rects_raw, list) or len(rects_raw) > 256:
                raise ValueError(f"obstacles[{i}].footprint_rects 须为 ≤256 项矩形列表")
            rects = []
            for r in rects_raw:
                if not isinstance(r, (list, tuple)) or len(r) != 4:
                    raise ValueError(f"obstacles[{i}].footprint_rects 项须为 [cx, cy, w, h]")
                rects.append([float(r[0]), float(r[1]), float(r[2]), float(r[3])])
        out.append({
            "type": otype,
            "pos": [x, y] if z_explicit is None else [x, y, z_explicit],
            "size": [sx, sy, sz],
            "yaw_deg": yaw_deg,
            "source": source,
            **({"footprint_rects": rects} if rects is not None else {}),
            "label": str(raw["label"]) if raw.get("label") else f"路障 {i + 1}",
        })
    return out


def obstacles_xml(
    obstacles: list[dict] | None,
    gt: dict | None = None,
    hfield: dict | None = None,
    rgba: str = "0.95 0.40 0.08 1",
    scene_rgba: str = "0.47 0.49 0.42 1",
) -> tuple[str, list[dict]]:
    """生成静态路障 worldbody geom XML 段（group=1 静态世界体：碰撞+雷达全可见）。

    分色（2026-12-02 用户拍板 Q3）：scene 件（场景固有障碍 proxy）用低饱和自然石色
    （MuJoCo 世界无该障碍自身视觉网格——cull 时随铺装剔除——ego 相机看橙箱破坏实景感；
    自然色近似真实花坛/石作）；user 件（巡检注入路障）保持橙色醒目语义。
    返回 (xml_lines, resolved_obstacles)；每项带 ground_z 与 center_z 便于前端 3D 同步渲染。
    """
    norm = normalize_obstacles(obstacles)
    if not norm:
        return "", []
    lines: list[str] = []
    resolved: list[dict] = []
    for i, ob in enumerate(norm):
        x, y = float(ob["pos"][0]), float(ob["pos"][1])
        sx, sy, sz = (float(v) for v in ob["size"])
        z_explicit = float(ob["pos"][2]) if len(ob["pos"]) >= 3 else None
        grounded = True
        if z_explicit is not None:
            gz = z_explicit
        elif gt is not None:
            gz = ground_z_at(gt, x, y)
        elif hfield is not None:
            lo = hfield["bbox_min"]
            hi = hfield["bbox_max"]
            ncol, nrow = int(hfield["ncol"]), int(hfield["nrow"])
            ix = int(np.clip(round((x - lo[0]) / max(hi[0] - lo[0], 1e-6) * (ncol - 1)), 0, ncol - 1))
            iy = int(np.clip(round((y - lo[1]) / max(hi[1] - lo[1], 1e-6) * (nrow - 1)), 0, nrow - 1))
            gz = float(hfield["heights"][iy, ix] * float(hfield["z_max"]))
        else:
            gz = 0.0
            grounded = False
        cz = gz + sz * 0.5
        yaw_rad = float(np.radians(ob["yaw_deg"]))
        qw, qz = float(np.cos(yaw_rad * 0.5)), float(np.sin(yaw_rad * 0.5))
        gname = f"m4p_obs_{i}"
        if ob["type"] == "box":
            sz_str = f"{sx * 0.5:.4f} {sy * 0.5:.4f} {sz * 0.5:.4f}"
        else:
            r = max(sx, sy) * 0.5
            sz_str = f"{r:.4f} {sz * 0.5:.4f}"
        col = scene_rgba if ob.get("source") == "scene" else rgba
        lines.append(
            f'    <geom name="{gname}" type="{ob["type"]}" group="1" '
            f'contype="1" conaffinity="1" '
            f'pos="{x:.4f} {y:.4f} {cz:.4f}" quat="{qw:.6f} 0 0 {qz:.6f}" '
            f'size="{sz_str}" rgba="{col}"/>'
        )
        resolved.append({
            **ob,
            "geom_name": gname,
            "ground_z": round(gz, 4),
            "center_z": round(cz, 4),
            "grounded": grounded,
        })
    return "\n".join(lines), resolved


def hfield_xml(scene: str, x_half: float, y_half: float, z_max: float, nrow: int, ncol: int,
               center=(0.0, 0.0)):
    """hfield 模式：返回 (asset 段内容, worldbody 段内容)——数据由 env_scene 装载后填充。

    **pos 必须写网格 bbox 中心**：MuJoCo hfield 以 geom pos 为网格中心，数据 [0,0] 对应
    pos+(-x_half,-y_half)。不设 pos（旧行为）时物理地面覆盖 [-half,half]，与 npz 的
    bbox 错位——kannonzaki 偏 (6.38,-4.10)≈7.6m、hautefort 偏 0.87m；视觉/可走性栅格/
    航点全是 bbox 坐标，物理却是偏移后的另一块地面。terrain_hf.py 已修同款 bug。"""
    cx, cy = float(center[0]), float(center[1])
    asset = (f'    <hfield name="m4p_hf_{scene}" nrow="{nrow}" ncol="{ncol}"\n'
             f'            size="{x_half:.3f} {y_half:.3f} {z_max:.3f} {HFIELD_BASE}"/>')
    world = (f'    <geom name="m4p_hf_{scene}" type="hfield" hfield="m4p_hf_{scene}" group="1"\n'
             f'          pos="{cx:.6f} {cy:.6f} 0" margin="{HFIELD_MARGIN:.3f}" '
             f'contype="1" conaffinity="1" rgba="0.55 0.52 0.47 1"/>')
    return asset, world


# ---- 场景装配（返回 env_scene 所需全部信息） ----

def ray_ground(model, data, x: float, y: float, z_from: float, geomgroup=None,
               walk_thresh: float = 0.3):
    """地面口径（两模式统一）：顶面命中 z<=walk_thresh 视为可站立地面；更高命中视作悬空薄物
    （线缆/薄板）向下再探一层——其下仍有可站立面则取下层（狗从下方走过），否则取顶面
    （厚实体：桌/建筑体块 = 障碍，顶面即障碍高程）。返回命中 z 或 None。
    票 132：首中为 hfield 地形时直接取顶面（hfield 是连续地形不是悬空薄物）——薄物二次
    探底从 hfield 内部起射会穿到 hfield 自身底面 z=0（0≤walk_thresh 误判「板下可走层」），
    抬升地形整列被读成 0（kannonzaki 混合世界 ground_z/出生高度伪影根源）。mesh/plane
    世界无 hfield geom，行为逐位不变。"""
    import mujoco

    z1, gid1 = ray_down(model, data, x, y, z_from, geomgroup=geomgroup, want_gid=True)
    if z1 is None or z1 <= walk_thresh:
        return z1
    if gid1 >= 0 and model.geom_type[gid1] == mujoco.mjtGeom.mjGEOM_HFIELD:
        return z1
    z2 = ray_down(model, data, x, y, z1 - 0.01, geomgroup=geomgroup)
    if z2 is not None and z2 <= walk_thresh:
        return z2
    return z1


def build_scene(scene: str, mode: str = "mesh", robot_key: str = "b2",
                ground_ray_z: float | None = None, extend_margin: float = 3.0,
                cfg: dict | None = None, obstacles: list[dict] | None = None) -> dict:
    """装配场景（不改 mujoco 状态）：返回 worldbody/asset 追加段 + 元信息 dict。
    ground_plane 兜底判定 = 凸包对地面网格采样覆盖率（hfield 模式也要拷 OBJ 作为射线源）。
    bbox 按 dog_loop.json 的 spawn/航点扩 extend_margin（kannonzaki 出生坪在碰撞 bbox 之外——
    hfield 网格必须覆盖狗活动区，否则狗出生在场外坠地）。
    cfg 覆盖（票 128b）：备用狗配置（env dog_cfg 同源）——bbox 扩展/l0_ground/ground_plane
    以覆盖配置为准，与 env 读到的 spawn/航点一致。"""
    objs = collision_obj_paths(scene)
    if not objs:
        raise ValueError(f"场景 {scene!r} collision 目录无可用凸包 OBJ")
    copy_dir = ensure_collision_copy(scene, robot_key)

    lo, hi = scene_bbox(scene)
    if cfg is None:
        cfg = load_dog_cfg(scene)
    # 场景低障碍 proxy 注入（排在用户路障之前；proxy 与用户路障共用 32→64 数量护栏）
    proxies = _scene_proxies_if_enabled(scene, cfg)
    if proxies:
        obstacles = [*proxies, *(obstacles or [])]
    if cfg:
        pts = [cfg.get("spawn_enu", [])[:2]] + [p[:2] for p in cfg.get("waypoints_enu", [])]
        pts = [p for p in pts if len(p) == 2]
        if pts:
            arr = np.asarray(pts)
            lo = np.array([min(lo[0], arr[:, 0].min() - extend_margin),
                           min(lo[1], arr[:, 1].min() - extend_margin), lo[2]])
            hi = np.array([max(hi[0], arr[:, 0].max() + extend_margin),
                           max(hi[1], arr[:, 1].max() + extend_margin), hi[2]])
    extent = float(np.linalg.norm(hi - lo)) / 2 or 3.0
    center = " ".join(f"{v:.3f}" for v in (lo + hi) / 2)

    if mode == "mesh":
        # ground_plane 兜底默认按覆盖率自动判定;kannonzaki 型场景(plane 上街面抬高,
        # 如 hautefort 街面 z≈0.43 而兜底 plane z=0)会在 ray_ground 双层探针下把
        # 地面读成 plane 层 → 狗嵌进街面出生。dog_loop.json "ground_plane": false
        # 显式关兜底(狗走真实街面网格),数据键缺省保持旧行为。
        l0_ground = str((cfg or {}).get("l0_ground", "plane"))
        if isinstance(cfg, dict) and "ground_plane" in cfg:
            ground_plane = bool(cfg["ground_plane"])
            print(f"[scene_l0] {scene}: ground_plane 兜底={ground_plane}(dog_loop 显式指定)",
                  flush=True)
        elif l0_ground == "terrain":
            # 票 135:terrain 混合世界地面=地形 hfield,兜底恒 False——跳过 mujoco
            # 覆盖率探针(闸门 FAIL 路径不触达 mujoco 的设计约束,票 133 刀 1b)。
            ground_plane = False
        else:
            ground_plane = _ground_coverage_low(scene, copy_dir, ground_ray_z)
        # 票 128b:dog_loop.json "l0_ground": "terrain" → 混合世界 = 凸包结构 + 双源
        # 地形 hfield(替代兜底 plane,125 刀 1 设计在 128 落地)。缺省 "plane" = 既有
        # 路径逐位零变化。hfield 网格为预构建资产(非凸包射线采样,与 hfield 模式区别:
        # 结构仍以 mesh geom 全 3D 在场)。
        if l0_ground == "terrain":
            gt = load_ground_terrain(scene)
            gt_lo, gt_hi = gt["lo"], gt["hi"]
            if (lo[0] < gt_lo[0] - 1e-6 or lo[1] < gt_lo[1] - 1e-6
                    or hi[0] > gt_hi[0] + 1e-6 or hi[1] > gt_hi[1] + 1e-6):
                raise ValueError(
                    f"场景 {scene!r} 活动域超出 ground_terrain.npz 覆盖"
                    f"(需 [{gt_lo[0]:.1f},{gt_lo[1]:.1f}]~[{gt_hi[0]:.1f},{gt_hi[1]:.1f}])"
                    "——重建地面资产后再启用 terrain")
            # 票 131 续刀：地面型凸包剔除（净空环方案①，dog 配置显式拍板启用）；
            # 拷贝目录不动（ensure_collision_copy 仍全量），只过滤 mesh geom 引用
            culled_names: list[str] = []
            if bool((cfg or {}).get("cull_ground_hulls", False)):
                objs, culled_names = cull_ground_hulls(objs, gt)
                print(f"[scene_l0] {scene}: cull_ground_hulls 剔除 {len(culled_names)}/"
                      f"{len(objs) + len(culled_names)} 件地面型凸包: "
                      f"{', '.join(culled_names[:12])}"
                      + ("…" if len(culled_names) > 12 else ""), flush=True)
            x_half, y_half = (gt_hi[0] - gt_lo[0]) / 2, (gt_hi[1] - gt_lo[1]) / 2
            gt_center = ((gt_lo + gt_hi) / 2)[:2].tolist()
            asset_hf, world_hf = hfield_xml(scene, x_half, y_half, gt["z_max"],
                                            gt["nrow"], gt["ncol"], center=gt_center)
            asset_m, world_m = mesh_xml(scene, objs, False)
            obs_xml, obs_res = obstacles_xml(obstacles, gt=gt)
            extra_world = world_hf + "\n" + world_m + ("\n" + obs_xml if obs_xml else "")
            print(f"[scene_l0] {scene}: l0_ground=terrain 混合世界 "
                  f"(hfield {gt['nrow']}x{gt['ncol']}@{gt['res']}m z_max={gt['z_max']:.2f} "
                  f"+ {len(objs)} 凸包结构"
                  + (f" + {len(obs_res)} 路障" if obs_res else "") + ")", flush=True)
            return {"scene": scene, "mode": mode, "extra": extra_world,
                    "asset_extra": asset_hf + "\n" + asset_m, "objs": objs,
                    "bbox_min": lo.tolist(), "bbox_max": hi.tolist(),
                    "statistic_center": center, "statistic_extent": round(extent, 3),
                    "ground_plane": False, "l0_ground": "terrain",
                    "culled_ground_hulls": culled_names,
                    "obstacle_proxies": len(proxies),
                    "hfield": {"nrow": gt["nrow"], "ncol": gt["ncol"], "z_max": gt["z_max"],
                               "x_half": x_half, "y_half": y_half, "heights": gt["heights"],
                               "bbox_min": gt_lo.tolist(), "bbox_max": gt_hi.tolist(),
                               "center": gt_center},
                    "obstacles": obs_res,
                    "n_geoms": len(objs) + 1 + len(obs_res)}
        asset, world = mesh_xml(scene, objs, ground_plane)
        obs_xml, obs_res = obstacles_xml(obstacles)
        if obs_xml:
            world = world + "\n" + obs_xml
        return {"scene": scene, "mode": mode, "extra": world, "asset_extra": asset, "objs": objs,
                "bbox_min": lo.tolist(), "bbox_max": hi.tolist(),
                "statistic_center": center, "statistic_extent": round(extent, 3),
                "ground_plane": bool(ground_plane), "obstacles": obs_res,
                "obstacle_proxies": len(proxies),
                "n_geoms": len(objs) + int(ground_plane) + len(obs_res)}

    if mode == "hfield":
        res = float((cfg or {}).get("hfield_res", 0.05))
        nrow, ncol, heights, z_max = sample_heightfield(scene, copy_dir, ground_ray_z, res=res,
                                                        bbox=(lo, hi))
        x_half, y_half = (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2
        hf_center = ((lo + hi) / 2)[:2].tolist()
        asset, world = hfield_xml(scene, x_half, y_half, z_max, nrow, ncol, center=hf_center)
        hf_info = {"nrow": nrow, "ncol": ncol, "z_max": z_max,
                   "x_half": x_half, "y_half": y_half, "heights": heights,
                   "bbox_min": lo.tolist(), "bbox_max": hi.tolist(),
                   "center": hf_center}
        obs_xml, obs_res = obstacles_xml(obstacles, hfield=hf_info)
        if obs_xml:
            world = world + "\n" + obs_xml
        return {"scene": scene, "mode": mode, "extra": world, "asset_extra": asset, "objs": objs,
                "bbox_min": lo.tolist(), "bbox_max": hi.tolist(),
                "statistic_center": center, "statistic_extent": round(extent, 3),
                "ground_plane": False, "obstacles": obs_res, "n_geoms": 1 + len(obs_res),
                "obstacle_proxies": len(proxies),
                "hfield": hf_info}

    raise ValueError(f"未知场景表示 mode={mode!r}（可选 mesh/hfield）")


def _ground_coverage_low(scene: str, copy_dir: Path, ray_z: float | None = None,
                         bbox: tuple | None = None, step: float = 1.0) -> bool:
    """凸包地面覆盖率 < 95% → 需要 plane 兜底（大场景 photogrammetry 地面可能缺片）。
    探针用 ground_probe_objs（排天花板——室内从上向下射线会先命中天花板）。"""
    model, data = _load_probe_model(scene, ground_probe_objs(scene), copy_dir)
    lo, hi = bbox if bbox is not None else scene_bbox(scene)
    z_from = float(ray_z if ray_z is not None else hi[2] + 1.0)
    xs = np.arange(lo[0] + step / 2, hi[0], step)
    ys = np.arange(lo[1] + step / 2, hi[1], step)
    hits = total = 0
    zs = []
    for x in xs:
        for y in ys:
            total += 1
            z = ray_ground(model, data, float(x), float(y), z_from)
            if z is not None:
                hits += 1
                zs.append(z)
    cover = hits / max(total, 1)
    ground = float(np.median(zs)) if zs else 0.0
    print(f"[scene_l0] {scene}: 地面覆盖率 {cover:.1%}（中位命中 z={ground:.3f}）"
          f" → plane 兜底={'开' if cover < 0.95 else '关'}", flush=True)
    return cover < 0.95


def _load_probe_model(scene: str, objs: list[Path], copy_dir: Path):
    """装载临时探针模型（mesh 模式同款 MJCF，仅供射线采样/决策门测量）。
    探针 XML 放 robots/<key>/assets/ 下，meshdir="." 与 mesh 子路径对齐；装载后即删。"""
    import mujoco

    asset, world = mesh_xml(scene, objs, False)
    xml = f"""<mujoco model="m4p_probe">
  <compiler angle="radian" meshdir="." autolimits="true"/>
  <asset>
{asset}
  </asset>
  <worldbody>
{world}
  </worldbody>
</mujoco>"""
    p = copy_dir.parent / f"m4p_probe_tmp_{os.getpid()}.xml"  # PID 隔离:并行评测共用固定名互踩(126 刀 2 实测)
    p.write_text(xml, encoding="utf-8")
    try:
        model = mujoco.MjModel.from_xml_path(str(p))
    finally:
        p.unlink(missing_ok=True)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def ray_down(model, data, x: float, y: float, z_from: float, geomgroup=None,
             want_gid: bool = False):
    """竖直向下射线（flg_static=1 含静态 geom），返回命中 z 或 None。
    geomgroup=None = 全部可见；env 内探针传 group 掩码避免打到狗自身（场景 geom=group1）。
    want_gid=True 时返回 (z, geom_id)（无命中=(-1,-1)；票 132 ray_ground 需要命中类型）。"""
    import mujoco

    pnt = np.array([x, y, z_from])
    vec = np.array([0.0, 0.0, -1.0])
    gid = np.array([-1], dtype=np.int32)
    dist = mujoco.mj_ray(model, data, pnt, vec, geomgroup, True, -1, gid)
    z = None if dist < 0 else z_from - dist
    return (z, int(gid[0]) if dist >= 0 else -1) if want_gid else z


def sample_heightfield(scene: str, copy_dir: Path, ray_z: float | None = None,
                       res: float = 0.05, bbox: tuple | None = None):
    """对凸包模型逐格向下射线 → 高度网格（hfield 数据口径：data = z/z_max，row0=-y/col0=-x）。
    网格节点与 MuJoCo hfield 节点对齐（linspace 含 bbox 边界）；结果按 res+范围缓存 npz。
    探针排除天花板（室内高度图须是地面/家具面，不是屋顶）；射线起点默认 bbox 顶+1m
    （低于结构顶会把高处楼顶漏成可走空洞）；地面口径走 ray_ground（薄悬空物穿透）；
    无命中格 = 地面 0（与 plane 兜底同语义，凸包不含地面的场景——如 kannonzaki——
    高度图才是可行走地面）。"""
    lo0, hi0 = bbox if bbox is not None else scene_bbox(scene)
    cache = copy_dir / f"hfield_cache_{res:g}_{lo0[0]:.1f}_{lo0[1]:.1f}_{hi0[0]:.1f}_{hi0[1]:.1f}.npz"
    if cache.is_file():
        z = np.load(cache)
        return int(z["nrow"]), int(z["ncol"]), z["heights"], float(z["z_max"])

    model, data = _load_probe_model(scene, ground_probe_objs(scene), copy_dir)
    lo, hi = np.asarray(lo0), np.asarray(hi0)
    z_from = float(ray_z if ray_z is not None else hi[2] + 1.0)
    ncol = max(int(round((hi[0] - lo[0]) / res)) + 1, 2)
    nrow = max(int(round((hi[1] - lo[1]) / res)) + 1, 2)
    xs = np.linspace(lo[0], hi[0], ncol)
    ys = np.linspace(lo[1], hi[1], nrow)
    grid = np.zeros((nrow, ncol))
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            z_hit = ray_ground(model, data, float(x), float(y), z_from)
            if z_hit is not None:
                grid[iy, ix] = z_hit
    z_max = float(max(grid.max(), 0.5))
    heights = np.clip(grid / z_max, 0.0, 1.0)
    print(f"[scene_l0] {scene}: hfield {nrow}x{ncol}@{res}m z_max={z_max:.2f} ray_from={z_from:.1f}",
          flush=True)
    np.savez_compressed(cache, nrow=nrow, ncol=ncol, heights=heights.astype(np.float32),
                        z_max=z_max)
    return nrow, ncol, heights.astype(np.float32), z_max


# ---- 兜底 spawn / 环线（无 dog_loop.json 时；须人工校验后固化为数据文件） ----

def auto_spawn(scene: str, info: dict, ray_z: float | None = None) -> list[float]:
    """取 bbox 中心附近首个可站立点：地面命中 z<=0.5（ground_plane 时无命中=plane 地面 z=0）
    且 0.3m 高度四周 0.5m 内无侧碰。兜底用途——正式 spawn/环线用 dog_loop.json 固化。
    射线起点默认 bbox 顶+1m（与 sample_heightfield 同口径）。"""
    import mujoco

    objs = ground_probe_objs(scene)
    copy_dir = ensure_collision_copy(scene, "b2")
    model, data = _load_probe_model(scene, objs, copy_dir)
    lo, hi = np.asarray(info["bbox_min"]), np.asarray(info["bbox_max"])
    z_from = float(ray_z if ray_z is not None else hi[2] + 1.0)
    ground_plane = bool(info.get("ground_plane"))
    step = 0.5
    xs = np.arange(lo[0] + step, hi[0] - step, step)
    ys = np.arange(lo[1] + step, hi[1] - step, step)
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    cand = sorted(((x, y) for x in xs for y in ys), key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)
    gid = np.array([-1], dtype=np.int32)
    grp = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    for x, y in cand:
        z = ray_ground(model, data, float(x), float(y), z_from)
        if z is None:
            if not ground_plane:
                continue
            z = 0.0
        elif z > 0.5:
            continue
        blocked = False
        for ang in np.linspace(0, 2 * np.pi, 8, endpoint=False):
            vec = np.array([np.cos(ang), np.sin(ang), 0.0])
            pnt = np.array([x, y, z + 0.3])
            dist = mujoco.mj_ray(model, data, pnt, vec, grp, True, -1, gid)
            if 0 <= dist < 0.5:
                blocked = True
                break
        if not blocked:
            return [float(x), float(y), 0.0]
    raise ValueError(f"场景 {scene!r} 自动 spawn 失败：无可站立净空点，请补 dog_loop.json")


def auto_loop(scene: str, info: dict, spawn_xy: list[float], radius: float = 1.5,
              n: int = 8) -> list[list[float]]:
    """spawn 环绕圆（ Indoor 小场景默认半径 1.5m；大场景请用 dog_loop.json 指定真实环线）。"""
    lo, hi = np.asarray(info["bbox_min"]), np.asarray(info["bbox_max"])
    r = min(radius, (hi[0] - lo[0]) / 2 - 0.3, (hi[1] - lo[1]) / 2 - 0.3)
    r = max(r, 0.5)
    return [[round(spawn_xy[0] + r * np.cos(2 * np.pi * k / n), 3),
             round(spawn_xy[1] + r * np.sin(2 * np.pi * k / n), 3)] for k in range(n)]
