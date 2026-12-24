#!/usr/bin/env python3
"""票43 平台版：场景重建网格 → M2b Plan B 合成障碍点云（v1 make_obstacle_cloud.py 思路泛化）

v1 走廊版合成的是硬编码杆塔/导线解析几何；本版云源=**物理同源**（日期制 2026-10-04，
t62 kannonzaki 实飞两轮实勘）——model.sdf 的 collision uri 清单（CoACD 凸包，与 gz
dartsim 物理同一文件集；airfiller_* 洞腔空气件票91 刀2 已停用不入物理=隧道廊道放行）。
此前云源=visual.obj 表面采样：视觉网格是摄影测量表面（kannonzaki 仅 1887m²，山体
大片未重建），表面采样云的「山体内部」无表面点=自由——FSM 弦钳制反死锁解锁后 A*
规划出 1m 高穿山幻影走廊，机体 11m/s 撞山（run_003210 ulg 实勘：估计 z 潜地 11m、
16.7m/s 后 invalid setpoints blind land）。凸包是闭合体：表面采样+grid 膨胀封死
内部，规划器自由空间≈物理自由空间。无 collision/ 的旧场景回退 visual.obj（v1 口径）。

平移 −spawn 到 planner 帧（原点=上电位置，与 m2b_make_route_params.py 的 M2B_SPAWN
同一变量同一直径）。grid_map 的 grid_map/cloud 独立点云订阅按 planner 系直接融合
（v1 冒烟实测，持久占用）。

采样密度 ≈0.25m（与 grid_map 分辨率匹配），点数钳 [5k, 280k]。固定随机种子可复现。
票99 壳层云：表面点云每个点只标一个 0.25m 格——薄地面在规划器世界模型里是「波点画」，
其下方=自由（run_1004-2115 实勘：spawn→WP0 走廊最近云点 5m=全盲，规划路径磨进草坪
地面凸包 |ω|312°/s 翻坠）。本版按面法线把采样点**加厚成壳**：朝上面（地面类，nz>0.5）
向下补 0.25/0.5m 两层、朝下面（顶盖类）向上补两层——地面下方/顶面上方同占，
「钻地面下方」幻觉消失；竖直墙不变。总预算不变，主采样点按朝向占比让额。

用法: python3 m2b_scene_cloud.py <visual.obj> <out.csv> <spawn_x,spawn_y,spawn_z>
产出: <out.csv>（x,y,z 表头 + planner 系点）
"""
import re
import sys
from pathlib import Path

import numpy as np

STEP_M = 0.25
MIN_PTS = 5_000
MAX_PTS = 280_000
SEED = 20260915


def load_obj_mesh(path):
    """读 OBJ 的 v/f 行（ASCII，8-12MB 秒级）；f 取首列顶点索引（1-based）。"""
    verts, faces = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for ln in f:
            if ln.startswith("v "):
                p = ln.split()
                verts.append((float(p[1]), float(p[2]), float(p[3])))
            elif ln.startswith("f "):
                p = ln.split()
                idx = [int(t.split("/")[0]) for t in p[1:]]
                # 扇形分解（>3 顶点多边形 → 三角扇），OBJ 面 99% 为三角
                for k in range(1, len(idx) - 1):
                    faces.append((idx[0], idx[k], idx[k + 1]))
    if not verts or not faces:
        raise SystemExit(f"OBJ 无顶点或面: {path} (v={len(verts)} f={len(faces)})")
    v = np.asarray(verts, dtype=np.float64)
    # 负索引（相对引用）极少见，统一转正
    f = np.asarray(faces, dtype=np.int64)
    f = np.where(f < 0, f + len(v), f - 1)
    return v, f


def sample_surface(v, f, n_target, rng):
    """三角形面积加权采样 + 薄面加厚（票99 壳层云，向量化解包重心坐标与 trimesh.sample 同法）。

    朝上面（地面类 nz>0.5）向下补 0.25/0.5m、朝下面（顶盖类）向上补 0.25/0.5m；
    总量钳 MAX_PTS，主采样按朝向面积占比让额（n_main=MAX/(1+2·f_ud)）。"""
    tri = v[f]  # (n,3,3)
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    area = 0.5 * np.linalg.norm(cross, axis=1)
    total = float(area.sum())
    if total <= 0:
        raise SystemExit("OBJ 表面积非正，无法采样")
    slope = np.abs(cross[:, 2]) / (2.0 * area + 1e-12)          # |nz|
    f_ud = float(area[(slope > 0.5)].sum() / total)              # 朝上+朝下面积占比
    budget = int(min(MAX_PTS, max(MIN_PTS, n_target)))
    n = int(min(budget, max(MIN_PTS, budget / (1.0 + 2.0 * f_ud))))
    pick = rng.choice(len(f), size=n, p=area / total)
    t = tri[pick]
    u = rng.random(n)
    w = rng.random(n)
    flip = u + w > 1.0
    u[flip], w[flip] = 1.0 - u[flip], 1.0 - w[flip]
    pts = t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + w[:, None] * (t[:, 2] - t[:, 0])
    nz = np.sign(cross[pick, 2]) * slope[pick]
    up = nz > 0.5
    dn = nz < -0.5
    extras = [pts[up] - [0.0, 0.0, 0.25], pts[up] - [0.0, 0.0, 0.50],
              pts[dn] + [0.0, 0.0, 0.25], pts[dn] + [0.0, 0.0, 0.50]]
    out = np.vstack([pts] + extras)
    if len(out) > budget:  # 朝向占比的采样噪声可使总量微超,硬钳回预算
        out = out[rng.choice(len(out), size=budget, replace=False)]
    return out


def sdf_collision_objs(visual_obj_path: str) -> list[str]:
    """visual.obj → 同 model 目录下 model.sdf 声明的碰撞 OBJ 绝对路径清单（物理同源）。

    SDF 的 <uri>meshes/collision/part_*.obj</uri> 相对 model 目录；缺 SDF/collision
    目录或清单为空（旧场景）→ 空列表，调用方回退 visual.obj。"""
    model_dir = Path(visual_obj_path).resolve().parent.parent  # <model>/meshes/visual.obj
    sdf = model_dir / "model.sdf"
    if not sdf.is_file():
        return []
    try:
        uris = re.findall(r"<uri>([^<]*collision/[^<]*)</uri>", sdf.read_text(encoding="utf-8", errors="replace"))
    except OSError:
        return []
    out = []
    for u in uris:
        p = model_dir / u.strip()
        if p.is_file():
            out.append(str(p))
    return out


def validate_waypoints(out_path: str, route_path: str, spawn: np.ndarray) -> None:
    """日期制（2026-10-04，t62 kannonzaki 实飞三轮实勘）航点可飞性预检（缺省跳过）。
    hull 云把规划图变成物理真值后，hand-drawn 航线的嵌壁航点不再被幻影自由空间
    掩护：FSM 对嵌壁航点的占位投影/弦钳制会把局部目标甩回机体附近 → Close-to-goal
    恒拒悬停 → 2 分钟停滞收任务（run_005857）。这里在起飞前按**与 grid_map 同一
    膨胀语义**（xy ±2 格 / z ±1 格 @0.25m）量每个 WP 到最近自由格的距离，超过
    odom 到达门 2m=真不可达 → exit 4 快速失败，报 wp 序号/世界坐标/最近可飞距离，
    用户在编辑器移点后重发（2 分钟预检失败 << 2 分钟飞行后失败，且原因可操作）。
    ≤2m 的嵌壁航点放行：FSM 到达门（odom 2m）+ 最近自由格投影可闭环（2026-10-04
    FSM 补丁）。PHOTO 行不进 FSM 航点，不检。"""
    from collections import deque

    wps = []
    with open(route_path, encoding="utf-8") as f:
        for ln in f:
            m = re.match(r"WP\s+(\S+)\s+(\S+)\s+(\S+)", ln.strip())
            if m:
                wps.append((float(m.group(1)), float(m.group(2)), float(m.group(3))))
    if not wps:
        return
    res = 0.25
    pts = np.loadtxt(out_path, delimiter=",", skiprows=1).reshape(-1, 3)
    occ = {(int(p[0] // res), int(p[1] // res), int(p[2] // res)) for p in pts}
    marked = set()
    for ix, iy, iz in occ:
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                for dz in range(-1, 2):
                    marked.add((ix + dx, iy + dy, iz + dz))
    gate = 2.0
    bad = []
    for i, (x, y, z) in enumerate(wps):
        lx, ly, lz = x - spawn[0], y - spawn[1], z - spawn[2]
        c = (int(lx // res), int(ly // res), int(lz // res))
        seen = {c}
        q = deque([(c, 0.0)])
        dist = None
        while q:
            cc, d = q.popleft()
            if cc not in marked:
                dist = d
                break
            if d > gate:
                continue
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        n = (cc[0] + dx, cc[1] + dy, cc[2] + dz)
                        if n not in seen:
                            seen.add(n)
                            q.append((n, d + res))
        if dist is None or dist > gate:
            bad.append((i, x, y, z, dist))
    if bad:
        lines = "; ".join(
            f"wp{b[0]} 世界({b[1]:.1f},{b[2]:.1f},{b[3]:.1f})"
            + (f" 距可飞空间 {b[4]:.2f}m" if b[4] is not None else " 2m 内无可飞空间")
            for b in bad
        )
        raise SystemExit(
            f"[wp-check] {len(bad)}/{len(wps)} 个航点嵌在场景实体内（膨胀后 2m 到达门内不可达）：{lines}"
            f" —— 请在航线编辑器把上述航点移出地形/结构体后再发实飞（票97 场景作业域口径）"
        )


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(1)
    obj_path, out_path, spawn_raw = sys.argv[1], sys.argv[2], sys.argv[3]
    try:
        spawn = np.asarray([float(x) for x in spawn_raw.split(",")], dtype=np.float64)
    except ValueError:
        raise SystemExit(f'spawn 须为 "x,y,z"，收到 {spawn_raw!r}')
    if spawn.shape != (3,):
        raise SystemExit(f'spawn 须为 "x,y,z"，收到 {spawn_raw!r}')

    sources = sdf_collision_objs(obj_path)
    if sources:
        # 多凸包合并成一张网格再统一面积加权采样（全局密度一致，钳帽作用于总量）
        vs, fs = [], []
        off = 0
        for p in sources:
            v, f = load_obj_mesh(p)
            fs.append(f + off)
            vs.append(v)
            off += len(v)
        v = np.vstack(vs)
        f = np.vstack(fs)
        src_label = f"collision hulls ×{len(sources)} (sdf 物理同源)"
    else:
        v, f = load_obj_mesh(obj_path)
        src_label = "visual.obj（无 collision 声明，回退 v1 口径）"
    tri = v[f]
    cross = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    total_area = float(0.5 * np.linalg.norm(cross, axis=1).sum())
    n_target = int(round(total_area / STEP_M**2))
    pts = sample_surface(v, f, n_target, np.random.default_rng(SEED))
    pts = pts - spawn[None, :]  # 世界系 → planner 帧（原点=上电位置）
    # 票56:剔除地图地板以下点（ spawn 后 z<0.3 的盒底面等,25k 级）——grid_map 地板 0
    # 以下无占据语义,负索引伴「First 3 control points in obstacles」幻影障碍死锁
    # （t56/m2b-apron-v8 实证）与 ego segfault（v6）高度相关。可撞面=墙+顶,语义无损。
    before = len(pts)
    pts = pts[pts[:, 2] >= 0.3]
    if len(pts) < MIN_PTS:
        raise SystemExit(f"cloud z-filter left {len(pts)} pts < {MIN_PTS}")
    print(f"[cloud] source {src_label}")
    print(f"[cloud] z-filter {before} -> {len(pts)} (dropped {before - len(pts)} below 0.3m)")

    with open(out_path, "w", encoding="utf-8") as fo:
        fo.write("x,y,z\n")
        for p in pts:
            fo.write(f"{p[0]:.3f},{p[1]:.3f},{p[2]:.3f}\n")
    print(f"[ok] {len(pts)} points (area {total_area:.0f}m² target {n_target}) "
          f"spawn=({spawn_raw}) -> {out_path}")

    # 航点可飞性预检（argv[4]=航线文件，可选；t62 实飞轮接入，缺省跳过兼容 v1 调用）
    if len(sys.argv) > 4:
        validate_waypoints(out_path, sys.argv[4], spawn)


if __name__ == "__main__":
    main()
