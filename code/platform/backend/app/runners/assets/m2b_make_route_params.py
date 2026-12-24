#!/usr/bin/env python3
"""票42 平台版：.waypoints → ego-planner 航点参数 + 航线包络自适应地图参数

平台自持（M3 m3_scene_flight.sh 同模式），v1 code/m2b/make_wp_params.py 一字不改。
密化/楼梯爬升逻辑与 v1 等价（注释指向 v1 内的实测教训，不在此复述）；
新增（票42 实锤 .scratch/evidence/m2b_loop/）：
  1. 航线包络校验：总航程/点数硬上限（FSM waypoints_[50]），超出直接报错而非飞行中暴露；
  2. grid_map 窗口自适应：v1 基础参数把地图钉在 spawn 附近（map_size_y=40 → y∈[-20,20]，
     原点=地图中心），编辑航线 y 超窗后越界=占据，replan 全被 "terminal point in obstacle"
     拒绝 → 200s 悬停僵死。此处按航线 bbox+余量生成 env_params.yaml 覆盖窗口；
  3. 到达半径：odom 门到达判定（overlay 补丁）配套 thresh_no_replan_meter=2.0。

用法: python3 m2b_make_route_params.py <in.waypoints> <out_dir>
      env M2B_SPAWN=x,y,z 场景模式（票43）：输入航点为场景世界系，先平移 −spawn 到
      planner 帧（原点=上电位置，m2b_route_flight.sh 同一变量定 PX4_GZ_MODEL_POSE 与
      点云平移）；缺省走廊模式行为与票42逐字节一致（无平移，SPAWN=(0,0,0.05)）。
      env M2B_SCENE_SRC=<场景资产目录>（票60）：读 meta.json physics.obb 障碍代理做
      航线×障碍前置校验，穿障 SystemExit（后端 validate_m2b_capacity 同源数学双保险）。
      env M2B_LOOP_MODE=0（票66-A，接力段单程交棒）：wp_params 追加 fsm/loop_mode: false
      （FSM 末点到达不再循环回 wp0），并产出 route_meta.json（末航点 planner 帧坐标+
      到达半径，链路脚本据此侦测「飞完即收」提前交棒）；缺省/走廊不写任何新内容
      （wp_params 逐字节一致，无 route_meta.json=循环语义不变）。
产出: <out_dir>/wp_params.yaml（航点，文件名与 v1 证据链一致）
      <out_dir>/env_params.yaml（grid_map 窗口/分辨率/到达半径覆盖）
      <out_dir>/route_meta.json（仅单程模式；末航点侦测契约）
"""
import json
import math
import os
import sys

MAX_LEG = 15.0
MAX_DZ = 8.0
MAX_WP = 50
CORRIDOR_SPAWN = (0.0, 0.0, 0.05)  # x500 世界原点出生（PX4 local frame 原点）
ENVELOPE_MARGIN = 25.0     # 窗口余量 ≥ A* 池 25m 作用域，规划全程不出图
VOXEL_CAP = 96_000_000     # ≈480MB（occupancy float + inflate char，双缓冲）
RES_STEPS = [0.25, 0.30, 0.35, 0.40]
ARRIVAL_RADIUS = 2.0       # odom 门到达半径（验收口径 ±2m）
Z_FLOOR = 0.3              # 航点最低高度（地面之上）
# 票60:OBB 外扩余量(m)。官方 mill19-ring 越顶净空 7.1m(z=35 vs 顶 27.87)、
# apron 侧向净空 ~40m,余量 1m 不误杀;用户事故段(spawn→wp1 横穿楼体)必拒。
COLLISION_MARGIN = 1.0


def resolve_spawn():
    """走廊模式（缺省）：无平移，出生=原点上方 0.05。
    场景模式（M2B_SPAWN=x,y,z，世界系落地出生）：航点/包络先平移到 planner 帧，
    出生即帧原点 (0,0,0)。返回 (平移原点, 起步梯基准)。"""
    raw = os.environ.get("M2B_SPAWN", "").strip()
    if not raw:
        return None, CORRIDOR_SPAWN
    parts = tuple(float(v) for v in raw.split(","))
    if len(parts) != 3:
        raise SystemExit(f'M2B_SPAWN 须为 "x,y,z"，收到 {raw!r}')
    return parts, (0.0, 0.0, 0.0)


def resolve_loop_mode():
    """票66-A:接力段单程交棒开关（M2B_LOOP_MODE=0 → False）。缺省 True=循环语义，
    wp_params/证据与票42 逐字节一致（不加参数行、不产 route_meta.json）。"""
    return os.environ.get("M2B_LOOP_MODE", "1").strip() != "0"


def parse_waypoints(path):
    wps = []
    with open(path, encoding='utf-8') as f:
        for ln in f:
            ln = ln.strip()
            if not ln or ln.startswith('#'):
                continue
            parts = ln.split()
            if parts[0] == 'WP':
                if len(parts) < 4:
                    raise SystemExit(f'WP 行参数不足: {ln}')
                x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                wps.append((x, y, z))
    if not wps:
        raise SystemExit('未解析到任何 WP 行')
    return wps


def densify(wps, max_leg=MAX_LEG):
    out = [wps[0]]
    for a, b in zip(wps[:-1], wps[1:]):
        d = math.dist(a, b)
        n = max(1, int(d / max_leg) + (1 if d % max_leg > 1e-9 else 0))
        for k in range(1, n + 1):
            t = k / n
            out.append(tuple(a[j] + (b[j] - a[j]) * t for j in range(3)))
    return out


def prepend_approach(wps, spawn):
    goal = wps[0]
    d3 = math.dist(spawn, goal)
    n = max(1, int(d3 / MAX_LEG) + 1, int(abs(goal[2] - spawn[2]) / MAX_DZ) + 1)
    staircase = [
        tuple(spawn[j] + (goal[j] - spawn[j]) * k / n for j in range(3))
        for k in range(1, n)
    ]
    return staircase + wps


# ---------- 票60:航线×障碍前置校验（线段×OBB,编辑器/后端/适配器同源） ----------

def load_obbs(meta_path, spawn):
    """场景 meta.json → planner 系 OBB 列表。

    meta.physics.obb/obstacles=平台系(y-up)足迹 OBB:ENU(x,y)=(x_p,−z_p)
    （gazebo=(x_p,−z_p,y_p),票56 定案,与前端碰撞图层/物理世界三方一致）;
    planner 系=ENU−spawn(spawn=帧原点,含 z)。楼体落地:z∈[−spawn_z, roof−spawn_z]。"""
    import json
    try:
        with open(meta_path, encoding='utf-8') as f:
            meta = json.load(f)
    except (OSError, ValueError):
        return []
    ph = meta.get('physics') or {}
    raw = list(ph.get('obstacles') or [])
    if ph.get('obb'):
        raw.insert(0, ph['obb'])
    obbs = []
    for o in raw:
        try:
            c = o['center']
            obbs.append({
                'x': float(c[0]) - float(spawn[0]),
                'y': -float(c[1]) - float(spawn[1]),
                # yaw 是平台系(x_p,z_p 平面)角;映 ENU 时 (x,y)=(x_p,−z_p) 为镜像
                # 变换,旋转角取反(与 mill19_world_build 烘焙 OBJ 顶点同一映射)
                'yaw': math.radians(-float(o.get('yaw_deg', 0.0))),
                'hu': float(o.get('half_u_m', 0.0)) + COLLISION_MARGIN,
                'hn': float(o.get('half_n_m', 0.0)) + COLLISION_MARGIN,
                'z0': -float(spawn[2]) - COLLISION_MARGIN,
                'z1': float(o.get('roof_m', 0.0)) - float(spawn[2]) + COLLISION_MARGIN,
            })
        except (KeyError, TypeError, ValueError, IndexError):
            continue
    return obbs


def seg_hits_obb(p0, p1, obb):
    """planner 系线段 × OBB slab 相交测试(线段旋到盒局部系后三轴裁剪);
    端点在盒内、线段完全穿过均命中。"""
    ca, sa = math.cos(obb['yaw']), math.sin(obb['yaw'])
    loc = []
    for p in (p0, p1):
        dx, dy = p[0] - obb['x'], p[1] - obb['y']
        loc.append((ca * dx + sa * dy, -sa * dx + ca * dy, p[2]))
    lo_t, hi_t = 0.0, 1.0
    for a, b, lo, hi in ((loc[0][0], loc[1][0], -obb['hu'], obb['hu']),
                         (loc[0][1], loc[1][1], -obb['hn'], obb['hn']),
                         (loc[0][2], loc[1][2], obb['z0'], obb['z1'])):
        d = b - a
        if abs(d) < 1e-9:
            if a < lo or a > hi:
                return False
            continue
        ta, tb = (lo - a) / d, (hi - a) / d
        if ta > tb:
            ta, tb = tb, ta
        lo_t, hi_t = max(lo_t, ta), min(hi_t, tb)
        if lo_t > hi_t:
            return False
    return True


def obstacle_problems(wps_world, spawn, meta_path):
    """世界系原始航点 × 场景障碍代理;返回穿障段文案列表(空=通过)。

    校验折线=spawn 起步(适配器 prepend_approach 直线进场同口径,用户事故段
    spawn→wp1 即此段)+原始航点;z 平移与 adapter 主流程一致(−spawn_z)。"""
    if not meta_path or not os.path.isfile(meta_path):
        return []
    obbs = load_obbs(meta_path, spawn)
    if not obbs:
        return []
    pts = [tuple(float(v) for v in spawn[:3])] + [tuple(float(v) for v in w) for w in wps_world]
    names = ['spawn'] + [f'WP{i}' for i in range(1, len(pts))]
    bad = []
    for i in range(len(pts) - 1):
        a = (pts[i][0] - spawn[0], pts[i][1] - spawn[1], pts[i][2] - spawn[2])
        b = (pts[i + 1][0] - spawn[0], pts[i + 1][1] - spawn[1], pts[i + 1][2] - spawn[2])
        if any(seg_hits_obb(a, b, obb) for obb in obbs):
            bad.append(f'第{i + 1}段({names[i]}→{names[i + 1]})')
    return bad


def write_wp_params(out_dir, wps, loop_mode=True):
    lines = ['/**:', '  ros__parameters:', '    fsm/flight_type: 2']
    if not loop_mode:
        # 票66-A:接力段单程交棒——FSM overlay 末点到达分支按此参数跳过循环重启
        lines.append('    fsm/loop_mode: false')
    lines.append(f'    fsm/waypoint_num: {len(wps)}')
    for i, (x, y, z) in enumerate(wps):
        lines.append(f'    fsm/waypoint{i}_x: {x:.2f}')
        lines.append(f'    fsm/waypoint{i}_y: {y:.2f}')
        lines.append(f'    fsm/waypoint{i}_z: {z:.2f}')
    dst = f'{out_dir}/wp_params.yaml'
    with open(dst, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    return dst, len(wps)


def write_route_meta(out_dir, wps):
    """票66-A:单程模式末点侦测契约（链路脚本 m2b_route_done_check.py 消费）。

    末航点=密化序列末点=最后原始航点（prepend_approach 只前插、densify 不动端点），
    planner 帧=ENU−spawn=trace 同帧（m2b trace 原点=boot=spawn，仅 ned→ENU 换轴）；
    到达半径=fsm/thresh_no_replan_meter（odom 门，与 FSM 到达判据同一口径）。"""
    meta = {
        'loop_mode': False,
        'final_wp': [round(wps[-1][0], 2), round(wps[-1][1], 2), round(wps[-1][2], 2)],
        'arrival_radius': ARRIVAL_RADIUS,
    }
    dst = f'{out_dir}/route_meta.json'
    with open(dst, 'w', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False)
        f.write('\n')
    return dst


def envelope_params(wps):
    xs = [0.0] + [w[0] for w in wps]
    ys = [0.0] + [w[1] for w in wps]
    zs = [0.0] + [w[2] for w in wps]
    size_x = max(xs) - min(xs) + 2 * ENVELOPE_MARGIN
    size_y = max(ys) - min(ys) + 2 * ENVELOPE_MARGIN
    size_z = max(zs) + 8.0          # 顶部余量供越障机动
    res = 0.25
    for res in RES_STEPS:
        voxels = (size_x * size_y * size_z) / res ** 3
        if voxels <= VOXEL_CAP:
            break
    else:
        raise SystemExit(
            f'航线包络 {size_x:.0f}x{size_y:.0f}x{size_z:.0f}m 在分辨率 {RES_STEPS[-1]}m 下'
            f'仍超体素上限 {VOXEL_CAP / 1e6:.0f}M，M2b 链路无法承载，请拆分航线')
    # 地图中心=包络中心：grid_map 原点 = (-size/2, -size/2, ground_height)，不可平移，
    # 故窗口大小按「覆盖 |坐标|+余量」取 2×max 包络半径（spawn 在原点）。
    half_x = max(abs(min(xs)), abs(max(xs))) + ENVELOPE_MARGIN
    half_y = max(abs(min(ys)), abs(max(ys))) + ENVELOPE_MARGIN
    size_x = 2 * half_x
    size_y = 2 * half_y
    res = 0.25
    for res in RES_STEPS:
        voxels = (size_x * size_y * size_z) / res ** 3
        if voxels <= VOXEL_CAP:
            break
    else:
        raise SystemExit(
            f'航线包络（半径 {half_x:.0f}x{half_y:.0f}m）在分辨率 {RES_STEPS[-1]}m 下'
            f'仍超体素上限，请拆分航线')
    lines = [
        '/**:',
        '  ros__parameters:',
        f'    grid_map/resolution: {res}',
        f'    grid_map/map_size_x: {size_x:.1f}',
        f'    grid_map/map_size_y: {size_y:.1f}',
        f'    grid_map/map_size_z: {size_z:.1f}',
        f'    grid_map/virtual_ceil_height: {max(30.0, max(zs) + 3.0):.1f}',
        f'    fsm/thresh_no_replan_meter: {ARRIVAL_RADIUS}',
    ]
    return '\n'.join(lines) + '\n', res, size_x, size_y, size_z


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    src, out_dir = sys.argv[1], sys.argv[2]
    os.makedirs(out_dir, exist_ok=True)
    frame_shift, spawn = resolve_spawn()
    LOOP_MODE = resolve_loop_mode()
    wps = parse_waypoints(src)
    # 票60 双保险:后端 422 之外的硬闸——绕过编辑器/保存直写 waypoints 提交也拦
    scene_src = os.environ.get('M2B_SCENE_SRC', '').strip()
    spawn_env = os.environ.get('M2B_SPAWN', '').strip()
    if scene_src and spawn_env and ',' in spawn_env:
        try:
            _spawn = tuple(float(v) for v in spawn_env.split(','))
            _probs = obstacle_problems(wps, _spawn, os.path.join(scene_src, 'meta.json'))
        except (ValueError, IndexError):
            _probs = []
        if _probs:
            raise SystemExit(
                f'航线穿障碍（线段×OBB 代理,外扩 {COLLISION_MARGIN}m）：'
                f'{";".join(_probs)} —— 请改道、升高越顶或拆分航线')
    if frame_shift is not None:
        wps = [(w[0] - frame_shift[0], w[1] - frame_shift[1], w[2] - frame_shift[2])
               for w in wps]
    route_len = sum(math.dist(a, b) for a, b in zip(wps[:-1], wps[1:]))
    wps = prepend_approach(wps, spawn)
    wps = densify(wps)
    if len(wps) > MAX_WP:
        raise SystemExit(f'密化后航点数 {len(wps)} 超过 FSM 上限 {MAX_WP}，请增大 max_leg 或拆分航线')
    low = [(i, w[2]) for i, w in enumerate(wps) if w[2] < Z_FLOOR - 1e-6]
    if low:
        det = '; '.join(f'密化点{i}(相对出生地面 {z:.2f}m)' for i, z in low[:5])
        raise SystemExit(f'存在低于地面安全高度 {Z_FLOOR}m 的航点:{det}')
    for w in wps:
        if any(math.isnan(v) or math.isinf(v) for v in w):
            raise SystemExit(f'航点含非法数值: {w}')
    dst_wp, n = write_wp_params(out_dir, wps, loop_mode=LOOP_MODE)
    if not LOOP_MODE:
        dst_meta = write_route_meta(out_dir, wps)
        print(f'[ok] one-way handover (ticket66-A) route meta -> {dst_meta}')
    env_yaml, res, sx, sy, sz = envelope_params(wps)
    dst_env = f'{out_dir}/env_params.yaml'
    with open(dst_env, 'w', encoding='utf-8') as f:
        f.write(env_yaml)
    print(f'[ok] {n} waypoints (densified) -> {dst_wp}')
    print(f'[ok] envelope map {sx:.0f}x{sy:.0f}x{sz:.0f}m @res {res} '
          f'(route {route_len:.0f}m) -> {dst_env}')


if __name__ == '__main__':
    main()
