#!/usr/bin/env python3
"""M2b I3: .waypoints(v1) → ego-planner 航点参数 YAML

flight_type=2（PRESET_TARGET）由 FSM 原生逐段推进（到达即规划下一段，走完循环回首点），
规避 flight_type=1 的目标 z 强制 1.0 硬编码（票据 11 实测结论）；且 realworld_experiment=false
时 have_trigger_ 初始即 true —— odom 一到就自动规划首段，无需 /traj_start_trigger。

密化（densify）：ego-planner 的 A* 池 100³@0.25m 只有 25m 作用域（planner_manager.cpp
硬编码 Eigen::Vector3i(100,100,100)），航段超限必爆池（"Ran out of pool"）——按 ≤15m
插值航段；插值点沿原航段线性取，继承 M2a 航线安全裕度。总点数 ≤50（FSM waypoints_[50][3]）。

spawn 爬升（prepend_approach）：池以规划起点为中心——首段目标水平 >15m 或高程差 >8m
同样爆池；且首爆池后 FSM 重试风暴（实测 56.9 万次爆池/100s 悬停，2026-09-06 avoid case）。
故从 spawn (0,0,0) 到首航点前置楼梯式航点（每段长度 ≤15m 且 Δz ≤8m）。

用法: python3 make_wp_params.py <in.waypoints> <out.yaml> [--raw]
  --raw  跳过航段密化（保留 spawn 楼梯爬升）。用于「长航段穿障」用例：
         密化会把障碍内的插值点变成航点目标，且微型航段会被 FSM 的
         轨迹推进式到达判定跳过（2026-09-06 avoid case3 实测）。
"""
import math
import sys

MAX_LEG = 15.0
MAX_DZ = 8.0
MAX_WP = 50
SPAWN = (0.0, 0.0, 0.05)  # x500 世界原点出生（PX4 local frame 原点）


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
            # ORIGIN / TAKEOFF_ALT / SPEED_DEFAULT 当前不消费（速度在 planner 参数里）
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


def prepend_approach(wps):
    """从 spawn 到首航点前置楼梯爬升：每段长度 ≤15m 且 Δz ≤8m（A* 池约束）。
    注意不含 SPAWN 本身——出生点作为航点目标会使 start≈target<0.2m，
    reboundReplan 直接 'Close to goal' 拒绝（2026-09-06 avoid case2 实测）。"""
    goal = wps[0]
    d3 = math.dist(SPAWN, goal)
    n = max(1, int(d3 / MAX_LEG) + 1, int(abs(goal[2] - SPAWN[2]) / MAX_DZ) + 1)
    staircase = [
        tuple(SPAWN[j] + (goal[j] - SPAWN[j]) * k / n for j in range(3))
        for k in range(1, n)
    ]
    return staircase + wps


def main():
    argv = sys.argv[1:]
    raw = '--raw' in argv
    argv = [a for a in argv if a != '--raw']
    if len(argv) != 2:
        print(__doc__)
        sys.exit(1)
    src, dst = argv
    wps = prepend_approach(parse_waypoints(src))
    if not raw:
        wps = densify(wps)
    if len(wps) > MAX_WP:
        raise SystemExit(f'密化后航点数 {len(wps)} 超过 FSM 上限 {MAX_WP}，请增大 max_leg')
    lines = ['/**:', '  ros__parameters:', '    fsm/flight_type: 2',
             f'    fsm/waypoint_num: {len(wps)}']
    for i, (x, y, z) in enumerate(wps):
        lines.append(f'    fsm/waypoint{i}_x: {x:.2f}')
        lines.append(f'    fsm/waypoint{i}_y: {y:.2f}')
        lines.append(f'    fsm/waypoint{i}_z: {z:.2f}')
    with open(dst, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print(f'[ok] {len(wps)} waypoints (densified) -> {dst}')


if __name__ == '__main__':
    main()
