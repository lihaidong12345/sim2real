#!/usr/bin/env python3
"""M2b Plan B：合成世界系障碍点云（全局障碍先验，绕开深度相机渲染崩溃）

场景几何（与 .waypoints v1 安全约束一致）：
- 杆塔柱: (x_t, 0)，r=0.5，z 0-24m，x_t = 100..500 步进 100（5 塔）
- 三相导线: y=-5/0/+5，z=21，塔间直线
- 地线: y=0，z=24.2，塔间直线

采样密度 0.25m（与 grid_map 分辨率匹配）。输出 CSV: x,y,z（ENU 世界系）。
grid_map 的 grid_map/cloud 独立点云订阅按世界系直接融合（冒烟实测），点云持久占用。

用法: python3 make_obstacle_cloud.py <out.csv>
"""
import math
import sys

TOWER_XS = [100.0, 200.0, 300.0, 400.0, 500.0]
TOWER_R = 0.6          # 略扩（真实 0.5 + 采样余量）
TOWER_TOP = 24.0
WIRE_Z = 21.0
GROUND_WIRE_Z = 24.2
WIRE_YS = [-5.0, 0.0, 5.0]
STEP = 0.25


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'obstacles.csv'
    pts = []
    # 杆塔柱: 环面采样（每 0.25m 高一层，每层 16 点）
    n_ring = 16
    for xt in TOWER_XS:
        z = 0.0
        while z <= TOWER_TOP:
            for k in range(n_ring):
                a = 2 * math.pi * k / n_ring
                pts.append((xt + TOWER_R * math.cos(a),
                            TOWER_R * math.sin(a), z))
            z += STEP
    # 导线 + 地线: 沿 x 采样（塔间档）
    xs = TOWER_XS
    for i in range(len(xs) - 1):
        x = xs[i]
        while x <= xs[-1]:
            for y in WIRE_YS:
                pts.append((x, y, WIRE_Z))
            pts.append((x, 0.0, GROUND_WIRE_Z))
            x += STEP
    with open(out, 'w', encoding='utf-8') as f:
        f.write('x,y,z\n')
        for p in pts:
            f.write(f'{p[0]:.3f},{p[1]:.3f},{p[2]:.3f}\n')
    print(f'[ok] {len(pts)} points -> {out}')


if __name__ == '__main__':
    main()
