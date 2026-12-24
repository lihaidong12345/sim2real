#!/usr/bin/env bash
G=/home/dev/sim2real/third_party/ego-planner-swarm/src/planner/plan_env/src/grid_map.cpp
grep -n "resetBuffer" "$G" | head -6
echo "=== resetBuffer 实现 ==="
awk '/void GridMap::resetBuffer\(Eigen::Vector3d min|void GridMap::resetBuffer\(const Eigen/,/^  }$/' "$G" | head -40
echo "=== cloudCallback 融合写点部分（前文 60 行之后）==="
awk '/void GridMap::cloudCallback/,/^}$/' "$G" | sed -n '60,110p'
