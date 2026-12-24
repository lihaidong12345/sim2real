#!/usr/bin/env bash
# 审计：FSM 补丁在源码与二进制中的真实状态
F=/home/dev/sim2real/third_party/ego-planner-swarm/src/planner/plan_manage/src/ego_replan_fsm.cpp
echo "=== 源文件存在与大小 ==="
ls -la "$F"
echo "=== 补丁标记计数 ==="
echo "M2b patch 出现次数: $(grep -c 'M2b patch' "$F")"
echo "M2b-diag 出现次数: $(grep -c 'M2b-diag' "$F")"
echo "getInflateOccupancy 在 FSM 中出现: $(grep -c 'getInflateOccupancy' "$F")"
echo "=== 二进制构建时间 ==="
ls -la --time-style=+'%m-%d %H:%M' /home/dev/sim2real/third_party/ego-planner-swarm/build/ego_planner/ego_planner_node
echo "=== 二进制内嵌字符串抽查（补丁注释不会编入，查 diag 字符串）==="
strings /home/dev/sim2real/third_party/ego-planner-swarm/build/ego_planner/ego_planner_node 2>/dev/null | grep -c "M2b-diag"
