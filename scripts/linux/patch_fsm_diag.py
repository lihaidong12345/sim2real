#!/usr/bin/env python3
"""给 local-target 补丁加取证打印（幂等）。"""
import sys

F = '/home/dev/sim2real/third_party/ego-planner-swarm/src/planner/plan_manage/src/ego_replan_fsm.cpp'
OLD = """          if (planner_manager_->grid_map_->getInflateOccupancy(cand) == 0)
          {
            local_target_pt_ = cand;
            fixed = true;
          }"""
NEW = """          if (planner_manager_->grid_map_->getInflateOccupancy(cand) == 0)
          {
            cout << "[M2b-diag] local target inside obstacle, shifted r=" << r << " k=" << k << endl;
            local_target_pt_ = cand;
            fixed = true;
          }"""
src = open(F, encoding='utf-8').read()
if '[M2b-diag]' in src:
    print('[skip] diag print already present')
    sys.exit(0)
if OLD not in src:
    print('[fail] anchor not found')
    sys.exit(1)
open(F, 'w', encoding='utf-8').write(src.replace(OLD, NEW, 1))
print('[ok] diag print added')
