#!/usr/bin/env python3
"""M2b FSM 补丁：PRESET 模式循环回首后不重置触发器。

ego_replan_fsm.cpp EXEC_TRAJ 的循环回首分支（waypoint 走完→wp_id_=0→WAIT_TARGET）
无条件 have_trigger_=false；realworld_experiment=false 时触发器仅启动置位一次，
清零后 WAIT_TARGET 永久阻塞（2026-09-06 avoid case 实飞死锁根因）。
改为仅手动/RC 模式清零。幂等：已打补丁则跳过。
"""
import sys

F = '/home/dev/sim2real/third_party/ego-planner-swarm/src/planner/plan_manage/src/ego_replan_fsm.cpp'
OLD = """          have_target_ = false;
          have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;"""
NEW = """          have_target_ = false;
          /* M2b patch (2026-09-06): PRESET mode keeps the trigger armed across
             waypoint-loop restarts. The trigger is armed once at init when
             realworld_experiment=false; resetting it here deadlocked the FSM
             in WAIT_TARGET forever (observed in flight). Manual/RC semantics
             unchanged. */
          if (target_type_ != TARGET_TYPE::PRESET_TARGET)
            have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;"""

src = open(F, encoding='utf-8').read()
if 'M2b patch (2026-09-06)' in src:
    print('[skip] patch already applied')
    sys.exit(0)
if OLD not in src:
    print('[fail] anchor text not found — file changed?')
    sys.exit(1)
open(F, 'w', encoding='utf-8').write(src.replace(OLD, NEW, 1))
print('[ok] patched', F)
