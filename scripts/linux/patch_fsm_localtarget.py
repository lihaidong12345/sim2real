#!/usr/bin/env python3
"""M2b FSM 补丁 2：局部目标落在膨胀障碍内时外推到最近自由点。

getLocalTarget 沿全局参考轨迹取局部目标（progress+horizon）。全局轨迹是直线
多项式、不感知地图，直穿障碍（长航段穿障用例）时局部目标会落入膨胀障碍内：
A* 初始化必失败 → 重规划停摆 → 旧轨迹到期 → 盲飞撞塔（avoid case4/5 实测，
时好时坏取决于弯曲是否赶在目标进障碍前发生）。
补丁：障碍内的局部目标沿水平面 8 向螺旋搜索（步长 0.5m，≤6m）外推到自由点，
绕障成为确定性行为。幂等：已打补丁则跳过。
"""
import sys

F = '/home/dev/sim2real/third_party/ego-planner-swarm/src/planner/plan_manage/src/ego_replan_fsm.cpp'
ANCHOR = """    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }"""
PATCH = """    /* M2b patch (2026-09-06): the global reference traj is a straight
       polynomial and map-unaware; when it crosses an obstacle the local
       target lands inside the inflated obstacle, A* init fails, replanning
       stalls and the stale trajectory flies the drone into the obstacle
       (observed in flight). Project an occupied local target to the nearest
       free point on the horizontal plane (8-direction spiral, <=6m). */
    if (planner_manager_->grid_map_->getInflateOccupancy(local_target_pt_) > 0)
    {
      for (double r = 0.5; r <= 6.0; r += 0.5)
      {
        bool fixed = false;
        for (int k = 0; k < 8 && !fixed; ++k)
        {
          double a = k * M_PI / 4.0;
          Eigen::Vector3d cand = local_target_pt_ + r * Eigen::Vector3d(cos(a), sin(a), 0.0);
          if (planner_manager_->grid_map_->getInflateOccupancy(cand) == 0)
          {
            local_target_pt_ = cand;
            fixed = true;
          }
        }
        if (fixed) break;
      }
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }"""

src = open(F, encoding='utf-8').read()
if 'M2b patch (2026-09-06): the global reference traj' in src:
    print('[skip] patch already applied')
    sys.exit(0)
if ANCHOR not in src:
    print('[fail] anchor not found')
    sys.exit(1)
open(F, 'w', encoding='utf-8').write(src.replace(ANCHOR, PATCH, 1))
print('[ok] patched', F)
