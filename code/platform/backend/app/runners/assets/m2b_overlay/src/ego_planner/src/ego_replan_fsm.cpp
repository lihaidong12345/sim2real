
#include <ego_planner/ego_replan_fsm.h>

namespace ego_planner
{

  void EGOReplanFSM::init(rclcpp::Node::SharedPtr &node)
  {
    node_ = node;
    
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;

    node_->declare_parameter("fsm/flight_type", -1);
    node_->declare_parameter("fsm/thresh_replan_time", -1.0);
    node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
    node_->declare_parameter("fsm/planning_horizon", -1.0);
    node_->declare_parameter("fsm/planning_horizen_time", -1.0);
    node_->declare_parameter("fsm/emergency_time", 1.0);
    node_->declare_parameter("fsm/realworld_experiment", false);
    node_->declare_parameter("fsm/fail_safe", true);
    node_->declare_parameter("fsm/loop_mode", true);

    node_->get_parameter("fsm/flight_type", target_type_);
    node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
    node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
    node_->get_parameter("fsm/planning_horizon", planning_horizen_);
    node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
    node_->get_parameter("fsm/emergency_time", emergency_time_);
    node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
    node_->get_parameter("fsm/fail_safe", enable_fail_safe_);
    node_->get_parameter("fsm/loop_mode", loop_mode_);

    have_trigger_ = !flag_realworld_experiment_;

    node_->declare_parameter("fsm/waypoint_num", -1);
    node_->get_parameter("fsm/waypoint_num", waypoint_num_);

    for (int i = 0; i < waypoint_num_; i++)
    {
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

      node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));

    planner_manager_.reset(new EGOPlannerManager);

    planner_manager_->initPlanModules(node_, visualization_);

    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback*/
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&EGOReplanFSM::execFSMCallback, this));

    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&EGOReplanFSM::checkCollisionCallback, this));

    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world",
        1,
        [this](const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
        {
          this->odometryCallback(msg);
        });
    // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
          sub_topic_name,
          10,
          [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
          {
            this->swarmTrajsCallback(msg);
          });
    }

    // ros2 中topic名字中不能出现负号，单机id是-1需要处理
    // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    string pub_topic_name;
    if (planner_manager_->pp_.drone_id <= -1)
    {
      RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
      pub_topic_name = string("/drone_") + "single" + string("_planning/swarm_trajs");
    }else
    {
      pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    }
    
    swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);

    broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
        "planning/broadcast_bspline_to_planner",
        100,
        [this](const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
        {
          this->BroadcastBsplineCallback(msg);
        });

    bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/move_base_simple/goal",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->waypointCallback(msg);
          });
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/traj_start_trigger",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->triggerCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 1000)
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

      while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      readGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::readGivenWps()

  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    bool success = false;
    /* 平台补丁（票70，2026-09-27）：航点推进的全局参考弦改锚「被推进离开的航点」，
     * 不再从瞬时 odom 重建。机理（0927 实飞 point-2-point seg2 实锤，证据
     * .scratch/evidence/t70-corner-clamp/）：推进门在 end_pt 2.0m 内即触发，此刻
     * 机体常处转角/贴楼瞬态位（mill19 磨坊东南角墙缝），从 odom 出发的两点参考弦
     * 整段贴墙（距墙面 0.2~0.5m，栅格膨胀带内）→ 票63 弦钳制把局部目标拉到墙面
     * 0.59m 处 → 机体跟飞 → rebound「轨迹终点在障内」连败 → 票66 钳制到达门
     * 自停，距可达航点 3.5m 冻结（剩余北腿+爬升段点云全净 ≥1.7m，本可飞完）。
     * 改锚后参考弦=两相邻航点连线，正是保存门/路由逐段验真过的航段，不继承瞬态
     * 位形；起步速度取零（参考曲线不朝机体速度方向鼓包；局部规划的起步速度仍由
     * odom_vel_ 提供，语义不变）。wp_id_=0（首航点/循环重启/手动目标）无已完成
     * 航点，保持 odom 锚定上游语义逐字节不变。 */
    const bool has_prev_wp = (wp_id_ > 0) && (wp_id_ < waypoint_num_);
    const Eigen::Vector3d ref_start = has_prev_wp ? wps_[wp_id_ - 1] : odom_pos_;
    const Eigen::Vector3d ref_start_vel =
        has_prev_wp ? Eigen::Vector3d::Zero() : odom_vel_;
    success = planner_manager_->planGlobalTraj(ref_start, ref_start_vel, Eigen::Vector3d::Zero(), next_wp, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
    {
      end_pt_ = next_wp;
      /* 票66（2026-09-27）：新目标=新全局弦，上一腿的弦钳制标记不得带入新腿
       * （否则 REPLAN 钳制到达门会用陈旧标记误停新腿的首段规划）。 */
      chord_clamped_ = false;

      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      /*** FSM状态转换 ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        while (exec_state_ != EXEC_TRAJ)
        {
          rclcpp::spin_some(node_);
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        changeFSMExecState(REPLAN_TRAJ, "TRIG");
      }

      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    if (msg->pose.position.z < -0.1)
      return;

    cout << "Triggered!" << endl;

    init_pt_ = odom_pos_;

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, 1.0);

    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
  {
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    // odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    // if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    rclcpp::Clock clock(RCL_SYSTEM_TIME);  // 确保使用当前节点的时间源
    auto msg_time = rclcpp::Time(msg->start_time, clock.get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Clock type: %d", rclcpp::Clock().now().get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Start time clock type: %d", rclcpp::Time(msg->start_time).get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "msg_time: %d", msg_time.get_clock_type());
    if (abs((rclcpp::Clock().now() - msg_time).seconds()) > 0.25)
    {
      // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                   msg->drone_id, (rclcpp::Clock().now() - msg_time).seconds());
      return;
    }

    // 路径缓冲区初始化
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    // 计算路径持续时间
    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    // 生成bspline并存储
    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    if (!have_odom_)
    {
      RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    // 处理每条路径
    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      // 存储路径控制点和节点
      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      // 计算路径持续时间
      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void EGOReplanFSM::execFSMCallback()
  {
    exec_timer_->cancel(); // To avoid blockage

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {
      /* 平台补丁（票57，2026-09-26）：格心死锁+REPLAN 风暴同源修复（probe-v12 修订版）。
       * 死锁机理：航点推进/末点到达两门只在 EXEC_TRAJ 评估，而规划成功是离开
       * REPLAN_TRAJ 的唯一出口；机体落在目标 2.0m 门内后周期 replan 被规划器
       * "Close to goal"（<0.2m）恒拒 → 永远回不到 EXEC_TRAJ → 悬停冻结
       * （t56-m2b-apron-v9：trace 终点=wp2 距 0.04m，65565 次连续拒绝，2/8）。
       * 修复：本态只要 odom 已在 end_pt 门内即交还 EXEC_TRAJ，由其既有两门
       * 推进航点/循环重启，口径不变。
       * ★ 不得从本态直接调 planNextWaypoint：其内部 while(!=EXEC_TRAJ)
       *   rclcpp::spin_some 忙等在 executor 回调里抛 "Node has already been
       *   added to an executor" → ego 整进程崩死（probe-v11 实锤）。
       * ★ 不得用 local_target_pt_==end_pt_ 判等作交还前置：getLocalTarget 返回
       *   扫描采样点，与 end_pt 差可达一个步长（>1e-3），判等永不成立=死锁原样
       *   复现（probe-v12：wp5 门内悬停，18 次 Close to goal，无新轨迹）。 */
      if ((end_pt_ - odom_pos_).norm() < no_replan_thresh_)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM"); // 到达语义交还 EXEC_TRAJ 评估
        break;
      }
      /* 平台补丁（票66，2026-09-27）：弦钳制到达闭环——票63 钳制点被飞到后
       * start≈LT（<0.2m），规划器 "Close to goal" 恒拒，REPLAN 连败空转刷屏
       * （seg2 实锤 995 连败）。票57 交还门只覆盖 end_pt 到达；此处补「钳制点
       * 到达」：弦被钳制（LT 停在障碍前自由侧，无法越过障碍推进）且 odom 已在
       * 钳制点门内=本腿可达部分已飞完，继续规划只产拒绝——置 have_target_=false
       * 进 WAIT_TARGET 自然停机悬停（与票66-A 末点单程停机同语义，到达语义一并
       * 闭环）。悬停期判停交脚本停滞看门狗（STAGNATION_ABORT），FSM 侧安静可诊断。
       * 门 0.5m=规划器拒绝阈 0.2m 上沿+跟踪误差余量，远小于 odom 到达门 2.0m：
       * 机体尚在接近途中的瞬时钳制不触发，只有物理贴上钳制点才停机——不损失
       * 任何可达覆盖。 */
      constexpr double kClampReachedGateM = 0.5; // 拒绝阈 0.2m 上沿+跟踪余量
      if (chord_clamped_ && (local_target_pt_ - odom_pos_).norm() < kClampReachedGateM)
      {
        /* 日期制订（2026-10-04，t62-demo/defect-tour kannonzaki 实飞四轮实勘）：钳制到达
         * 不再停机——从 odom 重锚参考弦。原语义（票66）：弦被钳+机体贴上钳制点=本腿可达
         * 部分飞完 → 停机悬停交停滞看门狗。实勘：场景地形航线「弦中段被挡」是常态，
         * 停机=任务提前夭折（tour 两轮停在爬升顶/洞口缝），而绕障自由空间客观存在
         * （A* 间歇成功即可到 P1——成功轮实锤）。改法：从 odom 重锚全局弦（end_pt 不变，
         * 与票91 刀4 航点推进同机制、锚点改机体）：阻塞段化为「起步即挡」→ 反死锁分支
         * （同日补丁）不钳 → LT=地平线点（自身自由）→ A* 与 rebound 每轮都有绕障机会；
         * 机体每绕过一段，重锚弦随之推进，收敛到目标。绕障空间客观不存在时 A* 仍连败
         * →票63 二段重锚/STUCK 日志+停滞看门狗兜底，失败终点与原语义一致（可诊断），
         * 可达场景不再误夭折。 */
        cout << "[M2b-diag] clamp reached, re-anchor chord from odom "
             << odom_pos_.transpose() << " -> " << end_pt_.transpose() << endl;
        chord_clamped_ = false;
        if (planner_manager_->planGlobalTraj(
                odom_pos_, odom_vel_, Eigen::Vector3d::Zero(),
                end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()))
        {
          planner_manager_->global_data_.last_progress_time_ = 0.0;
          break; // 留在 REPLAN_TRAJ：下周期对新弦 getLocalTarget（起步即挡→反死锁→A* 绕行）
        }
        have_target_ = false; // 重锚失败（两点直弦理论不出）→ 按原语义停机可诊断
        changeFSMExecState(WAIT_TARGET, "FSM");
        break;
      }
      rclcpp::Time now_retry = rclcpp::Clock().now();
      if ((now_retry - last_fail_replan_time_).nanoseconds() < 100000000LL)
        break; // 失败速率闸：上次失败后 100ms 内不重试（风暴 100Hz→≤10Hz）
      if (planFromCurrentTraj(1))
      {
        consecutive_replan_fails_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        last_fail_replan_time_ = now_retry;
        /* 平台补丁（票63，2026-09-27）：REPLAN 连败升级。
         * 死锁机理（seg2/0926 两锤实锤）：全局弦 map-unaware 穿障 → 局部目标
         * 落在膨胀障碍内/后方不可达 → A-star/LBFGS 永败，而本态只做 100ms 限速重试，
         * 规划器活着但连败数千次、机体悬停冻结到时长耗尽，链路全盲。
         * 升级两档：≥30 次（~3s）起每 50 次（5s）从 odom 真实位置重锚
         * （planFromGlobalTraj，poly-init 随机化——逃出陈旧轨迹末端锚点/贴墙
         * 小口袋；planFromCurrentTraj 的锚点是旧轨迹末端，可能停在口袋里）；
         * ≥300 次（30s）起每 100 次打 STUCK 标记（planner.log 可诊断）。
         * 悬停本身安全（PX4 位置保持），链路侧判停由脚本停滞看门狗兜底。 */
        consecutive_replan_fails_++;
        if (consecutive_replan_fails_ == 30 ||
            (consecutive_replan_fails_ > 30 && (consecutive_replan_fails_ - 30) % 50 == 0))
        {
          cout << "[M2b-diag] replan fail streak=" << consecutive_replan_fails_
               << ", re-anchor from odom " << odom_pos_.transpose() << endl;
          if (planFromGlobalTraj(10))
          {
            consecutive_replan_fails_ = 0;
            changeFSMExecState(EXEC_TRAJ, "FSM");
            publishSwarmTrajs(false);
          }
        }
        if (consecutive_replan_fails_ == 300 ||
            (consecutive_replan_fails_ > 300 && (consecutive_replan_fails_ - 300) % 100 == 0))
          cout << "[M2b-diag] FSM_STUCK replan fails=" << consecutive_replan_fails_
               << " odom=" << odom_pos_.transpose()
               << " local_target=" << local_target_pt_.transpose()
               << " end=" << end_pt_.transpose() << endl;
        if (exec_state_ != EXEC_TRAJ)
          changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = rclcpp::Clock().now();
      double t_raw = (time_now - info->start_time_).seconds();
      /* 票57 硬化（2026-09-26，apron 回归 segfault 实锤）：WSL 时钟回跳（dmesg
       * "Time jumped backwards"）会令 t_cur 为负，evaluateDeBoorT 负参数 UB →
       * ego 段错误（dmesg CaptureCrash signal 11）。评估用钳制值 [0, duration]。
       * 票57 补丁二（corridor 回归实锤）：钳制后负值变 0，周期重规划判据
       * t_cur>replan_thresh_ 永假 = 静默停摆（走廊机体 wp0 前 2.4m 定点 200s）。
       * 重规划触发改用原始 t_raw：过期(>thresh)或回跳(<0)都触发。 */
      double t_cur = std::max(0.0, std::min(info->duration_, t_raw));
      bool traj_stale = (t_raw < 0.0) || (t_raw > replan_thresh_);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      /* 平台补丁（票42，2026-09-14）：到达判定改用真实 odom 位置。
       * 上游用规划轨迹上的位置（t_cur 钳到轨迹末端）——轨迹走完即判定"到达"，
       * 无人机未到也推进 wp_id_，实锤 test_hx 从出生点直奔 waypoint5 抄近道
       * （.scratch/evidence/m2b_loop/ planner.log + trace 对照）。
       * 推进与循环重启两处都上 odom 门，其余逻辑与上游一致。 */
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - odom_pos_).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < no_replan_thresh_ &&
               (end_pt_ - odom_pos_).norm() < no_replan_thresh_) // close to the global target（且物理到达）
      /* 日期制（2026-10-04）：LT 判等 1e-3 → no_replan_thresh_ 同门——嵌壁末航点的
       * LT 会被占位投影平移到最近自由格（≤2m），1e-3 判等永不成立=末点近旁悬停
       * 到停滞收任务；到达语义本就锚在 odom 门（票42），LT 同门不放宽语义。 */
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          have_target_ = false;
          /* M2b patch (2026-09-06): PRESET mode keeps the trigger armed across
             waypoint-loop restarts. The trigger is armed once at init when
             realworld_experiment=false; resetting it here deadlocked the FSM
             in WAIT_TARGET forever (observed in flight). Manual/RC semantics
             unchanged. */
          if (target_type_ != TARGET_TYPE::PRESET_TARGET)
            have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET && loop_mode_)
          {
            /* 票66-A（2026-09-27）：接力段单程交棒——fsm/loop_mode:=false 时末点
             * 到达不再循环重启 wps_[0]。循环回程对接力只有三害：电梯空转烧段时长
             * （seg1 实测有效覆盖仅 1/3）、贴楼段低空暴露翻倍、回程单弦 map-unaware
             * 切膨胀墙带必被票63 钳制接住判停。have_target_=false 已置，下方
             * WAIT_TARGET 自然停机悬停（票42 trigger 常驻补丁使其不再阻塞），
             * 链路侧脚本侦测末点到达即提前收尾交棒（route_meta.json 契约）。
             * 缺省 loop_mode=true：单段/走廊循环语义逐字节不变。 */
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && traj_stale)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (traj_stale)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = rclcpp::Clock().now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    // exec_timer_.start();
    if (exec_timer_ && exec_timer_->is_canceled())
    {
      // 取消状态下无需重新创建，可以复用现有计时器
      exec_timer_->reset();
    }
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    // ros::Time time_now = ros::Time::now();
    auto time_now = rclcpp::Clock().now();
    // double t_cur = (time_now - info->start_time_).toSec();
    double t_cur = (time_now - info->start_time_).seconds();
    /* 票57 硬化（2026-09-26）：WSL 时钟回跳令 t_cur 为负，evaluateDeBoorT 负参数
     * UB → segfault。所有轨迹评估点统一钳到 [0, duration]（同 EXEC_TRAJ）。
     * 回跳(<0)时旧轨迹时间轴不可信：起始状态改用 odom 实测，不从旧轨迹评估。 */
    if (t_cur < 0.0)
    {
      start_pt_ = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();
      bool success = callReboundReplan(false, false);
      if (!success)
      {
        success = callReboundReplan(true, false);
        if (!success)
          return false;
      }
      return true;
    }
    t_cur = std::max(0.0, std::min(info->duration_, t_cur));

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback()
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    
    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    // double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();
    /* 票57 硬化：50ms 安全定时器热路径，时钟回跳负 t_cur → evaluateDeBoorT UB。 */
    t_cur = std::max(0.0, std::min(info->duration_, t_cur));

    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    // double t_cur_global = ros::Time::now().toSec();
    double t_cur_global = rclcpp::Clock().now().seconds();

    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.seconds();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_and_refine_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;

      traj_utils::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();

      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      bspline_pub_->publish(bspline);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    auto info = &planner_manager_->local_data_;

    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      // swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
      swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
    }

    broadcast_bspline_pub_->publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape cornor case \"getLocalTarget\"" << endl;
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    /* 平台补丁（票63，2026-09-27）：弦钳制——全局弦是 map-unaware 直线，穿越膨胀
     * 障碍时局部目标会落在障碍带内/后方（机体侧不可达）。实锤两例：0926/0927 循环
     * 重启弦切进楼体膨胀墙带，LT 不可达 → A-star/LBFGS 永败 → E-stop 风暴+冻结死锁
     * （4211 连败/悬停 130s）。钳制：沿弦从推进起点到选中点逐样本查占用，命中即
     * 回退到最后自由样本再撤 3×t_step（≈1.1m）余量，LT 停在障碍前自由侧——机体
     * 贴墙健康悬停（可诊断），不再把 LT 指到墙后造成永久连败。全程自由时行为与
     * 上游逐字节一致（含 LT=end_pt 到达门）。 */
    const double t_from = planner_manager_->global_data_.last_progress_time_; // 分支B会覆盖，先存扫描起点
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    double t_sel = std::min(t, planner_manager_->global_data_.global_duration_);
    double t_last_free = t_from;
    bool chord_blocked = false;
    for (double tc = t_from; tc <= t_sel + 1e-9; tc += t_step)
    {
      const double te = std::min(tc, t_sel);
      if (planner_manager_->grid_map_->getInflateOccupancy(
              planner_manager_->global_data_.getPosition(te)) > 0)
      {
        chord_blocked = true;
        break;
      }
      t_last_free = te;
    }
    /* 票66（2026-09-27）：钳制标记供 REPLAN 到达闭环（钳制点被飞到即停机，
     * 消除 Close to goal 恒拒空转）；未钳制时显式清位。 */
    chord_clamped_ = chord_blocked;
    if (chord_blocked)
    {
      double t_c = std::max(0.0, t_last_free - 3.0 * t_step);
      while (t_c > 0.0 &&
             planner_manager_->grid_map_->getInflateOccupancy(
                 planner_manager_->global_data_.getPosition(t_c)) > 0)
        t_c = std::max(0.0, t_c - t_step);
      /* 日期制（2026-10-04，t62-demo kannonzaki 实飞两轮同型实勘）：起步即挡死锁——
       * 全局弦是静止起步的多项式，前 ~2m 速度近零（时间参数化下占 1.4s+），弦在
       * 进度点附近即被占时，钳制点回退到机脚（实测距机体 0.05m），LT≈机体自身→
       * 局部轨迹毫米级「成功」→瞬间到达→进度被钉回 t_c→下轮再钳——机体原地悬停
       * 到停滞看门狗收任务（STAGNATION_ABORT）。此型改不钳：保留地平线内原 LT
       * （该点自身自由），由 initControlPoints 分段+A* detour 绕障（kannonzaki
       * spawn→wp0 绕洞口墙带 BFS 实证自由连通）；弦中段被挡（票63 原型：机体有
       * 实质进度、钳制点在机体前方）仍照旧钳，E-stop 风暴防护不回退。 */
      if (t_c <= t_from + 3.0 * t_step + 1e-9)
      {
        chord_clamped_ = false;
        cout << "[M2b-diag] chord blocked at progress start, clamp skipped (anti-deadlock),"
             << " t_from=" << t_from << " lt=" << local_target_pt_.transpose() << endl;
      }
      else
      {
        local_target_pt_ = planner_manager_->global_data_.getPosition(t_c);
        planner_manager_->global_data_.last_progress_time_ = t_c;
        t = t_c; // 速度参考同取钳制点，避免指向障碍后方
        cout << "[M2b-diag] global chord blocked, local target clamped t=" << t_c
             << " pt=" << local_target_pt_.transpose() << endl;
      }
    }

    /* M2b patch (2026-09-06): the global reference traj is a straight
       polynomial and map-unaware; when it crosses an obstacle the local
       target lands inside the inflated obstacle, A* init fails, replanning
       stalls and the stale trajectory flies the drone into the obstacle
       (observed in flight). Project an occupied local target to the nearest
       free point (3D cell search).
       日期制（2026-10-04，t62 kannonzaki run_005857 实勘）改 8 向水平螺旋 →
       按 2m 到达门限半径的 3D 最近自由格搜索：航点嵌壁（hand-drawn 航线常见，
       hull 云后更严）时水平螺旋会绕过头顶/侧向更近的自由格、把 LT 甩到机体
       脚下（实测 r=4.3m 反向）→ Close-to-goal 恒拒悬停 → 停滞看门狗收任务；
       最近自由格 ≤2m 时 arrival 门（odom 2m）本可判定到达。2m 内无自由格
       （真不可达）回退旧 8 向水平螺旋 ≤6m 原行为。 */
    if (planner_manager_->grid_map_->getInflateOccupancy(local_target_pt_) > 0)
    {
      constexpr double kArrivalGateM = 2.0; // 与 no_replan_thresh_ 同口径（odom 到达门）
      const double cell = planner_manager_->grid_map_->getResolution();
      const int rad = static_cast<int>(std::ceil(kArrivalGateM / cell));
      bool fixed = false;
      double best_d2 = 1e18;
      Eigen::Vector3d best_pt = local_target_pt_;
      for (int dx = -rad; dx <= rad; ++dx)
        for (int dy = -rad; dy <= rad; ++dy)
          for (int dz = -rad / 2; dz <= rad / 2; ++dz)
          {
            // z 向搜索半径取到达门一半（嵌壁航点最近自由格几乎总在水平邻域，省 2/3 查询）；
            // 4·dz² 使 z 向距离权重与 xy 同量级。全扫取最近，(2·8+1)²·9 ≈ 2.9k 次查询上限。
            const double d2 = dx * dx + dy * dy + 4.0 * dz * dz;
            if (d2 >= best_d2)
              continue;
            Eigen::Vector3d cand = local_target_pt_ + Eigen::Vector3d(dx * cell, dy * cell, dz * cell);
            if (planner_manager_->grid_map_->getInflateOccupancy(cand) == 0)
            {
              best_d2 = d2;
              best_pt = cand;
              fixed = true;
            }
          }
      if (fixed)
      {
        cout << "[M2b-diag] occupied local target shifted to nearest free cell ("
             << (best_pt - local_target_pt_).norm() << " m)" << endl;
        local_target_pt_ = best_pt;
      }
      else
      {
        for (double r = 0.5; r <= 6.0; r += 0.5)
        {
          bool fixed_r = false;
          for (int k = 0; k < 8 && !fixed_r; ++k)
          {
            double a = k * M_PI / 4.0;
            Eigen::Vector3d cand = local_target_pt_ + r * Eigen::Vector3d(cos(a), sin(a), 0.0);
            if (planner_manager_->grid_map_->getInflateOccupancy(cand) == 0)
            {
              cout << "[M2b-diag] local target inside obstacle, shifted r=" << r << " k=" << k << endl;
              local_target_pt_ = cand;
              fixed_r = true;
            }
          }
          if (fixed_r) break;
        }
      }
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

} // namespace ego_planner
