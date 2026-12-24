# 机器狗 Mock 网关字段对照 Unitree SDK 文档（票据 22 · P1② 交付物）

> 定位：**纸面对齐**（缺口分析 #14 定性：网关字段对齐 SDK 文档属 P1 #14 的纸面对齐，不接真机）。
> 目的：把平台 Mock 网关的简协议字段与 Unitree 官方 SDK 的通道/字段做系统对照，标注差距，
> 为未来真机接入（Out of scope，见 v2 地图）预留清晰的映射路径。
> 参考（外部实现出处）：[unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2)（C++/DDS）、
> [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)、
> [Unitree 官方支持文档](https://support.unitree.com/)（Motor/Sport SDK 章节）。

## 一、网关侧现状（两份实现，协议一致）

| 实现 | 位置 | 差异 |
|---|---|---|
| v1 Mock 网关 | `code/m4/gateway.py` | 执行循环只把 `cmd_vx` 写进 obs（vy/wyaw 不进策略观测） |
| 平台自持副本 | `code/platform/backend/app/runners/assets/m4_platform/gateway_velocity.py` | **三维指令全量写进 obs[6:9]**（票据 22）；state 增 cmd_vy/cmd_wyaw/vy/wz/rms |

端点（HTTP/JSON，127.0.0.1:8420，device b2-sim-001 / go2-sim-001）：

| 端点 | 方法 | 请求/响应字段 |
|---|---|---|
| `/health` | GET | `device_id, robot, mode, status, policy, protocol:"v1"` |
| `/api/v1/policy/deploy?name=` | POST(npz 二进制) | 响应 `ok, obs_dim, act_dim` |
| `/api/v1/task` | POST | `feature, cmd_vx, cmd_vy, cmd_wyaw, duration_s, rt_factor` → `task_id` |
| `/api/v1/cmd` | POST | `vx, vy, wyaw`（运行中实时改指令） |
| `/api/v1/task/stop` | POST | 停止当前任务 |
| `/api/v1/state` | GET | `t, base_z, roll_deg, pitch_deg, tilt_deg, cmd_vx/vy/wyaw, vx, vy, wz, x, y, rms, result, joint_pos[12], foot_contacts[4]` |
| `/api/v1/logs/export` | GET(CSV) | `t, cmd_*, vx, vy, wz, base_z, tilt_deg, rms, q0..q11` |

## 二、Unitree SDK2 通道概览（对照基准）

SDK2 通信基于 **DDS**（CycloneDDS），Python 侧 `unitree_sdk2_python`：

| 通道 | 类型 | 关键字段 |
|---|---|---|
| `rt/lowcmd` | 发布 | `LowCmd.motor_commands[20]`：每电机 `mode, q(目标位置), dq, tau(前馈力矩), kp, kd`——即 PD 位置内环，与本项目 MuJoCo 训练的执行方式同构 |
| `rt/lowstate` | 订阅 | `LowState.imu_state`（quaternion/gyroscope/accelerometer/rpy）+ `motor_state[20]`（`q, dq, tau_est, temperature`） |
| `rt/sportstate` | 订阅 | `SportModeState`: `position[2], velocity[2](x,y), yaw_speed, foot_force[4], mode`（高层运动状态） |
| `rt/api/sport/request` | 请求 | SportClient 高层动作 API：`Move(vx, vy, vyaw)`、`StopMove()`、`BalanceStand()`、`StandUp()`、`Damp()` 等（API id 见 `sport_mode_api_id`） |

## 三、逐字段对照

| 平台网关字段 | Unitree SDK2 对应 | 一致性说明 |
|---|---|---|
| `cmd_vx, cmd_vy, cmd_wyaw`（task/cmd） | `SportClient.Move(vx, vy, vyaw)` | **语义一致**：速度指令 (m/s, m/s, rad/s)；SDK 无 duration 概念（指令持续生效直到 StopMove） |
| `/api/v1/task/stop` | `SportClient.StopMove()` | 语义一致 |
| `state.joint_pos[12]` | `LowState.motor_state[i].q` | 电机序一致（FR/FL/RR/RL × hip/thigh/calf，票据 04 核实 DDS 电机编号=硬件编号）；需映射 12/20 槽位（SDK 布局 20 电机含手臂/头） |
| `state.base_z, roll/pitch/tilt_deg` | `LowState.imu_state.rpy` / `SportModeState` | IMU 姿态；z 高度 SDK 高层状态不直接给（可由 position/里程计或低层估计） |
| `state.vx, vy, wz` | `SportModeState.velocity[2], yaw_speed` | 高层速度估计语义一致；本平台为仿真真值/差分 |
| `state.foot_contacts[4]` | `SportModeState.foot_force[4]`（低层为接触估计） | 真机为足端力估计值，平台为碰撞布尔 |
| `state.rms`（跟踪误差） | 无对应 | 平台评估指标（指令−实际速度偏差），真机可离线计算 |
| `/api/v1/policy/deploy`（npz 在线部署） | **无对应** | 真机策略部署 = 板载自托管控制器（SDK 只提供通信，不提供模型热部署） |
| `/api/v1/task`（任务编排） | 无直接对应 | 真机 ≈ 上层服务按序调用 Sport API；duration/rt_factor 为仿真概念 |
| `/health`（设备发现/状态） | 无 HTTP 对应 | 真机设备发现走 DDS 域参与者；状态由通道心跳推断 |
| `/api/v1/logs/export`（回流 CSV） | 无对应 | 真机数据回流 = 订阅 lowstate/sportstate 自行落盘 |

## 四、差距清单（真机化前的最小补齐项，均属 Out of scope 留档）

1. **策略在线部署通道**：SDK 无热部署——需板载推理进程（npz 前向仅 45→12 MLP，CPU 可跑），通过 DDS 收 lowstate 发 lowcmd。
2. **安全层**：低层控制需异常 fallback（姿态超限→`Damp()` 阻尼急停）、指令限幅、心跳超时保护；平台仿真由物理引擎兜底，真机必须显式实现。
3. **实时性**：低层 50Hz 控制线程（训练同频 50Hz/CTRL_DT=0.02），真机需 RT 线程与 DDS QoS 配置。
4. **观测量真值差**：训练 obs 用仿真真值（重力投影/关节角），真机 obs 全部来自 IMU/编码器——本项目 obs 设计已按可观测口径（无位置/速度真值依赖），理论上可直接迁移，需实测验证。
5. **电机槽位映射**：SDK 20 电机布局 vs 项目 12 关节（FR/FL/RR/RL），按名映射已固化在 `robots.py`（JOINT_NAMES/ACT_NAMES）。

## 五、结论

平台网关协议在**速度指令语义（Move）、关节序（FR/FL/RR/RL）、PD 内环执行方式（kp/kd/q_ref）、姿态/速度状态字段**上与 Unitree SDK2 对齐良好，字段命名与端点结构为平台自定义简协议（`protocol: v1`）；差距集中在部署通道/安全层/实时性三类工程项，均为「硬件」红线（Out of scope），本文档仅作映射留档。
