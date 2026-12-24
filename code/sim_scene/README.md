# sim_scene · M2a 电力巡检合成场景

Gazebo Harmonic (8.x) 场景，**单位米制**。用途：M2a 航线优化闭环的仿真场景（票据 06 定稿：合成巡检场景为主；票据 10 跟踪实现）。

## 布局 v0（2026-09-05，I2 修订）

- 走廊沿 **+X**：5 基杆塔 `tower_0..4`，x = 100 / 200 / 300 / 400 / 500 m，y = 0，档距 100 m
- **世界原点 (0,0) 留作 x500 起飞区**（PX4 默认在世界原点生成机体）
- **通道**：y ∈ [-30, +30]，地面深色条带（460×60m）标示
- 杆塔（`models/power_tower`，静态）：
  - 塔身圆柱 r=0.5，高 24 m
  - 上层横担 z=22（沿 Y 长 12 m，挂点 y=-5/0/+5，绝缘子悬垂 1 m，**导线挂高 z=21**）
  - 下层横担 z=18（沿 Y 长 8 m，v0 未挂线）
- 导线（`models/conductor_100m`，静态，r=0.04）：4 档 × (三相 y=-5/0/+5 @z=21 + 地线 y=0 @z=24.2)，共 16 段
- **GPS 原点**：`<spherical_coordinates>` = 北纬 30.0°、东经 114.0°、海拔 50m（地面 z=0）
- **v0 简化**：导线无弧垂（直段替代悬链线）；杆塔/导线为基本几何体；无风载
- 重力/物理：默认（步长 1ms）

## 覆盖目标点与航线（M2a 输入/产物）

- **覆盖目标点** `waypoints/targets_v0.csv`：每塔 3 个"必须被观测到"的目标（左相挂点 (x,-5,21)、塔顶 (x,0,24)、右相挂点 (x,5,21)），共 15 点——这是 I4 覆盖度指标的判定对象，**不是机体航点**
- **机体航线**：由 `code/m2a/make_baseline_waypoints.py` 按安全规则（巡航 z≥27m 越线、侧向 |y|≥3m 观察）从目标点生成，格式见 `code/m2a/waypoints-format.md`

## 加载方式

```bash
# WSL 内，在仓库根目录执行（headless 验证，规避 C1 渲染问题）
export GZ_SIM_RESOURCE_PATH="$PWD/code/sim_scene/models"
gz sim -s -r --iterations 300 code/sim_scene/worlds/powerline_inspection.sdf
```

I2 起接入 PX4：`make px4_sitl gz_x500 powerline_inspection`（需把 worlds 目录加入 `GZ_SIM_RESOURCE_PATH`，具体见票据 10 进度）。

## 验证留痕

- I1 加载验证：`.scratch/evidence/m2a_world_load.log` + `m2a_world_pose.txt`（headless server，5 塔/16 线实体确认）；复验脚本 `scripts/linux/check_m2a_world.sh`
- I2 SITL 接入：`.scratch/evidence/m2a_sitl_px4.log`（挂接+spawn x500）、`m2a_sitl_mavsdk.log`（CONNECTED + 健康全绿 + GPS 原点 30N/114E 生效）；复验脚本 `scripts/linux/check_m2a_sitl.sh`
  - 接入方式：自启世界服务器 → PX4 rcS 自动探测已运行世界并挂接（`PX4_GZ_WORLD`/`PX4_GZ_WORLDS` 环境变量指定，未改 PX4 仓库任何文件）

## 后续迭代方向

- v1：导线弧垂（悬链线近似分段）、杆塔格子外观、第二回线、地形起伏
- 场景参数化生成（Python 脚本出 SDF），支撑不同档距/塔型的批量用例
