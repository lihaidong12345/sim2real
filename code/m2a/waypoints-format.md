# `.waypoints` 航线文件格式 v1（M2a 产物）

M2a 闭环的训练产物：优化器输出的可执行航线文件。I3 的执行器 `run_mission.py` 解析本格式并经 MAVSDK 下发 PX4 SITL 执行。

## 设计原则

- **纯文本、行式、无嵌套**：方便优化器（Python/RL）读写、diff 和人工检查
- **场景坐标系（ENU 米）**：优化器在米制世界系里工作，不必碰经纬度；执行器负责 ENU→WGS84 转换（原点取场景 `<spherical_coordinates>`）
- **目标点 ≠ 航点**：覆盖目标（要"看到"的挂点/塔顶）在 `sim_scene/waypoints/targets_v0.csv`；`.waypoints` 只描述机体位置序列

## 语法

- `#` 开头为注释；空行忽略；其余每行 `<关键字> <参数...>`（空白分隔）
- **ORIGIN** `lat_deg lon_deg elev_m` —— 场景 GPS 原点，必须与 world 的 `<spherical_coordinates>` 一致（当前 30.0 114.0 50.0）
- **TAKEOFF_ALT** `m` —— 起飞悬停高度（AGL）
- **SPEED_DEFAULT** `m/s` —— 未指定速度的航点默认巡航速度
- **WP** `x y z hold_s [speed [fly_through]]` —— 航点，ENU 米，z 为离地高
  - `hold_s`：到位悬停秒数（0 = 通过即走）
  - `speed`：到该点的速度（缺省用 SPEED_DEFAULT）
  - `fly_through`：1 = 通过不停（缺省 0，到点悬停）
- 关键字大小写敏感；未知行报错退出（宁可失败不可静默跳过）

## 安全约束（生成器必须遵守，执行器校验）

走廊内静止障碍：杆塔柱（各 (x_t,0)，r=0.5，z 0–24m）、三相导线（y=-5/0/+5，z=21，档间直线）、地线（y=0，z=24.2）。

- 巡航段（跨塔平飞）高度 **z ≥ 27m**（地线 24.2 + 2.8m 余量）
- z < 24.5m 的航段必须保持在 **|y| ≥ 3m** 或塔位 ±8m 侧向（远离导线 y=±5 与塔柱 y=0）
- 塔顶上方悬停 z ≥ 27m（塔高 24m）

（自动越障校验工具属 I4/I5；当前由生成器的固定模式保证）

## 示例

```
# M2A waypoints v1
ORIGIN 30.0 114.0 50.0
TAKEOFF_ALT 27.0
SPEED_DEFAULT 8.0
WP 100 -8 27 0 8 1
WP 100 -8 21 4 3 0
WP 100 0 27 3 4 0
```

## ENU→WGS84 转换

执行器用 WGS84 切面近似（500m 范围内毫米级误差，满足本场景）：

```
lat = lat0 + (y·180/π) / (R₁)          R₁ = a(1-e²)/(1-e²sin²lat0)^{3/2}
lon = lon0 + (x·180/π) / (R₂·cos lat0)  R₂ = a/√(1-e²sin²lat0)
a=6378137, e²=0.00669437999014
```

相对高度 = z（场景地面 z=0 即 home 位置地面）。
