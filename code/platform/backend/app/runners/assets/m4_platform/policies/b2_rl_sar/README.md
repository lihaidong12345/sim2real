# b2_rl_sar · B2 rl_sar robot_lab 预训练步态档案（票 213 定案①/③ · 票 214 落盘）

## 源头与许可

- **权重**：`policy.pt`（TorchScript，769,376 B，sha256 `d4aeb84894acda40f64feadaaad25d2be2ed3b8593b695b148e28673dff21e44`）
  - 来源：[fan-ziqi/rl_sar](https://github.com/fan-ziqi/rl_sar) `policy/b2/robot_lab/policy.pt`
  - 许可：**Apache-2.0**（本目录 `LICENSE` 为逐字副本；上游 LICENSE 见 rl_sar 仓库根）
  - 训练：[fan-ziqi/robot_lab](https://github.com/fan-ziqi/robot_lab) `UnitreeB2RoughEnvCfg`（Isaac Lab）
- **结构**：纯 4 层 ELU MLP `45 → 512 → 256 → 128 → 12`（单帧 45 维，无历史帧）
- **入库口径**：票 22「模型副本入库、训练产物不入库」同口径——权重随仓提交；`.scratch/` 下探针产物（原始下载件）不重复入库。

## 本仓实测（采纳依据）

票 211 在本仓 `m4_platform/robots/b2/b2.xml`（足端摩擦补丁 μ=1.0）闭环实测：**22/22 指令 0 摔倒**
（最大倾角 ≤4.9°），巡航 `vx=0.6 → 0.603 m/s` 精准跟踪、足端离地 p95 6.1~14.9 cm 自然抬腿小跑、
双向原地枢转（±0.6 → wz ±0.44~0.55）与弧线转弯响应清晰。产物：`.scratch/sim2real-v4-dog-nav/runs/211_policy_probe/`。

## 契约要点（见 profile.json，实现 = 同目录 `../policy_runner.py`）

| 维度 | 值 | 备注 |
| --- | --- | --- |
| 观测 | `ω, g, cmd, q−défaut, dq, a`（缩放 0.25/1/1/1/0.05/1，clip ±100） | 与本地旧档 `g,ω,…` 顺序不同——按名组装吸收 |
| 关节序 | `FR/FL/RR/RL` | 与本仓执行器序零映射 |
| default_dof_pos | `[0, 0.8, −1.5]×4` | ≠ 本地 STANCE_Q `[0, 0.9, −1.8]×4`（reset 落位随档案） |
| action_scale | `[0.125, 0.25, 0.25]×4` | **红线②**：髋 0.125 逐关节 |
| action_clip | ±100 | **红线①**：沿旧 ±1.0 会饱和无法抬腿 |
| PD | kp=160 / kd=5.0 ×12 | **红线③**：PD 随档案走，禁用 robots.py 本地 [150,300,400] |
| torque_limits | `[200,200,320]×4` | b2.xml ctrlrange（膝 300）之内再钳 |
| spawn_z | 0.56 m | 探针同值（站姿 0.8/−1.5 解算 ≈0.52 + 落地余量） |

已知短板（票 211 诚实注记，跟随器对策见 follower 节）：`|vx| ≤ 0.30` 站立死区 → Pure Pursuit
`v_min=0.45` 地板 + `r_reach=1.0` 内直接切站定；`vx=0.4~0.6` 约 `+0.08~0.10 rad/s` 开环偏航 →
`kp_yaw=1.8` 闭环消除；复杂楼梯/极端地形弱于历史帧策略（B2 GPU 精训票挂触发条件，票 213 定案①）。
