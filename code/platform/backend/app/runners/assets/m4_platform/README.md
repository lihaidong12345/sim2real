# M4 平台自持训练包 · 用法与结构
#
# 目的：票据 22（P1② 机器狗增量）速度跟踪指令化训练，平台自持（代码分离硬约束：v1 code/m4 只读）。
# 运行解释器：v1 venv（code/.venv，含 mujoco/SB3/torch/matplotlib）；后端 venv 只跑纯逻辑 pytest。
#
# 结构：
#   robots.py            机器人注册表（B2/Go2：PD/站姿/出生高/摩擦补丁；限位与 ctrlrange 从模型读）
#   cmds.py              指令采样域（票据 22 拍板适配域 vx[0,1] vy[-0.4,0.4] wyaw[-0.6,0.6]）
#   reward.py            奖励与终局判定（exp 跟踪 + upright + feet_slip + torque；纯 numpy 可测；
#                        票111：RewardWeights 束可配，缺省 = 模块常量）
#   terrain_ext.py       地形：v1 特征库只读复用 + narrow 窄梁（出梁 = off_beam 终局）
#   train_cfg.py         训练配置权威解析（票111：feature_probs/reward/dr/learning_rate 默认值、
#                        合法区间、越界校验；纯 stdlib，后端 runner importlib 复用同一口径）
#   env_velocity.py      VelocityTrackingEnv（obs 布局与 v1 45 维一致，npz 协议不变；
#                        票111：+ reward_cfg/dr_cfg kwargs，None = 既有默认零变化）
#   train_velocity.py    PPO 训练（SB3，超参沿 v1；progress.csv 列与 v1 对齐；
#                        票111：--seed + --cfg-b64 <base64 JSON>，配置全量回写 train_meta）
#   eval_command_sweep.py 指令扫描评估（27 格网格 + 低摩擦档 + narrow；--compare 出对比图表）
#   gateway_velocity.py  Mock 网关副本（v1 只写 vx 进 obs → 副本三维 cmd 全量进 obs）
#   smoke_env.py         双机器人环境冒烟
#
# 用法（code/.venv）：
#   python smoke_env.py
#   python train_velocity.py --robot b2 --steps 600000 --workers 8 --seed 0 --out runs/m4_vel_b2_v1
#   python train_velocity.py --robot go2 --steps 600000 --workers 8 --seed 0 --out runs/m4_vel_go2_v1
#   python train_velocity.py --robot b2 --out runs/x --cfg-b64 <base64 of
#       {"feature_probs":{"flat":1.0},"reward":{"w_track_lin":1.5},"dr":{"torque":null},"learning_rate":0.0005}>
#   python eval_command_sweep.py --robot b2 --policy runs/m4_vel_b2_v1/policy.npz --out eval_out
#   python eval_command_sweep.py --compare <sweep_a.json> <sweep_b.json> --out eval_out
#   python gateway_velocity.py 8420 --robot b2
#
# v1 复用边界：import v1 terrain.py 的纯几何函数（build_feature 等）；不 import v1 env/train（口径不同）；
# 不改 v1 任何文件；模型副本从 third_party 同步进本包 robots/（.m4p_sync_v1 标记幂等）。
