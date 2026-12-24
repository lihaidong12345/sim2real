# m4f_ext · 平台自持 M4F 故障注入扩展（票据 23，P1③）

基于 v1 `code/m4f/fly_fault_case.py` + `scripts/linux/run_m4f.sh` 骨架扩展（**v1 代码只读不动**）。
平台 m4f runner（`app/runners/m4f.py`）全部 case 统一走本目录 `run_m4f_ext.sh`，v1 脚本不再被平台调用。

## 用例池（7）

| case | 注入通道 | 参数预置（启动钉扎） | failsafe 期望 | 断言 |
|---|---|---|---|---|
| gps | EKF2_GPS_CTRL 0→7 运行中切换（v1 等价口径） | — | 降级窗口+恢复 | 无（对照 v1） |
| motor | `failure -i 2 motor off`（FailureInjector，回执级；gz 无物理执行层 C21） | — | 无（回执/ESC telemetry 证据） | 无（对照 v1） |
| battery | `failure battery off`（BatterySimulator force_empty） | — | 低电量降落 | 无（对照 v1） |
| mag | **启动预置 EKF2_MAG_TYPE=5（None）**，磁融合全程禁用（非运行时注入） | EKF2_MAG_TYPE 5 | 降级飞行完成 | 软断言 |
| baro | EKF2_BARO_CTRL 1→0→1 运行中切换 | — | 高度辅助降级+恢复 | 软断言 |
| rc_loss | MAVSDK manual_control 流先建立后停发 | COM_RC_LOSS_T 2.0 / NAV_RCL_ACT 2 / COM_RCL_EXCEPT 0 | RCL failsafe → RTL 返航 | 硬断言 |
| battery_rtl | `failure battery off` | COM_LOW_BAT_ACT 3 | critical→RTL，emergency→Land | 硬断言 |

rc_loss/battery_rtl 以 `--stop-on-failsafe` 运行：failsafe 接管（模式离开 OFFBOARD）后停发 setpoint
不与 RTL 抢控，等 RTL 返航降落自然收尾（实飞实锤：若持续发 setpoint，failsafe 降落完成后
OFFBOARD 流会重新抢占再次起飞）。RTL 主判证据 = ulog nav_state 变化出现 5（AUTO_RTL）。

`all` = 7 用例连跑（每用例独立重启 gz/px4，单用例失败不阻塞后续）。

## 通道实锤（PX4 v1.17 gz SITL 构建，源码核实）

- shell `failure` 命令发 `VEHICLE_CMD_INJECT_FAILURE`；本构建消费方仅
  **FailureInjector（motor 组件）** 与 **BatterySimulator（battery ok/off）**；
  mag/baro/gps 的传感器级注入只在 simulator_mavlink（jMAVSim）构建存在，**gz_bridge 未实现**。
- `failure battery wrong` 本构建不支持（BatterySimulator 仅 ok/off）；`SYS_FAIL_BAT_LVL` 参数不存在（票据 04 该点修正）。
- EKF2_MAG_TYPE 标记 `reboot_required` → 不可运行时切换，mag 用例只能启动预置（全程降级）。
- EKF2_BARO_CTRL 无 reboot 标记 → 运行时切换有效。
- SITL rcS 默认 `COM_RC_IN_MODE 1`（MAVLink manual control）；RCL failsafe 判定 =
  `manual_control_setpoint` 超时（COM_RC_LOSS_T），但 arm 时已丢失则 `_manual_control_lost_at_arming`
  永久豁免（failsafe.cpp）→ rc_loss 必须**先建立流再停发**。
- **rc_loss 排障实锤**：`set-default COM_RC_IN_MODE 1` 在 eeprom 已持久化旧值时不生效（set-default 只改默认，
  不覆盖已存参数），arm 时手控已丢 → RCL 永久豁免 → 停流不触发。诊断（diag_mc.sh：listener
  manual_control_input/setpoint）证明流链路本身通 → 根因=eeprom 污染。修复=preset_params 显式
  `param set COM_RC_IN_MODE 1`。MAVSDK 手控 API 名为 `set_manual_control_input`（无 set_manual_control）。
- 参数纪律：每轮启动**全量钉扎默认值**后按用例覆盖再 `param save`，防上一轮 save 污染下一轮。

## 双时钟取证（改进 v1「跨钟不强行对齐」）

- 宿主钟：markers/trace（`time.monotonic`，同进程自洽）；
- sim 钟：ulog 时间戳 / px4.log `t_boot_s`（lockstep 下 ulog 时间轴 = sim time）；
- 对齐桥：STATUSTEXT 双侧记录（fly 侧 `status_texts` 宿主钟 ↔ ulog `log_message` sim 钟），
  同文本顺序配对 → `statustext_align`（配对数/斜率/事件表，lockstep 斜率期望 ≈1.0）；
- 注入回执：px4.log `CMD_INJECT_FAILURE`（sim 钟单点锚）。

## 文件

- `fly_fault_case_ext.py` — MAVSDK OFFBOARD 用例编排（7 用例分发 + STATUSTEXT 双钟采集 + rc_loss 手控流）
- `run_m4f_ext.sh` — gz/px4 生命周期 + 参数钉扎 + ulog 回收 + metrics
- `fault_metrics_ext.py` — pyulog 指标 + STATUSTEXT 对齐 + failsafe 断言（`assertion.passed`）
- `diag_mc.sh` — rc_loss 通道诊断（listener manual_control_input/setpoint）
- 证据：`.scratch/evidence/m4f_ext_<case>/`（trace.csv / ulg / markers.json / metrics.json / px4.log / gz.log）
