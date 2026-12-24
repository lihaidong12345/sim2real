#!/usr/bin/env python3
"""票71 姿态翻滚看门狗（纯逻辑，mavsdk_io 链路侧判停的倾角门+失控角速度门）。

依据（票69 seg3 实锤）：PX4 failure_detector 需持续判据，翻滚类事件 fd_roll 仅
0.22s 短暂跳变，commander 不 failsafe；链路唯一 statustext 触发器迟到到坠机后
（翻滚 4.5s 平台零动作）。本狗在遥测上做双判据驻留判定，任一超阈持续 dwell 即
trip 一次（边沿触发后闩住，共享终态），交调用方走既有 failsafe 通路
（offboard.stop+land+16102 事件→桥接 F, 冻结→脚本 FAILSAFE_ABORT exit 42）：

  ① 倾角门 45°/1s——真倾角（机体 z 轴与竖直夹角）兜「倾翻」型事故；
  ② 失控角速度门 150°/s/1s（票71 续二，用户拍板补强）——兜 seg3 型「自旋主导、
     机体保持较平」的失控（真倾角全程 ≤29° 抓不住）。标定（2026-09-28 三份正常
     任务 ulog 全窗扫描）：正常飞行瞬时 |ω| max 111.5/116.4/112.2°/s 且无任何
     持续 ≥0.8s 的 >150°/s 窗口；seg3 失控段（ulog t=99.37..104.50，即 README
     墙钟 95.5 起的「翻转」——其时间线系 trace 墙钟口径，仿真时钟拉伸 4s+）
     持续 5.13s 超 180°/s。150°/s=正常瞬时包络的 1.3×，加 1s 驻留后瞬时机动峰
     全部免疫；预期 seg3 反演 trip≈t+100.4，比撞击早 ~4.9s。

仅 ENGAGED/TRACK 判由调用方状态门保证（介入前无 failsafe 通路），本狗不设门。

倾角定义 = 机体 z 轴与竖直方向夹角 = acos(1−2(x²+y²))（单位四元数，天然 0~180°，
覆盖倒扣）。勿用 acos(2w²−1)——那是四元数旋转总角（=2·acos(w)），把偏航也算进
去：gz-14540 实锤 EKF 启动 yaw 对齐（quat_reset 0→1，yaw 0→81.4° 对齐 spawn 航向，
roll=pitch=0 机体静止地面）被读成「倾角 81.4°」驻留 1s 误停；票71 初版记载的
「boot 段伪倾角 81.5°/C33 瞬态」即同一现象的误读（当时状态门恰好躲过，误判为
时序问题）。"""
import math


class AttitudeWatchdog:
    def __init__(self, threshold_deg=45.0, dwell_s=1.0, omega_thr_dps=150.0,
                 omega_dwell_s=1.0):
        self.threshold_deg = threshold_deg
        self.dwell_s = dwell_s
        self.omega_thr_dps = omega_thr_dps
        self.omega_dwell_s = omega_dwell_s
        self._tilt_over_since = None
        self._omega_over_since = None
        self._tripped = False

    @staticmethod
    def tilt_deg(q):
        x = max(-1.0, min(1.0, float(q[1])))
        y = max(-1.0, min(1.0, float(q[2])))
        return math.degrees(
            math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))

    def _dwell(self, over: bool, t: float, since_key: str, thr, dwell: float,
               reason_fmt):
        """共享闩锁的通用驻留判定：超阈起算、恢复清零、满 dwell 即 trip 一次。"""
        if self._tripped:
            return None
        if not over:
            setattr(self, since_key, None)
            return None
        since = getattr(self, since_key)
        if since is None:
            setattr(self, since_key, t)
            return None
        if t - since >= dwell:
            self._tripped = True
            return reason_fmt
        return None

    def update_tilt(self, q, t):
        """喂最新姿态四元数 (w,x,y,z) 与时间戳(s)；trip 边沿返回原因串，其余 None。"""
        tilt = self.tilt_deg(q)
        return self._dwell(
            tilt > self.threshold_deg, t, '_tilt_over_since',
            self.threshold_deg, self.dwell_s,
            (f"姿态翻滚看门狗: 倾角 {tilt:.0f}° > {self.threshold_deg:.0f}° "
             f"持续 {self.dwell_s:.0f}s（票71）"))

    def update_omega(self, omega_dps, t):
        """喂最新机体角速度模 |ω|(deg/s) 与时间戳(s)；失控角速度门（票71 续二）。"""
        return self._dwell(
            omega_dps > self.omega_thr_dps, t, '_omega_over_since',
            self.omega_thr_dps, self.omega_dwell_s,
            (f"失控角速度看门狗: |ω| {omega_dps:.0f}°/s > {self.omega_thr_dps:.0f}°/s "
             f"持续 {self.omega_dwell_s:.0f}s（票71 续二）"))

    def update(self, q, t):
        """兼容别名（票71 初版接口，现=倾角门）。"""
        return self.update_tilt(q, t)
