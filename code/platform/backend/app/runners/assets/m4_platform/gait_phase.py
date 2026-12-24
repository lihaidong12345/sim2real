# M4 平台自持训练包 · 步态相位发生器（票 124 刀 1）
# 相位观测是 legged_gym/IsaacLab 标准件（本栈唯一缺的零件）：φ = ∫2π·f(cmd)·dt，
# obs 尾部追加 [sin φ, cos φ]（余弦配对保证周期连续，勿裸相位）。
# 频率随水平指令速度缩放（快走高频）；‖cmd_xy‖ 低于冻结阈 → f=0 相位冻结（站立语义，
# 与刀 2 e_stop 冻结相位同机制）。纯函数零 RNG——相位是确定性时钟，不耗训练随机流
# （111 硬约束：RNG 抽取顺序勿动）。
import math

F_MIN_HZ = 1.2           # walk 态最低步频（Hz）
F_GAIN_HZ_PER_MS = 2.2   # 随水平指令速度的增益 Hz/(m/s)
F_MAX_HZ = 4.0           # 步频上限（B2 trot 实测量级）
FREEZE_BELOW_MS = 0.1    # 水平指令低于此速 = 站立，相位冻结
OBS_DIM = 2              # obs 尾部追加维数 [sin φ, cos φ]


def phase_hz(cmd_motion: float) -> float:
    """指令强度 → 步频 Hz；低于冻结阈 = 0（相位冻结）。
    现役口径（票 124 R1，两轮裁决胜出）：env 传 ‖cmd_xy‖——低速/原地转向相位冻结
    （站立语义）；R2 曾试全强度 ‖xy‖+|wyaw|（原地转向保留时钟），基准 body 退化记档。"""
    v = float(cmd_motion)
    if v < FREEZE_BELOW_MS:
        return 0.0
    return min(F_MIN_HZ + F_GAIN_HZ_PER_MS * v, F_MAX_HZ)


def advance(phase_rad: float, hz: float, dt_s: float) -> float:
    """相位积分一步（wrap 到 [0, 2π)；hz=0 冻结原值）。"""
    return (float(phase_rad) + 2.0 * math.pi * float(hz) * float(dt_s)) % (2.0 * math.pi)


def obs_pair(phase_rad: float) -> tuple[float, float]:
    """obs 尾部 2 维 (sin φ, cos φ)。"""
    p = float(phase_rad)
    return (math.sin(p), math.cos(p))


def runtime_dict() -> dict:
    """随 manifest/runtime 下发的相位参数（单一来源，机载计算单元复算 obs 用）。"""
    return {"f_min_hz": F_MIN_HZ, "f_gain_hz_per_ms": F_GAIN_HZ_PER_MS,
            "f_max_hz": F_MAX_HZ, "freeze_below_ms": FREEZE_BELOW_MS}
