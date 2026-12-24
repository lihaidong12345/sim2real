# M4 平台自持训练包 · 轻量步态状态机（票 124 刀 2；拍板③三态最小）
# 任务/指令层 FSM：stand / walk / e_stop——只管「什么时候站/走/停」，不进策略 obs、
# 不改奖励（「怎么转」是刀 1 相位观测的事，管不了的不装懂）。
# 转移规则：
#   stand ↔ walk：指令强度双阈值滞回（≥WALK_ON 进 walk，<WALK_OFF 回 stand，防边界抖动）；
#     强度 = ‖cmd_xy‖ + |wyaw|（原地旋转也是运动，标 walk 诚实）——与刀 1 相位发生器的
#     冻结判据（‖cmd_xy‖）是两个口径：FSM 是任务状态标注，相位是步态时钟，各自独立。
#   e_stop：estop() 即入，输出恒零（相位随 eff=0 自动冻结——与刀 1 同机制，无需另写）；
#   恢复需显式 resume()——新指令不自动解除（「恢复需显式指令」拍板口径）。
# 跌倒恢复态留刀（票面 follow-up）：恢复是独立技能（脚本化 PD 回站姿或训练恢复策略），
# 本票只留 FSM 状态位。纯 stdlib+numpy，后端 pytest 可按路径加载。
import numpy as np

STAND = "stand"
WALK = "walk"
E_STOP = "e_stop"
STATES = (STAND, WALK, E_STOP)

WALK_ON = 0.10   # 进 walk 阈值（指令强度）
WALK_OFF = 0.08  # 回 stand 阈值（滞回带 0.02 防抖）


def motion_level(cmd) -> float:
    """指令强度 = ‖cmd_xy‖ + |wyaw|（任意分量非零即运动）。"""
    c = np.asarray(cmd, dtype=np.float64)
    return float(np.hypot(c[0], c[1]) + abs(c[2]))


class GaitFSM:
    """三态状态机。update(cmd) 每控制步推进：返回 (state, eff_cmd)。
    e_stop 态输出恒零向量；stand/walk 态透传指令（FSM 不改写行走指令——那是策略的事）。"""

    def __init__(self):
        self.state = STAND

    def estop(self) -> str:
        self.state = E_STOP
        return self.state

    def resume(self) -> str:
        """e_stop → stand（显式恢复）；stand/walk 态幂等。"""
        if self.state == E_STOP:
            self.state = STAND
        return self.state

    def update(self, cmd):
        c = np.asarray(cmd, dtype=np.float64)
        if self.state == E_STOP:
            return self.state, np.zeros_like(c)
        v = motion_level(c)
        if self.state == STAND:
            if v >= WALK_ON:
                self.state = WALK
        elif v < WALK_OFF:
            self.state = STAND
        return self.state, c.copy()
