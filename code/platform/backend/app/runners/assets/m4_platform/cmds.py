# M4 平台自持训练包 · 指令采样域（票据 22 拍板：三维全开 + 适配域）
# legged_gym 标准全域 [-1,1]³ 收敛慢且对 B2/Go2 演示价值低，拍板取适配域（留档见票据 22）。
import numpy as np

# 适配域：前进 0-1.0 m/s，侧移 ±0.4 m/s，转向 ±0.6 rad/s
CMD_LOW = np.array([0.0, -0.4, -0.6], dtype=np.float64)
CMD_HIGH = np.array([1.0, 0.4, 0.6], dtype=np.float64)


def sample_cmd(rng: np.random.Generator, low=CMD_LOW, high=CMD_HIGH,
               wyaw_zero_p: float = 0.0) -> np.ndarray:
    """均匀采样 [vx, vy, wyaw] 指令。

    wyaw_zero_p>0 时以该概率把 wyaw 置 0（票 112.0 nav5 零质量采样偏置）：均匀采样下
    「直线」与「绕圈」episode 的 lin 奖励同分（117 刀 3 绕圈局部最优的成因），强制
    wyaw=0 的 episode 使两者可区分。默认 0 = 不抽额外随机数，RNG 抽取顺序零变化
    （票 111 硬约束）。vx/vy 两个维度始终均匀采样，与偏置无关。
    """
    c = rng.uniform(low, high)
    if wyaw_zero_p > 0.0 and rng.random() < wyaw_zero_p:
        c = c.copy()
        c[2] = 0.0
    return c
