# M4 平台自持训练包 · 域内技能先验（票 189 刀 7，候选⑤）
# 教师策略（冻结 npz：零 fall+wyaw 活的域内技能 ckpt）在环境内并行闭环——每控制步以
# 教师自身上一动作为上下文做一次前向，其 12 维动作作为学生 obs 尾段（skill prior 段）。
# 定位 = 域内技能以 obs 层输入形态复用（d6 预案第四支：组合缺口收敛于闭环反馈面——
# 学生在每个跟随器态都能看到技能的稳定机动计划，不做现役晋升）。
# 纯 numpy（不 import mujoco，后端 pytest 可直接单测）；前向式与
# eval_scene_loop.forward_npz 逐字同式（2 隐层 tanh→tanh→线性），数值一致性由
# test_t189d7_skill_prior 锚定（本模块不 import 评测编排模块，保持 env 依赖图干净）。
import numpy as np

SKILL_DIM = 12  # 教师动作维度 = 执行器数（B2/Go2 同 12；npz W2 行数即判据）


class SkillPrior:
    """冻结教师策略（npz 三层前向）。obs_dim/act_dim 从权重形状读取，构造即校验。"""

    def __init__(self, W0, b0, W1, b1, W2, b2, source: str = ""):
        self.W0, self.b0, self.W1, self.b1 = W0, b0, W1, b1
        self.W2, self.b2 = W2, b2
        self.obs_dim = int(W0.shape[1])
        act_dim = int(W2.shape[0])
        if act_dim != SKILL_DIM:
            raise ValueError(f"skill npz act_dim={act_dim} ≠ {SKILL_DIM}（动作段维度不符）")
        self.source = str(source)

    def forward(self, obs: np.ndarray) -> np.ndarray:
        """npz 同式前向（eval_scene_loop.forward_npz 逐字同式）；obs_dim 不符即 ValueError。"""
        o = np.asarray(obs)
        if o.shape[-1] != self.obs_dim:
            raise ValueError(f"skill 输入 obs_dim={o.shape[-1]} ≠ 权重 obs_dim={self.obs_dim}")
        h = np.tanh(o @ self.W0.T + self.b0)
        h = np.tanh(h @ self.W1.T + self.b1)
        return h @ self.W2.T + self.b2


def load(path: str) -> SkillPrior:
    """从 npz 装载教师（缺键/文件缺失自然抛错；env 装载时 fail-fast，解析侧不查盘）。"""
    z = np.load(path)
    keys = ("W0", "b0", "W1", "b1", "W2", "b2")
    missing = [k for k in keys if k not in z]
    if missing:
        raise ValueError(f"skill npz 缺键 {missing}（须为 policy.npz 三件套）")
    return SkillPrior(*[z[k] for k in keys], source=str(path))
