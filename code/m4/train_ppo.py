# M4 I2 · PPO 训练（SB3，8 并行 MuJoCo 子进程环境）
# 训练风格参考 legged_gym / unitree_rl_gym：动作=关节位置偏移，obs 固定尺度（不用 VecNormalize，便于策略包导出）
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

M4_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(M4_DIR))


def export_policy_npz(model, out_dir: Path):
    """SB3 PPO(MlpPolicy [64,64] tanh) → npz 权重包（网关/真机侧 numpy 前向，部署不依赖 SB3）。"""
    import torch

    net = model.policy.mlp_extractor.policy_net
    a_net = model.policy.action_net
    W0, b0 = net[0].weight.detach().cpu().numpy().astype(np.float32), net[0].bias.detach().cpu().numpy().astype(np.float32)
    W1, b1 = net[2].weight.detach().cpu().numpy().astype(np.float32), net[2].bias.detach().cpu().numpy().astype(np.float32)
    W2, b2 = a_net.weight.detach().cpu().numpy().astype(np.float32), a_net.bias.detach().cpu().numpy().astype(np.float32)
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savez(out_dir / "policy.npz", W0=W0, b0=b0, W1=W1, b1=b1, W2=W2, b2=b2)
    manifest = {
        "name": out_dir.name,
        "arch": "mlp_64_64_tanh",
        "obs_dim": int(W0.shape[1]), "act_dim": int(W2.shape[0]),
        "obs_layout": ["proj_gravity:3", "gyro/2:3", "cmd:3", "(q-stance)/0.5:12", "dq/5:12", "last_act:12"],
        "act_scale": 0.4, "action_clip": 1.0,
        "ctrl_dt": 0.02, "robot": "unitree_b2", "format": "npz-float32",
    }
    (out_dir / "policy_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    # 自校验：npz 前向 vs torch 前向（对齐设备）
    device = next(net.parameters()).device
    x = torch.randn(4, W0.shape[1], device=device)
    with torch.no_grad():
        y_torch = a_net(torch.tanh(net[2](torch.tanh(net[0](x))))).cpu().numpy()
    y_np = np.tanh(np.tanh(x.cpu().numpy() @ W0.T + b0) @ W1.T + b1) @ W2.T + b2
    assert np.allclose(y_torch, y_np, atol=1e-4), "npz 前向与 torch 不一致"
    print(f"[train] 策略包已导出 {out_dir / 'policy.npz'}（前向自校验 OK）")


def forward_npz(npz: dict, obs: np.ndarray) -> np.ndarray:
    h = np.tanh(obs @ npz["W0"].T + npz["b0"])
    h = np.tanh(h @ npz["W1"].T + npz["b1"])
    return h @ npz["W2"].T + npz["b2"]


class SuccessRateCB:
    """SB3 BaseCallback：统计 terminal_result（success/fall/timeout），周期写 progress.csv。

    票88 刀1：补 loss/ep_rew 列（学习曲线数据源）——取值=写行时刻 SB3 logger 最新值
    （rollout/ep_rew_mean、train/loss，首个 rollout 前无值写空串，后端按 null 解析）。"""

    def __init__(self, out_dir: Path, window: int = 50, log_every_s: float = 30.0):
        from stable_baselines3.common.callbacks import BaseCallback

        outer = self

        class _CB(BaseCallback):
            def _on_step(self) -> bool:
                outer.model = self.model  # flush 时读 logger 最新指标
                outer.on_step(self.locals.get("infos", []))
                return True

        self.cb = _CB()
        self.out_dir = out_dir
        self.window = window
        self.log_every_s = log_every_s
        self._t0 = time.time()
        self._last_log = 0.0
        self.rows: list[tuple] = []
        self.ep_count = 0
        self.model = None

    def on_step(self, infos) -> None:
        for info in infos:
            tr = info.get("terminal_result")
            if tr:
                self.ep_count += 1
                self.rows.append((time.time() - self._t0, self.ep_count, tr,
                                  info.get("progress", 0.0), info.get("feature", "?")))
        if time.time() - self._last_log >= self.log_every_s and self.rows:
            self._last_log = time.time()
            self.flush()

    def _logger_value(self, suffix: str) -> float | None:
        """SB3 logger 最新值（键形如 rollout/ep_rew_mean、train/loss；无值返回 None）。"""
        n2v = getattr(getattr(self.model, "logger", None), "name_to_value", {}) or {}
        for k, v in n2v.items():
            if k.split("/")[-1] == suffix and v is not None:
                return float(v)
        return None

    def flush(self):
        if not self.rows:
            return
        self.out_dir.mkdir(parents=True, exist_ok=True)
        recent = self.rows[-self.window:]
        succ = sum(1 for r in recent if r[2] == "success") / len(recent)
        fall = sum(1 for r in recent if r[2] == "fall") / len(recent)
        prog = float(np.mean([r[3] for r in recent]))
        ep_rew = self._logger_value("ep_rew_mean")
        loss = self._logger_value("loss")
        csv_path = self.out_dir / "progress.csv"
        new = not csv_path.exists()
        with open(csv_path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["t_s", "episodes", "success_rate", "fall_rate", "mean_progress", "ep_rew_mean", "loss"])
            w.writerow([round(self.rows[-1][0], 1), self.ep_count, round(succ, 3), round(fall, 3), round(prog, 3),
                        "" if ep_rew is None else round(ep_rew, 3), "" if loss is None else round(loss, 5)])
        print(f"[train] ep={self.ep_count} success={succ:.0%} fall={fall:.0%} progress={prog:.2f}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=3_000_000)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", type=str, default="runs/m4_ppo_v1")
    ap.add_argument("--ckpt-every", type=int, default=500_000)
    args = ap.parse_args()
    out_dir = (M4_DIR / args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    import torch
    from torch import nn

    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import SubprocVecEnv

    from env_b2 import B2TerrainEnv

    def make_env(rank: int):
        def _f():
            env = B2TerrainEnv(seed=args.seed * 100 + rank,
                               feature_probs={"flat": 1.0, "ramp": 1.2, "stairs": 1.5, "rough": 1.2})
            return Monitor(env, str(out_dir / f"monitor_{rank}.csv"))
        return _f

    venv = SubprocVecEnv([make_env(i) for i in range(args.workers)], start_method="spawn")
    success_cb = SuccessRateCB(out_dir)
    ckpt_cb = CheckpointCallback(save_freq=max(1, args.ckpt_every // args.workers), save_path=str(out_dir / "ckpt"),
                                 name_prefix="ppo", save_vecnormalize=False)

    model = PPO(
        "MlpPolicy", venv, seed=args.seed, verbose=1,
        policy_kwargs={"net_arch": [64, 64], "activation_fn": nn.Tanh},
        learning_rate=3e-4, n_steps=125, batch_size=500, n_epochs=10,
        gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.003, vf_coef=0.5, max_grad_norm=1.0,
    )
    t0 = time.time()
    model.learn(total_timesteps=args.steps, callback=[ckpt_cb, success_cb.cb])
    model.save(str(out_dir / "model"))
    export_policy_npz(model, out_dir)
    success_cb.flush()
    meta = {"steps": args.steps, "seed": args.seed, "workers": args.workers,
            "wall_time_s": round(time.time() - t0, 1),
            "final": success_cb.rows[-1] if success_cb.rows else None}
    (out_dir / "train_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    venv.close()
    print(f"[train] 完成 {args.steps} 步（{meta['wall_time_s']}s），模型在 {out_dir / 'model.zip'}")


if __name__ == "__main__":
    main()
