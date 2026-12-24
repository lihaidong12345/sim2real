# M4 平台自持训练包 · PPO 训练（SB3，SubprocVecEnv；超参沿用 v1 train_ppo 实测组合）
# progress.csv 列与 v1 对齐（t_s,episodes,success_rate,fall_rate,mean_progress）——m4 runner 的
# progress 尾随逻辑可直接复用；mean_progress 语义 = 跟踪质量（reward.tracking_quality）。
# 用法（code/.venv）：python train_velocity.py --robot b2 --steps 600000 --workers 8 --out runs/m4_vel_b2_v1
#   [--seed 0] [--cfg-b64 <base64(JSON)>]——cfg JSON = {feature_probs, reward, dr, learning_rate, net}
#   （票 111：runner 经 base64 传配置，避开 PS5.1 原生参数引号转义；缺省 = 既有默认值；
#     net = 策略隐层宽度 [h0, h1]，票 130 候选③，默认 [64,64] 零变化）
import argparse
import base64
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from train_cfg import arch_label, mirror_sched_p, parse_cfg  # noqa: E402
import height_scan as hs  # noqa: E402  (票 130 刀 3：v3 扫描段单一来源)
import skill_prior  # noqa: E402  (票 189 刀 7：技能先验段维度单一来源)


def expand_init_obs_weights(sd: dict, new_obs_dim: int) -> dict:
    """票 189 刀 7：暖启动 obs 输入层零列扩展（policy/value 第一层权重按列补零，其余
    张量原样）。新增列零权重 → 扩展后初始前向与 init 策略在既有段逐位同（零影响
    初始化，可测性质见 test_t189d7_skill_prior）。new_obs_dim < 旧维 = 拒绝。"""
    import torch

    out = dict(sd)
    # SB3 state_dict 键带 mlp_extractor 前缀（policy/value 共居一器）；匹配两种键面
    for key in ("mlp_extractor.policy_net.0.weight", "mlp_extractor.value_net.0.weight",
                "policy_net.0.weight", "value_net.0.weight"):
        w = out.get(key)
        if w is None:
            continue
        old = int(w.shape[1])
        if new_obs_dim < old:
            raise ValueError(f"init obs_dim {old} > 训练 obs_dim {new_obs_dim}（不可收缩）")
        if new_obs_dim > old:
            pad = torch.zeros(int(w.shape[0]), new_obs_dim - old, dtype=w.dtype)
            out[key] = torch.cat([w, pad], dim=1)
    if "mlp_extractor.policy_net.0.weight" in out:
        probe = out["mlp_extractor.policy_net.0.weight"]
    elif "policy_net.0.weight" in out:
        probe = out["policy_net.0.weight"]
    else:
        raise ValueError("init ckpt 未找到 obs 输入层权重（非 MlpPolicy 2 隐层结构）")
    if int(probe.shape[1]) != new_obs_dim:
        raise ValueError("init ckpt obs 输入层扩展后维度不符")
    return out


def _reward_desc(r: dict) -> str:
    """manifest reward 描述串从实际权重生成（票 111：权重可配后描述不得再硬编码）。"""
    s2 = r["tracking_sigma2"]
    return (f"{r['w_track_lin']}*exp(-|v_xy-cmd_xy|^2/{s2})"
            f"+{r['w_track_ang']}*exp(-(wz-cmd_wyaw)^2/{s2})"
            f"+{r['w_upright']}*upright+{r['w_slip']}*slip+{r['w_torque']}*torque")


def export_policy_npz(model, out_dir: Path, robot_key: str, reward_cfg: dict | None = None,
                      seed: int | None = None):
    """SB3 PPO(MlpPolicy 2 隐层 tanh，宽度 cfg.net 可配) → 策略包三件套（票 119）：
    policy.npz + policy_manifest.json + policy_runtime.json（同版本同载体，机载计算单元）。
    manifest/runtime 字段从 robots/cmds/policy_runtime 权威来源取，不另立魔数。
    arch 从实际权重形状生成（票 130 候选③）；obs 契约不随宽度变（obs_version 仍由 obs_dim
    决定，票 124 惯例：47=v2、45 无字段=v1；票 130 刀 3：234=v3 = v2 前缀 + 187 点扫描段）。"""
    import torch

    from cmds import CMD_HIGH, CMD_LOW
    from gait_phase import runtime_dict
    from policy_runtime import ACTION_CLIP, CTRL_DT, CMD_AXES, write_policy_runtime
    from robots import get_robot

    robot = get_robot(robot_key)
    net = model.policy.mlp_extractor.policy_net
    a_net = model.policy.action_net
    W0, b0 = net[0].weight.detach().cpu().numpy().astype(np.float32), net[0].bias.detach().cpu().numpy().astype(np.float32)
    W1, b1 = net[2].weight.detach().cpu().numpy().astype(np.float32), net[2].bias.detach().cpu().numpy().astype(np.float32)
    W2, b2 = a_net.weight.detach().cpu().numpy().astype(np.float32), a_net.bias.detach().cpu().numpy().astype(np.float32)
    out_dir.mkdir(parents=True, exist_ok=True)
    np.savez(out_dir / "policy.npz", W0=W0, b0=b0, W1=W1, b1=b1, W2=W2, b2=b2)
    cmd_domain = {ax: [float(lo), float(hi)] for ax, lo, hi in zip(CMD_AXES, CMD_LOW, CMD_HIGH)}
    obs_dim = int(W0.shape[1])
    obs_layout = ["proj_gravity:3", "gyro/2:3", "cmd:3", "(q-stance)/0.5:12", "dq/5:12", "last_act:12"]
    if obs_dim >= 47:  # 票 124 刀 1：相位观测段（v2 契约；45 维旧包无 obs_version 字段=v1）
        obs_layout.append("gait_sin_cos:2")
    if obs_dim >= 47 + hs.SCAN_DIM:  # 票 130 刀 3：高度扫描段（v3 = v2 前缀 + 187 点扫描）
        obs_layout.append(f"height_scan_{hs.SCAN_NX}x{hs.SCAN_NY}:{hs.SCAN_DIM}")
    # 票 189 刀 7：技能先验尾段（v4 = v2 前缀 + 12 维教师动作；scan+skill 组合=246/v5）。
    # 组合判定按段位余量（skill 段 = obs_dim − 基础 47 − 扫描段），既有 45/47/234 路径
    # 余量 0 = 零变化。
    skill_seg = (obs_dim - 47 - (hs.SCAN_DIM if obs_dim >= 47 + hs.SCAN_DIM else 0)
                 if obs_dim >= 47 else 0)
    has_skill = skill_seg >= skill_prior.SKILL_DIM
    if has_skill:
        obs_layout.append(f"skill_prior:{skill_seg}")
    manifest = {
        "name": out_dir.name,
        "arch": arch_label([int(W0.shape[0]), int(W1.shape[0])]),
        "obs_dim": obs_dim, "act_dim": int(W2.shape[0]),
        "obs_version": (5 if (skill_seg and obs_dim >= 47 + hs.SCAN_DIM)
                        else 4 if has_skill
                        else 3 if obs_dim >= 47 + hs.SCAN_DIM
                        else 2 if obs_dim >= 47 else 1),
        "obs_layout": obs_layout,
        "act_scale": float(robot.act_scale), "action_clip": ACTION_CLIP,
        "ctrl_dt": CTRL_DT, "robot": robot.title, "format": "npz-float32",
        "task": "velocity-tracking", "cmd_domain": cmd_domain,
        "reward": _reward_desc(reward_cfg or {}),
        "reward_weights": dict(reward_cfg or {}),
    }
    if has_skill:  # 票 189 刀 7：技能先验段来源（教师 npz provenance）
        manifest["skill_prior"] = {"dim": int(skill_seg),
                                   "teacher_npz": (reward_cfg or {}).get("skill_npz", "")}
    if obs_dim >= 47:
        manifest["gait"] = runtime_dict()
    if obs_dim >= 47 + hs.SCAN_DIM:
        manifest["height_scan"] = hs.scan_params()
    if seed is not None:
        manifest["seed"] = int(seed)
    (out_dir / "policy_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")
    write_policy_runtime(out_dir, robot_key)
    device = next(net.parameters()).device
    x = torch.randn(4, W0.shape[1], device=device)
    with torch.no_grad():
        y_torch = a_net(torch.tanh(net[2](torch.tanh(net[0](x))))).cpu().numpy()
    y_np = np.tanh(np.tanh(x.cpu().numpy() @ W0.T + b0) @ W1.T + b1) @ W2.T + b2
    assert np.allclose(y_torch, y_np, atol=1e-4), "npz 前向与 torch 不一致"
    print(f"[train] 策略包已导出 {out_dir / 'policy.npz'}（前向自校验 OK）")


class SuccessRateCB:
    """SB3 BaseCallback：统计 terminal_result（success/fall/off_beam/drift），周期写 progress.csv。"""

    def __init__(self, out_dir: Path, window: int = 50, log_every_s: float = 30.0):
        from stable_baselines3.common.callbacks import BaseCallback

        outer = self

        class _CB(BaseCallback):
            def _on_step(self) -> bool:
                outer.model = self.model  # 票88 刀1：flush 时读 logger 最新指标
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
        self.fall_count = 0  # 票 113.1：累计跌倒数（terminal_result=fall；off_beam 出梁不计入跌倒）
        self.model = None

    def on_step(self, infos) -> None:
        for info in infos:
            tr = info.get("terminal_result")
            if tr:
                self.ep_count += 1
                if tr == "fall":
                    self.fall_count += 1
                self.rows.append((time.time() - self._t0, self.ep_count, tr,
                                  info.get("quality", 0.0), info.get("feature", "?")))
        if time.time() - self._last_log >= self.log_every_s and self.rows:
            self._last_log = time.time()
            self.flush()

    def _logger_value(self, suffix: str) -> float | None:
        """SB3 logger 最新值（键形如 rollout/ep_rew_mean、train/loss；无值返回 None）。票88 刀1。"""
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
        bad = sum(1 for r in recent if r[2] in ("fall", "off_beam")) / len(recent)
        quality = float(np.mean([r[3] for r in recent]))
        ep_rew = self._logger_value("ep_rew_mean")
        loss = self._logger_value("loss")
        csv_path = self.out_dir / "progress.csv"
        new = not csv_path.exists()
        with open(csv_path, "a", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            if new:
                # 票88 刀1：列尾追加 ep_rew_mean/loss（与 v1 train_ppo.py 同序，旧 5 列 CSV 兼容）
                # 票 113.1：再追加 steps/fall_count 训练遥测两列（列尾追加=旧 CSV/旧读者零破坏；
                # steps=model.num_timesteps 供步频派生，fall_count=累计跌倒数供监控直读）
                w.writerow(["t_s", "episodes", "success_rate", "fall_rate", "mean_progress", "ep_rew_mean", "loss",
                            "steps", "fall_count"])
            steps = getattr(self.model, "num_timesteps", None)
            w.writerow([round(self.rows[-1][0], 1), self.ep_count, round(succ, 3), round(bad, 3), round(quality, 3),
                        "" if ep_rew is None else round(ep_rew, 3), "" if loss is None else round(loss, 5),
                        "" if steps is None else steps, self.fall_count])
        print(f"[train] ep={self.ep_count} success={succ:.0%} fall/off_beam={bad:.0%} quality={quality:.2f}", flush=True)


class MirrorSchedCB:
    """票 189 刀 47：镜像课程退火回调——dr.mirror_sched 在场时按全局步数钟把曲线值
    推送到全部 worker（venv.env_method("set_mirror_p")；推送粒度 1000 步=退火斜率
    误差 ≤1000/ramp_steps，远小于逐回合伯努利噪声；曲线求值=mirror_sched_p 单一
    来源）。缺席时零构造零推送=既有路径零变化。"""

    PUSH_EVERY = 1000

    def __init__(self, venv, sched: dict):
        from stable_baselines3.common.callbacks import BaseCallback

        outer = self

        class _CB(BaseCallback):
            def _on_step(self) -> bool:
                outer.push(int(self.model.num_timesteps))
                return True

        self.cb = _CB()
        self.venv = venv
        self.sched = sched
        self._last_t: int | None = None
        self.pushes = 0

    def push(self, t: int) -> None:
        if self._last_t is not None and t - self._last_t < self.PUSH_EVERY:
            return
        self.venv.env_method("set_mirror_p", mirror_sched_p(self.sched, t))
        self._last_t = t
        self.pushes += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=("b2", "go2"), default="b2")
    ap.add_argument("--steps", type=int, default=600_000)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", type=str, required=True, help="相对本包的输出目录，如 runs/m4_vel_b2_v1")
    ap.add_argument("--ckpt-every", type=int, default=200_000)
    ap.add_argument("--init", type=str, default="",
                    help="可选：SB3 model.zip 暖启动（诊断/微调用；缺省=从零训练，行为零变化）")
    ap.add_argument("--init-expand", action="store_true",
                    help="票 189 刀 7：--init ckpt obs 输入层零列扩展（ckpt obs_dim < 训练 "
                         "obs_dim 时，policy/value 输入层新增列零权重=初始前向逐位同 init "
                         "策略；缺省关=既有严格加载零变化）")
    ap.add_argument("--cfg-b64", type=str, default="",
                    help="票 111 训练配置 JSON 的 base64（feature_probs/reward/dr/learning_rate）；空 = 全默认")
    ap.add_argument("--scenes", type=str, default="",
                    help="票 189 场景域混训：逗号分隔 'scene[:dog_cfg]' 列表（如 "
                         "'hautefort_scan,kannonzaki:dog_stress.json'），worker 按序 round-robin；"
                         "特殊项 'proc' = 程序化地形域伪场景（票 189 刀 3 混合轮换，"
                         "该 worker 走既有 VelocityTrackingEnv 路径）；"
                         "空 = 既有程序化地形域零变化")
    args = ap.parse_args()
    out_dir = (PKG_DIR / args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.cfg_b64:
        raw_cfg = json.loads(base64.b64decode(args.cfg_b64).decode("utf-8"))
    else:
        raw_cfg = None
    cfg = parse_cfg(raw_cfg)  # 权威解析（越界即 ValueError），train_meta 记录已定值
    # 票 189 刀 42：训练侧 drx 接线修正——env 侧改传 raw dr 做单次权威解析。
    # parse_cfg 返回的 dr 是已解析字典（缺省注入 f1_p=1.0），再喂 parse_dr 会撞
    # 刀 21 F1 fail-fast（P0 形 dr={} 无 F1 轴的配置自刀 21 起双重解析即误触发，
    # 本刀首个 P0 基座训练暴露）。raw dr 与已解析 dr 逐值等价（d31a 系谱 diff 验证）。
    raw_dr = raw_cfg.get("dr") if isinstance(raw_cfg, dict) else None

    import torch
    from torch import nn

    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import SubprocVecEnv

    from env_velocity import VelocityTrackingEnv
    from robots import get_robot

    robot = get_robot(args.robot)

    # 票 189：场景域混训（world 单变量刀）——'scene[:dog_cfg]' 列表 worker round-robin；
    # reward/dr 配方原样进 SceneVelocityEnv（票 189 reward_cfg 透传），课程/槽位地形在
    # 场景模式自动失效（extra_worldbody 非 None 时 env 内恒关）。空列表 = 既有程序化域。
    # 票 189 刀 3：特殊项 'proc' = 程序化地形域伪场景（混合轮换 scene+程序化 50/50），
    # 该 worker 走既有 VelocityTrackingEnv 路径原样（feature_probs 课程域）；令牌避碰
    # 面如实注：assets/scenes 无同名场景，若未来入库 'proc' 场景须换令牌。
    scene_spec = [s for s in (x.strip() for x in args.scenes.split(",")) if s]
    PROC_SCENE = "proc"

    def make_env(rank: int):
        def _f():
            spec = scene_spec[rank % len(scene_spec)] if scene_spec else None
            if spec is None or spec == PROC_SCENE:
                env = VelocityTrackingEnv(robot=args.robot, seed=args.seed * 100 + rank,
                                          feature_probs=cfg["feature_probs"],
                                          reward_cfg=cfg["reward"], dr_cfg=raw_dr,
                                          # 票 189 刀 42：训练侧 drx 接线（缺省零变化）——cfg 无 drx
                                          # 时 None/全零等价，构造器 parse_drx 缺省双 0 不建缓冲不抽噪
                                          drx_cfg=cfg.get("drx"),
                                          # 复盘 A2：课程世界必须是纯 hfield（env 内同样强制关 plane）
                                          floor=not cfg["reward"]["terrain_curriculum"])
            else:
                from env_scene import SceneVelocityEnv
                name, _, dog_cfg = spec.partition(":")
                env = SceneVelocityEnv(robot=args.robot, scene=name, dog_cfg=dog_cfg or None,
                                       seed=args.seed * 100 + rank,
                                       reward_cfg=cfg["reward"], dr_cfg=raw_dr,
                                       # 票 189 刀 42：训练侧 drx 接线（缺省零变化，同程序化分支）
                                       drx_cfg=cfg.get("drx"))
            return Monitor(env, str(out_dir / f"monitor_{rank}.csv"))
        return _f

    venv = SubprocVecEnv([make_env(i) for i in range(args.workers)], start_method="spawn")
    success_cb = SuccessRateCB(out_dir)
    ckpt_cb = CheckpointCallback(save_freq=max(1, args.ckpt_every // args.workers), save_path=str(out_dir / "ckpt"),
                                 name_prefix="ppo", save_vecnormalize=False)
    # 票 189 刀 47：镜像课程退火回调（dr.mirror_sched 在场才构造；env 构造期即 p0，
    # 此处 t=0 显式推送对齐钟零点；缺席=零构造零回调零变化）。曲线不跨 --steps 时
    # 仅如实注（冒烟短跑全程 hold 相=p0，与恒镜像域冒烟先例同带可比）。
    sched_cb = MirrorSchedCB(venv, cfg["dr"]["mirror_sched"]) \
        if cfg["dr"]["mirror_sched"] is not None else None
    if sched_cb is not None:
        sched = cfg["dr"]["mirror_sched"]
        if args.steps < sched["hold_steps"] + sched["ramp_steps"]:
            print(f"[train] 如实注：--steps {args.steps} < hold+ramp "
                  f"{sched['hold_steps'] + sched['ramp_steps']}（schedule 不跨全程，末段停于 "
                  f"p={mirror_sched_p(sched, args.steps):.4f}）", flush=True)
        sched_cb.push(0)
        print(f"[train] 镜像课程退火回调已挂（p0={sched['p0']} p1={sched['p1']} "
              f"hold={sched['hold_steps']} ramp={sched['ramp_steps']}）", flush=True)

    model = PPO(
        "MlpPolicy", venv, seed=args.seed, verbose=1,
        policy_kwargs={"net_arch": list(cfg["net"]), "activation_fn": nn.Tanh},
        learning_rate=cfg["learning_rate"], n_steps=125, batch_size=500, n_epochs=10,
        gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=0.003, vf_coef=0.5, max_grad_norm=1.0,
    )
    if args.init:
        # 复盘 B1 诊断：暖启动（从平面策略初始化）——区分「接触表示不可学」与
        # 「从零探索掉进站立吸引子」；权重继承，优化器/回合计账按新训练重置。
        init_path = Path(args.init)
        if not init_path.is_absolute():
            init_path = PKG_DIR / init_path
        if args.init_expand:
            # 票 189 刀 7：obs 契约扩展暖启动——按 init 自身契约载入（不挂本训练 venv，
            # 避免 SB3 对输入层形状先报严格加载错），输入层零列扩展后继承（零影响
            # 初始化：初始前向与 init 策略在既有段逐位同）。
            loaded = PPO.load(str(init_path), device="cpu")
            try:
                model.policy.load_state_dict(
                    expand_init_obs_weights(loaded.policy.state_dict(),
                                            int(model.observation_space.shape[0])))
            except RuntimeError as e:
                raise ValueError(
                    f"暖启动扩展失败：--init {init_path.name} 与 cfg.net={cfg['net']} 结构不一致"
                    "（仅 obs 输入层可零列扩展，宽度不同的其余层不可继承）") from e
        else:
            try:
                loaded = PPO.load(str(init_path), env=venv, device="cpu")
            except ValueError as e:
                # 票 189 刀 14 修正：w_act_l2>0 时 env.action_space 放宽到 ±100，B4 init
                # 的 ±1 空间与训练 venv 不符；policy 权重形状与动作边界无关 → 按无 env
                # 载入后仅继承 policy（优化器仍重置，与既有 --init 语义一致）。
                if "Action spaces do not match" not in str(e):
                    raise
                loaded = PPO.load(str(init_path), device="cpu")
            try:
                model.policy.load_state_dict(loaded.policy.state_dict())
            except RuntimeError as e:
                raise ValueError(
                    f"暖启动失败：--init {init_path.name} 的网络结构与 cfg.net={cfg['net']} 不一致"
                    "（宽度不同的权重不可继承，须 fresh 训练或换同宽模型）") from e
        print(f"[train] 暖启动自 {init_path}（policy 权重继承，优化器重置"
              + ("；obs 输入层零列扩展" if args.init_expand else "") + "）", flush=True)
    t0 = time.time()
    cbs = [ckpt_cb, success_cb.cb] + ([sched_cb.cb] if sched_cb is not None else [])
    model.learn(total_timesteps=args.steps, callback=cbs)
    model.save(str(out_dir / "model"))
    export_policy_npz(model, out_dir, args.robot, reward_cfg=cfg["reward"], seed=args.seed)
    success_cb.flush()
    meta = {"robot": args.robot, "steps": args.steps, "seed": args.seed, "workers": args.workers,
            "scenes": scene_spec, "feature_probs": cfg["feature_probs"], "reward": cfg["reward"], "dr": cfg["dr"],
            "learning_rate": cfg["learning_rate"], "net": cfg["net"],
            "wall_time_s": round(time.time() - t0, 1),
            "final": success_cb.rows[-1] if success_cb.rows else None}
    (out_dir / "train_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    venv.close()
    print(f"[train] 完成 {args.steps} 步（{meta['wall_time_s']}s），模型在 {out_dir / 'model.zip'}")


if __name__ == "__main__":
    main()
