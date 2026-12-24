# M4 I3 · 通过率评估：未训练基线 vs 训练后，同一地形套件对比（M4 验收①）
# 套件 = 5 特征 × N 回合，固定种子可复现；输出 JSON + 对比图 + 渲染帧
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

M4_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(M4_DIR))

EVAL_FEATURES = ("flat", "ramp", "stairs", "rough", "mixed")


def load_policy(kind: str, model_dir: Path | None):
    """kind: 'random'(未训练基线) | 'trained'(SB3 模型)。返回 act_fn(obs)->action。"""
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv

    from env_b2 import B2TerrainEnv

    if kind == "random":
        dummy = DummyVecEnv([lambda: B2TerrainEnv(seed=991, feature_probs={"flat": 1.0})])
        model = PPO("MlpPolicy", dummy, seed=991,
                    policy_kwargs={"net_arch": [64, 64], "activation_fn": torch.nn.Tanh})
        model = model.policy.to("cpu")
        model.eval()

        def act(obs, det=True):
            with torch.no_grad():
                return model(torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0),
                             deterministic=det)[0].numpy()[0]
        return act, "untrained-random-init"
    if kind == "trained":
        model = PPO.load(str(model_dir / "model"), device="cpu")
        model.policy.eval()

        def act(obs, det=True):
            with torch.no_grad():
                return model.policy(torch.as_tensor(obs, dtype=torch.float32).unsqueeze(0),
                                    deterministic=det)[0].numpy()[0]
        return act, f"sb3:{model_dir.name}"
    raise ValueError(kind)


def run_suite(act_fn, seed0: int, episodes_per_feature: int, render_dir: Path | None = None):
    from env_b2 import B2TerrainEnv

    env = B2TerrainEnv(seed=4242, feature_probs={k: 1.0 for k in EVAL_FEATURES})
    rows = []
    for fi, feat in enumerate(EVAL_FEATURES):
        for ep in range(episodes_per_feature):
            seed = seed0 + fi * 1000 + ep
            obs, info = env.reset(seed=seed, options={"feature": feat})
            t0 = time.perf_counter()
            steps = 0
            result, prog = "timeout", 0.0
            while True:
                obs, r, term, trunc, info = env.step(act_fn(obs))
                steps += 1
                if term or trunc:
                    result = info.get("terminal_result", "timeout")
                    prog = info["progress"]
                    break
            rows.append({"feature": feat, "ep": ep, "seed": seed, "result": result,
                         "progress": round(prog, 3), "steps": steps,
                         "sim_s": round(steps * 0.02, 1)})
            if feat == "mixed" and render_dir is not None and ep < 2:
                render_dir.mkdir(parents=True, exist_ok=True)
                (render_dir / f"trained_mixed_ep{ep}.png").write_bytes(_png_bytes(env.render_frame()))
    return rows


def _png_bytes(arr) -> bytes:
    import io

    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(arr).save(buf, format="PNG")
    return buf.getvalue()


def summarize(rows: list[dict]) -> dict:
    out = {"overall_pass": 0.0, "per_feature": {}}
    n = len(rows)
    if n == 0:
        return out
    out["overall_pass"] = sum(1 for r in rows if r["result"] == "success") / n
    out["mean_progress"] = float(np.mean([r["progress"] for r in rows]))
    for feat in EVAL_FEATURES:
        sub = [r for r in rows if r["feature"] == feat]
        if sub:
            out["per_feature"][feat] = {
                "pass": sum(1 for r in sub if r["result"] == "success") / len(sub),
                "fall": sum(1 for r in sub if r["result"] == "fall") / len(sub),
                "mean_progress": float(np.mean([r["progress"] for r in sub])),
            }
    return out


def draw_compare(summary: dict, out_dir: Path, episodes: int, seed: int):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    feats = list(EVAL_FEATURES)
    x = np.arange(len(feats) + 1)
    base = [summary["random"]["per_feature"][f]["pass"] for f in feats] + [summary["random"]["overall_pass"]]
    train = [summary["trained"]["per_feature"][f]["pass"] for f in feats] + [summary["trained"]["overall_pass"]]
    fig, ax = plt.subplots(figsize=(8.6, 4.8))
    ax.bar(x - 0.18, base, 0.36, label="未训练基线 (random init)")
    ax.bar(x + 0.18, train, 0.36, label="训练后 (PPO)")
    ax.set_xticks(x, feats + ["overall"])
    ax.set_ylim(0, 1.18)
    ax.set_yticks(np.arange(0, 1.01, 0.2))
    ax.set_ylabel("通过率")
    ax.set_title(f"M4 地形通过性：训练前后对比（{episodes} 回合/特征, seed={seed}）")
    for xi, (b, t) in enumerate(zip(base, train)):
        ax.text(xi - 0.18, b + 0.02, f"{b:.0%}", ha="center", fontsize=8)
        ax.text(xi + 0.18, t + 0.02, f"{t:.0%}", ha="center", fontsize=8, fontweight="bold")
    ax.legend(loc="upper left", bbox_to_anchor=(0.60, 1.0), framealpha=0.95)
    fig.tight_layout()
    fig.savefig(out_dir / "eval_compare.png", dpi=120)
    print(f"[eval] 对比图已更新 {out_dir / 'eval_compare.png'}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", type=str, default="runs/m4_ppo_v1")
    ap.add_argument("--out", type=str, default="eval_out")
    ap.add_argument("--episodes", type=int, default=20)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--plot-only", action="store_true", help="仅从 eval_metrics.json 重绘图")
    args = ap.parse_args()
    model_dir = (M4_DIR / args.model).resolve()
    out_dir = (M4_DIR / args.out).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.plot_only:
        data = json.loads((out_dir / "eval_metrics.json").read_text(encoding="utf-8"))
        draw_compare(data["summary"], out_dir, data["episodes_per_feature"], data["seed"])
        return

    all_rows, summary = {}, {}
    for kind in ("random", "trained"):
        act_fn, label = load_policy(kind, model_dir)
        rows = run_suite(act_fn, args.seed, args.episodes, render_dir=out_dir)
        all_rows[kind] = rows
        summary[kind] = {"label": label, **summarize(rows)}
        print(f"[eval] {label}: overall pass = {summary[kind]['overall_pass']:.0%}, "
              f"mean progress = {summary[kind]['mean_progress']:.2f}")

    (out_dir / "eval_metrics.json").write_text(
        json.dumps({"seed": args.seed, "episodes_per_feature": args.episodes,
                    "features": list(EVAL_FEATURES), "summary": summary,
                    "rows": all_rows}, ensure_ascii=False, indent=2), encoding="utf-8")

    draw_compare(summary, out_dir, args.episodes, args.seed)
    print(f"[eval] 指标与图已存 {out_dir}")


if __name__ == "__main__":
    main()
