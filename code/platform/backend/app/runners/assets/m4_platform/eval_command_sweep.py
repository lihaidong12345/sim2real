# M4 平台自持训练包 · 指令扫描评估（票据 22 验收 A3/A4）
# 扫描网格 vx{0.1,0.5,0.9} × vy{-0.4,0,0.4} × wyaw{-0.6,0,0.6}（平地）→ 成功率/跟踪 RMS 逐格统计；
# 低摩擦档（打滑恢复）：friction=0.35 flat+rough；narrow 通过率：窄梁特征 10 回合。
# --compare 模式：合并多份 sweep json → 对比图/表 PNG+MD（B2/Go2/旧策略对照）。
# 用法（code/.venv）：python eval_command_sweep.py --robot b2 --policy runs/m4_vel_b2_v1/policy.npz \
#   --out <dir>    |    python eval_command_sweep.py --compare a.json b.json --out <dir>
import argparse
import json
import sys
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

import height_scan as hs  # noqa: E402  (票 130 刀 3：obs 契约分派)

GRID_VX = (0.1, 0.5, 0.9)
GRID_VY = (-0.4, 0.0, 0.4)
GRID_WYAW = (-0.6, 0.0, 0.6)


def forward_npz(npz: dict, obs: np.ndarray) -> np.ndarray:
    h = np.tanh(obs @ npz["W0"].T + npz["b0"])
    h = np.tanh(h @ npz["W1"].T + npz["b1"])
    return h @ npz["W2"].T + npz["b2"]


def run_episode(env, npz: dict, seed: int, feature: str, cmd=None) -> dict:
    obs, info = env.reset(seed=seed, options={"feature": feature, **({"cmd": cmd} if cmd else {})})
    while True:
        obs, _r, term, trunc, info = env.step(np.clip(forward_npz(npz, obs), -1, 1))
        if term or trunc:
            break
    return {"result": info.get("terminal_result", "timeout"),
            "rms": info.get("rms_final", info.get("rms", float("inf")))}


def _agg(rows: list[dict]) -> dict:
    return {"episodes": len(rows),
            "success_rate": sum(1 for r in rows if r["result"] == "success") / len(rows),
            "mean_rms": float(np.mean([r["rms"] for r in rows])) if rows else float("inf"),
            "falls": sum(1 for r in rows if r["result"] == "fall"),
            "off_beam": sum(1 for r in rows if r["result"] == "off_beam")}


def run_sweep(args) -> dict:
    from env_velocity import VelocityTrackingEnv

    # 票 124/130 契约双兼容：obs 维度即判据（47=相位 / 234=相位+高度扫描）→ env 同口径出 obs
    obs_dim = int(NPZ["W0"].shape[1])
    rc = {}
    if obs_dim >= 47:
        rc["gait_phase"] = True
    if obs_dim >= 47 + hs.SCAN_DIM:
        rc["height_scan"] = True  # box 世界无网格 → 扫描段恒零（平地假设）
    env = VelocityTrackingEnv(robot=args.robot, friction_range=(0.5, 1.25), reward_cfg=rc or None)
    cells = []
    for vx in GRID_VX:
        for vy in GRID_VY:
            for wyaw in GRID_WYAW:
                rows = [run_episode(env, NPZ, args.seed + i, "flat", cmd=[vx, vy, wyaw])
                        for i in range(args.episodes)]
                cells.append({"vx": vx, "vy": vy, "wyaw": wyaw, **_agg(rows)})
    lf_env = VelocityTrackingEnv(robot=args.robot, friction_range=(args.low_friction, args.low_friction),
                                 reward_cfg=rc)
    lf_rows = ([run_episode(lf_env, NPZ, args.seed + 900 + i, "flat") for i in range(5)]
               + [run_episode(lf_env, NPZ, args.seed + 950 + i, "rough") for i in range(5)])
    low_friction = {"friction": args.low_friction, **_agg(lf_rows)}
    nz_rows = [run_episode(env, NPZ, args.seed + 800 + i, "narrow") for i in range(10)]
    narrow = _agg(nz_rows)
    return {"label": args.label, "robot": args.robot, "episodes_per_cell": args.episodes,
            "grid": {"vx": list(GRID_VX), "vy": list(GRID_VY), "wyaw": list(GRID_WYAW)},
            "cells": cells, "low_friction": low_friction, "narrow": narrow,
            "overall": {"success_rate": float(np.mean([c["success_rate"] for c in cells])),
                        "mean_rms": float(np.mean([c["mean_rms"] for c in cells]))}}


def _set_cn_font(plt):
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


def draw_heatmap(data: dict, out_dir: Path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _set_cn_font(plt)
    grid = {(c["vx"], c["wyaw"]): c for c in data["cells"] if c["vy"] == 0.0}
    mat = np.zeros((len(GRID_WYAW), len(GRID_VX)))
    for i, vx in enumerate(GRID_VX):
        for j, wy in enumerate(GRID_WYAW):
            mat[len(GRID_WYAW) - 1 - j, i] = grid[(vx, wy)]["success_rate"]
    fig, ax = plt.subplots(figsize=(6.4, 4.6))
    im = ax.imshow(mat, vmin=0, vmax=1, cmap="RdYlGn")
    ax.set_xticks(range(len(GRID_VX)), [f"vx={v}" for v in GRID_VX])
    ax.set_yticks(range(len(GRID_WYAW)), [f"wyaw={w}" for w in reversed(GRID_WYAW)])
    for i in range(len(GRID_VX)):
        for j, wy in enumerate(GRID_WYAW):
            c = grid[(GRID_VX[i], wy)]
            ax.text(i, len(GRID_WYAW) - 1 - j, f"{c['success_rate']:.0%}\nRMS {c['mean_rms']:.2f}",
                    ha="center", va="center", fontsize=9)
    ax.set_title(f"指令扫描成功率（vy=0 切片）· {data['label']}")
    fig.colorbar(im, ax=ax, label="成功率")
    fig.tight_layout()
    name = f"sweep_heatmap_{data['label']}.png"
    fig.savefig(out_dir / name, dpi=120)
    print(f"[eval] 热力图已存 {out_dir / name}")


def draw_compare(datas: list[dict], out_dir: Path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    _set_cn_font(plt)
    labels = [d["label"] for d in datas]
    metrics = [("overall", "success_rate", "扫描成功率"),
               ("overall", "mean_rms", "平均跟踪 RMS"),
               ("low_friction", "success_rate", "低摩擦档成功率"),
               ("narrow", "success_rate", "窄梁通过率")]
    fig, axes = plt.subplots(1, 4, figsize=(15, 3.8))
    for ax, (sec, key, title) in zip(axes, metrics):
        vals = [float(d.get(sec, {}).get(key, np.nan)) for d in datas]
        bars = ax.bar(range(len(datas)), vals, 0.55, color="#3d9e8e")
        ax.set_xticks(range(len(datas)), labels, fontsize=8, rotation=12)
        ax.set_title(title, fontsize=10)
        for b, v in zip(bars, vals):
            if np.isfinite(v):
                ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.2f}", ha="center", va="bottom", fontsize=9)
    fig.suptitle("指令扫描评估对比（平地网格 27 格 / 低摩擦 0.35 / 窄梁）")
    fig.tight_layout()
    out = out_dir / "sweep_compare.png"
    fig.savefig(out, dpi=120)
    lines = ["| 策略 | 扫描成功率 | 平均RMS | 低摩擦成功率 | 窄梁通过率 |",
             "|---|---|---|---|---|"]
    for d in datas:
        lines.append(f"| {d['label']} | {d['overall']['success_rate']:.0%} | {d['overall']['mean_rms']:.2f} "
                     f"| {d['low_friction']['success_rate']:.0%} | {d['narrow']['success_rate']:.0%} |")
    (out_dir / "sweep_compare.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"[eval] 对比图/表已存 {out}")


def main():
    global NPZ
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=("b2", "go2"), default="b2")
    ap.add_argument("--policy", type=str, help="policy.npz 路径（相对本包或绝对）")
    ap.add_argument("--label", type=str, default=None)
    ap.add_argument("--out", type=str, required=True)
    ap.add_argument("--episodes", type=int, default=2)
    ap.add_argument("--seed", type=int, default=2026)
    ap.add_argument("--low-friction", type=float, default=0.35)
    ap.add_argument("--compare", nargs="+", help="对比模式：合并多份 sweep json")
    args = ap.parse_args()
    out_dir = Path(args.out) if Path(args.out).is_absolute() else (PKG_DIR / args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.compare:
        draw_compare([json.loads(Path(p).read_text(encoding="utf-8")) for p in args.compare], out_dir)
        return

    assert args.policy, "--compare 模式外必须给 --policy"
    npz_path = Path(args.policy) if Path(args.policy).is_absolute() else (PKG_DIR / args.policy)
    NPZ = dict(np.load(str(npz_path)))
    args.label = args.label or npz_path.parent.name
    data = run_sweep(args)
    (out_dir / f"sweep_{args.label}.json").write_text(
        json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    draw_heatmap(data, out_dir)
    print(f"[eval] {args.label}: overall success={data['overall']['success_rate']:.0%} "
          f"rms={data['overall']['mean_rms']:.2f} | 低摩擦 {data['low_friction']['success_rate']:.0%} "
          f"| narrow {data['narrow']['success_rate']:.0%}")


if __name__ == "__main__":
    main()
