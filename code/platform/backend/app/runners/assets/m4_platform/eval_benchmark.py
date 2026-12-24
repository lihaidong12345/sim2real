# M4 平台自持训练包 · 标准评估基准与榜单（票 112.2.3）
# 地形基准集 = 固定 seeds × 6 类地形（reset 指令采样 = env 默认分布，对所有策略同一分布），
# 逐格统计通过率（terminal_result=success）；--lin-frame 固定 RMS 判据参考系（默认 world=v1 口径，
# 117 起 body 系策略可另跑 body 判据，两套判据都随 bench.json 留痕，横向比对本基准内自洽）。
# 环线基准（票 117 接口形式化）：--loop 吃 eval_scene_loop.py 的 loop_eval.json——loop 模式
# success_rate 恒 0 无意义（result 恒 timeout），正式判据 = 圈数 laps（主）+ 航点 waypoints_reached
# （次）+ cross-track mean（低优），见 loop_scores()/LOOP_RANK_DOC。
# 榜单：--leaderboard 合并多份 bench json → 排名表 MD + PNG（排序 = 地形通过率 desc →
# 环线圈数 desc → cross-track asc）。
# 用法（code/.venv）：
#   python eval_benchmark.py --robot b2 --policy runs/<run>/policy.npz --label nav4 --out eval_out/bench_nav4
#   python eval_benchmark.py --leaderboard eval_out/bench_*/bench.json --out eval_out/bench_board
import argparse
import json
import sys
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PKG_DIR))

from train_cfg import FEATURES  # noqa: E402  与 terrain_ext.FEATURES 同源（纯 stdlib 侧）
import height_scan as hs  # noqa: E402  (票 130 刀 3：obs 契约分派)

BENCH_SEEDS = (0, 1, 2)
BENCH_EPS_PER_CELL = 8


def agg_rows(rows: list[dict]) -> dict:
    """逐格聚合：通过率/跌倒率/均 RMS（票 112.2.3 榜单元）。"""
    if not rows:
        return {"episodes": 0, "pass_rate": None, "fall_rate": None, "mean_rms": None}
    n = len(rows)
    return {
        "episodes": n,
        "pass_rate": sum(1 for r in rows if r["result"] == "success") / n,
        "fall_rate": sum(1 for r in rows if r["result"] in ("fall", "off_beam")) / n,
        "mean_rms": float(np.mean([r["rms"] for r in rows])),
    }


def loop_scores(data: dict) -> dict:
    """票 117→112 接口形式化：loop_eval.json → 榜单口径（success_rate 字段弃用，判据换圈数/航点/ct）。

    LOOP_RANK_DOC 的口径：主判据 = 圈数均值（laps_mean）；次 = 航点数均值；劣化指标 =
    cross-track mean（低优）。所有量对 episodes 平均。
    """
    eps = data.get("episodes", [])
    if not eps:
        return {"episodes": 0, "laps_mean": None, "waypoints_mean": None, "ct_mean": None}
    return {
        "episodes": len(eps),
        "laps_mean": float(np.mean([e["laps"] for e in eps])),
        "waypoints_mean": float(np.mean([e["waypoints_reached"] for e in eps])),
        "ct_mean": float(np.mean([e["cross_track_mean_m"] for e in eps])),
    }


LOOP_RANK_DOC = ("环线判据（loop 模式 result 恒 timeout，success_rate 无意义）："
                 "主 = 圈数均值 laps_mean；次 = 航点均值 waypoints_mean；劣化 = cross-track mean（低优）")


def bench_rank_key(entry: dict) -> tuple:
    """榜单排序键：地形通过率 desc → 环线圈数 desc → cross-track asc。None 殿后。"""
    terrain = entry.get("overall", {}).get("pass_rate")
    loop = entry.get("loop") or {}
    laps = loop.get("laps_mean")
    ct = loop.get("ct_mean")
    return (
        -(terrain if terrain is not None else -1.0),
        -(laps if laps is not None else -1e9),
        (ct if ct is not None else 1e9),
    )


def leaderboard_md(entries: list[dict]) -> str:
    """榜单 MD（票 112.2.3 交付物；排序 = bench_rank_key）。"""
    lines = [
        "# 标准评估基准榜单（票 112.2.3）",
        "",
        f"- 地形基准：seeds {list(BENCH_SEEDS)} × {'/'.join(FEATURES)} × {BENCH_EPS_PER_CELL} eps/格",
        f"- 通过判据：terminal_result=success（RMS<{0.25}，narrow 另需不出梁）",
        f"- {LOOP_RANK_DOC}",
        "",
        "| 排名 | 策略 | robot | lin_frame | 地形通过率 | 环线圈数 | 环线航点 | cross-track |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for i, e in enumerate(sorted(entries, key=bench_rank_key), 1):
        ov = e.get("overall", {})
        loop = e.get("loop") or {}
        pr = ov.get("pass_rate")
        cells = [
            str(i),
            str(e.get("label", e.get("policy", "?"))),
            str(e.get("robot", "?")),
            str(e.get("lin_frame", "world")),
            f"{pr:.0%}" if pr is not None else "—",
        ]
        if loop.get("laps_mean") is not None:
            cells += [f"{loop['laps_mean']:.2f}", f"{loop['waypoints_mean']:.1f}",
                      f"{loop['ct_mean']:.3f}"]
        else:
            cells += ["—", "—", "—"]
        lines.append("| " + " | ".join(cells) + " |")
    # 逐地形明细
    lines += ["", "## 逐地形通过率", "", "| 策略 | " + " | ".join(FEATURES) + " |", "|---" * (len(FEATURES) + 1) + "|"]
    for e in sorted(entries, key=bench_rank_key):
        per = e.get("per_feature") or {}
        cells = []
        for f in FEATURES:
            v = per.get(f, {}).get("pass_rate")
            cells.append(f"{v:.0%}" if v is not None else "—")
        lines.append(f"| {e.get('label', e.get('policy', '?'))} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def run_bench(args) -> dict:
    from env_velocity import VelocityTrackingEnv
    from eval_command_sweep import forward_npz, run_episode

    npz = dict(np.load(str(args.policy)))
    # 票 130 刀 2：--curriculum-level 指定 → hfield 课程地形固定难度评测（set_terrain_level
    # 钉级 + freeze，episode 终局不自动升降级）；None = 既有 box 条带基准零变化
    hf_level = args.curriculum_level
    # 票 124/130：obs 维度即判据（47=相位 / 234=相位+高度扫描）
    obs_dim = int(npz["W0"].shape[1])
    env = VelocityTrackingEnv(
        robot=args.robot, friction_range=(0.5, 1.25),
        # 判据参考系固定并留痕（默认 world = v1 口径）
        reward_cfg={"lin_frame": args.lin_frame,
                    **({"gait_phase": True} if obs_dim >= 47 else {}),
                    **({"height_scan": True} if obs_dim >= 47 + hs.SCAN_DIM else {}),
                    **({"terrain_curriculum": True} if hf_level is not None else {})})
    if hf_level is not None:
        env.set_terrain_level(int(round(hf_level * (env._rw.terrain_levels - 1))), freeze=True)
    per_feature: dict[str, list[dict]] = {f: [] for f in FEATURES}
    for f in FEATURES:
        for seed in BENCH_SEEDS:
            for i in range(BENCH_EPS_PER_CELL):
                per_feature[f].append(
                    run_episode(env, npz, seed * 1000 + i, f))  # 固定 seed 基准：同格同 seed 复现
    per_feature_agg = {f: agg_rows(rows) for f, rows in per_feature.items()}
    all_rows = [r for rows in per_feature.values() for r in rows]
    out = {
        "label": args.label, "robot": args.robot, "lin_frame": args.lin_frame,
        "policy": str(args.policy),
        "curriculum_level": hf_level,
        "bench": {"seeds": list(BENCH_SEEDS), "eps_per_cell": BENCH_EPS_PER_CELL,
                  "features": list(FEATURES),
                  "pass_rule": "terminal_result=success (RMS<0.25; narrow +不出梁)"},
        "per_feature": per_feature_agg,
        "overall": agg_rows(all_rows),
        "loop": None,
    }
    if args.loop:
        out["loop_files"] = list(args.loop)
        merged_eps = []
        for p in args.loop:
            merged_eps += json.loads(Path(p).read_text(encoding="utf-8")).get("episodes", [])
        out["loop"] = loop_scores({"episodes": merged_eps})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robot", choices=("b2", "go2"), default="b2")
    ap.add_argument("--policy", type=str)
    ap.add_argument("--label", type=str, default=None)
    ap.add_argument("--lin-frame", choices=("world", "body"), default="world",
                    help="基准 RMS 判据参考系（默认 world=v1 口径；body=117 体系口径，两套各自留痕）")
    ap.add_argument("--curriculum-level", type=float, default=None,
                    help="票 130 刀 2：hfield 课程地形难度分 0~1（0=最易/1=最难，固定难度评测；"
                         "缺省 = 既有 box 条带基准）")
    ap.add_argument("--loop", nargs="*", default=None,
                    help="环线 loop_eval.json（可多个，合并平均；117 接口形式化口径）")
    ap.add_argument("--leaderboard", nargs="+", help="榜单模式：合并多份 bench json")
    ap.add_argument("--out", type=str, required=True)
    args = ap.parse_args()
    out_dir = Path(args.out) if Path(args.out).is_absolute() else (PKG_DIR / args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.leaderboard:
        entries = [json.loads(Path(p).read_text(encoding="utf-8")) for p in args.leaderboard]
        md = leaderboard_md(entries)
        (out_dir / "leaderboard.md").write_text(md, encoding="utf-8")
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
            plt.rcParams["axes.unicode_minus"] = False
            ranked = sorted(entries, key=bench_rank_key)
            labels = [e.get("label", "?") for e in ranked]
            prs = [(e.get("overall", {}).get("pass_rate") or 0.0) * 100 for e in ranked]
            fig, ax = plt.subplots(figsize=(7.2, 0.6 * len(ranked) + 1.6))
            ax.barh(range(len(ranked)), prs, 0.55, color="#3d9e8e")
            ax.set_yticks(range(len(ranked)), labels, fontsize=9)
            ax.invert_yaxis()
            ax.set_xlabel("地形基准通过率 %")
            ax.set_title("标准评估基准榜单（票 112.2.3）")
            for i, (v, e) in enumerate(zip(prs, ranked)):
                loop = e.get("loop") or {}
                tag = f" 环线{loop['laps_mean']:.1f}圈" if loop.get("laps_mean") is not None else ""
                ax.text(v + 1, i, f"{v:.0f}%{tag}", va="center", fontsize=9)
            fig.tight_layout()
            fig.savefig(out_dir / "leaderboard.png", dpi=120)
        except ImportError:
            pass
        print(f"[bench] 榜单已存 {out_dir / 'leaderboard.md'}")
        return

    assert args.policy, "--leaderboard 模式外必须给 --policy"
    npz_path = Path(args.policy) if Path(args.policy).is_absolute() else (PKG_DIR / args.policy)
    args.label = args.label or npz_path.parent.name
    data = run_bench(args)
    (out_dir / "bench.json").write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
    ov = data["overall"]
    print(f"[bench] {args.label}({args.lin_frame}): 地形通过率 {ov['pass_rate']:.0%} "
          f"fall {ov['fall_rate']:.0%} rms {ov['mean_rms']:.2f}"
          + (f" | 环线 {data['loop']['laps_mean']:.2f}圈 ct {data['loop']['ct_mean']:.3f}m"
             if data.get("loop") else ""))


if __name__ == "__main__":
    main()
