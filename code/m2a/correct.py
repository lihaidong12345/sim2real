#!/usr/bin/env python3
"""M2a I6: 参数修正 —— 读本轮飞行指标，修正下一轮闭环参数（规则引擎 v0）。

规则（覆盖优先、耗时次之，每次最多动一档）:
  覆盖@5m < 15        → rollback: 回退到历史最优参数（无历史则转保守）
  覆盖@3m == 15 且 本轮耗时 < 历史最优×1.02 → advance: 加一档激进
                        （fly_visits→True；hold_s-1 下限 0；inspect_speed+1 上限 8）
  其余（@5m 满但 @3m 掉/无改进）      → hold: 参数不动（连续 2 次无改进 → 建议 stop）

用法: python3 correct.py --metrics m.json --params p.json --history h.json --next p2.json
退出码: 0=继续  1=继续(rollback)  2=建议停止（由 run_m2a.sh 决定是否采纳）
"""
import argparse
import json
import shutil
import sys

FULL = 15


def load(path, default=None):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except FileNotFoundError:
        return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--metrics", required=True)
    ap.add_argument("--params", required=True)
    ap.add_argument("--history", required=True)
    ap.add_argument("--next", required=True)
    args = ap.parse_args()

    m = load(args.metrics)
    p = dict(load(args.params, {"hold_s": 2.0, "inspect_speed": 5.0, "fly_visits": False}))
    hist = load(args.history, {"history": [], "best_time": None, "no_improve": 0})

    cov = m["coverage"]["by_radius_m"]
    cov5 = cov.get("5", cov.get("5.0", 0))
    cov3 = cov.get("3", cov.get("3.0", 0))
    t = m["time"]["mission_s"]
    best = hist.get("best_time")
    best_params = hist.get("best_params")

    if cov5 < FULL:
        decision = "rollback"
        if best_params:
            newp = dict(best_params)
        else:
            newp = {"fly_visits": False,
                    "hold_s": min(4.0, float(p.get("hold_s", 2)) + 1.0),
                    "inspect_speed": max(3.0, float(p.get("inspect_speed", 5)) - 1.0)}
        code = 1
    elif cov3 == FULL and (best is None or t < best * 1.02):
        decision = "advance"
        newp = dict(p)
        if not newp.get("fly_visits"):
            newp["fly_visits"] = True
        else:
            newp["hold_s"] = max(0.0, float(newp.get("hold_s", 0)) - 1.0)
            newp["inspect_speed"] = min(8.0, float(newp.get("inspect_speed", 5)) + 1.0)
        hist["best_time"] = t if best is None else min(best, t)
        hist["best_params"] = dict(p)  # 记录产生最优的参数（非激进候选参数）
        hist["no_improve"] = 0
        code = 0
    else:
        decision = "hold"
        newp = dict(p)
        hist["no_improve"] = hist.get("no_improve", 0) + 1
        code = 2 if hist["no_improve"] >= 2 else 0

    hist.setdefault("history", []).append(
        {"cov5": cov5, "cov3": cov3, "time_s": round(t, 1),
         "params": p, "decision": decision})

    with open(args.history, "w", encoding="utf-8") as f:
        json.dump(hist, f, ensure_ascii=False, indent=1)
    with open(args.next, "w", encoding="utf-8") as f:
        json.dump(newp, f, ensure_ascii=False, indent=1)
    shutil.copyfile(args.params, args.next + ".prev")

    print(f"correct: cov5={cov5}/15 cov3={cov3}/15 t={t:.1f}s best={best} "
          f"→ {decision}; next params={newp}")
    sys.exit(code)


if __name__ == "__main__":
    main()
