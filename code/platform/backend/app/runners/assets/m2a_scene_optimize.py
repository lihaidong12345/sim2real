#!/usr/bin/env python3
"""票43 平台版：M2a 场景泛化「环航策略档位搜索」（v1 optimize.py/correct.py 平行版）

v1 走廊版候选=塔巡检航线模式（TOWER_XS 硬编码）、correct 硬编码 FULL=15 目标——均不可
复用到任意场景。本版策略域=flight_plan 环航点的速度/停留档位（scene_import 自由空间
分析已保证环上净空），保持 v1 闭环语义：候选搜索 + 实飞指标 + 字典序择优（覆盖@5m 优先、
耗时次之）。执行器/指标器仍复用 v1 run_mission.py / metrics.py（LLA mission 与世界系
覆盖，与场景无关；ORIGIN 取场景 world spherical_coordinates，四个 ready 场景同 30/114/50）。

子命令:
  candidate --plan <flight_plan.json> --world <scene.sdf> --policy <baseline|fast|slow>
            --out <route.waypoints>     生成单档环航航线（闭环+落地由执行器负责）
  targets   --plan <flight_plan.json> --out <targets.csv>      环航点 → 世界系覆盖目标
  correct   --metrics <m.json> --history <h.json> --next <p.json>
            修正经 --params 传入；退出码 0=继续 2=停止（全档试毕）
"""
import argparse
import json
import math
import sys

# 策略档位（speed 系数, hold_s, fly_through）——对齐 v1 三候选语义：
# baseline=v1 标称停留 / fast=激进直通（fly_visits） / slow=保守慢巡
POLICIES = {
    "baseline": {"speed_f": 1.0, "hold_s": 1.5, "fly": 0},
    "fast": {"speed_f": 1.4, "hold_s": 0.0, "fly": 1},
    "slow": {"speed_f": 0.7, "hold_s": 2.5, "fly": 0},
}
POLICY_ORDER = ("baseline", "fast", "slow")
TRY_ORDER = ("baseline", "fast", "slow")
DEFAULT_ORIGIN = (30.0, 114.0, 50.0)  # 与 v1 corridors 及全部 scene_import 世界一致


def load_plan(path):
    with open(path, encoding="utf-8") as f:
        plan = json.load(f)
    wps = plan.get("waypoints_enu")
    if not wps or len(wps) < 4:
        raise SystemExit(f"flight_plan 环航点缺失或过少: {path}")
    return plan, [(float(w[0]), float(w[1]), float(w[2])) for w in wps]


def read_origin(world_sdf):
    """场景 world spherical_coordinates → (lat, lon, elev)；缺失回退 30/114/50。"""
    try:
        import re

        with open(world_sdf, encoding="utf-8") as f:
            txt = f.read()
        m = re.search(
            r"<spherical_coordinates>.*?<latitude_deg>([^<]+)</latitude_deg>"
            r".*?<longitude_deg>([^<]+)</longitude_deg>.*?<elevation>([^<]+)</elevation>",
            txt, re.S)
        if m:
            return tuple(float(v) for v in m.groups())
    except OSError:
        pass
    return DEFAULT_ORIGIN


def gen_targets(plan_path, out_path):
    plan, wps = load_plan(plan_path)
    lines = ["# M2a 场景覆盖目标（票43：flight_plan 环航点，世界系 ENU 米）",
             "# x,y,z,type,side,note"]
    for i, (x, y, z) in enumerate(wps):
        lines.append(f"{x},{y},{z},ring,wp{i},{plan.get('scene', 'scene')} 环航点{i}")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"[ok] {len(wps)} targets -> {out_path}")


def gen_candidate(plan_path, world_sdf, policy, out_path):
    if policy not in POLICIES:
        raise SystemExit(f"policy 须为 {'|'.join(POLICIES)}，收到 {policy}")
    plan, wps = load_plan(plan_path)
    pol = POLICIES[policy]
    speed = max(0.5, float(plan.get("speed_mps", 2.0)) * pol["speed_f"])
    hold = pol["hold_s"]
    fly = pol["fly"]
    lat, lon, elev = read_origin(world_sdf)
    ring_z = wps[0][2]
    takeoff_alt = max(1.0, ring_z + 0.3)
    # 到点判定半径：v1 M3 室内实锤 PX4 默认 ~5m 会"纸面到达"跳过小环航点
    accept = min(1.5, max(0.4, 0.3 * speed))
    rows = [
        f"# M2a 场景环航 v1（票43）policy={policy}",
        f"ORIGIN {lat} {lon} {elev}",
        f"TAKEOFF_ALT {takeoff_alt:.1f}",
        f"SPEED_DEFAULT {speed:.2f}",
        f"ACCEPT_RADIUS {accept:.2f}",
    ]
    loop = wps + [wps[0]]  # 闭环：末点回首点后再由执行器降落
    for i, (x, y, z) in enumerate(loop):
        rows.append(f"WP {x:.2f} {y:.2f} {z:.2f} {hold} {speed:.2f} {fly}")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(rows) + "\n")
    perimeter = sum(math.dist(a, b) for a, b in zip(loop[:-1], loop[1:]))
    est = perimeter / speed + len(wps) * hold
    print(f"[ok] policy={policy} speed={speed:.2f} hold={hold} loop {perimeter:.0f}m "
          f"est {est:.0f}s -> {out_path}")


def load_json(path, default):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return default


def correct(metrics_path, history_path, next_path):
    m = load_json(metrics_path, None) or {}
    hist = load_json(history_path, {"tried": [], "best": None})
    hist.setdefault("tried", [])
    cov = (m.get("coverage") or {}).get("by_radius_m") or {}
    cov5 = int(cov.get("5", 0))
    cov3 = int(cov.get("3", 0))
    time_s = float((m.get("time") or {}).get("mission_s") or 0.0)
    policy = str((m.get("policy") or "baseline"))
    total = int((m.get("coverage") or {}).get("targets_total") or 0)

    rec = {"policy": policy, "cov5": cov5, "cov3": cov3, "time_s": round(time_s, 1)}
    hist["tried"] = [t for t in hist["tried"] if t.get("policy") != policy]
    hist["tried"].append(rec)
    best = hist.get("best")
    # 字典序择优：覆盖@5m 优先，@3m 次之，耗时再次（与 v1 correct 决策口径一致）
    if best is None or (cov5, cov3, -time_s) > (best["cov5"], best["cov3"], -best["time_s"]):
        hist["best"] = dict(rec, total=total)

    nxt = load_json(next_path, {}) or {}
    untried = [p for p in TRY_ORDER if p not in {t["policy"] for t in hist["tried"]}]
    if not untried:
        nxt.update({"policy": (hist.get("best") or rec)["policy"], "stop": True})
        with open(next_path, "w", encoding="utf-8") as f:
            json.dump(nxt, f, ensure_ascii=False, indent=2)
        b = hist.get("best") or rec
        print(f"[stop] 全档试毕，最优 {b['policy']} cov5={b['cov5']} cov3={b['cov3']} t={b['time_s']}s")
        return 2
    nxt.update({"policy": untried[0], "stop": False})
    with open(next_path, "w", encoding="utf-8") as f:
        json.dump(nxt, f, ensure_ascii=False, indent=2)
    with open(history_path, "w", encoding="utf-8") as f:
        json.dump(hist, f, ensure_ascii=False, indent=2)
    print(f"[next] {nxt['policy']}（已试 {len(hist['tried'])} 档）")
    return 0


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("candidate")
    c.add_argument("--plan", required=True)
    c.add_argument("--world", required=True)
    c.add_argument("--policy", required=True)
    c.add_argument("--out", required=True)
    t = sub.add_parser("targets")
    t.add_argument("--plan", required=True)
    t.add_argument("--out", required=True)
    r = sub.add_parser("correct")
    r.add_argument("--metrics", required=True)
    r.add_argument("--history", required=True)
    r.add_argument("--next", required=True)
    args = ap.parse_args()
    if args.cmd == "candidate":
        gen_candidate(args.plan, args.world, args.policy, args.out)
    elif args.cmd == "targets":
        gen_targets(args.plan, args.out)
    else:
        sys.exit(correct(args.metrics, args.history, args.next))


if __name__ == "__main__":
    main()
