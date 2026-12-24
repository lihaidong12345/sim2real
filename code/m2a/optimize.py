#!/usr/bin/env python3
"""M2a I5: 航线优化器 v0（规则/候选搜索，非 RL）。

流程: 生成候选策略航线 → 离线模型预测任务耗时 + 覆盖度校验 + 安全校验（越障间隙）
      → 按字典序（覆盖@5m 优先，耗时次之）选优 → 写 .waypoints + 候选对比报告。

候选:
  baseline    每塔 5 点（下-上-下-上 回巡航），I3 实飞的策略
  serpentine  蛇形：塔间在同侧 z=21 平飞（与导线平行 3m 侧距，不穿越），每塔只越顶一次
  serpentine_flythrough  蛇形 + 观察点全直通（不停留，靠通过性覆盖）

耗时模型（仅用于候选排序，绝对值以实飞为准）:
  leg_time = dist/speed + speed/ACCEL (+ STOP_PENALTY 若到点停)
  以 baseline 预测值与 I3 实飞 254.8s 的差作全局校准常数（不改变候选排序）。

用法: python3 optimize.py [--out waypoints/optimized_v0.waypoints] [--report report.json]
"""
import argparse
import json
import math
import sys

CRUISE_ALT = 27.0
STANDOFF_Y = 8.0
INSPECT_ALT = 21.0
TOP_ALT = 27.0
TOWER_XS = [100.0, 200.0, 300.0, 400.0, 500.0]
V_CRUISE = 8.0
ACCEL = 3.5          # 离线模型用的加/减速度
STOP_PENALTY = 1.5   # 每个到点停的固定开销
BASELINE_ACTUAL_S = 254.8  # I3 实飞任务段（校准常数用）

# 安全校验的障碍（与 powerline_inspection.sdf 一致）与间隙要求
POLES = [(x, 0.0, 0.5, 24.0) for x in TOWER_XS]           # (x,y,r,top_z)
CONDUCTORS = []                                           # (x1,y1,z1,x2,y2,z2)
for i in range(len(TOWER_XS) - 1):
    x1, x2 = TOWER_XS[i], TOWER_XS[i + 1]
    for wy, wz in ((-5.0, 21.0), (0.0, 21.0), (5.0, 21.0), (0.0, 24.2)):
        CONDUCTORS.append((x1, wy, wz, x2, wy, wz))
WIRE_R = 0.04
MARGIN_POLE, MARGIN_WIRE, MARGIN_GROUND = 2.0, 1.5, 0.5
RADIUS_LIST = [3.0, 5.0, 8.0]


# ---------- 航线构造 ----------

def wp(x, y, z, hold=0.0, speed=None, fly=False):
    return {"x": x, "y": y, "z": z, "hold": hold,
            "speed": speed, "fly": fly}


def route_baseline():
    """与 make_baseline_waypoints.py 相同的模式（作参照候选）。"""
    wps = []
    for x in TOWER_XS:
        wps.append(wp(x, -STANDOFF_Y, CRUISE_ALT, 0, V_CRUISE, True))
        wps.append(wp(x, -STANDOFF_Y, INSPECT_ALT, 4, 3))
        wps.append(wp(x, 0, TOP_ALT, 3, 4))
        wps.append(wp(x, STANDOFF_Y, INSPECT_ALT, 4, 3))
        wps.append(wp(x, STANDOFF_Y, CRUISE_ALT, 0, V_CRUISE, True))
    return wps


def route_serpentine(hold, inspect_speed, fly_visits):
    """蛇形：同侧塔间转移（z=21, y=±8 与导线平行），每塔越过塔顶一次。"""
    wps = []
    side = 1.0  # 从原点起飞后先到 +8 侧
    for k, x in enumerate(TOWER_XS):
        wps.append(wp(x, side * STANDOFF_Y, INSPECT_ALT, hold, inspect_speed, fly_visits))
        wps.append(wp(x, 0, TOP_ALT, hold, inspect_speed, fly_visits))
        side = -side
        last = k == len(TOWER_XS) - 1
        wps.append(wp(x, side * STANDOFF_Y, INSPECT_ALT, hold, inspect_speed, fly_visits and not last))
    return wps


CANDIDATES = {
    "baseline": route_baseline,
    "serpentine": lambda: route_serpentine(2.0, 5.0, False),
    "serpentine_flythrough": lambda: route_serpentine(0.0, 6.0, True),
}


def candidates_from_params(params):
    """按闭环参数生成候选（I6：参数由 correct.py 逐轮修正）。"""
    hold = params.get("hold_s", 2.0)
    v = params.get("inspect_speed", 5.0)
    fly = params.get("fly_visits", False)
    cands = {
        "baseline": route_baseline,  # 恒作参照/校准
        "serpentine": lambda: route_serpentine(hold, v, fly),
        "serpentine_aggr": lambda: route_serpentine(
            0.0 if fly else max(0.0, hold - 1.0),
            min(8.0, v + 1.0), True),
    }
    return cands


# ---------- 覆盖度 / 耗时 / 安全（离线模型） ----------

def sample_route(wps, step=0.5):
    pts = [(wps[0]["x"], wps[0]["y"], wps[0]["z"])]
    for a, b in zip(wps, wps[1:]):
        d = math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
        n = max(1, int(d / step))
        for i in range(1, n + 1):
            t = i / n
            pts.append((a["x"] + (b["x"] - a["x"]) * t,
                        a["y"] + (b["y"] - a["y"]) * t,
                        a["z"] + (b["z"] - a["z"]) * t))
    return pts


def route_coverage(pts, targets):
    per, by_r = [], {r: 0 for r in RADIUS_LIST}
    for tg in targets:
        md = min(math.dist(p, (tg["x"], tg["y"], tg["z"])) for p in pts)
        per.append({"x": tg["x"], "y": tg["y"], "z": tg["z"], "min_dist": round(md, 2)})
        for r in RADIUS_LIST:
            if md <= r:
                by_r[r] += 1
    return per, by_r


def predict_time(wps):
    t = 0.0
    for a, b in zip(wps, wps[1:]):
        d = math.dist((a["x"], a["y"], a["z"]), (b["x"], b["y"], b["z"]))
        v = b["speed"] or V_CRUISE
        t += d / v + v / ACCEL
        if not b["fly"]:
            t += STOP_PENALTY
        t += b["hold"]
    return t


def seg_point_dist(p, seg):
    ax, ay, az, bx, by, bz = seg
    vx, vy, vz = bx - ax, by - ay, bz - az
    wx, wy, wz = p[0] - ax, p[1] - ay, p[2] - az
    c2 = vx * vx + vy * vy + vz * vz
    t = 0.0 if c2 == 0 else max(0.0, min(1.0, (wx * vx + wy * vy + wz * vz) / c2))
    return math.dist(p, (ax + t * vx, ay + t * vy, az + t * vz))


def safety_check(wps):
    """返回违规列表（空 = 通过）。间隙: 杆塔 2m / 导线 1.5m / 地面 0.5m。"""
    violations = []
    for p in sample_route(wps):
        for px, py, pr, topz in POLES:
            h = math.hypot(p[0] - px, p[1] - py)
            if p[2] <= topz + 1.0 and h - pr < MARGIN_POLE:
                violations.append(("pole", p, round(h - pr, 2)))
        for seg in CONDUCTORS:
            d = seg_point_dist(p, seg) - WIRE_R
            if d < MARGIN_WIRE:
                violations.append(("wire", p, round(d, 2)))
        if p[2] < MARGIN_GROUND:
            violations.append(("ground", p, p[2]))
    return violations


# ---------- 主流程 ----------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--targets", default="code/sim_scene/waypoints/targets_v0.csv")
    ap.add_argument("--out", default="code/m2a/waypoints/optimized_v0.waypoints")
    ap.add_argument("--report", default=None)
    ap.add_argument("--params", default=None,
                    help="闭环参数 JSON（hold_s/inspect_speed/fly_visits），缺省用内置候选")
    args = ap.parse_args()

    sys.path.insert(0, __file__.rsplit("/", 1)[0])
    from make_baseline_waypoints import parse_targets
    targets = parse_targets(args.targets)

    if args.params:
        with open(args.params, encoding="utf-8") as f:
            params = json.load(f)
        cands = candidates_from_params(params)
    else:
        params, cands = {}, CANDIDATES

    rows, details = [], {}
    for name, builder in cands.items():
        wps = builder()
        pts = sample_route(wps)
        per, by_r = route_coverage(pts, targets)
        t_pred = predict_time(wps)
        viol = safety_check(wps)
        details[name] = {"wps": wps, "by_r": by_r, "t_pred": t_pred,
                         "viol": viol, "per": per}
        rows.append((name, by_r[5.0], t_pred, len(viol)))

    # 校准常数（baseline 预测 vs I3 实飞），对所有候选统一加，不影响排序
    calib = BASELINE_ACTUAL_S - details["baseline"]["t_pred"]

    print(f"params: {params}")
    print(f"{'候选':<24}{'覆盖@5m':>8}{'模型耗时':>10}{'+校准':>8}{'安全违规':>9}")
    for name, cov, t, nv in rows:
        print(f"{name:<24}{cov:>5}/15{t:>9.1f}s{t + calib:>8.1f}s{nv:>8}")

    # 字典序：覆盖@5m 降序 → 预测耗时升序；安全违规直接淘汰
    eligible = [n for n in details if not details[n]["viol"]]
    if not eligible:
        raise SystemExit("所有候选均有安全违规，中止")
    best = max(eligible, key=lambda n: (details[n]["by_r"][5.0], -details[n]["t_pred"]))
    bw = details[best]
    print(f"\n选中: {best}  覆盖@5m={bw['by_r'][5.0]}/15  "
          f"模型耗时={bw['t_pred']:.1f}s (+校准 {bw['t_pred']+calib:.1f}s)  违规=0")

    # 写 .waypoints v1
    lines = [
        f"# M2A waypoints v1 — optimized ({best}), by optimize.py",
        f"# params={json.dumps(params)}",
        f"# coverage@5m {bw['by_r'][5.0]}/15 (offline), predicted {bw['t_pred']:.1f}s"
        f" (calibrated {bw['t_pred']+calib:.1f}s vs baseline {BASELINE_ACTUAL_S}s)",
        "ORIGIN 30.0 114.0 50.0",
        f"TAKEOFF_ALT {CRUISE_ALT}",
        f"SPEED_DEFAULT {V_CRUISE}",
    ]
    for w in bw["wps"]:
        sp = w["speed"] if w["speed"] is not None else V_CRUISE
        lines.append(f"WP {w['x']} {w['y']} {w['z']} {w['hold']} {sp} "
                     f"{1 if w['fly'] else 0}")
    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print(f"written: {args.out} ({len(bw['wps'])} WPs)")

    if args.report:
        with open(args.report, "w", encoding="utf-8") as f:
            json.dump({"params": params, "calibration_s": round(calib, 1), "best": best,
                       "candidates": {n: {"coverage@5m": details[n]["by_r"][5.0],
                                          "coverage@3m": details[n]["by_r"][3.0],
                                          "predicted_s": round(details[n]["t_pred"], 1),
                                          "calibrated_s": round(details[n]["t_pred"] + calib, 1),
                                          "violations": len(details[n]["viol"]),
                                          "per_target_min_dist": details[n]["per"]}
                                      for n in details}}, f, ensure_ascii=False, indent=1)
        print(f"report: {args.report}")


if __name__ == "__main__":
    main()
