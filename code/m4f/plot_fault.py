# M4F · 故障用例轨迹图（Windows 侧）：俯视轨迹（NED）+ 高度时程 + 注入/落地事件标记
import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--markers", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    import csv

    rows = list(csv.DictReader(open(args.trace, encoding="utf-8")))
    markers = json.load(open(args.markers, encoding="utf-8"))
    ts = [float(r["t_s"]) for r in rows]
    east = [float(r["east_m"]) for r in rows]
    north = [float(r["north_m"]) for r in rows]
    alt = [-float(r["down_m"]) for r in rows]  # down_m 取负=高度

    t_start = next((m["t_monotonic"] for m in markers["markers"] if m["event"] == "route_start"), None)
    t_start = markers.get("trace_t0_monotonic")
    inj = []
    for m in markers["markers"]:
        if m["event"].startswith("inject") or m["event"] in ("command_land",):
            t_rel = round(m["t_monotonic"] - t_start, 2) if t_start else m.get("t_rel_mission")
            if t_rel is not None:
                inj.append((m["event"], t_rel))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12.5, 5))
    sc = ax1.scatter(east, north, c=ts, s=5, cmap="viridis")
    fig.colorbar(sc, ax=ax1, label="t [s]")
    ax1.plot(east[0], north[0], "g^", ms=10, label="起点")
    ax1.plot(east[-1], north[-1], "rv", ms=10, label="终点")
    colors = {"inject_gps_loss": "red", "inject_gps_restore": "blue",
              "inject_motor2_off": "red", "inject_battery_off": "red",
              "command_land": "orange"}
    for ev, t_rel in inj:
        if t_rel is None:
            continue
        i = min(range(len(ts)), key=lambda k: abs(ts[k] - t_rel))
        ax1.annotate(ev, (east[i], north[i]), fontsize=8, color=colors.get(ev, "black"))
        ax1.plot(east[i], north[i], "x", ms=9, color=colors.get(ev, "black"))
        ax2.axvline(t_rel, color=colors.get(ev, "gray"), ls="--", lw=1)
    ax1.set_title(f"{args.case} 案例 · 俯视轨迹")
    ax1.set_xlabel("E [m]")
    ax1.set_ylabel("N [m]")
    ax1.axis("equal")
    ax1.legend(fontsize=8)
    ax1.grid(alpha=0.3)

    ax2.plot(ts, alt, lw=1)
    for ev, t_rel in inj:
        ax2.axvline(t_rel, color=colors.get(ev, "gray"), ls="--", lw=1)
    ax2.set_xlabel("t [s]")
    ax2.set_ylabel("相对高度 [m]")
    ax2.set_title(f"{args.case} 案例 · 高度时程（虚线=注入/降落事件）")
    ax2.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(args.out, dpi=120)
    print(f"[plot] saved {args.out}")


if __name__ == "__main__":
    main()
