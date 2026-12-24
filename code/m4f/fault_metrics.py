#!/usr/bin/env python3
"""M4F · 故障用例指标：ulog + trace + markers + px4.log → JSON 指标（WSL 侧，pyulog）

时间轴说明（诚实记录）：markers/trace 用宿主机 time.monotonic（同进程自洽）；
ulog/px4.log 用飞控侧时钟。跨钟不强行对齐，各侧内部时序独立成立：
- 检测/响应时序 ← ulog 内部（GPS 断流间隔、failsafe 标志翻转、nav_state 变化）
- 注入生效 ← px4.log 的 CMD_INJECT_FAILURE 回执行
- 响应时长 ← trace/markers（宿主钟）
"""
import argparse
import csv
import json
import re
import sys


def read_px4_injections(path):
    """px4.log 中的 CMD_INJECT_FAILURE 回执（含飞控侧启动秒数）。"""
    out = []
    if not path:
        return out
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            for ln in f:
                if "CMD_INJECT_FAILURE" in ln:
                    m = re.match(r"\s*INFO?\s*\[?(\d+)\]?", ln) or re.match(r"\s*WARN\s*\[?(\d+)\]?", ln)
                    t = float(m.group(1)) if m else None
                    out.append({"t_boot_s": t, "line": ln.strip()[:160]})
    except FileNotFoundError:
        pass
    return out


def analyze_ulog(ulg_path):
    import numpy as np
    from pyulog import ULog

    ul = ULog(ulg_path)
    t0 = ul.start_timestamp
    res = {"ulg_start_s": round(t0 / 1e6, 2)}

    def rel_us(arr):
        return np.round((arr.astype(np.float64) - t0) / 1e6, 2)

    # GPS 数据流：断流检测
    try:
        gps = ul.get_dataset("vehicle_gps_position")
        ts = rel_us(gps.data["timestamp"])
        res["gps_first_s"] = float(ts[0])
        res["gps_last_s"] = float(ts[-1])
        res["gps_samples"] = int(len(ts))
        gaps = [(round(float(b - a), 2), round(float(a), 2)) for a, b in zip(ts, ts[1:]) if b - a > 1.5]
        res["gps_stream_gaps_s"] = sorted(gaps, reverse=True)[:5]
    except Exception as e:
        res["gps_error"] = str(e)

    # failsafe 标志与 nav_state 时序
    try:
        vs = ul.get_dataset("vehicle_status")
        ts = rel_us(vs.data["timestamp"])
        fs = vs.data["failsafe"]
        ch = [(float(ts[i]), bool(fs[i])) for i in range(len(fs)) if i == 0 or fs[i] != fs[i - 1]]
        res["failsafe_flag_changes"] = ch[:20]
        ns = vs.data["nav_state"]
        ns_changes = [(float(ts[i]), int(ns[i])) for i in range(len(ns)) if i == 0 or ns[i] != ns[i - 1]]
        res["nav_state_changes"] = ns_changes[:30]
    except Exception as e:
        res["status_error"] = str(e)

    # 本地位置（GPS 案例的退化漂移 / motor 案例的下坠）
    try:
        lp = ul.get_dataset("vehicle_local_position")
        z = lp.data["z"]
        res["local_z_range_m"] = [round(float(np.min(z)), 2), round(float(np.max(z)), 2)]
        res["local_span_s"] = [float(rel_us(lp.data["timestamp"])[0]), float(rel_us(lp.data["timestamp"])[-1])]
    except Exception as e:
        res["lpos_error"] = str(e)

    # 执行器输出（motor 案例：3 号通道是否归零；x500 电机 1-4 对应 output[0..3]）
    try:
        try:
            ao = ul.get_dataset("actuator_outputs", 0)
        except TypeError:
            ao = ul.get_dataset("actuator_outputs")
        out2 = ao.data["output[2]"]
        ts = rel_us(ao.data["timestamp"])
        nz = np.nonzero(np.abs(out2) < 1e-4)[0]
        if len(nz) > 0 and float(ts[nz[0]]) > 10:  # 起飞前本就为 0，只看 10s 后
            res["motor3_zero_first_s"] = float(ts[nz[0]])
            res["motor3_zero_samples"] = int(len(nz))
        else:
            res["motor3_zero_first_s"] = None
    except Exception as e:
        res["actuator_error"] = str(e)

    return res


def trace_summary(trace_path, markers):
    rows = list(csv.DictReader(open(trace_path, encoding="utf-8")))
    if not rows:
        return {}
    ned = "down_m" in rows[0]  # offboard 版 trace（NED）；旧 mission 版为 lat/lon
    alt = [-float(r["down_m"]) for r in rows] if ned else [float(r["rel_alt_m"]) for r in rows]
    import math
    path_m = 0.0
    prev = None
    for r in rows:
        pt = ((float(r["north_m"]), float(r["east_m"])) if ned
              else (float(r["lat_deg"]) * 111320.0, float(r["lon_deg"]) * 111320.0 * 0.6769))
        if prev:
            path_m += math.hypot(pt[0] - prev[0], pt[1] - prev[1])
        prev = pt
    out = {
        "trace_rows": len(rows),
        "alt_min_m": round(min(alt), 2) if alt else None,
        "alt_max_m": round(max(alt), 2) if alt else None,
        "path_m": round(path_m, 1),
        "trace_span_s": [float(rows[0]["t_s"]), float(rows[-1]["t_s"])],
    }
    if "mode" in rows[0]:
        out["mode_seen"] = sorted({r["mode"] for r in rows if r["mode"] and r["mode"] != "unknown"})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", required=True)
    ap.add_argument("--ulg", required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--markers", required=True)
    ap.add_argument("--px4log", default="")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    markers = json.load(open(args.markers, encoding="utf-8"))
    metrics = {
        "case": args.case,
        "markers": markers,
        "px4_injections": read_px4_injections(args.px4log),
        "ulog": analyze_ulog(args.ulg),
        "trace": trace_summary(args.trace, markers),
    }
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)
    print(f"[metrics] written {args.out}")
    print(json.dumps(metrics["ulog"], ensure_ascii=False, indent=1)[:1200])


if __name__ == "__main__":
    sys.exit(main())
