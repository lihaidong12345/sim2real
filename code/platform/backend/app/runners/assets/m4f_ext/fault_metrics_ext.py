#!/usr/bin/env python3
"""M4F-EXT · 故障用例指标：ulog + trace + markers + px4.log → JSON 指标（WSL 侧，pyulog；票据 23）

时间轴（票据 23 双时钟口径，改进 v1「跨钟不强行对齐」）：
- 宿主钟：markers/trace 用 time.monotonic（同进程自洽）；
- sim 钟：ulog 时间戳 / px4.log t_boot_s（lockstep 下 ulog 时间轴 = sim time）；
- 对齐桥：STATUSTEXT 双侧记录（fly 侧 status_texts 宿主钟，ulog log_message sim 钟），
  同文本顺序配对得映射点，输出 aligned_events 与斜率估计（lockstep 期望 ≈1.0）；
- 注入回执：px4.log 的 CMD_INJECT_FAILURE（sim 钟单点锚）。
failsafe 断言：按用例断言期望行为（rc_loss→RTL / battery_rtl→critical RTL / baro、mag 降级飞行完成），
v1 三用例（gps/motor/battery）不设硬断言（与 v1 历史证据对照）。
"""
import argparse
import csv
import json
import re
import sys


def read_px4_injections(path):
    """px4.log 中的 CMD_INJECT_FAILURE 回执（含飞控侧启动秒数 = sim 钟）。"""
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


def read_ulog_statustexts(ul):
    """ulog logged_messages（STATUSTEXT）→ [{t_rel_s, text}]（sim 钟）。"""
    import numpy as np
    t0 = ul.start_timestamp
    out = []
    try:
        for m in ul.logged_messages:
            out.append({"t_rel_s": round(float(m.timestamp - t0) / 1e6, 2),
                        "text": str(m.message)})
    except Exception:
        pass
    return out


def _norm_text(t: str) -> str:
    """STATUSTEXT 规范化：ulog 侧带 '[组件] ' 前缀，MAVSDK 侧无 → 去前缀+strip 后比较。"""
    t = t.strip()
    return re.sub(r"^\[[^\]]*\]\s*", "", t).strip()


def align_statustexts(host_texts, ulog_texts):
    """同文本顺序配对 → 对齐事件与斜率（lockstep 期望 ≈1.0）。host t = monotonic - trace_t0（与 trace 同轴）。"""
    aligned = []
    j = 0
    for h in host_texts:
        ht = _norm_text(h["text"])
        if not ht:
            continue
        while j < len(ulog_texts):
            u = ulog_texts[j]
            j += 1
            if _norm_text(u["text"]) == ht:
                aligned.append({"text": ht[:80],
                                "t_host_s": round(h["t_monotonic"] - h["_t0"], 2),
                                "t_sim_s": u["t_rel_s"],
                                "delta_s": round(u["t_rel_s"] - (h["t_monotonic"] - h["_t0"]), 2)})
                break
    rate = None
    if len(aligned) >= 2:
        dh = aligned[-1]["t_host_s"] - aligned[0]["t_host_s"]
        ds = aligned[-1]["t_sim_s"] - aligned[0]["t_sim_s"]
        if dh > 5.0:
            rate = round(ds / dh, 4)
    return {"paired": len(aligned), "host_total": len(host_texts), "ulog_total": len(ulog_texts),
            "rate": rate, "rate_ok": bool(rate is not None and 0.9 <= rate <= 1.1),
            "events": aligned[:30]}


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
        res["failsafe_ever"] = any(bool(v) for _, v in ch)
        ns = vs.data["nav_state"]
        ns_changes = [(float(ts[i]), int(ns[i])) for i in range(len(ns)) if i == 0 or ns[i] != ns[i - 1]]
        res["nav_state_changes"] = ns_changes[:30]
    except Exception as e:
        res["status_error"] = str(e)

    # 本地位置（降级漂移 / 下坠 / RTL 返程观察）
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
    alt = [-float(r["down_m"]) for r in rows]
    import math
    path_m = 0.0
    prev = None
    for r in rows:
        pt = (float(r["north_m"]), float(r["east_m"]))
        if prev:
            path_m += math.hypot(pt[0] - prev[0], pt[1] - prev[1])
        prev = pt
    return {
        "trace_rows": len(rows),
        "alt_min_m": round(min(alt), 2) if alt else None,
        "alt_max_m": round(max(alt), 2) if alt else None,
        "path_m": round(path_m, 1),
        "trace_span_s": [float(rows[0]["t_s"]), float(rows[-1]["t_s"])],
    }


def assert_case(case, ulog_res, markers, statustexts_ulog):
    """按用例断言期望 failsafe 行为（v1 三用例不设硬断言，留对照）。

    RTL 判定主据 = ulog nav_state 变化中出现 AUTO_RTL(5)；STATUSTEXT 文本为辅助证据。
    （实飞实锤：RCL failsafe 于 nav_state 14→5 翻转触发，返航降落完成自动解除。）
    """
    events = [m.get("event", "") for m in markers]
    outcome = next((m.get("value") for m in markers if m.get("event") == "outcome"), None)
    texts_lower = [t["text"].lower() for t in statustexts_ulog]

    def st_any(*subs):
        return [t for t in texts_lower if any(s in t for s in subs)]

    fs_ever = bool(ulog_res.get("failsafe_ever"))
    nav_rtl = any(int(v) == 5 for _, v in ulog_res.get("nav_state_changes", []) if isinstance(v, (int, float)))

    if case == "rc_loss":
        rtl_hits = st_any("return", "rtl", "failsafe")
        passed = bool(nav_rtl and fs_ever and outcome == "ok")
        return {"expected": "manual control 停发 → COM_RC_LOSS_T(2s) → NAV_RCL_ACT=2(RTL) 返航降落",
                "checks": {"nav_state_rtl_5": nav_rtl, "failsafe_ever": fs_ever,
                           "rtl_or_failsafe_statustext": rtl_hits[:3], "outcome_ok": outcome == "ok"},
                "passed": passed}
    if case == "battery_rtl":
        crit_hits = st_any("critical")
        passed = bool(nav_rtl and fs_ever and outcome == "ok")
        return {"expected": "battery off + COM_LOW_BAT_ACT=3 → critical 电量 RTL 返航降落",
                "checks": {"nav_state_rtl_5": nav_rtl, "failsafe_ever": fs_ever,
                           "critical_statustext": crit_hits[:3], "outcome_ok": outcome == "ok"},
                "passed": passed}
    if case == "baro":
        passed = bool("inject_baro_disable" in events and "inject_baro_restore" in events and outcome == "ok")
        return {"expected": "EKF2_BARO_CTRL 0→1 运行中切换：降级窗口飞行继续，恢复后正常完成",
                "checks": {"disable_restore_marked": "inject_baro_disable" in events and "inject_baro_restore" in events,
                           "outcome_ok": outcome == "ok"}, "passed": passed}
    if case == "mag":
        passed = bool("mag_preset_disabled" in events and outcome == "ok")
        return {"expected": "EKF2_MAG_TYPE=5 启动预置（非运行时注入，gz 构建限制）：磁融合全程禁用飞行完成",
                "checks": {"preset_marked": "mag_preset_disabled" in events,
                           "outcome_ok": outcome == "ok"}, "passed": passed}
    # gps / motor / battery：v1 基线等价，不硬断言
    return {"expected": f"v1 基线用例等价（{case}）：指标供对照，无硬断言",
            "checks": {"outcome": outcome}, "passed": None}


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
    t0_host = float(markers.get("trace_t0_monotonic", 0.0))
    host_texts = [{**st, "_t0": t0_host} for st in markers.get("status_texts", [])]
    mk = markers.get("markers", [])

    from pyulog import ULog
    ul = ULog(args.ulg)
    ulog_res = analyze_ulog(args.ulg)
    texts_ulog = read_ulog_statustexts(ul)
    align = align_statustexts(host_texts, texts_ulog)

    metrics = {
        "case": args.case,
        "markers": {"events": mk, "inject_t_s": markers.get("inject_t_s"),
                    "status_text_count": len(host_texts)},
        "px4_injections": read_px4_injections(args.px4log),
        "ulog": ulog_res,
        "statustext_align": align,
        "trace": trace_summary(args.trace, mk),
        "assertion": assert_case(args.case, ulog_res, mk, texts_ulog),
    }
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)
    print(f"[metrics] written {args.out}")
    print(json.dumps({"ulog": {k: ulog_res.get(k) for k in ("failsafe_ever", "gps_samples")},
                      "statustext_align": {k: align.get(k) for k in ("paired", "rate", "rate_ok")},
                      "assertion": metrics["assertion"]}, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    sys.exit(main())
