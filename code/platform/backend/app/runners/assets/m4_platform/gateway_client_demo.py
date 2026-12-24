# M4 平台自持训练包 · 网关闭环演示客户端（上层平台视角，语义对齐 v1 gateway_demo.py）
# 健康检查 → 策略部署 → 三维指令任务下发 → 状态回流 → CSV 导出（目标=自持网关副本 gateway_velocity.py）
import argparse
import json
import sys
import time
import urllib.request
from pathlib import Path

PKG_DIR = Path(__file__).resolve().parent


def call(port: int, method: str, path: str, body=None, raw=False, timeout=30):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method=method)
    data = None
    if body is not None and not raw:
        data = json.dumps(body).encode("utf-8")
        req.add_header("Content-Type", "application/json")
    elif raw:
        data = body
        req.add_header("Content-Type", "application/octet-stream")
    with urllib.request.urlopen(req, data=data, timeout=timeout) as r:
        payload = r.read()
        return json.loads(payload) if payload[:1] in (b"{", b"[") else payload


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", type=str, required=True, help="policy.npz 路径（相对本包或绝对）")
    ap.add_argument("--name", type=str, default="m4_vel_policy")
    ap.add_argument("--feature", type=str, default="flat")
    ap.add_argument("--cmd-vx", type=float, default=0.6)
    ap.add_argument("--cmd-vy", type=float, default=0.0)
    ap.add_argument("--cmd-wyaw", type=float, default=0.0)
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--rt", type=float, default=2.0, help="仿真实时倍率（2=两倍速）")
    ap.add_argument("--port", type=int, default=8420)
    ap.add_argument("--out", type=str, default="", help="证据目录（CSV+摘要），空=不落盘")
    args = ap.parse_args()

    # 1. 健康检查
    health = call(args.port, "GET", "/health")
    print(f"[demo] 1/6 健康检查: {health}")
    assert health["status"] == "idle", "设备忙"

    # 2. 策略包部署（npz 二进制直传）
    npz_path = Path(args.policy) if Path(args.policy).is_absolute() else (PKG_DIR / args.policy)
    ret = call(args.port, "POST", f"/api/v1/policy/deploy?name={args.name}", npz_path.read_bytes(), raw=True)
    print(f"[demo] 2/6 策略部署: {ret} ({npz_path.name}, {npz_path.stat().st_size} bytes)")
    assert ret["ok"]

    # 3. 任务下发（三维指令完整下发——自持副本把 cmd 全量写进 obs）
    ret = call(args.port, "POST", "/api/v1/task",
               {"feature": args.feature, "cmd_vx": args.cmd_vx, "cmd_vy": args.cmd_vy,
                "cmd_wyaw": args.cmd_wyaw, "duration_s": args.duration, "rt_factor": args.rt})
    print(f"[demo] 3/6 任务下发: {ret}")
    task_id = ret["task_id"]

    # 4. 状态回流轮询
    print(f"[demo] 4/6 状态回流（{args.feature}, cmd=({args.cmd_vx}, {args.cmd_vy}, {args.cmd_wyaw})）:")
    t0 = time.time()
    last = None
    while True:
        time.sleep(0.5)
        s = call(args.port, "GET", "/api/v1/state")
        cur = (s["rms"], s["result"])
        if cur != last:
            last = cur
            print(f"    t={s['t']:5.1f}s vx={s['vx']:+.2f}/{s['cmd_vx']:+.2f} vy={s['vy']:+.2f}/{s['cmd_vy']:+.2f} "
                  f"wz={s['wz']:+.2f}/{s['cmd_wyaw']:+.2f} rms={s['rms']:.2f} z={s['base_z']:.2f} "
                  f"tilt={s['tilt_deg']:4.1f}° 触地={sum(s['foot_contacts'])}/4")
        if s["result"] is not None:
            break
        if time.time() - t0 > (args.duration + 30) / args.rt + 20:
            print("[demo] 超时中止")
            call(args.port, "POST", "/api/v1/task/stop")
            break

    # 5. 日志导出
    if args.out:
        out_dir = Path(args.out)
        out_dir.mkdir(parents=True, exist_ok=True)
        csv_bytes = call(args.port, "GET", "/api/v1/logs/export")
        (out_dir / "gateway_run_log.csv").write_bytes(csv_bytes)
        s = call(args.port, "GET", "/api/v1/state")
        summary = {"task_id": task_id, "health": health, "policy": ret, "task": ret,
                   "final_state": s, "result": s["result"], "rms": s["rms"]}
        (out_dir / "gateway_summary.json").write_text(
            json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        n_rows = len(csv_bytes.decode().strip().splitlines()) - 1
        print(f"[demo] 5/6 完成: CSV {n_rows} 行 + 摘要 -> {out_dir}")
        print(f"[demo] 任务结果: {s['result']}  跟踪RMS {s['rms']:.2f}")
        return 0 if s["result"] == "success" else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
