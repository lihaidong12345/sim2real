# 票88 刀3 · 8 ckpt rollout 采集：每个 checkpoint 走一遍网关任务闭环（deploy→task→状态回流→CSV 落盘）。
# 产物：code/m4/rollouts/<run>/ckpt_<steps>/{policy.npz, log.csv, meta.json}——后端 /api/m4/rollouts 直接消费。
# 用法（repo 根目录）: code/.venv/Scripts/python.exe code/m4/collect_ckpts.py [--run runs/m4_ppo_v1] [--port 8420]
import argparse
import json
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

M4_DIR = Path(__file__).resolve().parent


def call(method: str, base: str, path: str, body=None, raw=False, timeout=30):
    req = urllib.request.Request(base + path, method=method)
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


def ckpt_to_npz(ckpt: Path, out_dir: Path) -> bytes:
    """SB3 checkpoint zip → npz 策略包（网关部署格式）；复用 train_ppo 导出+前向自校验。"""
    sys.path.insert(0, str(M4_DIR))
    from stable_baselines3 import PPO

    from train_ppo import export_policy_npz

    model = PPO.load(str(ckpt), device="cpu")
    export_policy_npz(model, out_dir)
    return (out_dir / "policy.npz").read_bytes()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=str, default="runs/m4_ppo_v1")
    ap.add_argument("--port", type=int, default=8420)
    ap.add_argument("--feature", type=str, default="mixed")
    ap.add_argument("--cmd-vx", type=float, default=0.6)
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--rt", type=float, default=8.0, help="仿真实时倍率（采集无需演示节拍，8=快速）")
    ap.add_argument("--rerun", action="store_true", help="忽略已有产物强制重跑")
    args = ap.parse_args()

    run_dir = (M4_DIR / args.run).resolve()
    ckpts = sorted((run_dir / "ckpt").glob("ppo_*_steps.zip"))
    assert ckpts, f"无 checkpoint: {run_dir / 'ckpt'}"
    out_base = M4_DIR / "rollouts" / run_dir.name

    base = f"http://127.0.0.1:{args.port}"
    gw_proc = None
    try:
        try:
            call("GET", base, "/health", timeout=3)
            print(f"[collect] 复用已运行网关 {base}")
        except Exception:
            gw_proc = subprocess.Popen(
                [sys.executable, str(M4_DIR / "gateway.py"), str(args.port)],
                cwd=str(M4_DIR), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            for _ in range(60):
                try:
                    call("GET", base, "/health", timeout=2)
                    break
                except Exception:
                    time.sleep(0.5)
            else:
                raise RuntimeError("网关启动超时")
            print(f"[collect] 网关已启动 {base} (pid={gw_proc.pid})")

        for ckpt in ckpts:
            steps = int(ckpt.name.split("_")[1])
            name = f"ckpt_{steps:07d}"
            out_dir = out_base / name
            if not args.rerun and (out_dir / "meta.json").is_file():
                print(f"[collect] 跳过已有 {name}")
                continue
            out_dir.mkdir(parents=True, exist_ok=True)
            t0 = time.time()
            npz = ckpt_to_npz(ckpt, out_dir)
            ret = call("POST", base, f"/api/v1/policy/deploy?name={run_dir.name}/{name}", npz, raw=True)
            assert ret["ok"], ret
            ret = call("POST", base, "/api/v1/task", {"feature": args.feature, "cmd_vx": args.cmd_vx,
                                                      "duration_s": args.duration, "rt_factor": args.rt})
            task_id = ret["task_id"]
            deadline = time.time() + args.duration / args.rt + 60
            while True:
                st = call("GET", base, "/api/v1/state")
                if st.get("result"):
                    break
                if time.time() > deadline:
                    raise TimeoutError(f"{task_id} 超时未结束")
                time.sleep(0.4)
            csv_text = call("GET", base, "/api/v1/logs/export").decode("utf-8")
            (out_dir / "log.csv").write_text(csv_text, encoding="utf-8")
            meta = {
                "run": run_dir.name, "ckpt": name, "steps": steps,
                "policy": f"{run_dir.name}/{name}", "robot": "unitree_b2", "protocol": "v1",
                "feature": args.feature, "cmd_vx": args.cmd_vx, "duration_s": args.duration,
                "rt_factor": args.rt, "task_id": task_id,
                "result": st.get("result"), "progress": st.get("progress"),
                "rows": len(csv_text.splitlines()) - 1, "columns": csv_text.splitlines()[0].split(","),
                "ended_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            }
            (out_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"[collect] {name}: result={meta['result']} progress={meta['progress']:.0%} "
                  f"rows={meta['rows']}（{time.time() - t0:.1f}s）")
        print(f"[collect] 完成 {len(ckpts)} 个 ckpt → {out_base}")
    finally:
        if gw_proc is not None:
            gw_proc.terminate()
            print("[collect] 已停自启网关")


if __name__ == "__main__":
    main()
