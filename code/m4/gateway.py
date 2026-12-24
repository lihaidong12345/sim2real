# M4 I4 · Mock 设备网关（HTTP/JSON 简协议）：策略下发 → 模拟执行 → 数据回流
# 字段为真机 SDK 预留（部署/任务/指令/状态/日志五类端点）；模拟执行 = MuJoCo B2 + npz 策略 numpy 前向
import io
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

M4_DIR = Path(__file__).resolve().parent
if str(M4_DIR) not in sys.path:
    sys.path.insert(0, str(M4_DIR))

from env_b2 import B2TerrainEnv  # noqa: E402

STATE = {
    "t": 0.0, "base_z": 0.0, "roll_deg": 0.0, "pitch_deg": 0.0, "tilt_deg": 0.0,
    "cmd_vx": 0.0, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
    "vx": 0.0, "x": 0.0, "y": 0.0,
    "quat": [1.0, 0.0, 0.0, 0.0],  # 基座四元数 wxyz（票88 刀2：回放契约，真机=IMU imu_state.quaternion 预留）
    "x_finish": 0.0, "progress": 0.0,
    "result": None, "task_id": None, "policy": None,
    "joint_pos": [0.0] * 12, "foot_contacts": [False] * 4,
}


class DeviceSim:
    """B2 模拟设备：部署策略后按 50Hz 执行感知-决策-控制闭环。"""

    def __init__(self, feature: str = "mixed", rt_factor: float = 1.0):
        self.env = B2TerrainEnv(seed=77, feature_probs={"mixed": 1.0})
        self.feature = feature
        self.rt_factor = rt_factor
        self.policy_npz = None
        self.policy_name = None
        self.cmd = np.array([0.6, 0.0, 0.0])
        self.duration_s = 20.0
        self.lock = threading.Lock()
        self.log_rows: list[list] = []
        self._task_seq = 0
        self._thread = None

    def deploy(self, name: str, npz_bytes: bytes) -> dict:
        z = np.load(io.BytesIO(npz_bytes))
        for k in ("W0", "b0", "W1", "b1", "W2", "b2"):
            assert k in z.files, f"策略包缺 {k}"
        with self.lock:
            self.policy_npz = {k: z[k].astype(np.float32) for k in z.files}
            self.policy_name = name
            STATE["policy"] = name
        return {"ok": True, "obs_dim": int(z["W0"].shape[1]), "act_dim": int(z["W2"].shape[0])}

    def start_task(self, feature: str | None, cmd_vx: float, duration_s: float, rt_factor: float | None) -> dict:
        if self.policy_npz is None:
            raise RuntimeError("未部署策略包（先 POST /api/v1/policy/deploy）")
        if self._thread and self._thread.is_alive():
            raise RuntimeError("已有任务在执行")
        with self.lock:
            self._task_seq += 1
            task_id = f"task-{self._task_seq:04d}"
            self.feature = feature or self.feature
            self.cmd = np.array([cmd_vx, 0.0, 0.0])
            self.log_rows = []
            self.duration_s = duration_s
            self.rt_factor = rt_factor or self.rt_factor
        STATE["result"] = None
        STATE["task_id"] = task_id
        self._thread = threading.Thread(target=self._run, args=(task_id, duration_s, rt_factor or self.rt_factor), daemon=True)
        self._thread.start()
        return {"ok": True, "task_id": task_id, "feature": self.feature}

    def _forward(self, obs: np.ndarray) -> np.ndarray:
        z = self.policy_npz
        h = np.tanh(obs @ z["W0"].T + z["b0"])
        h = np.tanh(h @ z["W1"].T + z["b1"])
        return h @ z["W2"].T + z["b2"]

    def _run(self, task_id: str, duration_s: float, rt_factor: float):
        env = self.env
        obs, info = env.reset(seed=5150, options={"feature": self.feature})
        x_finish = info["x_finish"]
        max_steps = int(min(duration_s, 30.0) / 0.02)
        t_start = time.time()
        result = None
        for i in range(max_steps):
            with self.lock:
                obs[6] = self.cmd[0]  # obs 布局: 0-2 重力投影, 3-5 gyro, 6-8 cmd
            action = np.clip(self._forward(obs), -1.0, 1.0)
            obs, r, term, trunc, info = env.step(action)
            d = env.data
            g1 = d.contact.geom1[: d.ncon] if d.ncon else ()
            g2 = d.contact.geom2[: d.ncon] if d.ncon else ()
            contacts = [bool(np.any(g1 == g) or np.any(g2 == g)) for g in env.foot_gids]
            # 票88 刀2：基座完整位姿（MuJoCo free joint qpos[0:7]=xyz+四元数 wxyz）
            base_x, base_y = float(d.qpos[0]), float(d.qpos[1])
            quat = [round(float(v), 4) for v in d.qpos[3:7]]
            with self.lock:
                STATE.update(t=round(i * 0.02, 2), base_z=round(float(d.qpos[2]), 3),
                             cmd_vx=round(float(self.cmd[0]), 2),
                             cmd_vy=round(float(self.cmd[1]), 2), cmd_wyaw=round(float(self.cmd[2]), 2),
                             vx=round(info["vx"], 3), x=round(base_x, 3), y=round(base_y, 3),
                             quat=quat,
                             x_finish=round(info["x_finish"], 2),
                             progress=info["progress"], tilt_deg=round(info["tilt_deg"], 1),
                             joint_pos=[round(float(v), 3) for v in d.qpos[env.qa]],
                             foot_contacts=contacts)
                # 列序：旧 6+12 列前缀不变（旧 CSV 消费方兼容），票88 新列一律尾追加
                self.log_rows.append([
                    round(i * 0.02, 2), STATE["cmd_vx"], STATE["vx"], STATE["base_z"], STATE["tilt_deg"],
                    round(info["progress"], 3)] + STATE["joint_pos"]
                    + [STATE["cmd_vy"], STATE["cmd_wyaw"], round(base_x, 3), round(base_y, 3)] + quat
                    + [int(c) for c in contacts])
            if term or trunc:
                result = info.get("terminal_result", "timeout")
                break
            # 实时节拍
            target = (i + 1) * 0.02 / rt_factor
            delay = t_start + target - time.time()
            if delay > 0:
                time.sleep(delay)
        with self.lock:
            STATE["result"] = result or "timeout"
            print(f"[gateway] {task_id} 结束: result={STATE['result']} progress={STATE['progress']:.0%}", flush=True)
        self._write_artifact(task_id, result or "timeout")

    # 票88 刀2：列序=旧 6 列 + 12 关节角（旧 CSV 消费方兼容）+ 新列尾追加（基座完整位姿+足接触）
    ARTIFACT_HEADER = [
        "t", "cmd_vx", "est_vx", "base_z", "tilt_deg", "progress",
        "q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q11",
        "cmd_vy", "cmd_wyaw", "base_x", "base_y", "quat_w", "quat_x", "quat_y", "quat_z",
        "fc0", "fc1", "fc2", "fc3",
    ]

    def _write_artifact(self, task_id: str, result: str) -> None:
        out = M4_DIR / "gateway_runs" / task_id
        try:
            out.mkdir(parents=True, exist_ok=True)
            rows_text, n = self.export_csv()
            (out / "log.csv").write_text(rows_text, encoding="utf-8")
            with self.lock:
                meta = {
                    "task_id": task_id, "protocol": "v1", "robot": "unitree_b2",
                    "policy": STATE["policy"], "feature": self.feature,
                    "cmd_vx": STATE["cmd_vx"], "cmd_vy": STATE["cmd_vy"], "cmd_wyaw": STATE["cmd_wyaw"],
                    "duration_s": self.duration_s, "rt_factor": self.rt_factor,
                    "result": result, "progress": STATE["progress"], "rows": n,
                    "schema": "log.csv 列见本文件 columns；回放契约=基座完整位姿(base_x/base_y/quat_*)+12 关节角",
                    "columns": self.ARTIFACT_HEADER,
                    "ended_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                }
            (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
            print(f"[gateway] 产物落盘 {out}（{n} 行）", flush=True)
        except OSError as e:
            print(f"[gateway] 产物落盘失败 {task_id}: {e}", flush=True)

    def list_artifacts(self) -> list[dict]:
        """设备侧任务产物清单（真机预留：设备持有其历史任务 run 元数据）。"""
        root = M4_DIR / "gateway_runs"
        if not root.is_dir():
            return []
        items = []
        for d in sorted(root.iterdir()):
            mf = d / "meta.json"
            if not mf.is_file():
                continue
            try:
                items.append(json.loads(mf.read_text(encoding="utf-8")))
            except (OSError, ValueError):
                continue
        return items

    def export_csv(self) -> tuple[str, int]:
        import csv as _csv

        from io import StringIO

        buf = StringIO()
        w = _csv.writer(buf)
        w.writerow(self.ARTIFACT_HEADER)
        with self.lock:
            w.writerows(self.log_rows)
            n = len(self.log_rows)
        return buf.getvalue(), n


SIM = DeviceSim()


class Handler(BaseHTTPRequestHandler):
    def _send(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):  # 静默默认访问日志
        pass

    def do_GET(self):
        if self.path == "/health":
            self._send(200, {"device_id": "b2-sim-001", "robot": "unitree_b2", "mode": "sim-mock",
                             "status": "running" if (SIM._thread and SIM._thread.is_alive()) else "idle",
                             "policy": STATE["policy"], "protocol": "v1"})
        elif self.path == "/api/v1/state":
            with SIM.lock:
                self._send(200, dict(STATE))
        elif self.path == "/api/v1/tasks":
            self._send(200, {"ok": True, "tasks": SIM.list_artifacts()})
        elif self.path.startswith("/api/v1/logs/export"):
            csv_text, n = SIM.export_csv()
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", 'attachment; filename="b2_run_log.csv"')
            self.end_headers()
            self.wfile.write(csv_text.encode("utf-8"))
            print(f"[gateway] 回流日志 {n} 行", flush=True)
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        try:
            if self.path.startswith("/api/v1/policy/deploy"):
                name = self.path.split("name=")[-1].split("&")[0] or "unnamed"
                self._send(200, SIM.deploy(name, body))
            elif self.path == "/api/v1/task":
                req = json.loads(body or b"{}")
                self._send(200, SIM.start_task(req.get("feature"), float(req.get("cmd_vx", 0.6)),
                                               float(req.get("duration_s", 20.0)),
                                               float(req.get("rt_factor", 1.0))))
            elif self.path == "/api/v1/cmd":
                req = json.loads(body or b"{}")
                with SIM.lock:
                    SIM.cmd = np.array([float(req.get("vx", SIM.cmd[0])),
                                        float(req.get("vy", SIM.cmd[1])),
                                        float(req.get("wyaw", SIM.cmd[2]))])
                self._send(200, {"ok": True, "cmd": [round(v, 2) for v in SIM.cmd]})
            elif self.path == "/api/v1/task/stop":
                with SIM.lock:
                    STATE["result"] = "stopped"
                self._send(200, {"ok": True})
            else:
                self._send(404, {"error": "not found"})
        except Exception as e:
            self._send(400, {"error": str(e)})


def serve(port: int = 8420):
    httpd = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"[gateway] Mock 设备网关 http://127.0.0.1:{port} (device b2-sim-001)", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    serve(port=int(sys.argv[1]) if len(sys.argv) > 1 else 8420)
