"""票 119 刀3 · 网关 runtime 配置消费黑盒测试（子进程真 MuJoCo，同 test_teleop_gateway 约定）。

覆盖：meta 端点装载与 /health、/api/v1/state 生效摘要；npz-only 旧协议回退不 404；
默认 meta 与 npz-only 行为一致（同任务终态逐位相等）；参数级——action_clip 与看门狗
超时随 runtime 变化；机型不符拒收。npz-only/等价性对比用独立网关实例（meta 一经装载
持续生效，共享实例会互相污染）。
"""
import contextlib
import json
import socket
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
PKG = ROOT / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
VENV_PY = ROOT / "code" / ".venv" / "Scripts" / "python.exe"
RUN = PKG / "runs" / "m4_vel_b2_v1"

pytestmark = pytest.mark.skipif(not (RUN / "policy_runtime.json").is_file(),
                                reason="现役 run 未回填 policy_runtime.json")

RT_DEFAULT = json.loads((RUN / "policy_runtime.json").read_text(encoding="utf-8"))


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _req(port: int, method: str, path: str, body: dict | bytes | None = None, timeout: float = 10.0):
    url = f"http://127.0.0.1:{port}{path}"
    data = None
    headers = {}
    if body is not None:
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        headers["Content-Type"] = "application/json"
    r = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(r, timeout=timeout) as resp:
            raw = resp.read()
    except urllib.error.HTTPError as e:
        return {"_status": e.code, **json.loads(e.read() or b"{}")}
    try:
        return json.loads(raw)
    except Exception:
        return raw


def _wait_health(port: int, deadline_s: float = 40.0) -> None:
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        try:
            _req(port, "GET", "/health", timeout=2.0)
            return
        except Exception:
            time.sleep(0.3)
    raise RuntimeError(f"gateway {port} 健康检查超时")


def _wait_task_done(port: int, deadline_s: float = 30.0) -> dict:
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        st = _req(port, "GET", "/api/v1/state")
        if st.get("result") is not None or st.get("task_id") is None:
            return st
        time.sleep(0.2)
    raise RuntimeError("task 未按时结束")


@contextlib.contextmanager
def _gw():
    port = _free_port()
    proc = subprocess.Popen(
        [str(VENV_PY), str(PKG / "gateway_velocity.py"), str(port), "--robot", "b2"],
        cwd=str(PKG), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    try:
        _wait_health(port)
        yield port
    finally:
        proc.kill()
        proc.wait(timeout=10)


def _deploy(port: int, runtime: dict | None = None, manifest: dict | None = None) -> dict | None:
    _req(port, "POST", "/api/v1/policy/deploy?name=t119/m4_vel_b2_v1",
         (RUN / "policy.npz").read_bytes())
    if runtime is None and manifest is None:
        return None
    return _req(port, "POST", "/api/v1/policy/meta",
                {"name": "m4_vel_b2_v1", "manifest": manifest, "runtime": runtime})


def _run_task(port: int, duration_s: float = 2.0, rt: float = 4.0) -> dict:
    _req(port, "POST", "/api/v1/task", {"cmd_vx": 0.6, "cmd_vy": 0.0, "cmd_wyaw": 0.0,
                                        "duration_s": duration_s, "rt_factor": rt})
    return _wait_task_done(port)


def test_health_state_default_summary():
    with _gw() as port:
        h = _req(port, "GET", "/health")
        # 票 216 对账注:票 214 档案槽位给 runtime_summary 增 profile/policy_backend 两键
        # (缺省 None),本断言收口轮补齐——214 收口未跑全量 backend 套件的既有欠账。
        assert h["runtime"] == {"source": "default", "schema_version": None, "robot": None,
                                "profile": None, "policy_backend": None,
                                "ctrl_dt_s": 0.02, "control_hz": 50, "action_clip": 1.0,
                                "cmd_low": [0.0, -0.4, -0.6], "cmd_high": [1.0, 0.4, 0.6],
                                "cmd_timeout_s": 0.5, "fence_m": 0.0, "max_task_s": 30.0}
        assert _req(port, "GET", "/api/v1/state")["runtime"]["source"] == "default"


def test_meta_applies_and_summary_flips():
    with _gw() as port:
        r = _deploy(port, runtime=RT_DEFAULT)
        assert r["ok"] is True
        assert r["applied"]["source"] == "runtime"
        assert r["applied"]["schema_version"] == 1
        assert r["applied"]["robot"] == "unitree_b2"
        assert _req(port, "GET", "/api/v1/state")["runtime"]["source"] == "runtime"


def test_npz_only_task_runs_without_meta():
    """旧协议：只发 npz、从不 POST meta → 任务正常跑（不 404），摘要保持 default。"""
    with _gw() as port:
        _deploy(port)
        st = _run_task(port)
        assert st["result"] in ("timeout", "fall", "drift", "success")
        assert st["runtime"]["source"] == "default"


def test_default_meta_equivalent_to_npz_only():
    """验收主线：默认 runtime 值 = 今日硬编码 → 同任务终态逐位一致。"""
    with _gw() as port:
        _deploy(port)
        a = _run_task(port)
        _deploy(port, runtime=RT_DEFAULT)
        b = _run_task(port)
        for k in ("x", "y", "rms", "tilt_deg", "vx", "result"):
            assert a[k] == b[k], f"npz-only 与默认 meta 终态分歧: {k} {a[k]} != {b[k]}"


def test_action_clip_param_changes_behavior():
    """参数级：action_clip=0 → 动作全零=站姿定住，位移远小于默认裁剪。"""
    with _gw() as port:
        _deploy(port, runtime={**RT_DEFAULT, "control": {**RT_DEFAULT["control"], "action_clip": 0.0}})
        frozen = _run_task(port)
        assert frozen["x"] < 0.15, f"clip=0 应定住: x={frozen['x']}"
        assert frozen["runtime"]["action_clip"] == 0.0
        _deploy(port, runtime=RT_DEFAULT)
        walking = _run_task(port)
        assert walking["x"] > frozen["x"] + 0.2, "默认裁剪应正常前行"


def test_watchdog_timeout_param_changes_behavior():
    """参数级：runtime 看门狗 0.2s → 静默 0.35s 回零（默认 0.5s 不会）。"""
    with _gw() as port:
        _deploy(port, runtime={**RT_DEFAULT, "safety": {**RT_DEFAULT["safety"], "watchdog_timeout_s": 0.2}})
        _req(port, "POST", "/api/v1/task", {"cmd_vx": 0.5, "duration_s": 3.0, "rt_factor": 1.0})
        _req(port, "POST", "/api/v1/cmd", {"vx": 0.6})  # 首次 POST = 激活看门狗
        time.sleep(0.35)
        st = _req(port, "GET", "/api/v1/state")
        assert st["cmd_vx"] == 0.0 and st["watchdog_zeroed"] is True
        assert st["runtime"]["cmd_timeout_s"] == 0.2
        _wait_task_done(port)


def test_robot_mismatch_meta_rejected():
    with _gw() as port:
        _deploy(port, runtime=RT_DEFAULT)
        r = _deploy(port, runtime={**RT_DEFAULT, "robot": "unitree_go2"})
        assert r["_status"] == 400 and "机型" in r["error"]
        assert _req(port, "GET", "/api/v1/state")["runtime"]["robot"] == "unitree_b2"  # 旧配置不动
