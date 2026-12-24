"""票 117 刀 2 · 网关场景模式黑盒测试（子进程真 MuJoCo，同 test_t119_gateway_runtime 约定）。

覆盖：--scene 装载 SceneVelocityEnv（/health 透出 scene）、waypoints 航点任务全链
（部署 → 任务 → STATE.nav 进度 → 终局 ∈ {nav_completed, nav_timeout, stuck, fall}）、
无 waypoints 的既有 cmd 任务不受影响。航点任务不预设策略成功（现任策略欠跟踪为既有水平），
只验证桥接机制与终局口径。
"""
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
SCENE_CFG = ROOT / "assets" / "scenes" / "replica_office_0" / "dog_loop.json"

pytestmark = [
    pytest.mark.skipif(not (RUN / "policy.npz").is_file(), reason="现役 run 无 policy.npz"),
    pytest.mark.skipif(not SCENE_CFG.is_file(), reason="replica_office_0 无 dog_loop.json"),
]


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


def _wait_health(port: int, deadline_s: float = 60.0) -> None:
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        try:
            if _req(port, "GET", "/health").get("status") in ("idle", "running"):
                return
        except Exception:
            pass
        time.sleep(0.5)
    raise RuntimeError("网关未在时限内就绪")


@pytest.fixture(scope="module")
def gateway():
    port = _free_port()
    proc = subprocess.Popen(
        [str(VENV_PY), str(PKG / "gateway_velocity.py"), str(port), "--robot", "b2",
         "--scene", "replica_office_0", "--max-task-s", "40"],
        cwd=str(PKG), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        encoding="utf-8", errors="replace")
    try:
        _wait_health(port)
        yield port, proc
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()


def _deploy(port):
    npz = (RUN / "policy.npz").read_bytes()
    r = _req(port, "POST", f"/api/v1/policy/deploy?name=t117_scene_test", npz)
    assert r.get("ok") is True, r
    return r


def _wait_result(port, deadline_s=120.0):
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        st = _req(port, "GET", "/api/v1/state")
        if st.get("result"):
            return st
        time.sleep(1.0)
    raise RuntimeError("任务未在时限内结束")


def test_health_exposes_scene(gateway):
    port, _ = gateway
    h = _req(port, "GET", "/health")
    assert h["scene"] == "replica_office_0"
    assert h["robot"] == "unitree_b2"


def test_waypoint_task_full_chain(gateway):
    port, _ = gateway
    _deploy(port)
    cfg = json.loads(SCENE_CFG.read_text(encoding="utf-8"))
    body = {"waypoints": cfg["waypoints_enu"][:3], "loop": False,
            "v_cmd": 0.5, "budget_s": 30.0, "rt_factor": 10.0}
    r = _req(port, "POST", "/api/v1/task", body)
    assert r.get("ok") is True and r.get("scene") == "replica_office_0", r
    st = _wait_result(port)
    assert st["result"] in ("nav_completed", "nav_timeout", "stuck", "fall")
    assert st["nav"] is not None
    assert st["nav"]["waypoints"] == 3
    assert isinstance(st["nav"]["wp_index"], int)


def test_cmd_task_still_works_in_scene_mode(gateway):
    port, _ = gateway
    # 场景网关里无 waypoints 的 cmd 任务仍可用——回归确认既有行为不受影响
    body = {"cmd_vx": 0.5, "cmd_vy": 0.0, "cmd_wyaw": 0.0, "duration_s": 2.0, "rt_factor": 20.0}
    r = _req(port, "POST", "/api/v1/task", body)
    assert r.get("ok") is True and "nav" not in r, r
    st = _wait_result(port, deadline_s=60.0)
    assert st["result"] in ("drift", "success", "fall", "timeout", "truncated", "stopped")
    assert st.get("nav") is None
