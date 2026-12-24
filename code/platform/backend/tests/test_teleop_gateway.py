"""票89 狗端遥操作 · gateway_velocity 网关补丁黑盒测试(子进程真 MuJoCo)。

补丁面(平台自持副本,票22 产物,非 v1 只读域):
- /api/v1/cmd 钳幅到适配域 cmds.CMD_LOW/HIGH(vx[0,1]/vy±0.4/wyaw±0.6,后退=回零);
- cmd 看门狗:首次 /api/v1/cmd POST 激活(流式模式),--cmd-timeout(默认 0.5s)无帧→指令回零
  ——一次性 cmd 闭环(run_velocity.ps1/eval)从不 POST cmd,不受影响(向后兼容);
- 软围栏 --fence(默认 0=关,既有 eval 长距 sweep 不受影响):越界时朝外分量钳零+fence_hit;
- STATE 补 quat(wxyz,票88 刀2 同款,实况 3D 驱动 dogActor 需要)。

跑法:子进程 = code/.venv python(带 mujoco),pytest 侧只做 HTTP 断言。
"""
import json
import socket
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
PKG = ROOT / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
VENV_PY = ROOT / "code" / ".venv" / "Scripts" / "python.exe"
POLICY_NPZ = PKG / "runs" / "m4_vel_b2_v1" / "policy.npz"

CMD_DOMAIN = {"vx": (0.0, 1.0), "vy": (-0.4, 0.4), "wyaw": (-0.6, 0.6)}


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
    with urllib.request.urlopen(r, timeout=timeout) as resp:
        raw = resp.read()
    ctype = "application/json"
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


def _is_idle(st: dict) -> bool:
    # 全新网关 task_id=None；运行中 result=None 且 task_id 非空；结束/停止后 result 非空
    return st.get("result") is not None or st.get("task_id") is None


def _wait_task_done(port: int, deadline_s: float = 30.0) -> dict:
    t0 = time.time()
    while time.time() - t0 < deadline_s:
        st = _req(port, "GET", "/api/v1/state")
        if _is_idle(st):
            return st
        time.sleep(0.2)
    raise RuntimeError("task 未按时结束")


def _ensure_idle(port: int, deadline_s: float = 30.0) -> None:
    """上一用例任务自然结束后再开新任务（task/stop 不杀线程，不能当结束用）。"""
    _wait_task_done(port, deadline_s)


@pytest.fixture(scope="module")
def gw_default():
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


@pytest.fixture(scope="module")
def gw_fence():
    port = _free_port()
    proc = subprocess.Popen(
        [str(VENV_PY), str(PKG / "gateway_velocity.py"), str(port), "--robot", "b2",
         "--fence", "1.0", "--cmd-timeout", "999"],
        cwd=str(PKG), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    try:
        _wait_health(port)
        yield port
    finally:
        proc.kill()
        proc.wait(timeout=10)


def _deploy_and_start(port: int, cmd: dict, duration_s: float = 3.0, rt: float = 1.0) -> dict:
    _ensure_idle(port)
    ack = _req(port, "POST", f"/api/v1/policy/deploy?name=t89/{POLICY_NPZ.stem}",
               POLICY_NPZ.read_bytes())
    # 票123：deploy 回执带 sha256（npz 字节摘要），/api/v1/state 透出 policy_sha256（对账/跳过 re-deploy 依据）
    import hashlib as _hl
    assert ack["sha256"] == _hl.sha256(POLICY_NPZ.read_bytes()).hexdigest()
    st = _req(port, "GET", "/api/v1/state")
    assert st["policy_sha256"] == ack["sha256"]
    return _req(port, "POST", "/api/v1/task",
                {"cmd_vx": cmd.get("vx", 0.0), "cmd_vy": cmd.get("vy", 0.0),
                 "cmd_wyaw": cmd.get("wyaw", 0.0), "duration_s": duration_s, "rt_factor": rt})


def test_cmd_clamped_to_domain(gw_default):
    _deploy_and_start(gw_default, {"vx": 0.0}, duration_s=1.0)
    r = _req(gw_default, "POST", "/api/v1/cmd", {"vx": 5.0, "vy": -3.0, "wyaw": 9.0})
    assert r["cmd"] == [1.0, -0.4, 0.6]
    r = _req(gw_default, "POST", "/api/v1/cmd", {"vx": -2.0, "vy": 0.0, "wyaw": 0.0})
    assert r["cmd"] == [0.0, 0.0, 0.0]  # 后退不在适配域(票22),钳到回零
    _wait_task_done(gw_default)


def test_state_has_quat_wxyz(gw_default):
    _deploy_and_start(gw_default, {"vx": 0.4}, duration_s=1.0)
    time.sleep(0.8)
    st = _req(gw_default, "GET", "/api/v1/state")
    assert isinstance(st.get("quat"), list) and len(st["quat"]) == 4
    assert abs(sum(v * v for v in st["quat"]) - 1.0) < 0.05  # 单位四元数
    _wait_task_done(gw_default)


def test_watchdog_zeroes_after_silence(gw_default):
    _deploy_and_start(gw_default, {"vx": 0.5}, duration_s=4.0)
    _req(gw_default, "POST", "/api/v1/cmd", {"vx": 0.6})  # 首次 POST = 激活看门狗
    time.sleep(0.9)  # > --cmd-timeout 默认 0.5s
    st = _req(gw_default, "GET", "/api/v1/state")
    assert st["cmd_vx"] == 0.0, f"静默 {0.9}s 后应回零, 实际 cmd_vx={st['cmd_vx']}"
    assert st["watchdog_zeroed"] is True
    _wait_task_done(gw_default)


def test_watchdog_kept_alive_by_stream(gw_default):
    _deploy_and_start(gw_default, {"vx": 0.5}, duration_s=4.0)
    for _ in range(5):  # 0.15s 间隔流式喂帧 ≈ 0.75s > 超时窗
        _req(gw_default, "POST", "/api/v1/cmd", {"vx": 0.6})
        time.sleep(0.15)
    st = _req(gw_default, "GET", "/api/v1/state")
    assert st["cmd_vx"] > 0.3, "流式喂帧期间看门狗不得回零"
    assert st["watchdog_zeroed"] is False
    _wait_task_done(gw_default)


def test_legacy_one_shot_cmd_unaffected(gw_default):
    """run_velocity.ps1/eval 闭环只在 task 启动时设 cmd、从不 POST /api/v1/cmd——看门狗不得激活。"""
    _deploy_and_start(gw_default, {"vx": 0.5}, duration_s=3.0)
    time.sleep(1.2)
    st = _req(gw_default, "GET", "/api/v1/state")
    assert st["cmd_vx"] == 0.5, "一次性 cmd 闭环看门狗不得回零(向后兼容)"
    _wait_task_done(gw_default)


def test_no_fence_by_default(gw_default):
    """默认 fence=0=关:既有 eval 长距 sweep 不受影响(策略实际步速≈0.2m/s=票22 已知水平,
    断言只要求越过 fence=1.0 量级+fence_hit 恒 False)。"""
    _deploy_and_start(gw_default, {"vx": 1.0}, duration_s=10.0, rt=8.0)
    time.sleep(1.8)  # rt8 → t_sim≈10s 走完
    st = _req(gw_default, "GET", "/api/v1/state")
    assert st["x"] > 1.5, f"无围栏应持续前行: x={st['x']}"
    assert st["fence_hit"] is False
    _wait_task_done(gw_default)


def test_fence_clamps_outward_cmd(gw_fence):
    _deploy_and_start(gw_fence, {"vx": 1.0}, duration_s=6.0, rt=8.0)
    time.sleep(1.2)  # t_sim≈9.6s → 必然越过 fence=1.0
    st = _req(gw_fence, "GET", "/api/v1/state")
    assert st["fence_hit"] is True, f"fence=1.0 越界未标记: x={st['x']}"
    assert st["cmd_vx"] == 0.0, "越界后朝外 vx 分量应钳零"
    assert st["x"] < 2.0, f"围栏内应停住: x={st['x']}"
    _wait_task_done(gw_fence)
