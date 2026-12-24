"""票 118 · 网关雷达扫描黑盒测试（子进程真 MuJoCo，同 test_t117_gateway_scene 约定）。

覆盖：--lidar 参数生效（/health 透出 + /api/v1/lidar params=CLI 值）、任务执行中扫描帧
推进（n_scans 增长、hit 点世界系落在场景 bbox 内、n_rays=rays×层数）、点云/栅格端点
（b64 紧凑数组可解码、cloud 随扫描增长、map 三态计数）、无 --lidar 的网关端点 enabled=False。
扫描与策略解耦：雷达不进 obs（policy 三件套协议不变，由既有 t117/t119 测试回归覆盖）。
kannonzaki mesh 模式（室外大场景，l0_mode=mesh，装载快无 hfield 采样）。
"""
import base64
import json
import socket
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[4]
PKG = ROOT / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"
VENV_PY = ROOT / "code" / ".venv" / "Scripts" / "python.exe"
RUN = PKG / "runs" / "m4_vel_b2_v1"
SCENE_CFG = ROOT / "assets" / "scenes" / "kannonzaki" / "dog_loop.json"
LIDAR_JSON = '{"fov_deg":270,"range_m":8,"rays":90,"layers":[-0.2,-0.35],"rate_hz":10}'

pytestmark = [
    pytest.mark.skipif(not (RUN / "policy.npz").is_file(), reason="现役 run 无 policy.npz"),
    pytest.mark.skipif(not SCENE_CFG.is_file(), reason="kannonzaki 无 dog_loop.json"),
]


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _req(port: int, method: str, path: str, body: dict | bytes | None = None, timeout: float = 15.0):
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
         "--scene", "kannonzaki", "--lidar", LIDAR_JSON, "--max-task-s", "60"],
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
    r = _req(port, "POST", "/api/v1/policy/deploy?name=t118_lidar_test", npz)
    assert r.get("ok") is True, r


@pytest.fixture(scope="module")
def patrol_task(gateway):
    """module 级:起一个环线航点任务供全部用例观测(rfactor=10 加速)。"""
    port, _ = gateway
    _deploy(port)
    cfg = json.loads(SCENE_CFG.read_text(encoding="utf-8"))
    body = {"waypoints": cfg["waypoints_enu"], "loop": True,
            "v_cmd": 0.5, "budget_s": 55.0, "rt_factor": 10.0}
    r = _req(port, "POST", "/api/v1/task", body)
    assert r.get("ok") is True, r
    time.sleep(4.0)  # 等 40s 仿真 → ≥400 帧 @10Hz
    return port


def test_health_exposes_lidar_params(gateway):
    port, _ = gateway
    h = _req(port, "GET", "/health")
    assert h["scene"] == "kannonzaki"
    assert h["lidar"] == {"fov_deg": 270.0, "range_m": 8.0, "rays": 90,
                          "layers": [-0.35, -0.2], "rate_hz": 10.0}


def test_lidar_scan_frames_advance(patrol_task):
    port = patrol_task
    a = _req(port, "GET", "/api/v1/lidar")
    assert a["enabled"] is True
    assert a["params"]["rays"] == 90 and a["params"]["fov_deg"] == 270.0
    assert a["n_scans"] >= 1
    scan = a["scan"]
    assert scan is not None and scan["n_rays"] == 90 * 2  # rays × 2 层
    assert scan["n_hits"] <= scan["n_rays"]
    if scan["n_hits"] > 0:
        pts = np.asarray(scan["hit_xyz"], dtype=float)
        lo = np.array([-90.0, -50.0])
        hi = np.array([95.0, 50.0])
        assert bool(np.all(pts[:, :2] >= lo)) and bool(np.all(pts[:, :2] <= hi)), \
            f"命中点越界: {pts[:, :2].min(axis=0)}..{pts[:, :2].max(axis=0)}"
        st = _req(port, "GET", "/api/v1/state")
        assert st["lidar"]["enabled"] is True
        assert st["lidar"]["n_scans"] >= a["n_scans"]  # 两笔 GET 间可恰好扫一帧:单调即可
    deadline = time.time() + 15.0
    b = a
    while time.time() < deadline:
        b = _req(port, "GET", "/api/v1/lidar")
        if b["n_scans"] > a["n_scans"]:
            break
        time.sleep(0.5)  # rt_factor 加速受机器负载影响:轮询窗口内推进即过(不卡死时序)
    assert b["n_scans"] > a["n_scans"], "扫描帧应随时钟推进(15s 窗口)"


def test_lidar_cloud_grows_and_decodes(patrol_task):
    port = patrol_task
    r = _req(port, "GET", "/api/v1/lidar/cloud")
    assert r["n"] >= 0 and r["unit"] == "cm_int16"
    raw = np.frombuffer(base64.b64decode(r["points_b64"]), dtype=np.int16)
    assert raw.size == r["n"] * 3
    if r["n"] > 0:
        pts = raw.reshape(-1, 3).astype(float) / 100.0
        assert float(np.abs(pts).max()) < 200.0  # 场景系量级
    time.sleep(1.5)
    r2 = _req(port, "GET", "/api/v1/lidar/cloud")
    assert r2["n"] >= r["n"]


def test_lidar_map_tri_state(patrol_task):
    port = patrol_task
    r = _req(port, "GET", "/api/v1/lidar/map")
    assert r["enabled"] is True
    assert r["free"] > 0 and r["occupied"] >= 0 and r["unknown"] > 0
    cells = np.frombuffer(base64.b64decode(r["cells_b64"]), dtype=np.uint8)
    assert cells.size == r["nx"] * r["ny"]
    vals = set(np.unique(cells).tolist())
    assert vals <= {0, 1, 2}
    assert 1 in vals  # 已观察到 free（环线周围开阔）


def test_lidar_disabled_by_default():
    """不开 --lidar 的网关:端点恒在但 enabled=False（既有行为不受影响的回归）。"""
    port = _free_port()
    proc = subprocess.Popen(
        [str(VENV_PY), str(PKG / "gateway_velocity.py"), str(port), "--robot", "b2",
         "--scene", "kannonzaki", "--max-task-s", "10"],
        cwd=str(PKG), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        encoding="utf-8", errors="replace")
    try:
        _wait_health(port)
        h = _req(port, "GET", "/health")
        assert h["lidar"] is None
        r = _req(port, "GET", "/api/v1/lidar")
        assert r["enabled"] is False and r["scan"] is None
        m = _req(port, "GET", "/api/v1/lidar/map")
        assert m["enabled"] is False
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            proc.kill()


def test_task_spawn_enu_override(gateway):
    """票 172:任务体 spawn_enu 覆盖出生点(env.reset options={"spawn"} 既有契约);
    wp0=spawn 使狗驻留原点,断言 state x,y ≈ 覆盖值(非 dog_loop 固化 spawn 77.7)。"""
    port, _ = gateway
    _req(port, "POST", "/api/v1/task/stop")  # module 任务可能仍在跑:先停
    time.sleep(1.0)
    _deploy(port)
    body = {"waypoints": [[78.7, -20.6]], "loop": False,
            "v_cmd": 0.5, "budget_s": 20.0, "rt_factor": 10.0,
            "spawn_enu": [78.7, -20.6, 0.5]}
    r = _req(port, "POST", "/api/v1/task", body)
    assert r.get("ok") is True, r
    time.sleep(1.5)
    st = _req(port, "GET", "/api/v1/state")
    assert abs(st["x"] - 78.7) < 1.0 and abs(st["y"] - (-20.6)) < 1.0, \
        f"spawn_enu 未生效: x={st['x']:.2f} y={st['y']:.2f}(应为 78.7/-20.6)"
    _req(port, "POST", "/api/v1/task/stop")


def test_lidar_requires_scene():
    """--lidar 无 --scene → 启动即拒（雷达扫描是场景巡检语义）。"""
    port = _free_port()
    proc = subprocess.Popen(
        [str(VENV_PY), str(PKG / "gateway_velocity.py"), str(port), "--robot", "b2",
         "--lidar", LIDAR_JSON],
        cwd=str(PKG), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        encoding="utf-8", errors="replace")
    try:
        rc = proc.wait(timeout=30)
        out = proc.stdout.read() if proc.stdout else ""
        assert rc != 0 and "--lidar 需 --scene" in out, f"rc={rc} out={out[-400:]}"
    finally:
        if proc.poll() is None:
            proc.kill()
