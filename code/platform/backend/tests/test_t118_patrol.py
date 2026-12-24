"""票 118 · 巡检会话服务单测(纯逻辑:场景清单/航点源解析/端口互斥/预设档)。

真网关全链(spawn+deploy+task+推流)由 test_t118_gateway_lidar.py 黑盒覆盖网关侧;
此处不拉真子进程——端口互斥用本地 dummy HTTP 服务占端口验证拒绝路径。
"""
import asyncio
import json
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest

from app.services.patrol import (LIDAR_PRESETS, PatrolError, PatrolManager,
                                 load_waypoints)


def _write_scene(base: Path, name: str, *, coverage: bool = False,
                 wps: list | None = None):
    d = base / name
    d.mkdir(parents=True)
    (d / "dog_loop.json").write_text(json.dumps({
        "spawn_enu": [1.0, 2.0, 0.0],
        "waypoints_enu": wps or [[3.0, 2.0], [2.0, 5.0]],
        "loop": True}), encoding="utf-8")
    if coverage:
        (d / "coverage_patrol.json").write_text(json.dumps({
            "spawn_enu": [1.0, 2.0, 0.0],
            "waypoints_enu": [[3.0, 2.0], [4.0, 6.0], [8.0, 6.0]]}), encoding="utf-8")


def test_load_waypoints_loop_and_coverage(tmp_path, monkeypatch):
    from app.services import patrol as pmod

    _write_scene(tmp_path, "alpha", coverage=True)
    monkeypatch.setattr(pmod, "scenes_root", lambda: tmp_path)
    loop = load_waypoints("alpha", "loop")
    assert loop["loop"] is True and len(loop["waypoints"]) == 2
    cov = load_waypoints("alpha", "coverage")
    assert cov["loop"] is False and len(cov["waypoints"]) == 3  # 覆盖巡检非环
    with pytest.raises(PatrolError):
        load_waypoints("alpha", "xx")
    _write_scene(tmp_path, "beta")
    with pytest.raises(PatrolError):  # 无 coverage_patrol.json
        load_waypoints("beta", "coverage")
    with pytest.raises(PatrolError):  # 场景不存在
        load_waypoints("nope", "loop")


def test_list_patrol_scenes(tmp_path, monkeypatch):
    from app.services import patrol as pmod

    _write_scene(tmp_path, "alpha", coverage=True)
    _write_scene(tmp_path, "beta")
    (tmp_path / "empty_dir").mkdir()
    monkeypatch.setattr(pmod, "scenes_root", lambda: tmp_path)
    scenes = {s["scene"]: s for s in pmod.list_patrol_scenes()}
    assert set(scenes) == {"alpha", "beta"}
    assert scenes["alpha"]["has_coverage"] is True
    assert scenes["beta"]["has_coverage"] is False


def test_list_patrol_scenes_spawn_enu(tmp_path, monkeypatch):
    """票 172:场景清单携带 dog_loop.json 缺省出生点(缺键/坏 JSON=None 不炸清单)。"""
    from app.services import patrol as pmod

    _write_scene(tmp_path, "alpha")  # spawn_enu=[1,2,0]
    (tmp_path / "broken").mkdir()
    (tmp_path / "broken" / "dog_loop.json").write_text("{bad json", encoding="utf-8")
    monkeypatch.setattr(pmod, "scenes_root", lambda: tmp_path)
    scenes = {s["scene"]: s for s in pmod.list_patrol_scenes()}
    assert scenes["alpha"]["spawn_enu"] == [1.0, 2.0, 0.0]
    assert scenes["broken"]["spawn_enu"] is None


def test_validate_spawn_walkable(tmp_path, monkeypatch):
    """票 172:自选出生点可走栅格校验——可走过/栅格外与不可走格拒绝/无 npz 放行。"""
    import numpy as np

    from app.services import patrol as pmod

    _write_scene(tmp_path, "alpha")
    # 4×3 栅格 res=1,x0=0,y0=0:仅 (0..3, 0..1) 行可走,iy=2 行全不可走
    walk = np.zeros((3, 4), dtype=bool)
    walk[:2, :] = True
    np.savez(tmp_path / "alpha" / "coverage_walk.npz", walk=walk,
             meta_res=np.float64(1.0), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
    monkeypatch.setattr(pmod, "scenes_root", lambda: tmp_path)
    pmod.validate_spawn_walkable("alpha", [2.5, 1.5])          # 可走格 → 放行
    pmod.validate_spawn_walkable("alpha", [2.5, 1.5, 0.7])     # 带 yaw 同样放行
    with pytest.raises(PatrolError, match="不可走"):
        pmod.validate_spawn_walkable("alpha", [1.5, 2.5])      # 不可走格
    with pytest.raises(PatrolError, match="不可走"):
        pmod.validate_spawn_walkable("alpha", [99.0, 1.5])     # 栅格外
    with pytest.raises(PatrolError, match="至少"):
        pmod.validate_spawn_walkable("alpha", [1.0])           # 缺 y
    pmod.validate_spawn_walkable("beta", [99.0, 99.0])         # 无 npz 场景 → 放行


def test_lidar_presets_cover_ticket_dimensions():
    """预设档覆盖票面参数维度:FOV/量程/线数/层高/频率(票 174 三分感知:离线档
    layers=环数整型,不参与层 z 偏移维度断言)。"""
    assert len(LIDAR_PRESETS) >= 3
    for name, p in LIDAR_PRESETS.items():
        assert {"fov_deg", "range_m", "rays", "layers", "rate_hz"} <= set(p)
        assert 90 <= p["fov_deg"] <= 360
        assert 8 <= p["range_m"] <= 16
        if isinstance(p["layers"], list):
            assert len(p["layers"]) <= 4


def test_lidar_presets_three_tier_174():
    """票 174 观测域三分:2D 现役原样(零回退)/试跑档 t169 ml4 冻结+no-go 标注/
    离线档 offline_only+t176 冻结参数(48 环×720@2Hz 12m)。"""
    legacy = {k: LIDAR_PRESETS[k] for k in
              ("标准 360°/12m", "稠密 360°/12m", "远距 360°/16m", "前向 270°/8m")}
    for p in legacy.values():  # 2D 现役档:无 tier/notice,行为零回退
        assert "tier" not in p and "offline_only" not in p

    trial = LIDAR_PRESETS["3D 试跑 4线 360°/12m"]
    assert trial["tier"] == "online_trial" and "offline_only" not in trial
    assert trial["layers"] == [-0.05, -0.15, -0.25, -0.35]  # t169 ml4 冻结
    assert trial["rays"] == 360 and trial["rays"] <= 1080   # RAYS_RANGE 域内
    assert -0.25 in trial["layers"]                          # 含现役单层平面=严格超集
    assert "no-go" in trial["notice"] and "169" in trial["notice"]

    off = LIDAR_PRESETS["3D 离线建图 48环/12m(票177)"]
    assert off["tier"] == "offline_only" and off["offline_only"] is True
    assert off["layers"] == 48 and off["rays"] == 720 and off["rate_hz"] == 2.0
    assert off["rings_elev_deg"] == [-85.0, 55.0]            # t176 冻结
    assert "177" in off["notice"]


def test_start_rejects_offline_only_preset():
    """票 174:离线建图档 start 校验拒绝(先于网关拉起/端口检查,不出进程)。"""
    off = LIDAR_PRESETS["3D 离线建图 48环/12m(票177)"]
    mgr = PatrolManager(port=1)  # 端口 1:校验若失效会走占用/拉起路径暴露

    async def run():
        return await mgr.start(scene="kannonzaki", mode="loop", lidar=off)

    with pytest.raises(PatrolError, match="offline_only"):
        asyncio.run(run())
    assert mgr.status()["status"] == "idle"  # 无残留会话态


class _DummyHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        body = json.dumps({"variant": "other-thing"}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


def test_start_rejects_occupied_port():
    srv = HTTPServer(("127.0.0.1", 0), _DummyHandler)
    th = threading.Thread(target=srv.serve_forever, daemon=True)
    th.start()
    mgr = PatrolManager(port=srv.server_address[1])
    try:

        async def run():
            return await mgr.start(scene="kannonzaki", mode="loop")

        with pytest.raises(PatrolError, match="已被占用"):
            asyncio.run(run())
    finally:
        srv.shutdown()
        srv.server_close()


def test_status_idle_and_stop_idempotent():
    mgr = PatrolManager(port=1)  # 端口 1 不会被拉起(不 spawn)
    st = mgr.status()
    assert st["status"] == "idle" and st["scene"] is None

    async def run():
        return await mgr.stop()

    out = asyncio.run(run())
    assert out["status"] == "idle"


class _AliveProc:
    """票 182:存活进程桩(returncode=None=running 语义,无真实网关)。"""

    pid = 424242

    @property
    def returncode(self):
        return None


def test_status_ended_when_result_set_and_proc_alive():
    """票 182:任务终局(result 已置)而进程仍存活=「ended」如实透出(预算到点
    UI 态不自愈修复的三态判定);state 载荷保留(冻结态数据)。"""
    mgr = PatrolManager(port=1)
    mgr._proc = _AliveProc()  # type: ignore[assignment]
    mgr._scene = "kannonzaki"
    mgr._started_at = 1.0
    mgr._last_state = {"t": 299.98, "result": "nav_timeout"}
    st = mgr.status()
    assert st["status"] == "ended"
    assert st["state"] == {"t": 299.98, "result": "nav_timeout"}


def test_status_running_without_result_and_ended_variants():
    """票 182:无 result=仍 running(进程存活);终局变体(nav_completed 等)
    一律 ended——判定只看 result 是否已置,不看值。"""
    mgr = PatrolManager(port=1)
    mgr._proc = _AliveProc()  # type: ignore[assignment]
    mgr._started_at = 1.0
    mgr._last_state = {"t": 10.0, "result": None}
    assert mgr.status()["status"] == "running"
    for res in ("nav_completed", "stuck", "fall", "timeout"):
        mgr._last_state = {"t": 60.0, "result": res}
        assert mgr.status()["status"] == "ended"
