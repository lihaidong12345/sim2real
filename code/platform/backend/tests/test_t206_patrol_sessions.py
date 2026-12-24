"""票 206 · 巡检会话回放录制器 + coverage npz 读数面单测(纯逻辑,不拉真网关)。

录制器数据源注入为假流(与 PatrolManager.read_state/read_map 同签名);落盘走
tmp_path 会话根。覆盖:样本采集/到达沿检测(含环线回绕)/覆盖率节拍/终局三路
(result/进程死/外部 stop)/落盘 schema/列表读数/非法 id 拒绝/coverage_grid 轴序。
pytest-asyncio auto 模式:async 用例在事件环内(录制器 create_task 同环)。
"""
import asyncio
import base64
import json

import numpy as np
import pytest

from app.services.patrol_sessions import (
    SESSION_SCHEMA,
    PatrolSessionRecorder,
    list_session_summaries,
    load_session,
    read_coverage_grid,
)


def _state(t: float, x: float, y: float, wp: int | None = None, laps: int = 0,
           result: str | None = None, quat=None) -> dict:
    st = {"t": t, "x": x, "y": y, "base_z": 0.35, "tilt_deg": 3.2,
          "vx": 0.4, "vy": 0.1, "quat": quat or [1, 0, 0, 0],
          "joint_pos": [0.01 * i for i in range(12)]}
    if wp is not None:
        st["nav"] = {"waypoints": 3, "loop": True, "wp_index": wp, "laps": laps,
                     "wp_dist": 1.2, "done": False}
    if result:
        st["result"] = result
    return st


def _map(observed=0.42, free=100, occupied=20, nx=4, ny=3):
    cells = bytes([0] * (nx * ny))
    return {"enabled": True, "nx": nx, "ny": ny, "res": 0.25, "x0": 0.0, "y0": 0.0,
            "unknown": nx * ny - free - occupied, "free": free, "occupied": occupied,
            "observed_frac": observed, "layout": "row=y asc, col=x asc",
            "cells_b64": base64.b64encode(cells).decode("ascii")}


def _make_recorder(states: list[dict], maps: list[dict] | None = None,
                   root=None, poll_s=0.0, cov_every=0.0, alive: bool = True):
    """假流录制器:states 按序吐出后挂起(或终局即停);maps 循环吐最后一帧。"""
    idx = {"i": 0}
    midx = {"i": 0}

    async def state_fn():
        i = idx["i"]
        if i < len(states):
            idx["i"] += 1
            return states[i]
        if states and states[-1].get("result"):
            return states[-1]  # 终局态持续推(冻结帧口径)
        await asyncio.sleep(0.02)  # 无终局:模拟网关读数超时窗口(契约=read_state 失败返 None)
        return None

    async def map_fn():
        if not maps:
            return {"enabled": False}
        m = maps[min(midx["i"], len(maps) - 1)]
        midx["i"] += 1
        return m

    return PatrolSessionRecorder(state_fn, map_fn, lambda: alive, poll_s=poll_s,
                                 coverage_every_s=cov_every, root=root)


async def _wait_done(rec: PatrolSessionRecorder) -> dict:
    for _ in range(300):
        await asyncio.sleep(0.01)
        if rec._task is not None and rec._task.done():
            break
    assert rec._task is not None and rec._task.done(), "录制器未按终局收口"
    return rec.summary()


async def test_recorder_samples_events_and_schema(tmp_path):
    """采样/到达沿/环线回绕/终局收口/落盘 schema 逐键断言。"""
    states = [
        _state(0.0, 1.0, 2.0, wp=0),
        _state(0.1, 1.1, 2.1, wp=0),
        _state(0.2, 1.5, 2.5, wp=1),          # wp0 抵达
        _state(0.3, 2.0, 3.0, wp=2),          # wp1 抵达
        _state(0.4, 2.5, 3.5, wp=0, laps=1),  # 末航点抵达+回绕计圈
        _state(0.5, 3.0, 4.0, wp=0, laps=1, result="nav_timeout"),
    ]
    rec = _make_recorder(states, [_map()], root=tmp_path)
    sid = rec.begin({"scene": "kannonzaki", "mode": "loop", "policy": "p",
                     "waypoints": [[1, 2], [3, 4]], "loop": True, "waypoint_count": 2})
    assert sid.startswith("20") and sid.endswith("kannonzaki")
    rec.start()
    summary = await _wait_done(rec)
    d = load_session(sid, root=tmp_path)

    assert d["schema"] == SESSION_SCHEMA
    assert d["result"] == "nav_timeout" and d["ended_at"] is not None
    assert d["duration_s"] == pytest.approx(0.5)
    assert len(d["samples"]) == 6
    s0 = d["samples"][0]
    assert {"t", "x", "y", "z", "q", "tilt", "vx", "vy", "wp", "laps", "wdist", "j"} <= set(s0)
    assert s0["q"] == [1, 0, 0, 0] and len(s0["j"]) == 12
    # 到达沿:wp0/wp1/末航点回绕三事件(回绕沿=末航点域内序号抵达)
    assert [(e["wp"], e["laps"]) for e in d["events"]] == [(0, 0), (1, 0), (2, 0)]
    assert d["events"][0]["x"] == pytest.approx(1.5)  # 抵达位置=沿样本位姿
    assert summary["n_events"] == 3 and summary["result"] == "nav_timeout"


async def test_recorder_stop_before_task_writes_file(tmp_path):
    """未 start 即 stop(外部收口路径):落盘 result=stopped,空样本不炸。"""
    rec = _make_recorder([], root=tmp_path)
    sid = rec.begin({"scene": "s", "mode": "loop", "waypoint_count": 0})
    await rec.stop("stopped")
    d = load_session(sid, root=tmp_path)
    assert d["result"] == "stopped" and d["samples"] == [] and d["events"] == []


async def test_recorder_gateway_lost_when_process_dead(tmp_path):
    """读数断流+进程死→gateway_lost 收口(不悬挂)。"""
    rec = _make_recorder([_state(0.0, 0.0, 0.0, wp=0)], maps=None, alive=False, root=tmp_path)
    sid = rec.begin({"scene": "s", "mode": "loop", "waypoint_count": 0})
    rec.start()
    await _wait_done(rec)
    assert load_session(sid, root=tmp_path)["result"] == "gateway_lost"


async def test_recorder_external_stop_interrupts_polling(tmp_path):
    """外部 stop 打断无终局挂起流:样本保留,收口=stopped。"""
    rec = _make_recorder([_state(0.0, 1.0, 1.0, wp=0), _state(0.1, 1.2, 1.2, wp=0)],
                         root=tmp_path)
    sid = rec.begin({"scene": "s", "mode": "loop", "waypoint_count": 0})
    rec.start()
    await asyncio.sleep(0.05)  # 让轮询吃掉两帧进入挂起
    await rec.stop("stopped")
    d = load_session(sid, root=tmp_path)
    assert d["result"] == "stopped" and len(d["samples"]) >= 2


async def test_recorder_coverage_snapshots_and_final_map(tmp_path):
    """覆盖率快照节拍+终图快照(stats/cells_b64)。"""
    maps = [_map(observed=0.1), _map(observed=0.5)]
    states = [
        _state(0.0, 0.0, 0.0, wp=0),
        _state(0.1, 0.1, 0.1, wp=0),
        _state(0.2, 0.2, 0.2, wp=0),
        _state(0.3, 0.3, 0.3, wp=0, result="nav_timeout"),
    ]
    rec = _make_recorder(states, maps, root=tmp_path)
    sid = rec.begin({"scene": "s", "mode": "loop", "waypoint_count": 0})
    rec.start()
    await _wait_done(rec)
    d = load_session(sid, root=tmp_path)
    assert len(d["coverage"]) >= 1
    assert d["final_map"]["nx"] == 4 and d["final_map"]["observed_frac"] == pytest.approx(0.5)
    assert base64.b64decode(d["final_map"]["cells_b64"]) == bytes(12)
    assert d["coverage"][0]["t"] is not None


async def test_session_list_and_bad_input_guards(tmp_path):
    """列表(新→旧)/坏件跳过/非法 id 拒绝/缺失 404 语义。"""
    rec = _make_recorder([_state(0.0, 0.0, 0.0, wp=0, result="nav_timeout")], root=tmp_path)
    sid = rec.begin({"scene": "alpha", "mode": "loop", "waypoint_count": 0})
    rec.start()
    await _wait_done(rec)
    (tmp_path / "broken.json").write_text("{bad", encoding="utf-8")
    lst = list_session_summaries(root=tmp_path)
    assert [s["id"] for s in lst] == [sid]
    assert lst[0]["scene"] == "alpha" and lst[0]["result"] == "nav_timeout"
    with pytest.raises(ValueError):
        load_session("../escape", root=tmp_path)
    with pytest.raises(FileNotFoundError):
        load_session("20990101_000000_alpha", root=tmp_path)


async def test_recorder_meta_snapshot_roundtrip(tmp_path):
    """meta 快照含航点计划/spawn/雷达(回放页计划层与实况同源抽检基准)。"""
    rec = _make_recorder([_state(0.0, 0.0, 0.0, wp=0, result="fall")], root=tmp_path)
    sid = rec.begin({"scene": "s", "mode": "custom", "policy": "t117nav4",
                     "lidar": {"fov_deg": 360.0}, "spawn_enu": [7.0, 8.0],
                     "waypoints": [[1, 2], [3, 4], [5, 6]], "loop": False,
                     "waypoint_count": 3})
    rec.start()
    await _wait_done(rec)
    d = load_session(sid, root=tmp_path)
    assert d["meta"]["waypoints"] == [[1, 2], [3, 4], [5, 6]]
    assert d["meta"]["spawn_enu"] == [7.0, 8.0] and d["meta"]["loop"] is False
    assert json.dumps(d)[:1] == "{"  # 可序列化冒烟


def test_coverage_grid_axis_order(tmp_path, monkeypatch):
    """coverage_grid:walk[iy,ix] 轴序(行=y 增列=x 增)+meta 键面透传;
    4 键 v1 schema(hautefort_scan 口径)同样可读。"""
    from app.services import patrol_sessions as ps

    scene_dir = tmp_path / "alpha"
    scene_dir.mkdir()
    walk = np.zeros((3, 4), dtype=bool)  # ny=3(行,y), nx=4(列,x)
    walk[1, 2] = True                     # y 行 1、x 列 2
    np.savez(scene_dir / "coverage_walk.npz", walk=walk,
             meta_res=np.float64(0.5), meta_x0=np.float64(-1.0), meta_y0=np.float64(-2.0))
    monkeypatch.setattr(ps, "_scenes_root", lambda: tmp_path)
    g = read_coverage_grid("alpha")
    assert g["nx"] == 4 and g["ny"] == 3 and g["res"] == 0.5
    assert g["n_walk"] == 1 and len(g["walk_rows"]) == 3 and len(g["walk_rows"][0]) == 4
    assert g["walk_rows"][1][2] == "1"          # 行=y=1, 列=x=2(轴序断言)
    assert g["walk_rows"][0] == "0000" and g["walk_rows"][2] == "0000"
    assert g["x0"] == -1.0 and g["y0"] == -2.0 and g["note"] is None

    with pytest.raises(ValueError):
        read_coverage_grid("../escape")
    with pytest.raises(FileNotFoundError):
        read_coverage_grid("nope")
