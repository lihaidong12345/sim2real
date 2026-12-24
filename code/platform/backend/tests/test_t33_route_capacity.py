"""票33 v2：航线保存前 m2b 容量前置校验（密化点数/包络体素/z 下限）。

背景实锤：mill19-test-circle 首版 6 角点大圈（±250m）编辑器按原始角点放行，
任务链路密化后 82 > FSM 50 exit 1，任务未起飞即失败。校验与适配器单一真相源
（import m2b_make_route_params），本测试锁行为。
"""
import pytest

from app.services.waypoints import Waypoint, WaypointsFile, validate_m2b_capacity


def _wf(scene: str | None, wps, name="t"):
    wf = WaypointsFile(name=name, scene=scene)
    wf.wps = [Waypoint(x=x, y=y, z=z, hold=0) for x, y, z in wps]
    return wf


def test_giant_circle_rejected_for_densified_count():
    """mill19-test-circle 首版复刻：场景系大圈 6 角点（±250m）→ 密化 82 > 50 拒绝。

    票61 起「密化超限」可被自动分段接力治愈，但该圈弦线切楼体东翼（票60 穿障拦截）
    属分段不可治愈项 → 仍 422，且错误消息同时含点数超限与穿障段号。"""
    big = [
        (-168.3, 13.1, 14.8),
        (-176.8, -144.9, 27.0),
        (-5.5, -91.6, 27.0),
        (103.2, -195.8, 27.0),
        (243.3, 48.9, 27.0),
        (0.7, 30.2, 27.0),
    ]
    with pytest.raises(ValueError, match="超过 FSM 上限"):
        validate_m2b_capacity(_wf("mill19_building", big))


def test_cross_envelope_voxel_cap_rejected():
    """包络超体素帽（半径拉到 400m）→ 包络拒绝信息。"""
    huge = [(-400.0, 0.0, 20.0), (400.0, 0.0, 20.0)]
    with pytest.raises(ValueError, match="M2b 容量校验未通过"):
        validate_m2b_capacity(_wf("mill19_building", huge))


def test_small_ring_passes():
    """apron 量级小环（r=15,z=10,绕当前 spawn）应放行（不抛异常）。

    票56 帧修复后 spawn 从 flight_plan 现读（旧硬编码 55.06,-118.08 是剪切帧产物，
    新帧下该环的进场段穿楼被正确拒绝——fixture 必须跟真帧 spawn 走）。"""
    import json
    import math
    from pathlib import Path

    fp = Path(__file__).resolve().parents[4] / "assets" / "scenes" / "mill19_building" / "flight_plan.json"
    sx, sy, _ = json.loads(fp.read_text(encoding="utf-8"))["spawn_enu"]
    ring = [
        (sx + 15.0 * math.cos(2 * math.pi * k / 8), sy + 15.0 * math.sin(2 * math.pi * k / 8), 10.0)
        for k in range(8)
    ]
    validate_m2b_capacity(_wf("mill19_building", ring))


def test_low_waypoint_rejected():
    """低于地面安全高度 0.3m 的航点拒绝。"""
    with pytest.raises(ValueError, match="地面安全高度"):
        validate_m2b_capacity(_wf(None, [(5.0, 5.0, 0.1)]))


def test_corridor_small_route_passes():
    """走廊模式（无场景声明）小航线放行。"""
    validate_m2b_capacity(_wf(None, [(5.0, 5.0, 4.0), (15.0, 5.0, 4.0)]))
