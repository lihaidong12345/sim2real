"""遥测桥单元测试：trace 解析 / ENU 投影 / tail 尾随与重写重置 / land 相位位置钳制。"""
import asyncio

from app.runners.trace_bridge import LandPosClamp
from app.services.telemetry_bridge import EnuProjector, parse_trace_line, tail_file


def test_parse_trace_line():
    assert parse_trace_line("t_s,phase,lat_deg,lon_deg,rel_alt_m,mission_seq") is None
    assert parse_trace_line("") is None
    parsed = parse_trace_line("1.5,takeoff,30.0,114.0,27.5,0")
    assert parsed == {"t": 1.5, "phase": "takeoff", "lat": 30.0, "lon": 114.0, "alt": 27.5}
    assert parse_trace_line("bad,row") is None


def test_enu_projector():
    p = EnuProjector(30.0, 114.0, 50.0)
    origin = p.project(30.0, 114.0, 50.0)
    assert origin == {"e": 0.0, "n": 0.0, "u": 0.0}
    east = p.project(30.0, 114.001, 52.0)
    north = p.project(30.001, 114.0, 51.0)
    assert east["e"] == pytest_approx(111320 * 0.001 * 0.8660254, 1.0)
    assert north["n"] == pytest_approx(111320 * 0.001, 1.0)
    assert east["u"] == pytest_approx(2.0, 1e-6)
    assert abs(north["e"]) < 1e-9


def pytest_approx(expected, tol):
    class _Approx:
        def __eq__(self, other):
            return abs(other - expected) <= tol

    return _Approx()


def test_land_pos_clamp():
    """票46 反馈：land 相位位置钳到触地点——静置期 EKF 漂移（office 实测 ±300m）不进回放。"""
    clamp = LandPosClamp()
    touch = {"e": 0.4, "n": 1.0, "u": 0.0}
    # 飞行相位正常透传并记录末位
    assert clamp.apply({"e": 1.7, "n": 1.4, "u": -0.2}, "idle") == {"e": 1.7, "n": 1.4, "u": -0.2}
    assert clamp.apply(touch, "descend") == touch
    # land 相位：无论漂多远，位置钳到触地点
    assert clamp.apply({"e": -302.0, "n": -191.0, "u": -384.0}, "land") == touch
    assert clamp.apply({"e": 104.0, "n": 104.0, "u": 105.0}, "land") == touch
    # 首 sample 即 land（无末位可钳）：透传不崩溃
    fresh = LandPosClamp()
    first = {"e": 9.0, "n": 9.0, "u": 0.0}
    assert fresh.apply(first, "land") == first


async def test_tail_file_reads_new_lines_and_handles_rewrite(tmp_path):
    target = tmp_path / "trace.csv"
    target.write_text("t_s,phase\n", encoding="utf-8")
    stop = asyncio.Event()
    lines: list[str] = []

    async def on_line(line: str) -> None:
        lines.append(line)

    task = asyncio.create_task(tail_file(target, on_line, stop, poll_interval=0.05))
    await asyncio.sleep(0.15)
    with target.open("a", encoding="utf-8") as f:
        f.write("1.0,takeoff\n")
        f.write("2.0,inspect\n")
        f.flush()
    await asyncio.sleep(0.25)
    # 重写（尺寸收缩）：attempt 重试场景
    target.write_text("0.5,takeoff\n", encoding="utf-8")
    await asyncio.sleep(0.3)
    stop.set()
    await task

    assert "1.0,takeoff" in lines
    assert "2.0,inspect" in lines
    assert lines[-1] == "0.5,takeoff"
