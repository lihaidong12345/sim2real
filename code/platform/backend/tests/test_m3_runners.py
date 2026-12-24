"""M3′ 批 1 单测：实时 trace 解析器与航线解析（不依赖 PG/WSL）。"""
import pytest

from app.core import runtime
from app.core.config import get_settings, win_to_wsl_path
from app.runners.trace_bridge import parse_ned_line, parse_odom_line, wsl_home_path
from app.runners.m2b import resolve_waypoints_win


class TestTraceParsers:
    def test_odom(self):
        assert parse_odom_line("t,x,y,z") is None
        assert parse_odom_line("") is None
        row = parse_odom_line("1788698683.157,0.004,0.002,0.075")
        assert row == {"t": 1788698683.157, "phase": "fly", "pos": {"e": 0.004, "n": 0.002, "u": 0.075}}
        assert parse_odom_line("garbage") is None

    def test_ned(self):
        assert parse_ned_line("t_s,phase,x_ned,y_ned,z_ned,seq") is None
        # 列序=北/东/下（写入端 docstring：x_ned=北=世界 y）——东/北曾互换致大环镜像
        row = parse_ned_line("12.5,cruise,1.0,-2.0,-25.0,3")
        assert row == {
            "t": 12.5,
            "phase": "cruise",
            "pos": {"e": -2.0, "n": 1.0, "u": 25.0},  # NED→ENU：u = -z_ned
        }

    def test_ned_m4f_variant(self):
        """m4f trace（t_s,phase,north_m,east_m,down_m,mode）与 m3 x_ned 同序同义，同一解析器通吃。"""
        row = parse_ned_line("0.03,idle,0.025,0.022,-0.017")
        assert row == {"t": 0.03, "phase": "idle", "pos": {"e": 0.022, "n": 0.025, "u": 0.017}}

    def test_sniff_trace_kind(self):
        """表头嗅探：m4f north_m 变体曾落 t_s, 前缀被误判 odom → 回放 0 样本 404。"""
        from app.runners.trace_bridge import sniff_trace_kind

        assert sniff_trace_kind("t_s,phase,lat_deg,lon_deg,rel_alt_m,mission_seq") == "gps"
        assert sniff_trace_kind("t_s,phase,x_ned,y_ned,z_ned,seq") == "ned"
        assert sniff_trace_kind("t_s,phase,north_m,east_m,down_m,mode") == "ned"
        assert sniff_trace_kind("t,x,y,z") == "odom"
        assert sniff_trace_kind("garbage,header") == "auto"


class TestResolveWaypoints:
    def test_v1_baseline_found(self):
        p = resolve_waypoints_win("baseline_v0")
        assert p.is_file() and p.parent.name == "waypoints"

    def test_missing(self):
        import pytest

        with pytest.raises(ValueError, match="航线文件不存在"):
            resolve_waypoints_win("__nope__")

    def test_unc_path_shape(self, monkeypatch):
        monkeypatch.setattr(runtime, "is_native_linux_host", lambda: False)  # 按 WSL 形态断言
        p = wsl_home_path("m2b_trace_live.csv")
        s = get_settings()
        assert p == f"/home/{s.wsl_user}/sim2real/m2b_trace_live.csv"


def test_wsl_path_conversion(monkeypatch):
    monkeypatch.setattr(runtime, "is_native_linux_host", lambda: False)  # 按 WSL 形态断言
    assert win_to_wsl_path(r"C:\Users\a\sim2real").startswith("/mnt/c/")
