"""宿主平台差异单测：解释器位置、链路路径换算、COLMAP 缺省位置、链路命令的派生形式。

两种形态都在当前机器上模拟（不依赖真实操作系统）：Windows 上能测 Linux 分支，反之亦然。
"""
import base64
import re
import sys
from pathlib import Path

import pytest

from app.core import host, runtime
from app.core.config import Settings, get_settings, win_to_wsl_path
from app.runners import wsl
from app.runners.trace_bridge import wsl_home_path


@pytest.fixture
def linux_host(monkeypatch):
    monkeypatch.setattr(runtime, "is_native_linux_host", lambda: True)


@pytest.fixture
def windows_host(monkeypatch):
    monkeypatch.setattr(runtime, "is_native_linux_host", lambda: False)


class TestNativeLinuxPredicate:
    def test_linux_os_without_compose_flag(self, monkeypatch):
        monkeypatch.delenv(runtime.DEPLOY_ENV, raising=False)
        with monkeypatch.context() as m:
            m.setattr(sys, "platform", "linux")
            assert runtime.is_native_linux_host() is True

    def test_compose_plane_is_not_host(self, monkeypatch):
        """容器编排面也是 Linux，但不算宿主：口径保持原样。"""
        monkeypatch.setenv(runtime.DEPLOY_ENV, runtime.DEPLOY_COMPOSE)
        with monkeypatch.context() as m:
            m.setattr(sys, "platform", "linux")
            assert runtime.is_native_linux_host() is False

    def test_windows_os(self, monkeypatch):
        monkeypatch.delenv(runtime.DEPLOY_ENV, raising=False)
        with monkeypatch.context() as m:
            m.setattr(sys, "platform", "win32")
            assert runtime.is_native_linux_host() is False


class TestVenvPython:
    def test_windows_layout(self, windows_host):
        venv = Path("C:/r/code/.venv")
        assert host.venv_python(venv) == venv / "Scripts" / "python.exe"

    def test_linux_layout(self, linux_host):
        venv = Path("/opt/sim2real/code/platform/backend/.venv")
        assert host.venv_python(venv) == venv / "bin" / "python"

    def test_interpreter_location_has_a_single_source(self):
        """app/ 下只有 host.py 知道解释器在虚拟环境里的位置；别处再写死，Linux 上就找不到解释器。"""
        app_dir = Path(__file__).resolve().parents[1] / "app"
        strays = [
            p.relative_to(app_dir).as_posix()
            for p in app_dir.rglob("*.py")
            if p.name != "host.py"
            and re.search(r"Scripts[\"']\s*/\s*[\"']python\.exe", p.read_text(encoding="utf-8"))
        ]
        assert strays == []


class TestWinToWslPath:
    def test_windows_drive(self, windows_host):
        assert win_to_wsl_path(r"C:\Users\a\sim2real") == "/mnt/c/Users/a/sim2real"

    def test_windows_rejects_non_drive_path(self, windows_host):
        with pytest.raises(ValueError, match="非 Windows 路径"):
            win_to_wsl_path("/srv/sim2real")

    def test_linux_identity(self, linux_host):
        assert win_to_wsl_path("/srv/sim2real/assets/scenes/kannonzaki") == "/srv/sim2real/assets/scenes/kannonzaki"

    def test_linux_rejects_relative_path(self, linux_host):
        with pytest.raises(ValueError, match="绝对路径"):
            win_to_wsl_path("assets/scenes")

    def test_project_root_wsl_is_repo_itself_on_linux(self, monkeypatch, linux_host):
        monkeypatch.delenv("SIM2REAL_WSL_PROJECT_ROOT", raising=False)
        monkeypatch.setattr(Settings, "project_root_win", property(lambda self: "/srv/sim2real"))
        assert Settings(_env_file=None).project_root_wsl == "/srv/sim2real"

    def test_chain_home_is_backend_user_home_on_linux(self, linux_host):
        """Linux 宿主上链路脚本跑在后端进程自己的账号下，实时 trace 落在 $HOME/sim2real。"""
        assert wsl_home_path("m2b_trace_live.csv") == str(Path.home() / "sim2real" / "m2b_trace_live.csv")


class TestChainCmd:
    def test_linux_is_wsl_form_without_wsl_prefix(self, monkeypatch, linux_host):
        """两种形态只差 wsl.exe 前缀：后面的 base64 管道一字不差。"""
        inner = "echo '引号 空格'; exit 3"
        native = wsl.chain_cmd(inner)
        monkeypatch.setattr(runtime, "is_native_linux_host", lambda: False)
        s = get_settings()
        assert wsl.chain_cmd(inner) == ["wsl", "-d", s.wsl_distro, "-u", s.wsl_user, "--", *native]
        assert native[:2] == ["bash", "-c"]
        encoded = base64.b64encode(inner.encode("utf-8")).decode("ascii")
        assert native[2] == f"echo {encoded} | base64 -d | bash"


class TestColmapDefault:
    def test_windows(self, windows_host):
        assert host.default_colmap_bin() == "tools/bin/colmap.exe"

    def test_linux(self, linux_host):
        assert host.default_colmap_bin() == "tools/bin/colmap"

    def test_settings_default_matches_real_platform(self):
        assert Settings.model_fields["colmap_bin"].default == host.default_colmap_bin()
