"""算力看板采样：容器里项目根没有盘符，磁盘统计要以文件系统根为目标。"""
import sys
from pathlib import PurePosixPath
from types import SimpleNamespace

import pytest

from app.services import system_resources as sr


def _settings_with_project_root(root: str) -> SimpleNamespace:
    return SimpleNamespace(project_root_win=root)


async def _no_gpu(max_age_s: float = 2.0) -> dict | None:
    return None


@pytest.mark.asyncio
async def test_disk_usage_targets_the_filesystem_root_in_the_container(monkeypatch):
    """容器里项目根是 /sim2real/…：按前三个字符取盘符会得到 /si，目录不存在，接口回 500。

    测试跑在 Windows 上，容器里的路径语义用 PurePosixPath 模拟（采样只用到了路径的锚点）。
    """
    root = "/sim2real/code/platform/backend"
    monkeypatch.setattr(sr, "Path", PurePosixPath)
    monkeypatch.setattr(sr, "get_settings", lambda: _settings_with_project_root(root))
    monkeypatch.setattr(sr, "gpu_info", _no_gpu)
    sample = await sr.sample_resources(token_status=[])
    assert sample["disk"]["drive"] == "/"
    assert sample["disk"]["total_gb"] > 0


@pytest.mark.asyncio
@pytest.mark.skipif(sys.platform != "win32", reason="只验 Windows 宿主的盘符口径；Linux 宿主没有盘符")
async def test_disk_drive_is_still_the_drive_letter_on_windows(monkeypatch):
    """宿主形态：盘符照旧，算力看板「磁盘」一栏的显示不变。"""
    root = r"C:\Users\x\sim2real\code\platform\backend"
    monkeypatch.setattr(sr, "get_settings", lambda: _settings_with_project_root(root))
    monkeypatch.setattr(sr, "gpu_info", _no_gpu)
    sample = await sr.sample_resources(token_status=[])
    assert sample["disk"]["drive"] == "C:\\"
    assert sample["disk"]["total_gb"] > 0
