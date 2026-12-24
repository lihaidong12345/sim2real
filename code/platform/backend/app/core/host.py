"""宿主操作系统差异：虚拟环境解释器与外部工具在两个平台上的位置。

只收「同一份仓库，路径因操作系统而不同」的条目；进程怎么派生、怎么终止属于各 runner
自己的事，不在这里。形态判断见 runtime.is_native_linux_host。
"""
from pathlib import Path

from app.core import runtime


def venv_python(venv: Path) -> Path:
    """虚拟环境里的解释器：Windows 是 Scripts\\python.exe，Linux 是 bin/python。"""
    return venv / ("bin/python" if runtime.is_native_linux_host() else "Scripts/python.exe")


def default_colmap_bin() -> str:
    """COLMAP 的缺省位置（相对仓库根）：Windows 用 tools/ 下的免安装版，Linux 用 tools/bin/colmap。"""
    return "tools/bin/colmap" if runtime.is_native_linux_host() else "tools/bin/colmap.exe"
