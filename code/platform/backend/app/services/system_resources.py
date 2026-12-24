"""算力中心资源采样：CPU/内存/磁盘（psutil）+ GPU（nvidia-smi，2s 缓存）。

单机档位（gap-analysis #20）；多节点资源池为演示标注，不在此采样。
"""
import asyncio
import shutil
import time
from pathlib import Path

from app.core.config import get_settings

_gpu_cache: tuple[float, dict | None] = (0.0, None)


def _query_gpu_sync() -> dict | None:
    exe = shutil.which("nvidia-smi")
    if exe is None:
        return None
    try:
        import subprocess

        out = subprocess.run(
            [
                exe,
                "--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=4,
        ).stdout.strip()
        row = out.splitlines()[0].split(",")
        if len(row) < 5:
            return None
        return {
            "name": row[0].strip(),
            "util_pct": float(row[1]),
            "mem_used_mb": float(row[2]),
            "mem_total_mb": float(row[3]),
            "temp_c": float(row[4]),
        }
    except Exception:  # noqa: BLE001 — nvidia-smi 不可用/驱动缺席时静默降级
        return None


async def gpu_info(max_age_s: float = 2.0) -> dict | None:
    global _gpu_cache
    ts, cached = _gpu_cache
    if time.monotonic() - ts < max_age_s:
        return cached
    loop = asyncio.get_running_loop()
    info = await loop.run_in_executor(None, _query_gpu_sync)
    _gpu_cache = (time.monotonic(), info)
    return info


async def sample_resources(token_status: list[dict] | None = None) -> dict:
    """一次全量采样。token_status 由编排器提供（资源令牌占用）。"""
    import psutil

    # 盘符取自路径的锚点：Windows 上是 C:\，容器里项目根形如 /sim2real/…，锚点是 /。
    # 不能截路径的前三个字符，那样在容器里会得到不存在的 /si。
    root_drive = Path(get_settings().project_root_win).anchor
    mem = psutil.virtual_memory()
    disk = psutil.disk_usage(root_drive)
    gpu = await gpu_info()
    return {
        "cpu_pct": psutil.cpu_percent(interval=None),
        "cores": psutil.cpu_count(),
        "ram": {
            "used_gb": round(mem.used / 2**30, 1),
            "total_gb": round(mem.total / 2**30, 1),
            "pct": mem.percent,
        },
        "disk": {
            "drive": root_drive,
            "used_gb": round(disk.used / 2**30, 1),
            "total_gb": round(disk.total / 2**30, 1),
            "pct": disk.percent,
        },
        "gpu": gpu,
        "tokens": token_status or [],
    }
