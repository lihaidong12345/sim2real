"""高频遥测：文件 tail 主通道 → 解析 → GPS→ENU → 进程内 Hub（票据 07/11：不进 DB/outbox）。"""
import asyncio
import csv
import io
import math
from pathlib import Path

# 推送节流由「每订阅者队列容量 1、永远保留最新样本」实现（消费速度即推送频率上限）
_SAMPLEQueue_MAX = 1


class EnuProjector:
    """局部平面 ENU 近似（米）：500m 级走廊场景精度足够（票据 07）。"""

    _M_PER_DEG = 111320.0

    def __init__(self, lat0: float, lon0: float, alt0: float):
        self.lat0 = lat0
        self.lon0 = lon0
        self.alt0 = alt0
        self._cos_lat0 = math.cos(math.radians(lat0))

    def project(self, lat: float, lon: float, alt: float) -> dict:
        return {
            "e": (lon - self.lon0) * self._M_PER_DEG * self._cos_lat0,
            "n": (lat - self.lat0) * self._M_PER_DEG,
            "u": alt - self.alt0,
        }


def parse_trace_line(line: str) -> dict | None:
    """m2a trace.csv 行：t_s,phase,lat_deg,lon_deg,rel_alt_m,mission_seq"""
    line = line.strip()
    if not line or line.startswith("t_s,"):
        return None
    try:
        row = next(csv.reader(io.StringIO(line)))
        return {
            "t": float(row[0]),
            "phase": row[1],
            "lat": float(row[2]),
            "lon": float(row[3]),
            "alt": float(row[4]),
        }
    except (ValueError, IndexError):
        return None


class TelemetryHub:
    """进程内遥测中枢：最新值缓存 + 每订阅者容量 1 队列（永远推最新）。"""

    def __init__(self) -> None:
        self._latest: dict[str, dict] = {}
        self._queues: dict[str, list[asyncio.Queue]] = {}

    def publish(self, task_id: str, sample: dict) -> None:
        self._latest[task_id] = sample
        for q in self._queues.get(task_id, []):
            try:
                q.put_nowait(sample)
            except asyncio.QueueFull:
                try:
                    q.get_nowait()
                    q.put_nowait(sample)
                except asyncio.QueueEmpty:
                    pass

    def subscribe(self, task_id: str) -> asyncio.Queue:
        q: asyncio.Queue = asyncio.Queue(maxsize=_SAMPLEQueue_MAX)
        self._queues.setdefault(task_id, []).append(q)
        latest = self._latest.get(task_id)
        if latest is not None:
            q.put_nowait(latest)
        return q

    def unsubscribe(self, task_id: str, q: asyncio.Queue) -> None:
        subs = self._queues.get(task_id, [])
        if q in subs:
            subs.remove(q)
        if not subs:
            self._queues.pop(task_id, None)
            self._latest.pop(task_id, None)

    def latest(self, task_id: str) -> dict | None:
        return self._latest.get(task_id)


async def tail_file(
    path: Path,
    on_line,
    stop: asyncio.Event,
    poll_interval: float = 0.2,
) -> None:
    """从当前末尾开始尾随文本文件新增行；尺寸收缩视为重写、从头再读。

    on_line 为 async callable(str)。
    """
    with path.open("rb") as f:
        f.seek(0, 2)
        buf = b""
        while not stop.is_set():
            size = path.stat().st_size
            cur = f.tell()
            if size < cur:  # 文件被重写
                f.seek(0)
                buf = b""
            chunk = f.read()
            if chunk:
                buf += chunk
                *complete, buf = buf.split(b"\n")
                for raw in complete:
                    await on_line(raw.decode("utf-8", "replace").rstrip("\r"))
            else:
                try:
                    await asyncio.wait_for(stop.wait(), timeout=poll_interval)
                except asyncio.TimeoutError:
                    pass
        # 结束时冲刷残余行
        if buf:
            await on_line(buf.decode("utf-8", "replace").rstrip("\r"))
