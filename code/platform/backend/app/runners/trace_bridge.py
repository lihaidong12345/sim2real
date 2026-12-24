"""链路 runner 共用：实时 trace 遥测桥（尾随 trace → 解析 → TelemetryHub）。

m2a 走 NTFS 证据目录 glob 发现（m2a.py 自带）；m2b/m3 的运行期 trace 在 WSL ext4
（~/sim2real/*_trace_live.csv，ext4 纪律），UNC 在 mirrored 网络不可达（C30）→
经 wsl.WslTail（tail -F 流式管道）逐行回传；m4f 的 trace 直接落 NTFS 证据目录。
三种 trace 列格式各配一个行解析器。
"""
import asyncio
import csv
import io
import time
from pathlib import Path
from typing import Callable

from app.core import runtime
from app.core.config import get_settings
from app.services.telemetry_bridge import tail_file


def wsl_home_path(filename: str) -> str:
    """链路侧 ~/sim2real/<filename> 的 Linux 路径（WslTail 用）：WSL 里是 wsl_user 的家目录，
    Linux 宿主上就是后端进程自己的家目录——两种形态下链路脚本都写到 $HOME/sim2real。"""
    if runtime.is_native_linux_host():
        return str(Path.home() / "sim2real" / filename)
    s = get_settings()
    return f"/home/{s.wsl_user}/sim2real/{filename}"


class LandPosClamp:
    """land 相位位置钳到触地点（票46 反馈口径）。

    m3/m2a 的 land 相位在 action.land() 下令时即置位（真实飞行结束于 descend 末）；
    室内假GPS 场景静置等待落地检测期间 EKF 估计随机游走（office 实测 200s 漂出
    ±300m），回放/实时把这段垃圾尾画出来导致「轨迹乱+场景极小」。钳制后轨迹=飞行
    轨迹，相位/HUD 语义保留。mid-flight EKF 爆炸（hotel，C33 已知局限）不在此列。
    """

    def __init__(self) -> None:
        self.last: dict | None = None

    def apply(self, pos: dict, phase: str | None) -> dict:
        if phase == "land" and self.last is not None:
            return dict(self.last)
        self.last = dict(pos)
        return dict(pos)


async def run_wsl_tail_bridge(
    task_id,
    trace_wsl_path: str,
    parse_line: Callable[[str], dict | None],
    *,
    stop: asyncio.Event,
    hub,
    pos_offset: tuple[float, float, float] | None = None,
    spawn_enu: tuple[float, float, float] | None = None,
    on_world_pos: Callable[[tuple[float, float, float]], None] | None = None,
) -> None:
    """经 WslTail 流式跟随 WSL 内 trace 文件并发布遥测（tail 先起，文件出现即出行）。

    pos_offset（票61 分段接力）：m2b trace 是 PX4 本地系（原点=boot 位置=本段 spawn，
    每次 PX4 重启重锚），段 k≥2 样本按 (spawn_k − spawn_1) 平移后拼接进同一轨迹帧。
    spawn_enu（票67）：spawn_1 的**世界系 ENU** 随每个样本下发——本地系轨迹样本
    （拼接帧原点=seg1 出生点）加此平移即落场景世界系，前端 enuToScene 纯换轴即可
    对位；None（走廊/世界系 trace）不携带，客户端零补偿行为不变。
    on_world_pos（票95 刀2）：每样本的世界系位置回调（拼接帧+spawn_1 还原）——
    拍摄点到点触发判定用，None 不回调。"""
    t0: float | None = None
    clamp = LandPosClamp()
    de, dn, du = pos_offset or (0.0, 0.0, 0.0)
    spawn_field = [round(spawn_enu[0], 3), round(spawn_enu[1], 3), round(spawn_enu[2], 3)] \
        if spawn_enu is not None else None
    first_pub = [True]  # 本桥实例（=本段轨迹）尚未发布过样本

    def rebase(pos: dict | None) -> dict | None:
        if pos is None or (de == 0.0 and dn == 0.0 and du == 0.0):
            return pos
        return {"e": pos["e"] + de, "n": pos["n"] + dn, "u": pos["u"] + du}

    def wrap(t: float, pos: dict | None, phase: str, failsafe: bool = False) -> dict:
        sample = {
            "t": round(t - t0, 2),
            "kind": "drone",
            "pos": pos,
            "phase": phase,
            "raw": pos,
        }
        if first_pub[0]:
            # 票68：新轨迹实例（接力段）首样本——前端断线+机体 snap，不与上一实例直连
            sample["seg_break"] = True
            first_pub[0] = False
        if spawn_field is not None:
            sample["spawn_enu"] = spawn_field  # 票67：None（走廊/世界系）不携带=零补偿
        if failsafe:
            sample["failsafe"] = True
        return sample

    async def on_line(line: str) -> None:
        nonlocal t0
        parsed = parse_line(line)
        if parsed is None:
            return
        if t0 is None:
            t0 = parsed["t"]  # m2b/m3 的 t 为 unix 纪元 → 归零为任务相对时（HUD T+）
        if parsed.get("failsafe"):
            # 票60:冻结在最后已知位置,phase 带原因(监控红字);此前无样本则无冻结点可挂
            pos = dict(clamp.last) if clamp.last is not None else None
            if pos is not None:
                hub.publish(str(task_id), wrap(
                    parsed["t"], pos, parsed["phase"], failsafe=True))
            return
        pos = clamp.apply(rebase(parsed["pos"]), parsed.get("phase"))
        if on_world_pos is not None and spawn_enu is not None:
            # 票95 刀2：拼接帧样本 + seg1 世界出生 = 世界系位置（拍摄点触发判定）
            on_world_pos((pos["e"] + spawn_enu[0], pos["n"] + spawn_enu[1], pos["u"] + spawn_enu[2]))
        hub.publish(str(task_id), wrap(parsed["t"], pos, parsed["phase"]))

    from app.runners.wsl import WslTail

    tail = WslTail(trace_wsl_path, lambda line: asyncio.ensure_future(on_line(line)))
    try:
        await tail.start()
        await stop.wait()
    finally:
        # 启动失败或被取消也要停掉 tail，否则 WSL 里的 tail -F 进程留下
        await asyncio.shield(tail.stop(lambda msg: asyncio.ensure_future(asyncio.sleep(0))))


def parse_odom_line(line: str) -> dict | None:
    """m2b trace 行：t,x,y,z（ros_udp_bridge 本地米制 ENU）。

    票60 failsafe 冻结标记行 `F,<epoch>,<原因>` → phase=failsafe:<原因>、pos=None、
    failsafe=原因；消费方（实时桥/回放）须冻结在最后已知位置。"""
    line = line.strip()
    if not line or line.startswith("t,"):
        return None
    if line.startswith("F,"):
        try:
            row = next(csv.reader(io.StringIO(line)))
            t = float(row[1])
        except (ValueError, IndexError):
            return None
        reason = (",".join(row[2:]).strip() or "PX4 failsafe")[:80]
        return {"t": t, "phase": f"failsafe:{reason}", "pos": None,
                "failsafe": reason}
    try:
        row = next(csv.reader(io.StringIO(line)))
        return {"t": float(row[0]), "phase": "fly", "pos": {"e": float(row[1]), "n": float(row[2]), "u": float(row[3])}}
    except (ValueError, IndexError):
        return None


def sniff_trace_kind(head: str) -> str:
    """表头嗅探 trace 方言：gps(lat_deg) / ned(x_ned·north_m 两同构变体) / odom(t,x,y,z) / auto。

    ned 两变体同序同义：m3=t_s,phase,x_ned,y_ned,z_ned,seq（x_ned=北），m4f=t_s,phase,
    north_m,east_m,down_m,mode——列名不同但 2/3/4 列同为北/东/下，parse_ned_line 通吃。
    m4f 变体（north_m）曾无归属 → 落 t_s, 前缀被误判 odom → 全文件 0 样本（票57 前排查实锤）。
    """
    head = head.strip().lower()
    if "lat_deg" in head:
        return "gps"
    if "x_ned" in head or "north_m" in head:
        return "ned"
    if head.startswith("t,") or head.startswith("t_s,"):
        return "odom"
    return "auto"


def parse_ned_line(line: str) -> dict | None:
    """NED 米制 trace 行 → ENU。两种同构变体（见 sniff_trace_kind）：列 2/3/4=北/东/下。

    注意东/北不可互换：x_ned/north_m=北（m3 写入端 docstring 明示 x_ned=北=世界 y），
    曾误把北当 e——对称环形轨迹掩蔽，mill19 大环镜像到楼对侧 100m（票57 前排查实锤）。
    """
    line = line.strip()
    if not line or line.startswith("t_s,"):
        return None
    try:
        row = next(csv.reader(io.StringIO(line)))
        return {
            "t": float(row[0]),
            "phase": row[1],
            "pos": {"e": float(row[3]), "n": float(row[2]), "u": -float(row[4])},
        }
    except (ValueError, IndexError):
        return None


async def run_live_trace_bridge(
    task_id,
    trace_path: Path,
    parse_line: Callable[[str], dict | None],
    *,
    since_epoch: float,
    stop: asyncio.Event,
    hub,
) -> None:
    """发现 mtime≥since_epoch 的 trace 文件并尾随发布（kind=drone；文件未出现时轮询等待）。"""
    while not stop.is_set():
        if trace_path.is_file() and trace_path.stat().st_mtime >= since_epoch - 5:
            break
        try:
            await asyncio.wait_for(stop.wait(), timeout=1.0)
            return
        except asyncio.TimeoutError:
            continue

    async def on_line(line: str) -> None:
        parsed = parse_line(line)
        if parsed is None:
            return
        hub.publish(
            str(task_id),
            {
                "t": parsed["t"],
                "kind": "drone",
                "pos": parsed["pos"],
                "phase": parsed["phase"],
                "raw": parsed["pos"],
            },
        )

    await tail_file(trace_path, on_line, stop)


async def index_dir_artifacts(ctx, ev_dir: Path, *, since_epoch: float, limit: int = 60) -> int:
    """递归索引证据目录中新写的文件（m4 证据有 smoke/train/eval 子目录）。"""
    if not ev_dir.is_dir():
        return 0
    root = Path(get_settings().project_root_win)
    fresh = sorted(
        (p for p in ev_dir.rglob("*") if p.is_file() and p.stat().st_mtime >= since_epoch),
        key=lambda p: p.stat().st_mtime,
    )
    for p in fresh[:limit]:
        rel = str(p.relative_to(root)).replace("\\", "/")
        await ctx.artifact(rel, p.stat().st_size)
    if len(fresh) > limit:
        await ctx.log(f"产物超过 {limit} 个，仅索引最早 {limit} 个", level="warning")
    return len(fresh)


def utc_now_epoch() -> float:
    return time.time()
