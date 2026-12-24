"""票95 刀2:`# PHOTO` 拍摄点解析(编辑器航线文件注释行,票87 文件格式提案定案)。

格式(票87 Q4/票90 刀1):`# PHOTO <id> FREE <x> <y> <z> TGT <tx> <ty> <tz> TRIG <语义> [参数]`
- 语义按票87 三档:arrive(到点即拍 1 帧)/hover(悬停拍 1+2N 帧,N=参数)/timer(全程连拍、
  点仅开关——v1 按 arrive 单帧下发,连拍语义前端挂账)。
- 飞控不读注释行(票87 定案),解析责任在平台编译层;位置为场景世界 ENU(与 # SCENE 同帧)。
"""
from __future__ import annotations

import re
from dataclasses import dataclass


@dataclass(frozen=True)
class PhotoPoint:
    pid: str
    pos: tuple[float, float, float]  # 机位 世界 ENU
    tgt: tuple[float, float, float]  # 目标 世界 ENU
    trig: str  # arrive | hover | timer
    param: float  # hover/timer 参数(P 秒等;arrive=0)


_PHOTO_RE = re.compile(
    r"^#\s*PHOTO\s+(?P<pid>\S+)\s+FREE\s+(?P<x>-?\d+(?:\.\d+)?)\s+(?P<y>-?\d+(?:\.\d+)?)\s+"
    r"(?P<z>-?\d+(?:\.\d+)?)\s+TGT\s+(?P<tx>-?\d+(?:\.\d+)?)\s+(?P<ty>-?\d+(?:\.\d+)?)\s+"
    r"(?P<tz>-?\d+(?:\.\d+)?)(?:\s+TRIG\s+(?P<trig>\S+)(?:\s+(?P<arg>\S+))?(?:\s+(?P<arg2>\S+))?)?",
    re.IGNORECASE,
)


def parse_photo_points(path) -> list[PhotoPoint]:
    """宽容解析 .waypoints 的 # PHOTO 行(位置参数缺省=arrive/0;不匹配行忽略)。"""
    out: list[PhotoPoint] = []
    for raw in path.read_text(encoding="utf-8", errors="replace").splitlines():
        m = _PHOTO_RE.match(raw.strip())
        if not m:
            continue
        trig = (m.group("trig") or "arrive").lower()
        param = 0.0
        if trig == "hover":
            # 形态 `hover P 4`(P=秒 标记可选)与 `hover 4` 都收
            raw_arg = m.group("arg2") if (m.group("arg") or "").upper() == "P" else m.group("arg")
            try:
                param = float(raw_arg)
            except (TypeError, ValueError):
                param = 0.0
        elif m.group("arg"):
            try:
                param = float(m.group("arg"))
            except ValueError:
                param = 0.0
        out.append(PhotoPoint(
            pid=m.group("pid"),
            pos=(float(m.group("x")), float(m.group("y")), float(m.group("z"))),
            tgt=(float(m.group("tx")), float(m.group("ty")), float(m.group("tz"))),
            trig=trig,
            param=param,
        ))
    return out


def hits(
    points: list[PhotoPoint], world: tuple[float, float, float], radius_m: float, fired_ids: set[str]
) -> list[PhotoPoint]:
    """票95 刀2:到点判定——世界位置进入拍摄点半径且未触发过。纯函数便于单测。"""
    return [
        p
        for p in points
        if p.pid not in fired_ids
        and sum((world[i] - p.pos[i]) ** 2 for i in range(3)) <= radius_m * radius_m
    ]
