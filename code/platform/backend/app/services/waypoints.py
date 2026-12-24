"""航线（.waypoints v1）解析/序列化/统计/模板/存储。

解析规则与 v1 `code/m2a/run_mission.py` 严格一致（格式见 code/m2a/waypoints-format.md）：
ORIGIN/TAKEOFF_ALT/SPEED_DEFAULT/ACCEPT_RADIUS/WP，行内 # 注释，未知关键字报错。
平台存储目录 `assets/waypoints/`（平台可写区，票据 08；datasets 只读不动）。
"""
import json
import math
import re
import time
from dataclasses import dataclass, field
from pathlib import Path

from app.core.config import get_settings

# v1 场景 GPS 原点（waypoints-format.md：与 world spherical_coordinates 一致）
DEFAULT_ORIGIN = (30.0, 114.0, 50.0)


@dataclass
class Waypoint:
    x: float
    y: float
    z: float
    hold: float
    speed: float | None = None
    fly: bool = False


@dataclass
class PhotoPoint:
    """票90 刀1:拍摄点(route viewpoint,CONTEXT 票84 定名)——航线文件 `# PHOTO` 行。

    place: T <t>(t∈[0,1] 沿航线弧长插值,航点编辑自动跟随)或 FREE x y z(自由机位,ENU 米);
    aim:   TGT x y z(视线指向目标点)或 YAW <deg> PITCH <deg>(手动,罗盘角=北 0 顺时针);
    trig:  arrive(到点拍 1 帧)| hover <sec>(到点 1 帧+悬停期每 0.5s 1 帧=1+2N)
           | timer <sec>(全程按间隔连拍,与点位无关——票87 react 定案三语义)。
    作用口径(票87 结论):无人机/飞控不读注释行,由平台任务编译层展开(离线渲染=摆机位,
    实飞=拍照动作);旧版解析器忽略整行=回读兼容。"""
    id: str
    place_t: float | None = None      # 插值态:沿航线弧长参数 [0,1]
    free: tuple[float, float, float] | None = None  # 自由机位 (x,y,z) ENU
    tgt: tuple[float, float, float] | None = None   # 朝向=目标点 (x,y,z)
    yaw_pitch: tuple[float, float] | None = None    # 朝向=手动 (yaw_deg, pitch_deg)
    trig: str = "arrive"              # arrive|hover|timer
    period_s: float | None = None     # hover/timer 的间隔或时长参数
    invalid: bool = False             # 编辑器派生状态(自由点距航线过远标失效),不落盘

    def place_str(self) -> str:
        if self.free is not None:
            return f"FREE {self.free[0]:g} {self.free[1]:g} {self.free[2]:g}"
        return f"T {self.place_t:g}" if self.place_t is not None else "T 0"

    def aim_str(self) -> str:
        if self.tgt is not None:
            return f"TGT {self.tgt[0]:g} {self.tgt[1]:g} {self.tgt[2]:g}"
        if self.yaw_pitch is not None:
            return f"YAW {self.yaw_pitch[0]:g} PITCH {self.yaw_pitch[1]:g}"
        return "YAW 0 PITCH 0"


@dataclass
class WaypointsFile:
    name: str = "untitled"
    origin: tuple[float, float, float] = DEFAULT_ORIGIN
    takeoff_alt: float = 20.0
    speed_default: float = 8.0
    accept_radius: float | None = None
    scene: str | None = None  # 票据 33：航线坐标系所属场景（# SCENE <name> 注释声明；None=走廊）
    wps: list[Waypoint] = field(default_factory=list)
    photos: list[PhotoPoint] = field(default_factory=list)  # 票90 刀1:拍摄点(# PHOTO 行)


def parse_photo(tokens: list[str], ln: int) -> PhotoPoint:
    """票90 刀1:`# PHOTO <id> (T <t>|FREE x y z) (TGT x y z|YAW d PITCH d) TRIG arrive|hover|timer [P <sec>]`
    (票87 原型产出格式;括号为预览装饰,解析时按噪音剔除)。"""
    # 括号为票87 预览装饰,可能粘连记号((T/0.5))——剥记号首尾括号再解析
    toks = [t for t in (tok.strip("()") for tok in tokens) if t]
    if not toks:
        raise ValueError("PHOTO 行缺 id")
    ph = PhotoPoint(id=toks[0])
    i = 1
    while i < len(toks):
        k = toks[i].upper()
        if k == "T" and i + 1 < len(toks):
            ph.place_t, ph.free = float(toks[i + 1]), None
            i += 2
        elif k == "FREE" and i + 3 < len(toks):
            ph.free, ph.place_t = (float(toks[i + 1]), float(toks[i + 2]), float(toks[i + 3])), None
            i += 4
        elif k == "TGT" and i + 3 < len(toks):
            ph.tgt, ph.yaw_pitch = (float(toks[i + 1]), float(toks[i + 2]), float(toks[i + 3])), None
            i += 4
        elif k == "YAW" and i + 1 < len(toks):
            yaw = float(toks[i + 1])
            if i + 3 < len(toks) and toks[i + 2].upper() == "PITCH":
                ph.yaw_pitch, ph.tgt = (yaw, float(toks[i + 3])), None
                i += 4
            else:
                ph.yaw_pitch, ph.tgt = (yaw, 0.0), None
                i += 2
        elif k == "PITCH" and i + 1 < len(toks):  # YAW d 后接 PITCH d(空格分隔变体)
            if ph.yaw_pitch is None:
                ph.yaw_pitch = (0.0, float(toks[i + 1]))
            else:
                ph.yaw_pitch = (ph.yaw_pitch[0], float(toks[i + 1]))
            i += 2
        elif k == "TRIG" and i + 1 < len(toks):
            ph.trig = toks[i + 1].lower()
            i += 2
        elif k == "P" and i + 1 < len(toks):
            ph.period_s = float(toks[i + 1])
            i += 2
        else:
            raise ValueError(f"无法识别的 PHOTO 记号 {toks[i]!r}")
    if ph.trig not in ("arrive", "hover", "timer"):
        raise ValueError(f"TRIG 语义非法: {ph.trig}(arrive|hover|timer)")
    if ph.trig in ("hover", "timer") and ph.period_s is None:
        raise ValueError(f"trig={ph.trig} 缺 P <sec> 参数")
    if ph.free is None and ph.place_t is None:
        raise ValueError("缺机位(T <t> 或 FREE x y z)")
    return ph


def parse_text(text: str, name: str = "untitled") -> WaypointsFile:
    """严格解析 .waypoints v1 文本；任何未知/缺参行抛 ValueError（宁可失败不静默）。"""
    wf = WaypointsFile(name=name)
    for ln, raw in enumerate(text.splitlines(), 1):
        # 票据 33：# SCENE <name> 注释声明航线坐标系所属场景（其余注释仍忽略，v1 兼容）
        # 票90 刀1：# PHOTO <id> ... 拍摄点行（票87 结论格式;飞控不感知,任务编译层展开）
        stripped = raw.strip()
        if stripped.startswith("#"):
            head = stripped.lstrip("#").split()
            if len(head) >= 2 and head[0] == "SCENE":
                wf.scene = head[1]
            elif head and head[0] == "PHOTO":
                try:
                    wf.photos.append(parse_photo(head[1:], ln))
                except ValueError as exc:
                    raise ValueError(f"第 {ln} 行 PHOTO 解析失败：{exc}") from exc
            continue
        line = raw.split("#")[0].strip()
        if not line:
            continue
        tok = line.split()
        key = tok[0]
        try:
            if key == "ORIGIN":
                wf.origin = tuple(float(v) for v in tok[1:4])  # type: ignore[assignment]
            elif key == "TAKEOFF_ALT":
                wf.takeoff_alt = float(tok[1])
            elif key == "SPEED_DEFAULT":
                wf.speed_default = float(tok[1])
            elif key == "ACCEPT_RADIUS":
                wf.accept_radius = float(tok[1])
            elif key == "WP":
                x, y, z, hold = (float(v) for v in tok[1:5])
                speed = float(tok[5]) if len(tok) > 5 else None
                fly = bool(int(tok[6])) if len(tok) > 6 else False
                wf.wps.append(Waypoint(x=x, y=y, z=z, hold=hold, speed=speed, fly=fly))
            else:
                raise ValueError(f"未知关键字 {key}")
        except (ValueError, IndexError) as exc:
            raise ValueError(f"第 {ln} 行解析失败：{exc}（原文：{raw.rstrip()}）") from exc
    if wf.wps:
        return wf
    raise ValueError("航线没有任何 WP 行")


def serialize(wf: WaypointsFile) -> str:
    lines = [
        f"# 平台航线编辑器导出 · {wf.name} · {time.strftime('%Y-%m-%d %H:%M:%S')}",
    ]
    if wf.scene:
        lines.append(f"# SCENE {wf.scene}")
    lines += [
        f"ORIGIN {wf.origin[0]:g} {wf.origin[1]:g} {wf.origin[2]:g}",
        f"TAKEOFF_ALT {wf.takeoff_alt:g}",
        f"SPEED_DEFAULT {wf.speed_default:g}",
    ]
    if wf.accept_radius is not None:
        lines.append(f"ACCEPT_RADIUS {wf.accept_radius:g}")
    for w in wf.wps:
        row = f"WP {w.x:g} {w.y:g} {w.z:g} {w.hold:g}"
        # 格式约束：fly 列前必须有 speed 列（解析器按位置取参）。
        # speed 缺省且 fly_through 时，把 SPEED_DEFAULT 显式写出到 speed 列，保证 roundtrip 一致。
        if w.speed is not None:
            row += f" {w.speed:g}"
        if w.fly:
            if w.speed is None:
                row += f" {wf.speed_default:g}"
            row += " 1"
        elif w.speed is not None:
            row += " 0"
        lines.append(row)
    # 票90 刀1：拍摄点序列化(# PHOTO 行,任务编译层展开;解析器 roundtrip 见 test_t90)
    for ph in wf.photos:
        row = f"# PHOTO {ph.id} {ph.place_str()} {ph.aim_str()} TRIG {ph.trig}"
        if ph.trig in ("hover", "timer") and ph.period_s is not None:
            row += f" P {ph.period_s:g}"
        lines.append(row)
    return "\n".join(lines) + "\n"


def stats(wf: WaypointsFile) -> dict:
    """几何统计：航程/预估时间/高度带/包络（编辑器与「仿真验证」离线检查用）。"""
    total = 0.0
    # 起飞段：从 (0,0,takeoff_alt) 到首航点
    if wf.wps:
        w0 = wf.wps[0]
        total += math.dist((0, 0, wf.takeoff_alt), (w0.x, w0.y, w0.z))
    for a, b in zip(wf.wps, wf.wps[1:]):
        total += math.dist((a.x, a.y, a.z), (b.x, b.y, b.z))
    t_hover = sum(w.hold for w in wf.wps)
    t_fly = 0.0
    for a, b in zip(wf.wps, wf.wps[1:]):
        v = b.speed or a.speed or wf.speed_default
        t_fly += math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) / max(v, 0.1)
    alts = [w.z for w in wf.wps]
    return {
        "n_wp": len(wf.wps),
        "total_length_m": round(total, 1),
        "est_time_s": round(t_fly + t_hover, 1),
        "alt_min_m": min(alts) if alts else None,
        "alt_max_m": max(alts) if alts else None,
        "bounds": {
            "x": [min(w.x for w in wf.wps), max(w.x for w in wf.wps)] if wf.wps else None,
            "y": [min(w.y for w in wf.wps), max(w.y for w in wf.wps)] if wf.wps else None,
        },
    }


_NAME_RE = re.compile(r"^[\w\u4e00-\u9fff.-]{1,64}$")


def safe_name(name: str) -> str:
    name = name.strip()
    if not _NAME_RE.fullmatch(name):
        raise ValueError(f"非法航线名：{name!r}（仅限中英文/数字/点/横线/下划线，≤64 字符）")
    return name


def waypoints_dir() -> Path:
    d = Path(get_settings().project_root_win) / "assets" / "waypoints"
    d.mkdir(parents=True, exist_ok=True)
    return d


def list_waypoints() -> list[dict]:
    # 票120：条目增补 deploys（additive，sidecar 缺失/损坏 → 空表，不破坏既有字段）
    from app.services.drone_deploy import read_deploys

    deploys = read_deploys()
    out = []
    for p in sorted(waypoints_dir().glob("*.waypoints")):
        scene = None
        try:
            for raw in p.read_text(encoding="utf-8", errors="replace").splitlines()[:6]:
                st = raw.strip()
                if st.startswith("#"):
                    head = st.lstrip("#").split()
                    if len(head) >= 2 and head[0] == "SCENE":
                        scene = head[1]
                        break
        except OSError:
            pass
        out.append({"name": p.stem, "size": p.stat().st_size, "mtime": p.stat().st_mtime,
                    "scene": scene, "deploys": deploys.get(p.stem, [])})
    return out


def read_text(name: str) -> str:
    p = waypoints_dir() / f"{safe_name(name)}.waypoints"
    if not p.is_file():
        raise LookupError(f"航线不存在: {name}")
    return p.read_text(encoding="utf-8")


def _entry_hint(raw_wps, spawn_enu, meta_path, mod) -> str:
    """spawn 进场段(spawn→WP1)切楼时的指路文案。

    第1段=地面出生直线爬升进场(适配器 prepend_approach 口径,编辑器不绘制该段),
    WP1 在楼对侧时爬升线斜穿楼体裙板,WP1 抬高也无解(爬得越远越平缓)。
    建议=在 WP1 前插入「出生点上空衔接点」(spawn 原地爬升到 z 再平飞进场),
    候选 z 从 WP1 自身高度起逐级抬升,取第一条 spawn→衔接点→WP1 全清的高度;
    全部候选仍切楼(典型=WP1 自身太低)则指引改 WP1。"""
    from app.services.route_router import ENTRY_Z_CANDIDATES
    candidates = dict.fromkeys([float(raw_wps[0][2]), *ENTRY_Z_CANDIDATES])
    for z in candidates:
        if z < mod.Z_FLOOR:
            continue
        entry = (float(spawn_enu[0]), float(spawn_enu[1]), z)
        if not mod.obstacle_problems([entry] + list(raw_wps), tuple(float(v) for v in spawn_enu),
                                     str(meta_path)):
            return (f"建议在 WP1 前插入出生点上空衔接航点"
                    f"(x={entry[0]:.1f}, y={entry[1]:.1f}, z={entry[2]:.0f})——"
                    "飞机从出生点原地垂直爬升到该高度再平飞进场(该点即爬升顶)")
    return ("请在 WP1 前插入出生点同侧航点，或把 WP1 移到出生侧/抬到 ≥30m"
            "（spawn 直线爬升进场段对 WP1 的位置与高度有硬约束）")


def validate_m2b_capacity(wf: WaypointsFile) -> None:
    """票33 v2（2026-09-26）：保存前复算 m2b 链路容量，超限抛 ValueError（编辑器保存即红字）。

    数学与 `m2b_make_route_params.py` 单一真相源（直接 import 适配器模块：常量/密化/包络
    全部复用），杜绝「编辑器按原始角点放行 → 任务链路密化后 exit 1」的滞后失败
    （mill19-test-circle 实锤：6 角点密化 82 > FSM 50，任务未起飞即失败）。
    票60 追加：场景模式复用适配器 obstacle_problems 做航线×障碍（线段×OBB 代理）前置
    校验，422 文案含穿障段号——编辑器 catch 直显红字，编辑/任务两层同一数学。
    场景模式出生=该场景 flight_plan 的 spawn_enu（与 runner M2B_SPAWN 同源，
    gz_spawn 操作员覆盖的边角差异不校验）；无声明场景/无 flight_plan 时按走廊出生。
    票61 追加：密化点数/包络体素两类超限若能被「自动分段接力」（route_segments，
    场景+户外+meta 可读）治愈则放行——长航线保存不再被单段双帽挡死；z 越限/穿障
    分段无意义，仍直拒。"""
    if not wf.wps:
        return
    from app.services.route_segments import load_adapter, segment_route

    mod = load_adapter()

    raw_wps = [(w.x, w.y, w.z) for w in wf.wps]
    wps = raw_wps
    # 场景解析单一真相=route_router.scene_flight_context（票62;与路由器/预览同源）
    from app.services.route_router import scene_flight_context
    spawn_enu, meta_path, indoor = scene_flight_context(wf.scene)
    if spawn_enu is not None:
        # 票61：室内场景 runner 不分段（爬升穿楼板），保存门同口径放不了行
        wps = [(w[0] - spawn_enu[0], w[1] - spawn_enu[1], w[2] - spawn_enu[2]) for w in wps]
        start = (0.0, 0.0, 0.0)
    else:
        start = mod.CORRIDOR_SPAWN

    wps = mod.prepend_approach(wps, start)
    wps = mod.densify(wps)

    # 票66：接力可行性先行判定——接力任务单程交棒（M2B_LOOP_MODE=0），不飞回程弦；
    # 单段/室内任务保留循环语义，回程弦是航线的一部分（下方校验）。
    relayed = False
    relay_err: str | None = None
    if spawn_enu is not None and not indoor:
        try:
            relayed = len(segment_route(
                raw_wps, tuple(float(v) for v in spawn_enu), meta_path)) > 1
        except ValueError as exc:
            relay_err = str(exc)

    problems: list[str] = []
    obstacle_segs: list[str] = []
    seg_fixable = True  # 只有容量类超限可被分段治愈；z 越限/穿障分段无意义
    if len(wps) > mod.MAX_WP:
        problems.append(
            f"密化后航点数 {len(wps)} 超过 FSM 上限 {mod.MAX_WP}（15m/段密化口径，航线太长请拆分或加角点）"
        )
    # 票97 追加④:点名 offending 航点(用户实测「是哪个航点低于地面」——原文案只报存在不报名);
    # min 跑在 prepend_approach+densify 之后:用户航点本身低于出生地面 与 起飞爬升梯度过缓
    #(staircase 首步 z=首航点相对高/n<0.3,出生抬高后首航点低远时触发)两种成因分开报。
    low = [(i, w[2]) for i, w in enumerate(wps) if w[2] < mod.Z_FLOOR - 1e-6]
    if low:
        seg_fixable = False
        if spawn_enu is not None:
            bad_own = [(i, w) for i, w in enumerate(raw_wps)
                       if w[2] - spawn_enu[2] < mod.Z_FLOOR - 1e-6]
            if bad_own:
                own = "; ".join(
                    f"WP{i + 1}(东{w[0]:.1f},北{w[1]:.1f},高{w[2]:.1f}m,"
                    f"比出生地面低 {spawn_enu[2] - w[2]:.2f}m)"
                    for i, w in bad_own)
                problems.append(
                    f"存在低于地面安全高度 {mod.Z_FLOOR}m 的航点(出生点地面 z={spawn_enu[2]:.1f}m):{own}"
                    "——抬高这些航点到出生地面+0.3m 以上,或在编辑器把出生点拖到更低处")
            else:
                problems.append(
                    f"起飞爬升段存在低于地面安全高度 {mod.Z_FLOOR}m 的密化点"
                    f"(出生点地面 z={spawn_enu[2]:.1f}m,首航点相对出生地面爬升梯度过缓)"
                    "——抬高首航点高度或将其靠近出生点")
        else:
            problems.append(
                f"存在低于地面安全高度 {mod.Z_FLOOR}m 的航点:"
                + "; ".join(f"WP{i + 1}(相对高度 {z:.2f}m)" for i, z in low))
    try:
        mod.envelope_params(wps)
    except SystemExit as exc:
        problems.append(str(exc).strip())
    if spawn_enu is not None:
        # 票60:航线×障碍（代理=meta.json physics OBB,planner 帧=ENU−spawn,与任务一致）
        obstacle_segs = mod.obstacle_problems(
            raw_wps, tuple(float(v) for v in spawn_enu), str(meta_path))
        problems += [
            f"航线穿障碍（线段×OBB 代理，外扩 {mod.COLLISION_MARGIN}m）：{seg}"
            for seg in obstacle_segs
        ]
        if obstacle_segs:
            seg_fixable = False
        # 票66-B:循环任务回程弦前置校验——FSM 末点循环重启的全局弦=末航点→wps_[0]
        # （进场梯首点，落在 spawn→WP1 连线上，故弦延伸到 spawn 与「末航点→wps_[0] +
        # 已验进场子段」对质等价），map-unaware 直线切楼只能起飞后靠票63 钳制兜底
        # （0926/0927 两飞实锤）。接力任务单程交棒不飞回程，豁免。
        if not problems and not relayed:
            spawn_t = tuple(float(v) for v in spawn_enu)
            obbs = mod.load_obbs(str(meta_path), spawn_t)
            tail = (raw_wps[-1][0] - spawn_t[0], raw_wps[-1][1] - spawn_t[1],
                    raw_wps[-1][2] - spawn_t[2])
            if obbs and any(mod.seg_hits_obb(tail, (0.0, 0.0, 0.0), obb) for obb in obbs):
                problems.append(
                    "回程穿越障碍（末航点→出生点循环弦，线段×OBB 代理，外扩 "
                    f"{mod.COLLISION_MARGIN}m）：循环任务回程是 map-unaware 直线弦，"
                    "请为末航点改道/加角点绕行，或把航线拉长走分段接力"
                    "（接力单程交棒不飞回程）")
    if problems:
        if seg_fixable and relayed:
            # 票61/66:接力=单程交棒，容量类超限由分段治愈、回程弦不飞——直接放行
            #（runner run_m2b 以同一 segment_route 数学执行分段）
            return
        if seg_fixable and spawn_enu is not None and not indoor and relay_err is not None:
            problems.append(f"自动分段接力也不可行：{relay_err}")
        if spawn_enu is not None and "第1段(spawn→WP1)" in obstacle_segs[:1]:
            # 第1段=编辑器不绘制的出生直线爬升进场段,单独指路(票61 用户实测两轮卡此)
            problems.append(_entry_hint(raw_wps, spawn_enu, meta_path, mod))
        raise ValueError("M2b 容量校验未通过：" + "；".join(problems))


def write_text(name: str, text: str) -> WaypointsFile:
    wf = parse_text(text, name=safe_name(name))  # 先校验再落盘
    (waypoints_dir() / f"{wf.name}.waypoints").write_text(text, encoding="utf-8")
    return wf


def delete(name: str) -> None:
    p = waypoints_dir() / f"{safe_name(name)}.waypoints"
    if p.is_file():
        p.unlink()


# ---------- 模板（拍板：手动编辑 + 标准航线模板自动生成；视觉自动规划不做） ----------


def build_tower_ring(
    name: str = "tower-ring",
    *,
    radius_m: float = 60.0,
    n_points: int = 8,
    alt_m: float = 30.0,
    hold_s: float = 3.0,
    speed: float = 8.0,
) -> WaypointsFile:
    """杆塔/区域环飞模板：n 点闭合环（M3 环飞形态放大到巡检尺度）。"""
    wf = WaypointsFile(name=name, takeoff_alt=alt_m, speed_default=speed)
    for i in range(n_points):
        ang = 2 * math.pi * i / n_points
        wf.wps.append(
            Waypoint(
                x=round(radius_m * math.cos(ang), 2),
                y=round(radius_m * math.sin(ang), 2),
                z=alt_m,
                hold=hold_s,
            )
        )
    return wf


def build_corridor_sweep(
    name: str = "corridor-sweep",
    *,
    length_m: float = 240.0,
    span_m: float = 8.0,
    tower_gap_m: float = 60.0,
    cruise_alt_m: float = 27.0,
    inspect_alt_m: float = 21.0,
    hold_s: float = 4.0,
    speed: float = 8.0,
) -> WaypointsFile:
    """电力走廊逐塔巡检模板（v1 走廊场景纪律：巡航 z≥27，塔顶检查走塔侧 |x-x_t|≈8）。"""
    wf = WaypointsFile(name=name, takeoff_alt=cruise_alt_m, speed_default=speed)
    n_towers = max(2, int(length_m // tower_gap_m) + 1)
    for i in range(n_towers):
        x_t = i * tower_gap_m
        if i > 0:  # 跨塔巡航段（地线上方）
            wf.wps.append(Waypoint(x=x_t - tower_gap_m / 2, y=0, z=cruise_alt_m, hold=0, fly=True))
        wf.wps.append(Waypoint(x=x_t + span_m, y=0, z=cruise_alt_m, hold=0, fly=True))
        wf.wps.append(Waypoint(x=x_t + span_m, y=0, z=inspect_alt_m, hold=hold_s))
        wf.wps.append(Waypoint(x=x_t + span_m, y=0, z=cruise_alt_m, hold=0, fly=True))
    return wf
