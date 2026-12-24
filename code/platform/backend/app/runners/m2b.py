"""M2b 避障强化闭环 runner：包装平台自持脚本 `m2b_route_flight.sh`（票42 平行版）。

票42 前 v1 `scripts/linux/run_m2b.sh` 实锤两项缺陷（编辑航线≠实飞）：
① ego-planner 地图窗口钉死 spawn 附近（y∈[-20,20]），编辑航线 y 超窗 → replan 全拒
  200s 悬停僵死；② FSM 到达判定用轨迹位置非真实 odom → 跳点抄近道。
平台版差异（v1 脚本保留可手工直跑，v1 目录零改动）：航线包络自适应地图窗口
（m2b_make_route_params.py）+ FSM odom 门补丁 overlay（m2b_overlay/，缺失硬失败）。

票43 场景泛化：params.scene = 平台重建场景 → 部署场景世界 + 出生=flight_plan 安全
选址落地 0.2m（M2B_SPAWN，航点/点云平移到 planner 帧）+ 强制 Plan B 合成点云
（m2b_scene_cloud.py 场景网格采样）；缺省走廊行为不变。帧一致性校验（防误飞）：
航线坐标系声明（# SCENE）必须等于执行场景。

票61 长航线分段接力（场景+户外）：航线超单段双帽（FSM 密化 50 点/包络体素帽）时
route_segments.segment_route 自动切段，每段独立起降（M2B_SPAWN=上段末航点正下
z=0.2 落地重生），证据按 <evidence>/seg<k>/ 分目录；单段可行走原路径（逐字节等价）。
走廊（出生钉原点）/室内（爬升穿楼板）不分段。

脚本用法：M2B_NO_DEPTH=1 bash m2b_route_flight.sh [waypoints] [运行时长s]，证据 →
.scratch/evidence/m2b_loop/（结束时从 ext4 拷回；evidence_name 参数可分目录防覆盖）。
运行期实时 trace 在 WSL ext4 ~/sim2real/m2b_trace_live.csv（列 t,x,y,z 本地米制）；
UNC 在 mirrored 网络不可达（C30），经 WslTail（tail -F 流式管道）逐行回传发布遥测。
资源令牌：gz-14540（SITL 互斥）。
"""
import asyncio
import json
import re
from pathlib import Path

from app.core.config import get_settings, win_to_wsl_path
from app.runners.trace_chain import run_wsl_trace_chain
from app.runners.scene_support import (  # noqa: F401 (load_flight_plan 旧导入路径兼容)
    check_route_scene,
    ground_spawn,
    is_indoor_plan,
    parse_route_scene,
    stamp_evidence,
    validate_scene_dir,
)
from app.runners.trace_bridge import parse_odom_line
from app.services.orchestrator import RunnerContext
from app.services.route_segments import RouteSegment, read_route, segment_route

SCRIPT_REL = "code/platform/backend/app/runners/assets/m2b_route_flight.sh"
EVIDENCE_SUBDIR = "m2b_loop"
LIVE_TRACE = "m2b_trace_live.csv"
EVIDENCE_NAME_RE = r"^[a-z0-9][a-z0-9_/-]*$"
PHOTO_TRIGGER_RADIUS_M = 2.5  # 票95 刀2:拍摄点到点触发半径(FSM 到达门 2m 略放,到点即算)


def resolve_waypoints_win(name: str) -> Path:
    """航线名 → Windows 路径：先平台 assets/waypoints，再 v1 code/m2a、code/m2b。"""
    root = Path(get_settings().project_root_win)
    stem = name if name.endswith(".waypoints") else f"{name}.waypoints"
    for base in ("assets/waypoints", "code/m2a/waypoints", "code/m2b"):
        p = root / base / stem
        if p.is_file():
            return p
    raise ValueError(f"航线文件不存在：{name}（查找 assets/waypoints、code/m2a/waypoints、code/m2b）")


async def run_m2b(ctx: RunnerContext) -> None:
    wps_name = str(ctx.params.get("waypoints", "")).strip()
    if not wps_name:
        raise ValueError("需要 waypoints 参数（航线名，见航线编辑器）")
    duration = int(ctx.params.get("duration_s", 240))
    if not 60 <= duration <= 1800:
        raise ValueError(f"运行时长须在 60-1800s，收到 {duration}")
    no_depth = bool(ctx.params.get("no_depth", False))
    # 票98 追加(2026-10-05,173812 实飞):单程开关——末航点到达即收,FSM 不循环回 wp0。
    # 173812 实锤:0-t62-demo 全程飞完(99.2s)后循环重启弦 WP4→WP1 直穿西山,规划风暴+
    # 参考跳变→|ω| 翻滚 failsafe(票71 续二)。M2B_LOOP_MODE=0=票66-A 单程交棒机制
    # (fsm/loop_mode:false + route_meta.json→脚本侦测末点到达提前收尾),接力段固有单程。
    one_way = bool(ctx.params.get("one_way", False))
    if "gz-14540" not in ctx.resource_tokens:
        raise ValueError("M2b 需要 gz-14540 资源令牌（SITL 实例互斥）")
    scene = str(ctx.params.get("scene", "")).strip()
    gz_spawn = ctx.params.get("gz_spawn")
    evidence_name = str(ctx.params.get("evidence_name", "")).strip().strip("/")
    if evidence_name and not re.match(EVIDENCE_NAME_RE, evidence_name):
        raise ValueError(f"evidence_name 非法:{evidence_name!r}(小写字母/数字/下划线/连字符/一级子目录)")
    ev_subdir = evidence_name or stamp_evidence(EVIDENCE_SUBDIR)  # 票45:默认每跑唯一防覆盖

    wps_win = resolve_waypoints_win(wps_name)
    depth_env = ["M2B_NO_DEPTH=1"] if no_depth else []

    # 票95 刀2：`# PHOTO` 拍摄点编译层展开——解析注释行(飞控不读,票87 定案),链路运行期
    # 按实时轨迹世界位置判到点(<PHOTO_TRIGGER_RADIUS_M),到点发 task.photo_trigger 事件
    # (事件总线全类型透传:task_events 可回放+task stream WS 实时推),前端监控视图订阅后
    # 按拍摄点位姿截帧(浏览器画布,票94 定案)回灌 /api/defects/ingest。走廊模式无场景
    # 可截,有 PHOTO 行也只记日志不触发。
    from app.runners.photo_points import hits, parse_photo_points

    photo_points = parse_photo_points(wps_win)
    photo_state: dict = {"fired": set()}

    def make_photo_trigger():
        if not scene or not photo_points:
            return None

        async def fire(pt) -> None:
            photo_state["fired"].add(pt.pid)
            await ctx.event("task.photo_trigger", {
                "point_id": pt.pid,
                "pos_enu": list(pt.pos),
                "tgt_enu": list(pt.tgt),
                "trig": pt.trig,
                "param": pt.param,
            })
            await ctx.log(
                f"[photo] {pt.pid} 到点触发（{pt.trig}{' ' + format(pt.param, 'g') if pt.param else ''}）"
                f" 机位 ({pt.pos[0]:.1f},{pt.pos[1]:.1f},{pt.pos[2]:.1f}) → 前端截帧回灌")

        def on_world_pos(world) -> None:
            for pt in hits(photo_points, world, PHOTO_TRIGGER_RADIUS_M, photo_state["fired"]):
                asyncio.ensure_future(fire(pt))

        return on_world_pos

    photo_trigger = make_photo_trigger()
    if scene and photo_points:
        await ctx.log(f"[photo] 编译层展开 {len(photo_points)} 个拍摄点: "
                      + ", ".join(f"{p.pid}@({p.pos[0]:.0f},{p.pos[1]:.0f},{p.pos[2]:.0f})/{p.trig}" for p in photo_points))
    elif not scene and photo_points:
        await ctx.log("[photo] 走廊模式无场景可截帧,PHOTO 行仅解析不触发", level="warning")

    if not scene:
        if gz_spawn is not None:
            raise ValueError("gz_spawn 覆盖仅场景模式可用（走廊出生固定原点）")
        oneway_env = ["M2B_LOOP_MODE=0"] if one_way else []
        await _fly_once(
            ctx, wps_win, [f"M2B_EV_NAME={ev_subdir}"] + depth_env + oneway_env,
            ev_subdir, duration,
            log_head=(f"M2b 避障闭环启动：航线 {wps_win.name}，时长 {duration}s"
                      f"（看门狗 {duration * 3 + 900:.0f}s）"
                      + ("，单程（末航点到达即收，票66-A）" if one_way else "")))
        return
    from app.runners.m3 import load_flight_plan

    root = Path(get_settings().project_root_win)
    scene_dir = validate_scene_dir(scene, root)
    plan = load_flight_plan(scene_dir / "flight_plan.json")
    spawn = ground_spawn(plan, gz_spawn)
    # 防误飞（票43 口径）：航线坐标系声明必须等于执行场景
    check_route_scene(parse_route_scene(wps_win), scene)
    scene_env = [
        f"M2B_SCENE={scene}",
        f"M2B_SCENE_SRC={win_to_wsl_path(str(scene_dir))}",
        f"M2B_EV_MODE={1 if is_indoor_plan(plan) else 0}",
    ]

    # 票61：长航线分段接力（仅场景+户外；室内/走廊不分段）。段数≤1 → 单段原路径零改动。
    relay: tuple[list[RouteSegment], list[str]] | None = None
    if not is_indoor_plan(plan):
        wps_world, wp_lines, header_lines, speed = read_route(wps_win)
        segments = segment_route(
            wps_world, tuple(float(v) for v in spawn), scene_dir / "meta.json",
            wp_lines=wp_lines, speed_default=speed)
        if len(segments) > 1:
            relay = (segments, header_lines)

    if relay is None:
        oneway_env = ["M2B_LOOP_MODE=0"] if one_way else []
        await _fly_once(
            ctx, wps_win, [f"M2B_EV_NAME={ev_subdir}"] + depth_env + scene_env
            + [f"M2B_SPAWN={','.join(str(v) for v in spawn)}"] + oneway_env,
            ev_subdir, duration,
            log_head=(f"M2b 避障闭环启动：航线 {wps_win.name} × 场景 {scene}"
                      f"（出生 {','.join(str(v) for v in spawn)}），时长 {duration}s"
                      f"（看门狗 {duration * 3 + 900:.0f}s）"
                      + ("，单程（末航点到达即收，不循环回起点，票66-A）" if one_way else "")),
            spawn_enu=tuple(float(v) for v in spawn),
            on_world_pos=photo_trigger)
        return

    await _fly_relay(ctx, relay, ev_subdir=ev_subdir, depth_env=depth_env,
                     scene_env=scene_env, duration_user=duration,
                     on_world_pos=photo_trigger)


async def _fly_once(ctx: RunnerContext, wps_path: Path, env: list[str],
                    ev_subdir: str, duration: int, *, log_head: str,
                    pos_offset: tuple[float, float, float] | None = None,
                    spawn_enu: tuple[float, float, float] | None = None,
                    on_world_pos=None) -> None:
    try:
        await run_wsl_trace_chain(
            ctx,
            script_rel=SCRIPT_REL,
            env_assignments=env,
            script_args=[win_to_wsl_path(str(wps_path)), str(duration)],
            live_trace=LIVE_TRACE,
            parse_line=parse_odom_line,
            evidence_subdir=ev_subdir,
            timeout_s=duration * 3 + 900,
            log_head=log_head,
            pos_offset=pos_offset,
            spawn_enu=spawn_enu,
            on_world_pos=on_world_pos,
        )
    except RuntimeError as exc:
        if "退出码 42" in str(exc):
            # 票60/票71:链路内 failsafe 中止(PX4 failsafe/健康失效/姿态翻滚看门狗)
            raise RuntimeError(
                "链路 failsafe 中止：撞机翻滚或健康失效，mavsdk_io 判停断流落停、"
                "trace 冻结（原因见任务流 FAILSAFE_ABORT 行与证据 trace.csv 尾部"
                " F, 标记）"
            ) from exc
        if "退出码 43" in str(exc):
            # 票63/票70:轨迹停滞中止(stag 看门狗判定悬停停滞→提前收尾,证据已回拷;
            # 悬停成因=规划器连败或贴障钳制到达自停,以任务流 STAGNATION_ABORT 行为准)
            raise RuntimeError(
                "轨迹停滞中止：trace 20s+ 无位移（悬停停滞看门狗，票63/票70）——"
                "链路已提前收尾、证据已回拷（原因见任务流 STAGNATION_ABORT 行）"
            ) from exc
        raise
    _assert_flew(ev_subdir)


def _assert_flew(ev_subdir: str) -> None:
    _assert_flew_at(Path(get_settings().project_root_win) / ".scratch" / "evidence" / ev_subdir / "trace.csv")


def _assert_flew_at(path: Path) -> None:
    """实飞门(2026-10-04 用户实测「已完成未飞」):trace 全程最大相对高 <1m 判失败。

    出生点落坡机体倾斜 → PX4 预检「Attitude failure」拒解锁,FSM 重试到时长收尾,
    链路脚本正常退出(证据齐全)→ 任务曾误报 done;trace 列=t,x,y,z(PX4 本地系,
    z=boot 上方米)。正常起飞即爬 2.5m+,门 1.0m 免地面弹跳误杀;trace 缺失(链路
    更早失败)不在此判,交给既有错误路径。"""
    if not path.is_file():
        return
    max_z = -1e9
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            header = f.readline()
            if "z" not in header:
                return
            zi = header.strip().split(",").index("z")
            for ln in f:
                parts = ln.split(",")
                if len(parts) <= zi:
                    continue
                try:
                    max_z = max(max_z, float(parts[zi]))
                except ValueError:
                    continue
    except OSError:
        return
    if max_z < 1.0:
        raise RuntimeError(
            f"机体全程未离地（trace 最大相对高 {max_z:.2f}m < 1m）——多为出生点落坡/嵌体,"
            f"PX4 预检拒解锁（证据 px4.log 搜 'Arming denied'）;请把出生点拖到平缓地面"
            f"（保存时有坡度校验）后重飞"
        )


async def _fly_relay(ctx: RunnerContext,
                     relay: tuple[list[RouteSegment], list[str]], *,
                     ev_subdir: str, depth_env: list[str],
                     scene_env: list[str], duration_user: int,
                     on_world_pos=None) -> None:
    """票61 分段接力：每段=独立起降任务（脚本 kill_all→重启 gz/PX4），证据 <ev>/seg<k>/。

    段 k 出生=段 k−1 末航点正下地面（M2B_SPAWN z=0.2 落地档），衔接点=上段末航点=
    本段首航点（FSM odom 门 2m 到达判据覆盖衔接点）；段文件=原始 WP 行切片+合成衔接
    行（route_segments 产出，逐字节保真），SCENE/速度等头部随写，spawn.json 落本段
    出生供回放拼接。m2b trace 是 PX4 本地系（原点=本段 boot 位置），实时桥与回放均按
    (spawn_k − spawn_1) 平移拼接全程轨迹（票61 验收②分段拼接呈现），并随样本下发
    spawn_1 世界系 ENU（票67：前端加此平移后轨迹落场景世界系）。段时长=max(用户
    时长, 几何估时+60s) 截 [60,1800] 为上限——接力段单程交棒（M2B_LOOP_MODE=0，票66-A：
    FSM 末点不循环回 wp0，消除电梯空转/回程暴露/回程弦不可飞三害），脚本侦测末航点
    到达即提前收尾交棒，正常收尾 exit 0。任一段失败即整任务失败。"""
    segments, header_lines = relay
    n = len(segments)
    base = Path(get_settings().project_root_win) / ".scratch" / "evidence" / ev_subdir
    await ctx.log(
        f"长航线分段接力（票61）：共 {n} 段；衔接点=上段末航点正下落地重生（z=0.2），"
        f"每段独立起降（gz/PX4 重启 ~15s/段），证据 {ev_subdir}/seg<k>/")
    spawn0 = segments[0].spawn
    for seg in segments:
        seg_name = f"seg{seg.index}"
        seg_dir = base / seg_name
        seg_dir.mkdir(parents=True, exist_ok=True)
        seg_file = seg_dir / "route.waypoints"
        seg_file.write_text("\n".join(header_lines + seg.lines) + "\n", encoding="utf-8")
        (seg_dir / "spawn.json").write_text(
            json.dumps({"spawn_enu": list(seg.spawn)}, ensure_ascii=False) + "\n",
            encoding="utf-8")
        duration = int(max(60, min(1800, max(duration_user, seg.est_s + 60))))
        watchdog = duration * 3 + 900
        await ctx.progress(100.0 * (seg.index - 1) / n, stage=f"分段接力 段{seg.index}/{n}")
        offset = tuple(seg.spawn[i] - spawn0[i] for i in range(3))
        try:
            await _fly_once(
                ctx, seg_file,
                [f"M2B_EV_NAME={ev_subdir}/{seg_name}"] + depth_env + scene_env
                + [f"M2B_SPAWN={','.join(str(v) for v in seg.spawn)}",
                   "M2B_LOOP_MODE=0"],
                f"{ev_subdir}/{seg_name}", duration,
                log_head=(f"M2b 分段接力 {seg.index}/{n}：航点 {len(seg.wps)}"
                          f"（密化 {seg.densified}），长 {seg.length_m:.0f}m"
                          f" @res {seg.res:.2f}m，出生 {','.join(str(round(v, 2)) for v in seg.spawn)}"
                          f"，时长上限 {duration}s（单程交棒，末点到达即收，看门狗 {watchdog:.0f}s）"),
                pos_offset=offset,
                spawn_enu=spawn0,
                on_world_pos=on_world_pos)
        except RuntimeError as exc:
            raise RuntimeError(f"段 {seg.index}/{n} 失败：{exc}") from exc
        await ctx.log(f"段 {seg.index}/{n} 完成（末航点 {tuple(round(v, 1) for v in seg.wps[-1])} 正下落地交棒）")
    await ctx.log(f"分段接力收官：{n} 段全部完成，航线全程覆盖")
