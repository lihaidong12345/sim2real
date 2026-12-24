"""REST：/api/tasks（票据 08 契约 + 票据 30 设备绑定：创建/列表/详情/取消/事件回放）。"""
import json
import re
import uuid
from pathlib import Path

from fastapi import APIRouter, Depends, HTTPException, Query
from sqlalchemy.ext.asyncio import AsyncSession

from app.api.deps import get_orchestrator
from app.core.config import get_settings
from app.core.db import get_session
from app.core.runtime import require_host_runtime
from app.models import Device, Task, TaskStatus
from app.schemas.task import ArtifactOut, EventOut, TaskCreate, TaskOut
from app.services import device_pool
from app.services.event_bus import replay_events
from app.services.orchestrator import IllegalTransition, Orchestrator, list_tasks

router = APIRouter(prefix="/api/tasks", tags=["tasks"])

# 票61 分段接力证据目录：<base>/seg<k>/trace.csv（一个任务多份 trace 的合并回放标记）
_SEG_TRACE_RE = re.compile(r"/seg\d+/[^/]*trace\.csv$")


def select_replay_traces(paths: list[str]) -> list[str]:
    """回放 trace 产物选择（输入=按 TaskArtifact.id 降序，最新在前，即查询原序）：
    分段接力任务（≥1 份 seg<k>/ 路径）→ 全部段按段序（id 升序）合并；
    其余任务（m4f all 用例目录命名非 seg<k>）→ 只取最新一份（原口径）。"""
    seg = [p for p in reversed(paths) if _SEG_TRACE_RE.search(p)]
    return seg or paths[:1]


def seg_spawn_offsets(paths: list[str], root: Path) -> dict[str, tuple[float, float, float]]:
    """票61 分段拼接平移：seg<k> trace 路径 → 该段样本平移量 (spawn_k − spawn_1)。

    m2b trace 是 PX4 本地系（原点=本段 boot 位置=spawn，每次 PX4 重启重锚——实证：
    证据 trace 首行恒 ≈(0,0,0)）；spawn 取各 seg 目录 spawn.json（runner 接力时落盘）。
    缺 spawn.json（旧证据/非 seg 路径）→ 不平移。"""
    offsets: dict[str, tuple[float, float, float]] = {}
    seg_paths = [p for p in paths if _SEG_TRACE_RE.search(p)]
    # 帧原点=段序第一段的 spawn.json；缺失即整个拼接帧无锚——全零不平移
    #（宁可乱也不静默错接，与「已登记产物缺文件 404」同纪律），replay_spawn_enu 同此选择器
    first = _read_spawn_json(root / Path(seg_paths[0]).parent / "spawn.json") if seg_paths else None
    for p in seg_paths:
        s = _read_spawn_json(root / Path(p).parent / "spawn.json")
        if s is None or first is None:
            offsets[p] = (0.0, 0.0, 0.0)
        else:
            offsets[p] = (s[0] - first[0], s[1] - first[1], s[2] - first[2])
    return offsets


def _read_spawn_json(path: Path) -> tuple[float, float, float] | None:
    try:
        s = json.loads(path.read_text(encoding="utf-8"))["spawn_enu"]
        return (float(s[0]), float(s[1]), float(s[2]))
    except (OSError, ValueError, TypeError, KeyError, IndexError):
        return None


def replay_spawn_enu(kind: str, task_params: dict, trace_paths: list[str],
                     root: Path | None = None) -> list[float] | None:
    """票67：本地系 trace（m2b/m3，原点=boot=出生点）的出生点**世界系 ENU**——
    客户端把样本加此平移后即落场景世界系（enuToScene 纯换轴无需再补平移），
    爬升柱画在出生点正上方而非楼质心。

    取值序：接力任务=段序第一段的 spawn.json（**帧锚选择器与 seg_spawn_offsets
    同一语义**：该段缺 spawn.json 即整个拼接帧无锚 → None，两函数不得各自为政）；
    单段场景任务按 runner 同源逻辑复算（m2b=ground_spawn(flight_plan, gz_spawn)，
    旧证据无 spawn.json 也能对位；m3=gz_spawn 或 gazebo_spawn_enu||spawn_enu，
    m3_scene_flight.sh 同式）；走廊/世界系 trace（m2a）/无法确定 → None 不补偿
    （走廊出生=原点，零平移即既有正确行为）。"""
    root = root or Path(get_settings().project_root_win)
    seg_paths = [p for p in trace_paths if _SEG_TRACE_RE.search(p)]
    if seg_paths:
        s = _read_spawn_json(root / Path(seg_paths[0]).parent / "spawn.json")
        return [s[0], s[1], s[2]] if s is not None else None
    if kind not in ("m2b", "m3"):
        return None
    scene = str(task_params.get("scene", "")).strip()
    if not scene:
        return None
    gz_spawn = task_params.get("gz_spawn")
    if isinstance(gz_spawn, list) and len(gz_spawn) == 3:
        return [float(v) for v in gz_spawn]
    try:
        from app.runners.m3 import load_flight_plan
        from app.runners.scene_support import ground_spawn, validate_scene_dir

        scene_dir = validate_scene_dir(scene, root)
        plan = load_flight_plan(scene_dir / "flight_plan.json")
        if kind == "m2b":
            spawn = ground_spawn(plan, None)
        else:
            # m3_scene_flight.sh：indoor 落地档 gazebo_spawn_enu 优先，回退 spawn_enu
            spawn = [float(v) for v in (plan.get("gazebo_spawn_enu") or plan["spawn_enu"])]
        return [float(spawn[0]), float(spawn[1]), float(spawn[2])]
    except (ValueError, OSError, TypeError, KeyError):
        return None


async def _attach_device_names(session: AsyncSession, rows: list[TaskOut]) -> list[TaskOut]:
    """device_name 填充：join devices；设备已删则回退 params.device_snapshot 快照。"""
    ids = {r.device_id for r in rows if r.device_id}
    names: dict[uuid.UUID, str] = {}
    if ids:
        from sqlalchemy import select

        devs = (await session.scalars(select(Device).where(Device.id.in_(ids)))).all()
        names = {d.id: d.name for d in devs}
    for r in rows:
        if r.device_id:
            r.device_name = names.get(r.device_id) or (r.params.get("device_snapshot") or {}).get("name")
        else:
            r.device_name = (r.params.get("device_snapshot") or {}).get("name") or None
    return rows


@router.post("", response_model=TaskOut, status_code=201)
async def create_task(
    body: TaskCreate,
    session: AsyncSession = Depends(get_session),
    orch: Orchestrator = Depends(get_orchestrator),
):
    require_host_runtime(body.kind)  # 容器编排面形态拒链路类任务（票据 25 双轨）；异常由 app.main 转成 422
    # 票据 30：设备绑定（None=按品类自动分配空闲机器人设备；显式指定则校验）
    device = None
    try:
        if body.device_id is not None:
            device = await device_pool.validate_binding(session, body.device_id, body.kind)
        else:
            device = await device_pool.pick_device(session, body.kind)
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    try:
        task = await orch.submit(
            body.kind,
            body.name,
            body.params,
            body.tokens,
            device_id=device.id if device else None,
            device_name=device.name if device else None,
        )
    except ValueError as exc:
        raise HTTPException(status_code=422, detail=str(exc)) from exc
    out = TaskOut.model_validate(task)
    out.device_name = device.name if device else None
    return out


@router.get("", response_model=list[TaskOut])
async def list_tasks_(
    status: TaskStatus | None = Query(default=None),
    limit: int = Query(default=50, ge=1, le=200),
    session: AsyncSession = Depends(get_session),
):
    rows = await list_tasks(session, status, limit)
    return await _attach_device_names(session, [TaskOut.model_validate(t) for t in rows])


@router.get("/{task_id}", response_model=TaskOut)
async def get_task_(task_id: uuid.UUID, session: AsyncSession = Depends(get_session)):
    task = await session.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="任务不存在")
    return (await _attach_device_names(session, [TaskOut.model_validate(task)]))[0]


@router.post("/{task_id}/cancel", response_model=TaskOut)
async def cancel_task(
    task_id: uuid.UUID,
    orch: Orchestrator = Depends(get_orchestrator),
):
    try:
        return await orch.cancel(task_id)
    except LookupError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc
    except IllegalTransition as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc


@router.get("/{task_id}/events", response_model=list[EventOut])
async def task_events(
    task_id: uuid.UUID,
    after_seq: int = Query(default=0, ge=0),
    session: AsyncSession = Depends(get_session),
):
    if await session.get(Task, task_id) is None:
        raise HTTPException(status_code=404, detail="任务不存在")
    return await replay_events(session, after_seq, task_id)


def _propagate_seg_break(samples: list[dict], stride: int) -> list[dict]:
    """票68：抽稀可能把 seg_break 标记样本跳掉（标记挂在实例首样本上，落在步长内
    即不出现在 samples[::stride] 里）——把标记传到保留流中该实例的首个保留样本，
    断线语义不因抽稀丢失（位置差 ≤1 步长样本，snap 语义不变）。"""
    out = samples[::stride]
    if stride <= 1:
        return out
    flagged = [i for i, s in enumerate(samples) if s.get("seg_break")]
    fi = 0
    for j, s in enumerate(out):
        lo = (j - 1) * stride + 1 if j else 0
        hi = j * stride
        while fi < len(flagged) and flagged[fi] <= hi:
            if flagged[fi] >= lo:
                s = dict(s)  # 复制后打标,不污染调用方的 samples（元素为共享引用）
                s["seg_break"] = True
                out[j] = s
            fi += 1
    return out


@router.get("/{task_id}/telemetry")
async def task_telemetry_replay(
    task_id: uuid.UUID,
    max_samples: int = Query(default=1500, ge=10, le=5000),
    session: AsyncSession = Depends(get_session),
):
    """已完成任务的遥测回放：从证据目录读 trace 文件全量解析、按 max_samples 抽稀。"""
    task = await session.get(Task, task_id)
    if task is None:
        raise HTTPException(status_code=404, detail="任务不存在")
    from sqlalchemy import select

    from app.models import TaskArtifact
    from app.services.telemetry_bridge import EnuProjector, parse_trace_line

    rows = (
        await session.scalars(
            select(TaskArtifact)
            .where(TaskArtifact.task_id == task_id)
            .where(TaskArtifact.path.like("%_trace.csv"))
            .order_by(TaskArtifact.id.desc())
        )
    ).all()
    if not rows:
        raise HTTPException(status_code=404, detail="该任务没有 trace 遥测产物")
    # 票61 分段接力：证据按 <base>/seg<k>/ 分目录，一个任务多份 trace——按段序全量合并；
    # 非分段任务仍取最新一份（原口径），m4f all 的用例目录命名非 seg<k> 不受影响。
    trace_paths = select_replay_traces([r.path for r in rows])
    # m2b trace=PX4 本地系（原点=本段 boot 位置）→ 段间按 spawn.json 平移拼接全程轨迹
    offsets = seg_spawn_offsets(trace_paths, Path(get_settings().project_root_win))
    # 票67：本地系轨迹的出生点世界系 ENU 随回放下发（客户端加平移落场景世界系；
    # 走廊/世界系 trace=None 不补偿）
    spawn_enu = replay_spawn_enu(str(task.kind), dict(task.params or {}), trace_paths,
                                 Path(get_settings().project_root_win))

    samples: list[dict] = []
    origin: dict | None = None
    projector: EnuProjector | None = None
    # 三种 trace 格式自适应（M3′）：m2a=GPS(t_s,phase,lat,lon,alt)、
    # m2b=本地米制(t,x,y,z)、m3=NED(t_s,phase,x_ned,y_ned,z_ned,seq)
    # t 统一归零为任务相对时（m2b/m3 源列为 unix 纪元，HUD「T+」口径）；
    # 分段合并时各段纪元天然后随（每段独立起跑），t0 取首段首样本即全程单调。
    from app.runners.trace_bridge import LandPosClamp, parse_ned_line, parse_odom_line, sniff_trace_kind

    t0: float | None = None

    def _absorb(trace_path: Path, offset: tuple[float, float, float]) -> None:
        """单份 trace 解析入 samples（t0 跨段共享；land 钳位逐段独立——段间落停不延续）。
        seg_break（票68）：每份 trace 的首个样本带段边界标记——接力段间是「实例切换」
        （上段空中收尾→下一段正下地面重生，约 26s 空窗），前端据此断线+snap，
        不把两实例直连成 dive 线。"""
        nonlocal t0, origin, projector
        clamp = LandPosClamp()
        de, dn, du = offset
        seg_break_pending = [True]  # 本份 trace 尚未出样本

        def _append_local(local: dict) -> None:
            nonlocal t0, origin
            if t0 is None:
                origin = {"lat": 30.0, "lon": 114.0, "alt": 50.0}  # 场景 GPS 原点（ENU 直出，仅供展示）
                t0 = local["t"]
            if local.get("failsafe"):
                # 票60:冻结标记行 → 样本钉在最后已知位置,phase 带原因(回放红字同实时口径)
                if clamp.last is not None:
                    samples.append({"t": local["t"] - t0, "pos": dict(clamp.last),
                                    "phase": local["phase"]})
                return
            # land 相位位置钳到触地点（票46 反馈口径，详见 LandPosClamp）：
            # 室内假GPS 静置期 EKF 漂移尾迹（office 实测 200s ±300m）不进回放；
            # 票61：段间平移先于钳位（拼接帧内钳到触地点）
            pos = {"e": local["pos"]["e"] + de, "n": local["pos"]["n"] + dn,
                   "u": local["pos"]["u"] + du}
            pos = clamp.apply(pos, local.get("phase"))
            sample = {"t": local["t"] - t0, "pos": pos, "phase": local["phase"]}
            if seg_break_pending[0]:
                sample["seg_break"] = True
                seg_break_pending[0] = False
            samples.append(sample)

        with trace_path.open("r", encoding="utf-8", errors="replace") as f:
            # 票34 实锤预存缺陷：m3 NED 行与 m2a GPS 行同为 6 列（t_s,phase,4 数），原自适应链
            # 让 parse_trace_line 把 NED 米当 GPS 度整文件吃掉 → 回放坐标被投影到数百公里外。
            # 改为按表头嗅探锁定单一解析器；无表头的旧 trace 退回原自适应链（行为不变）。
            head = f.readline().strip().lower()
            f.seek(0)
            kind = sniff_trace_kind(head)
            for line in f:
                if kind == "ned":
                    local = parse_ned_line(line)
                    if local is not None:
                        _append_local(local)
                    continue
                if kind == "odom":
                    local = parse_odom_line(line)
                    if local is not None:
                        _append_local(local)
                    continue
                parsed_gps = parse_trace_line(line)
                if parsed_gps is not None:
                    if projector is None:
                        projector = EnuProjector(parsed_gps["lat"], parsed_gps["lon"], parsed_gps["alt"])
                        origin = {"lat": parsed_gps["lat"], "lon": parsed_gps["lon"], "alt": parsed_gps["alt"]}
                        t0 = parsed_gps["t"]
                    pos = projector.project(parsed_gps["lat"], parsed_gps["lon"], parsed_gps["alt"])
                    # land 相位钳到触地点（口径同 _append_local，m2a 静置期漂移同此理）
                    pos = clamp.apply(pos, parsed_gps.get("phase"))
                    samples.append({"t": parsed_gps["t"] - t0, "pos": pos, "phase": parsed_gps["phase"]})
                    continue
                if kind == "auto":
                    local = parse_odom_line(line) or parse_ned_line(line)
                    if local is not None:
                        _append_local(local)

    missing: list[str] = []
    for rel in trace_paths:
        trace_path = Path(get_settings().project_root_win) / rel
        if not trace_path.is_file():
            missing.append(rel)
            continue
        _absorb(trace_path, offsets.get(rel, (0.0, 0.0, 0.0)))
    if missing:
        # 宁可失败不静默：已登记产物缺文件=证据损坏，拼接轨迹会静默缺段
        raise HTTPException(status_code=404, detail=f"trace 文件缺失: {missing[0]}")
    if not samples:
        raise HTTPException(status_code=404, detail="trace 文件无可解析样本")
    stride = max(1, len(samples) // max_samples)
    return {"origin": origin, "count": len(samples), "stride": stride,
            "spawn_enu": spawn_enu, "samples": _propagate_seg_break(samples, stride)}


@router.get("/{task_id}/artifacts", response_model=list[ArtifactOut])
async def task_artifacts(
    task_id: uuid.UUID,
    session: AsyncSession = Depends(get_session),
):
    if await session.get(Task, task_id) is None:
        raise HTTPException(status_code=404, detail="任务不存在")
    from sqlalchemy import select

    from app.models import TaskArtifact

    rows = (
        await session.scalars(
            select(TaskArtifact).where(TaskArtifact.task_id == task_id).order_by(TaskArtifact.id)
        )
    ).all()
    return list(rows)


# 全局事件流（审计/排查用途）：GET /api/events?after_seq=N
events_router = APIRouter(prefix="/api/events", tags=["events"])


@events_router.get("/latest")
async def latest_event(session: AsyncSession = Depends(get_session)):
    """当前最大事件 seq（票据 41：冷启动从此处订阅，避免全量历史回放洪泛）。"""
    from sqlalchemy import func, select

    from app.models import TaskEvent

    seq = (await session.scalar(select(func.max(TaskEvent.seq)))) or 0
    return {"seq": int(seq)}


@events_router.get("", response_model=list[EventOut])
async def all_events(
    after_seq: int = Query(default=0, ge=0),
    limit: int = Query(default=200, ge=1, le=1000),
    session: AsyncSession = Depends(get_session),
):
    rows = await replay_events(session, after_seq)
    return rows[-limit:]
