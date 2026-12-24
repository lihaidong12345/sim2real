"""目录域种子与状态推导：devices / policies（票据 08 七表之四、五的 M3′ 接线）。

设备口径（gap-analysis #10，Mock 层）：SITL 实例 + Mock 网关 + 训练工作器 + 重建工作器，
在线状态从资源令牌占用与网关探活推导（真数据），累计运行时长/健康分等真机字段不做（硬件项）。
策略：扫描 code/m4/runs/*（v1 训练产物，只读引用）幂等注册；m4 runner 成功后同样调用。
"""
import asyncio
import json
import re
import time
from pathlib import Path

from sqlalchemy import select
from sqlalchemy.ext.asyncio import AsyncSession

from app.core.config import get_settings
from app.models import Device, Policy

_gateway_probe_cache: tuple[float, bool] = (0.0, False)

SEED_DEVICES: list[dict] = [
    {"name": "PX4 SITL x500（WSL）", "kind": "drone", "meta": {"type": "sitl", "token": "gz-14540"}},
    {"name": "Mock 网关 B2 :8420", "kind": "quadruped", "meta": {"type": "gateway", "port": 8420}},
    {"name": "MuJoCo 训练工作器 B2", "kind": "quadruped", "meta": {"type": "trainer", "token": "gpu"}},
    {"name": "COLMAP 重建工作器", "kind": "drone", "meta": {"type": "reconstructor", "stage": "P1 预留"}},
]


async def _gateway_alive(max_age_s: float = 5.0) -> bool:
    """Mock 网关 :8420 探活（M4 网关演示期间在线；httpx 流式反代同端口）。"""
    global _gateway_probe_cache
    ts, cached = _gateway_probe_cache
    if time.monotonic() - ts < max_age_s:
        return cached
    import httpx

    try:
        async with httpx.AsyncClient(timeout=0.8) as client:
            resp = await client.get("http://127.0.0.1:8420/health")
            alive = resp.status_code < 500
    except Exception:  # noqa: BLE001 — 网关未启动属常态
        alive = False
    _gateway_probe_cache = (time.monotonic(), alive)
    return alive


async def ensure_devices(session: AsyncSession) -> list[Device]:
    existing = (await session.scalars(select(Device))).all()
    by_name = {d.name: d for d in existing}
    for item in SEED_DEVICES:
        if item["name"] not in by_name:
            session.add(Device(name=item["name"], kind=item["kind"], status="offline", meta=item["meta"]))
    await session.commit()
    return list((await session.scalars(select(Device).order_by(Device.created_at))).all())


async def compute_device_status(rows: list[Device], orch, session: AsyncSession | None = None) -> list[dict]:
    """状态推导（票据 30 扩展）。

    - 基础设施（SITL/网关/训练器/重建器）：令牌占用=运行中；网关探活=在线（原口径不变）。
    - 机器人设备（meta.type='robot'，模拟设备池）：busy=有排队/运行中任务绑定；
      online=空闲可接；offline=手动禁用（不参与自动分配）。
    """
    snapshot = orch.resources_snapshot() if orch is not None else {}
    busy = {name for name, st in snapshot.items() if st.get("held")}
    holder = {name: st.get("task_id") for name, st in snapshot.items() if st.get("held")}
    gw_alive = await _gateway_alive()

    bound: dict = {}
    if session is not None:
        from app.models import Task
        from app.services.device_pool import ACTIVE

        trows = (
            await session.scalars(select(Task).where(Task.status.in_(ACTIVE), Task.device_id.is_not(None)))
        ).all()
        bound = {t.device_id: t for t in trows}

    out = []
    for d in rows:
        dtype = (d.meta or {}).get("type")
        token = (d.meta or {}).get("token")
        if dtype == "robot":
            t = bound.get(d.id)
            status = "offline" if d.status == "offline" else ("busy" if t is not None else "online")
            out.append(
                {
                    "id": str(d.id),
                    "name": d.name,
                    "kind": d.kind,
                    "type": dtype,
                    "model": (d.meta or {}).get("model"),
                    "status": status,
                    "meta": d.meta,
                    "running_task_id": str(t.id) if t is not None else None,
                    "updated_at": d.updated_at.isoformat() if d.updated_at else None,
                }
            )
            continue
        if dtype == "gateway":
            status = "online" if gw_alive else "offline"
        elif dtype == "sitl":
            status = "running" if token in busy else "idle"
        elif dtype == "trainer":
            status = "running" if "gpu" in busy else "idle"
        else:
            status = "offline"
        out.append(
            {
                "id": str(d.id),
                "name": d.name,
                "kind": d.kind,
                "type": dtype,
                "status": status,
                "meta": d.meta,
                "running_task_id": holder.get(token) if token else None,
                "updated_at": d.updated_at.isoformat() if d.updated_at else None,
            }
        )
    return out


_DEVICE_ALIASES = {
    "quadruped": "quadruped",
    "dog": "quadruped",
    "机器狗": "quadruped",
    "drone": "drone",
    "uav": "drone",
    "无人机": "drone",
}
_DOG_TOKENS = {"quadruped", "dog", "go1", "go2", "b1", "b2", "a1", "a2", "anymal", "unitree", "m4"}
_DRONE_TOKENS = {"drone", "uav", "quadrotor", "quadcopter", "x500", "px4", "iris", "m2a", "m2b", "m3", "m4f"}


def _normalize_device_kind(raw: object) -> str | None:
    if raw is None:
        return None
    return _DEVICE_ALIASES.get(str(raw).strip().lower())


def infer_device_kind(run_dir: Path, manifest: dict, default: str | None = None) -> str:
    """从 manifest 显式字段 → robot 字段 → run 目录/名称 token 推断品类。

    全部无可靠信息时回退 `SIM2REAL_POLICY_DEFAULT_DEVICE_KIND`（默认 quadruped）。
    修复票110：此前硬编码 quadruped，导致无人机训练产物注册进策略中心后品类错误。
    """
    for key in ("device_kind", "device", "kind", "robot"):
        kind = _normalize_device_kind(manifest.get(key))
        if kind:
            return kind
    text = " ".join(
        str(v) for v in (run_dir.name, manifest.get("name", ""), manifest.get("robot", ""), manifest.get("task", ""))
    ).lower()
    tokens = set(re.split(r"[^a-z0-9]+", text))
    dog, drone = tokens & _DOG_TOKENS, tokens & _DRONE_TOKENS
    if dog and not drone:
        return "quadruped"
    if drone and not dog:
        return "drone"
    return (
        _normalize_device_kind(default)
        or _normalize_device_kind(get_settings().policy_default_device_kind)
        or "quadruped"
    )


def _scan_run_dir(run_dir: Path, origin: str) -> dict | None:
    """单个训练产物目录 → 策略条目（policy.npz + manifest + runtime 侧车，只读引用）。"""
    npz = run_dir / "policy.npz"
    if not npz.is_file():
        return None
    manifest: dict = {}
    mpath = run_dir / "policy_manifest.json"
    if mpath.is_file():
        try:
            manifest = json.loads(mpath.read_text(encoding="utf-8"))
        except ValueError:
            manifest = {}
    runtime: dict | None = None  # 票119：运行配置侧车；旧 run 未回填=None（前端不展示）
    rpath = run_dir / "policy_runtime.json"
    if rpath.is_file():
        try:
            runtime = json.loads(rpath.read_text(encoding="utf-8"))
        except ValueError:
            runtime = None
    return {
        "name": run_dir.name,
        "algorithm": str(manifest.get("algo", "PPO")),
        "device_kind": infer_device_kind(run_dir, manifest),
        "checkpoint_path": str(npz),
        "meta": {
            "manifest": manifest,
            "runtime": runtime,
            "model_zip": str(run_dir / "model.zip") if (run_dir / "model.zip").is_file() else None,
            "run_dir": str(run_dir),
            "origin": origin,
        },
    }


def scan_policy_runs() -> list[dict]:
    """训练产物目录扫描（只读引用）：v1 code/m4/runs + 平台自持 m4_platform/runs（票据 22）。"""
    root = Path(get_settings().project_root_win)
    roots = [
        (root / "code" / "m4" / "runs", "m4-run"),
        (root / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform" / "runs",
         "m4-platform-velocity"),
    ]
    out: list[dict] = []
    for runs, origin in roots:
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            item = _scan_run_dir(run_dir, origin)
            if item:
                out.append(item)
    return out


def scan_eval_reports() -> list[dict]:
    """扫描证据目录中的 eval_metrics.json（m4 评估产物：random vs trained 通过率）。"""
    ev = Path(get_settings().project_root_win) / ".scratch" / "evidence"
    out: list[dict] = []
    if not ev.is_dir():
        return out
    for p in sorted(ev.glob("*/eval/eval_metrics.json")):
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
        except (ValueError, OSError):
            continue
        summary = data.get("summary", {})
        out.append(
            {
                "rel": f"{p.parent.parent.name}/eval/eval_metrics.json".replace("\\", "/"),
                "tag": p.parent.parent.name,
                "trained_pass": summary.get("trained", {}).get("overall_pass"),
                "random_pass": summary.get("random", {}).get("overall_pass"),
                "trained_per_feature": summary.get("trained", {}).get("per_feature", {}),
                "features": data.get("features", []),
            }
        )
    return out


async def ensure_policies(session: AsyncSession) -> list[Policy]:
    """扫描注册（幂等，按 name）；返回全量行。

    票119：已存在行的 meta 随盘上产物刷新（runtime 侧车回填后无须重建 DB 即可见），
    但保留 `meta.deploys` 登记不覆盖。
    """
    existing = (await session.scalars(select(Policy))).all()
    by_name = {p.name: p for p in existing}
    for item in scan_policy_runs():
        row = by_name.get(item["name"])
        if row is None:
            session.add(
                Policy(
                    name=item["name"],
                    algorithm=item["algorithm"],
                    device_kind=item["device_kind"],
                    checkpoint_path=item["checkpoint_path"],
                    meta=item["meta"],
                )
            )
            continue
        merged = dict(item["meta"])
        deploys = (row.meta or {}).get("deploys")
        if deploys:
            merged["deploys"] = deploys
        if merged != row.meta:
            row.meta = merged
    await session.commit()
    return list((await session.scalars(select(Policy).order_by(Policy.created_at))).all())
