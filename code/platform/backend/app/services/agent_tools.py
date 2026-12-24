"""Agent 工具面：六工具 schema + 实现 + 确认卡生成 + 下发登记（票据 08 清单）。

项6/S3 自 agent.py 拆出：会话循环（agent.py）只见「execute(name, args, meta) →
(结果, 待确认卡)」小接口，工具的 DB 细节/确认卡构造/部署登记全在本模块实现。
安全边界（票据 08/调研2）：launch_task / deploy_policy 为下发类工具——只生成
「待确认卡」（agent_sessions.meta.confirmations），人工 confirm 后才真正执行
（执行体 = register_deploy 与 orchestrator.submit，由 agent.confirm 调度）。
"""
import json
import time
import uuid
from datetime import datetime, timezone

from sqlalchemy import select

from app.models import Policy, Task, TaskEvent
from app.services import catalog_seed, evidence, scene_registry
from app.services.orchestrator import Orchestrator
from app.services.policy_deploy import append_deploy

EVIDENCE_ENTRY_LIMIT = 30

# 任务类型 → 资源令牌/参数口径（与 TrainingView 逐项一致；最终校验仍在 runner）
KIND_PRESETS: dict[str, dict] = {
    "m2a": {"label": "M2a 无人机闭环优化", "tokens": ["gz-14540"],
            "params": "iterations: 迭代轮数 1-5，默认 1"},
    "m2b": {"label": "M2b 避障强化闭环", "tokens": ["gz-14540"],
            "params": "waypoints: 航线名（必填，如 avoid_case_tower1）；duration_s: 60-1800 默认 240；no_depth: bool 可选"},
    "m3": {"label": "M3 Real2Sim 环飞", "tokens": ["gz-14540"],
           "params": "duration_s: 60-1200，默认 180；scene: 可选重建场景名（如 courtyard_recon，默认 v1 Replica office_0）；flight_mode: ring|wall_probe 默认 ring"},
    "m4": {"label": "M4 机器狗 PPO 训练", "tokens": ["gpu"],
           "params": "steps: 50000-4200000 默认 400000；workers: 1-16 默认 8；skip_train: bool 可选"},
    "m4f": {"label": "M4F 故障注入闭环", "tokens": ["gz-14540"],
            "params": "case: gps|motor|all，默认 all"},
    "scene_convert": {"label": "场景网格转换", "tokens": [],
                      "params": "scene: Replica 场景目录名（如 hotel_0）"},
    "scene_import": {"label": "重建场景入库", "tokens": [],
                     "params": "workspace: assets/reconstruct 工作区名（如 courtyard-b5a385e3）；scene_name 可选"},
}

# 六工具 schema（票据 08 清单；OpenAI tools 格式。下发类 launch_task/deploy_policy
# 在 execute 中只生成确认卡，服务端硬边界，与 prompt 约定双保险）
TOOL_SCHEMAS: list[dict] = [
    {
        "type": "function",
        "function": {
            "name": "launch_task",
            "description": "发起一个仿真任务（需用户确认卡确认后才真正执行）",
            "parameters": {
                "type": "object",
                "properties": {
                    "kind": {"type": "string", "enum": sorted(KIND_PRESETS), "description": "任务类型"},
                    "name": {"type": "string", "description": "任务名称（中文短语）"},
                    "params": {"type": "object", "description": "任务参数（按系统提示中各类型口径）"},
                },
                "required": ["kind"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_task",
            "description": "查询任务状态：按 id 精确查，或按名称模糊查，缺省查最近 5 条",
            "parameters": {
                "type": "object",
                "properties": {
                    "task_id": {"type": "string", "description": "任务 UUID（可选）"},
                    "name_query": {"type": "string", "description": "名称模糊匹配（可选）"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "list_scenes",
            "description": "列出平台全部场景资产（名称/来源/状态）",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "list_policies",
            "description": "列出策略版本库与评估报告",
            "parameters": {"type": "object", "properties": {}},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_evidence",
            "description": "浏览证据目录（v1 链路证据文件索引）",
            "parameters": {
                "type": "object",
                "properties": {"dir": {"type": "string", "description": "证据目录相对路径，空为根目录"}},
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "deploy_policy",
            "description": "把策略下发到执行网关（需用户确认卡确认后才真正执行；Mock 网关登记）",
            "parameters": {
                "type": "object",
                "properties": {
                    "policy_id": {"type": "string", "description": "策略 UUID（先 list_policies 获取）"},
                    "gateway": {"type": "string", "description": "网关标识，默认 mock-8420"},
                },
                "required": ["policy_id"],
            },
        },
    },
]


def task_summary(t: Task) -> dict:
    return {
        "id": str(t.id), "kind": t.kind, "name": t.name,
        "status": t.status.value if hasattr(t.status, "value") else str(t.status),
        "progress": t.progress, "error": (t.error or "")[:160],
        "created_at": t.created_at.isoformat() if t.created_at else None,
    }


class AgentTools:
    """Agent 工具面接口：execute 分发六工具；register_deploy 执行确认后的策略登记。"""

    def __init__(self, session_factory, orchestrator: Orchestrator):
        self._sf = session_factory
        self._orch = orchestrator

    async def execute(self, name: str, args: dict, meta: dict) -> tuple[dict, dict | None]:
        """返回 (给 GLM 的 tool 结果 JSON, 待确认卡或 None)。查询类直接执行；下发类只出卡。"""
        if name == "launch_task":
            return self._launch_task(args)
        if name == "deploy_policy":
            return await self._deploy_policy(args)
        if name == "get_task":
            return await self._get_task(args), None
        if name == "list_scenes":
            return await self._list_scenes(), None
        if name == "list_policies":
            return await self._list_policies(), None
        if name == "get_evidence":
            return self._get_evidence(args), None
        return {"error": f"未知工具 {name}"}, None

    def _new_confirmation(self, tool: str, summary: str, detail: dict, submit_args: dict) -> dict:
        return {
            "id": uuid.uuid4().hex[:12],
            "tool": tool,
            "summary": summary,
            "detail": detail,
            "submit_args": submit_args,
            "status": "pending",
            "created_at": datetime.now(timezone.utc).isoformat(),
        }

    def _launch_task(self, args: dict) -> tuple[dict, dict | None]:
        kind = str(args.get("kind", "")).strip()
        if kind not in KIND_PRESETS:
            return {"error": f"未知任务类型 {kind!r}，可用: {sorted(KIND_PRESETS)}"}, None
        preset = KIND_PRESETS[kind]
        params = args.get("params") if isinstance(args.get("params"), dict) else {}
        name = str(args.get("name") or f"AI-{kind}-{time.strftime('%H%M%S')}").strip()
        card = self._new_confirmation(
            tool="launch_task",
            summary=f"发起任务「{name}」（{preset['label']}）",
            detail={"kind": kind, "name": name, "params": params, "tokens": preset["tokens"]},
            submit_args={"kind": kind, "name": name, "params": params, "tokens": list(preset["tokens"])},
        )
        return {
            "confirmation_required": True,
            "confirm_id": card["id"],
            "plan": card["detail"],
            "message": "已生成人工确认卡，等待用户确认后才会真正发起任务",
        }, card

    async def _deploy_policy(self, args: dict) -> tuple[dict, dict | None]:
        pid = str(args.get("policy_id", "")).strip()
        try:
            policy_uuid = uuid.UUID(pid)
        except ValueError:
            return {"error": f"policy_id 非法: {pid!r}（请先 list_policies 取 id）"}, None
        async with self._sf() as session:
            policy = await session.get(Policy, policy_uuid)
            if policy is None:
                return {"error": f"策略不存在: {pid}"}, None
            policy_name = policy.name
        gateway = str(args.get("gateway", "mock-8420")).strip() or "mock-8420"
        card = self._new_confirmation(
            tool="deploy_policy",
            summary=f"下发策略「{policy_name}」→ 网关 {gateway}",
            detail={"policy_id": pid, "policy_name": policy_name, "gateway": gateway},
            submit_args={"policy_id": pid, "gateway": gateway},
        )
        return {
            "confirmation_required": True,
            "confirm_id": card["id"],
            "message": "已生成人工确认卡，等待用户确认后才会真正下发",
        }, card

    async def _get_task(self, args: dict) -> dict:
        task_id = str(args.get("task_id", "")).strip()
        name_query = str(args.get("name_query", "")).strip()
        async with self._sf() as session:
            if task_id:
                try:
                    task = await session.get(Task, uuid.UUID(task_id))
                except ValueError:
                    return {"error": f"task_id 非法: {task_id!r}"}
                rows = [task] if task else []
            elif name_query:
                rows = list(
                    (
                        await session.scalars(
                            select(Task)
                            .where(Task.name.ilike(f"%{name_query}%"))
                            .order_by(Task.created_at.desc())
                            .limit(5)
                        )
                    ).all()
                )
            else:
                rows = list(
                    (
                        await session.scalars(
                            select(Task).order_by(Task.created_at.desc()).limit(5)
                        )
                    ).all()
                )
            out = [task_summary(t) for t in rows]
        # 最近一条任务的最近事件（帮 GLM 说清进度）
        if out and task_id:
            async with self._sf() as session:
                events = (
                    await session.scalars(
                        select(TaskEvent).where(TaskEvent.task_id == uuid.UUID(task_id))
                        .order_by(TaskEvent.seq.desc()).limit(8)
                    )
                ).all()
            out[0]["recent_events"] = [
                {"type": e.type, "payload": e.payload, "at": e.created_at.isoformat() if e.created_at else None}
                for e in reversed(events)
            ]
        return {"tasks": out, "count": len(out)}

    async def _list_scenes(self) -> dict:
        async with self._sf() as session:
            rows = await scene_registry.sync_scene_assets(session)
            scenes = [
                {
                    "id": str(r.id), "name": r.name, "source": r.source,
                    "status": r.status,
                    "meta_keys": sorted((r.meta or {}).keys()),
                }
                for r in rows
            ]
        return {"scenes": scenes, "count": len(scenes)}

    async def _list_policies(self) -> dict:
        async with self._sf() as session:
            rows = await catalog_seed.ensure_policies(session)
            policies = [
                {
                    "id": str(p.id), "name": p.name, "algorithm": p.algorithm,
                    "device_kind": p.device_kind,
                    "deploys": (p.meta or {}).get("deploys", []),
                }
                for p in rows
            ]
        return {"policies": policies, "eval_reports": catalog_seed.scan_eval_reports()[:10]}

    def _get_evidence(self, args: dict) -> dict:
        dir_ = str(args.get("dir", "")).strip()
        try:
            listing = evidence.list_dir(dir_)
        except (LookupError, ValueError) as exc:
            return {"error": str(exc)}
        entries = listing.get("entries", listing if isinstance(listing, list) else [])
        if isinstance(entries, list) and len(entries) > EVIDENCE_ENTRY_LIMIT:
            entries = entries[:EVIDENCE_ENTRY_LIMIT] + [{"truncated": True, "total": len(entries)}]
        return {"dir": dir_ or ".", "entries": entries}

    async def register_deploy(self, policy_id: str, gateway: str) -> dict:
        """deploy_policy 实际执行：与 api/policies.deploy_policy 共用 append_deploy（票 99-S3）。"""
        async with self._sf() as session:
            policy, deploys = await append_deploy(session, policy_id, gateway)
            return {"policy_id": policy_id, "name": policy.name, "gateway": gateway, "deploys": deploys}
