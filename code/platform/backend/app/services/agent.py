"""Agent GLM 服务：会话 / 对话工具循环 / 人工确认卡 / AI 日报 门面（票据 18）。

项6/S3 拆分后本模块是 Agent 域门面：工具面（六工具 schema+实现+确认卡生成+下发
登记）在 agent_tools.py，视觉面（多模态①②+材质表）在 agent_vision.py——对外
接口（AgentService 方法签名）与拆分前完全一致，装配与测试面不变。

安全边界（票据 08/调研2 继承）：launch_task / deploy_policy 为下发类工具——模型调用后
只生成「待确认卡」（agent_sessions.meta.confirmations），人工 confirm/reject 后才真正
执行；查询类工具（get_task/list_scenes/list_policies/get_evidence）直接执行。
会话历史与确认卡持久化在 agent_sessions.meta（JSONB，无独立消息表）。带图消息走
glm-4v-flash 纯视觉（V 档不支持 tools），文本/工具循环走 glm-4.5-flash。
agent 事件经 EventBus 以 type=agent.* 发布（events 表 task_id 无 FK，用会话 id），前端
复用 /ws/events 实时感知；票据 08 契约中的 /ws/agent 以此等价实现（见票据 18 Answer）。
"""
import json
import time
import uuid
from datetime import datetime, timedelta, timezone

from sqlalchemy import func, select
from sqlalchemy.ext.asyncio import AsyncSession, async_sessionmaker

from app.core.config import Settings, get_settings
from app.models import AgentSession, Policy, SceneAsset, Task, TaskArtifact, TaskStatus
from app.services.agent_tools import KIND_PRESETS, TOOL_SCHEMAS, AgentTools
from app.services.event_bus import EventBus
from app.services.glm_client import GlmClient, build_image_content
from app.services.orchestrator import Orchestrator

MAX_TOOL_ROUNDS = 6
HISTORY_LIMIT = 40

SYSTEM_PROMPT = """你是「具身智能仿真训练平台」的 AI 编排助手（Agent GLM）。平台承载无人机/机器狗仿真任务全流程（场景→任务→执行→监控→策略/证据）。

你可以调用工具查询和操作平台，规则：
1. 任务类型 kind 与参数口径：
{kind_table}
2. launch_task 与 deploy_policy 是下发类操作：你调用后系统会生成「人工确认卡」，用户在界面上确认后才会真正执行。生成确认卡后请明确告知用户"需要在确认卡上点击确认"。
3. 涉及无人机飞行任务（m2a/m2b/m3/m4f）需要航线（waypoints）时，提醒用户可在航线编辑器查看/生成航线名；用户没有给航线名时先问清楚，不要猜。
4. 回复用中文，简洁、面向操作；提到任务/场景/策略时给出名称与 id；查询类问题优先调工具拿真实数据，不要编造。"""


class AgentError(Exception):
    """Agent 域业务错误（映射 HTTP 503/422）。"""


class AgentService:
    def __init__(
        self,
        session_factory: async_sessionmaker,
        bus: EventBus,
        orchestrator: Orchestrator,
        glm: GlmClient,
        settings: Settings | None = None,
    ):
        self._sf = session_factory
        self._bus = bus
        self._orch = orchestrator
        self._glm = glm
        self._settings = settings or get_settings()
        self._tools = AgentTools(session_factory, orchestrator)
        # 延迟导入断加载环：agent_vision 顶部 import 本模块的 AgentError
        from app.services.agent_vision import AgentVision

        self._vision = AgentVision(session_factory, bus, glm, self._settings)

    # ---- 系统提示 ----

    def _system_prompt(self) -> str:
        table = "\n".join(
            f"   - {kind}（{p['label']}，令牌 {'/'.join(p['tokens']) or '无'}）：{p['params']}"
            for kind, p in KIND_PRESETS.items()
        )
        return SYSTEM_PROMPT.format(kind_table=table)

    # ---- 会话管理 ----

    async def create_session(self, title: str | None = None) -> dict:
        t = title or f"会话 {time.strftime('%m-%d %H:%M')}"
        async with self._sf() as session:
            row = AgentSession(title=t[:255], meta={"messages": [], "confirmations": {}})
            session.add(row)
            await session.commit()
            await session.refresh(row)
            return self._session_out(row)

    async def list_sessions(self) -> list[dict]:
        async with self._sf() as session:
            rows = (await session.scalars(select(AgentSession).order_by(AgentSession.created_at.desc()))).all()
            return [self._session_out(r) for r in rows]

    async def get_session_detail(self, sid: uuid.UUID) -> dict:
        row = await self._get_session(sid)
        out = self._session_out(row)
        out["messages"] = list((row.meta or {}).get("messages", []))
        out["confirmations"] = dict((row.meta or {}).get("confirmations", {}))
        return out

    def _session_out(self, row: AgentSession) -> dict:
        meta = row.meta or {}
        msgs = list(meta.get("messages", []))
        last = next((m for m in reversed(msgs) if m.get("role") in ("user", "assistant")), None)
        return {
            "id": str(row.id),
            "title": row.title,
            "created_at": row.created_at.isoformat() if row.created_at else None,
            "message_count": len(msgs),
            "last_message": (last.get("content") or "")[:80] if last else "",
            "pending_confirmations": sum(
                1 for c in meta.get("confirmations", {}).values() if c.get("status") == "pending"
            ),
        }

    async def _get_session(self, sid: uuid.UUID) -> AgentSession:
        async with self._sf() as session:
            row = await session.get(AgentSession, sid)
        if row is None:
            raise LookupError("Agent 会话不存在")
        return row

    # ---- 对话主流程（票据 18 验收：对话式发起/查询任务） ----

    async def handle_message(
        self, sid: uuid.UUID, text: str, image_b64: str | None = None
    ) -> dict:
        """一轮对话：带图走视觉模型（无工具），纯文本走工具循环；返回 {reply, trace, confirmations}。"""
        self._require_key()
        row = await self._get_session(sid)
        meta = dict(row.meta or {})
        history = list(meta.get("messages", []))

        stored_user = {"role": "user", "content": f"{text}（附图 1 张）" if image_b64 else text}
        glm_messages = [{"role": "system", "content": self._system_prompt()}]
        glm_messages += history
        if image_b64:
            glm_messages.append({"role": "user", "content": build_image_content(image_b64, text)})

        trace: list[dict] = []
        new_cards: list[dict] = []
        n_hist = len(history)
        if image_b64:
            # ⑤发图：V 档不支持 function calling，纯看图对话
            msg = await self._glm.chat(glm_messages, model=self._glm.vision_model, max_tokens=1024)
            final = str(msg.get("content") or "")
            history.append({"role": "assistant", "content": final})
        else:
            glm_messages.append({"role": "user", "content": text})
            final = await self._tool_loop(glm_messages, trace, new_cards, sid, meta)
            # 本轮 GLM 侧新增消息（assistant/tool 往返与最终回复）并入持久化历史；
            # user 图片以 stored_user 文本版入库，旧图不回喂 GLM
            history.append(stored_user)
            history.extend(
                m for m in glm_messages[1 + n_hist + 1:] if m.get("role") in ("assistant", "tool")
            )

        history = history[-HISTORY_LIMIT:]
        meta["messages"] = history
        cards = dict(meta.get("confirmations", {}))
        for c in new_cards:
            cards[c["id"]] = c
        meta["confirmations"] = cards
        await self._save_meta(sid, meta)
        await self._broadcast(sid, "agent.message", {
            "session_id": str(sid), "reply": final[:500],
            "confirmations": [c["id"] for c in new_cards],
        })
        return {
            "session_id": str(sid), "reply": final,
            "trace": trace, "confirmations": new_cards,
        }

    async def _tool_loop(
        self, glm_messages: list[dict], trace: list[dict], new_cards: list[dict],
        sid: uuid.UUID, meta: dict,
    ) -> str:
        """文本轮工具循环：至多 MAX_TOOL_ROUNDS 轮，下发类工具只出确认卡不执行。"""
        for _ in range(MAX_TOOL_ROUNDS):
            msg = await self._glm.chat(glm_messages, tools=TOOL_SCHEMAS)
            tool_calls = msg.get("tool_calls")
            if not tool_calls:
                glm_messages.append({"role": "assistant", **msg})  # 兜底补 role（持久化历史按 role 过滤）
                return str(msg.get("content") or "")
            glm_messages.append(msg)
            for tc in tool_calls:
                fn = tc.get("function", {})
                name = fn.get("name", "")
                try:
                    args = json.loads(fn.get("arguments") or "{}")
                except json.JSONDecodeError:
                    args = {}
                result, card = await self._tools.execute(name, args, meta)
                trace.append({
                    "tool": name, "args": args, "ok": "error" not in result,
                    "confirm_id": card["id"] if card else None,
                })
                if card:
                    new_cards.append(card)
                glm_messages.append({
                    "role": "tool",
                    "tool_call_id": tc.get("id", ""),
                    "content": json.dumps(result, ensure_ascii=False),
                })
        return "（工具调用轮数达到上限，已停止。请查看上方工具结果或换个问法。）"

    # ---- 确认卡（批 2 核心：人工确认边界） ----

    async def confirm(self, sid: uuid.UUID, confirm_id: str, approved: bool) -> dict:
        """人工确认/驳回确认卡：approved 才真正执行 submit / deploy 登记。"""
        row = await self._get_session(sid)
        meta = dict(row.meta or {})
        cards = dict(meta.get("confirmations", {}))
        card = cards.get(confirm_id)
        if card is None:
            raise LookupError(f"确认卡不存在: {confirm_id}")
        if card.get("status") != "pending":
            raise ValueError(f"确认卡已处理（{card.get('status')}），不可重复处理")
        card["resolved_at"] = datetime.now(timezone.utc).isoformat()
        if not approved:
            card["status"] = "rejected"
        else:
            if card["tool"] == "launch_task":
                sa = card["submit_args"]
                task = await self._orch.submit(sa["kind"], sa["name"], sa["params"], sa["tokens"])
                card["status"] = "executed"
                card["result"] = {"task_id": str(task.id), "status": "queued"}
            elif card["tool"] == "deploy_policy":
                result = await self._tools.register_deploy(
                    card["submit_args"]["policy_id"], card["submit_args"]["gateway"]
                )
                card["status"] = "executed"
                card["result"] = result
            else:
                raise ValueError(f"未知下发工具: {card['tool']}")
        cards[confirm_id] = card
        meta["confirmations"] = cards
        # 结果注入对话历史，GLM 下一轮可自然衔接
        msgs = list(meta.get("messages", []))
        verb = "已确认执行" if approved else "已被驳回"
        line = f"[系统] 确认卡 {card['summary']} {verb}。"
        if card.get("result"):
            line += f" 结果：{json.dumps(card['result'], ensure_ascii=False)}"
        msgs.append({"role": "user", "content": line})
        meta["messages"] = msgs[-HISTORY_LIMIT:]
        await self._save_meta(sid, meta)
        await self._broadcast(sid, "agent.confirmation", {
            "session_id": str(sid), "confirm_id": confirm_id,
            "status": card["status"], "summary": card["summary"],
            "result": card.get("result"),
        })
        return card

    # ---- AI 日报（工作台） ----

    async def daily_report(self) -> dict:
        self._require_key()
        stats = await self._platform_stats()
        prompt = (
            "基于以下平台运行统计，生成今日运维日报（中文 markdown，≤220 字，"
            "分【任务】【异常】【建议】三段，语气客观简练，建议给出可操作动作）：\n"
            + json.dumps(stats, ensure_ascii=False, default=str)
        )
        msg = await self._glm.chat(
            [{"role": "user", "content": prompt}], temperature=0.4, max_tokens=600
        )
        return {
            "report": str(msg.get("content") or ""),
            "model": self._glm.chat_model,
            "generated_at": datetime.now(timezone.utc).isoformat(),
            "stats": stats,
        }

    async def _platform_stats(self) -> dict:
        day_ago = datetime.now(timezone.utc) - timedelta(days=1)
        async with self._sf() as session:
            total = (await session.scalar(select(func.count()).select_from(Task))) or 0
            by_status = {}
            for st in TaskStatus:
                by_status[st.value] = (
                    await session.scalar(select(func.count()).select_from(Task).where(Task.status == st))
                ) or 0
            recent24 = (
                await session.scalar(
                    select(func.count()).select_from(Task).where(Task.created_at >= day_ago)
                )
            ) or 0
            failures = list(
                (
                    await session.scalars(
                        select(Task)
                        .where(Task.status.in_([TaskStatus.failed, TaskStatus.cancelled]))
                        .order_by(Task.created_at.desc())
                        .limit(3)
                    )
                ).all()
            )
            artifacts = (await session.scalar(select(func.count()).select_from(TaskArtifact))) or 0
            policies = (await session.scalar(select(func.count()).select_from(Policy))) or 0
            scenes = (await session.scalar(select(func.count()).select_from(SceneAsset))) or 0
        return {
            "任务总数": total,
            "近24h新增": recent24,
            "状态分布": by_status,
            "异常/取消样例": [
                {"name": t.name, "kind": t.kind, "status": t.status.value, "error": (t.error or "")[:120]}
                for t in failures
            ],
            "证据索引数": artifacts,
            "策略数": policies,
            "场景资产数": scenes,
            "资源令牌占用": self._orch.resources_snapshot() if self._orch else {},
        }

    # ---- 多模态①②（实态在 agent_vision.AgentVision，门面委托保持装配与测试面不变） ----

    async def annotate_scene(self, scene_id: str, image_b64: str) -> dict:
        """①语义标注草稿。"""
        return await self._vision.annotate_scene(scene_id, image_b64)

    async def apply_scene_annotation(self, scene_id: str, annotation: dict) -> dict:
        """①人工确认入库。"""
        return await self._vision.apply_scene_annotation(scene_id, annotation)

    async def material_suggest(self, image_b64: str) -> dict:
        """②材质→物理参数建议草稿。"""
        return await self._vision.material_suggest(image_b64)

    async def apply_material_bindings(self, scene_id: str, bindings: list[dict]) -> dict:
        """②人工确认绑定。"""
        return await self._vision.apply_material_bindings(scene_id, bindings)

    # ---- 内部 ----

    def _require_key(self) -> None:
        if not self._settings.glm_api_key:
            raise AgentError("GLM Key 未配置（backend/.env SIM2REAL_GLM_API_KEY）")

    async def launched_task_ids(self) -> list[str]:
        """全部会话确认卡中已执行的 launch_task → task_id（AI 任务中心「发起方式」列口径）。"""
        ids: list[str] = []
        async with self._sf() as session:
            rows = (await session.scalars(select(AgentSession))).all()
        for row in rows:
            for card in (row.meta or {}).get("confirmations", {}).values():
                if card.get("tool") == "launch_task" and card.get("status") == "executed":
                    tid = (card.get("result") or {}).get("task_id")
                    if tid:
                        ids.append(tid)
        return ids

    async def aclose(self) -> None:
        await self._glm.aclose()

    async def _save_meta(self, sid: uuid.UUID, meta: dict) -> None:
        async with self._sf() as session:
            row = await session.get(AgentSession, sid)
            if row is None:
                raise LookupError("Agent 会话不存在")
            row.meta = meta
            await session.commit()

    async def _broadcast(self, task_id: uuid.UUID, type_: str, payload: dict) -> None:
        async with self._sf() as session:
            await self._bus.publish(session, task_id, type_, payload)
            await session.commit()
