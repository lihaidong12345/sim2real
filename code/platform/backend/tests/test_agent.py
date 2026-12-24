"""M4′ Agent GLM：六工具 + 确认卡 + 会话 + 多模态（GLM 调用全部 Fake，不打真 API）。"""
import json
import uuid
from types import SimpleNamespace

import pytest
from sqlalchemy import text

from app.models import AgentSession, Policy, SceneAsset, Task
from app.services.agent import TOOL_SCHEMAS, AgentService


class FakeGlm:
    """可编程假 GLM：script 依次弹出回复；默认回固定文本。"""

    def __init__(self, script=None):
        self.script = list(script or [])
        self.chat_model = "fake-chat"
        self.vision_model = "fake-vision"
        self.calls: list[dict] = []

    async def chat(self, messages, tools=None, model=None, **kw):
        self.calls.append({"messages": messages, "tools": tools, "model": model})
        if self.script:
            return self.script.pop(0)
        return {"role": "assistant", "content": "好的。"}

    async def aclose(self):
        pass


def tool_call_msg(name: str, args: dict, call_id: str = "call_1") -> dict:
    return {
        "role": "assistant",
        "content": None,
        "tool_calls": [
            {
                "id": call_id,
                "type": "function",
                "function": {"name": name, "arguments": json.dumps(args, ensure_ascii=False)},
            }
        ],
    }


@pytest.fixture
async def agent(stack, monkeypatch):
    # 清 agent 域表（conftest.stack 只清任务域）
    async with stack.sf() as session:
        await session.execute(text("TRUNCATE agent_sessions, scene_assets, policies, devices RESTART IDENTITY CASCADE"))
        await session.commit()
    # 测试注入 fake 任务类型（真表只含六条链路；fake runner 由 stack 注册）
    # 项6/S3:KIND_PRESETS 住 agent_tools(工具校验读它);agent._system_prompt 的提示表
    # 不受此 patch 影响——patch 意图是工具接受 fake,提示少一行无碍。
    import app.services.agent_tools as tools_mod

    monkeypatch.setattr(
        tools_mod,
        "KIND_PRESETS",
        {**tools_mod.KIND_PRESETS, "fake": {"label": "假任务（测试）", "tokens": [], "params": "无"}},
    )
    glm = FakeGlm()
    svc = AgentService(stack.sf, stack.bus, stack.orch, glm)
    yield SimpleNamespace(svc=svc, glm=glm, stack=stack)


async def test_six_tools_registered():
    names = {t["function"]["name"] for t in TOOL_SCHEMAS}
    assert names == {"launch_task", "get_task", "list_scenes", "list_policies", "get_evidence", "deploy_policy"}


async def test_session_create_list_detail(agent):
    created = await agent.svc.create_session("测试会话")
    assert created["title"] == "测试会话"
    rows = await agent.svc.list_sessions()
    assert len(rows) == 1 and rows[0]["id"] == created["id"]
    detail = await agent.svc.get_session_detail(uuid.UUID(created["id"]))
    assert detail["messages"] == []


async def test_plain_reply_no_tool(agent):
    s = await agent.svc.create_session()
    turn = await agent.svc.handle_message(uuid.UUID(s["id"]), "你好")
    assert turn["reply"] == "好的。"
    detail = await agent.svc.get_session_detail(uuid.UUID(s["id"]))
    assert [m["role"] for m in detail["messages"]] == ["user", "assistant"]


async def test_launch_task_generates_confirmation_not_execute(agent):
    """下发类工具：只出确认卡，不直接建任务（人工确认边界）。"""
    s = await agent.svc.create_session()
    sid = uuid.UUID(s["id"])
    agent.glm.script = [
        tool_call_msg("launch_task", {"kind": "fake", "name": "AI 冒烟", "params": {}}, "call_a"),
        {"content": "已生成确认卡，请确认。"},
    ]
    turn = await agent.svc.handle_message(sid, "帮我发起一个 fake 任务")
    assert len(turn["confirmations"]) == 1
    card = turn["confirmations"][0]
    assert card["status"] == "pending" and card["tool"] == "launch_task"
    assert turn["trace"][0]["tool"] == "launch_task"
    # 任务表无新行
    async with agent.stack.sf() as session:
        tasks = list((await session.scalars(__import__("sqlalchemy").select(Task))).all())
    assert tasks == []


async def test_confirm_launch_task_executes(agent):
    s = await agent.svc.create_session()
    sid = uuid.UUID(s["id"])
    agent.glm.script = [tool_call_msg("launch_task", {"kind": "fake", "name": "AI 冒烟", "params": {}})]
    turn = await agent.svc.handle_message(sid, "发起 fake 任务")
    card = turn["confirmations"][0]
    result = await agent.svc.confirm(sid, card["id"], approved=True)
    assert result["status"] == "executed"
    assert result["result"]["status"] == "queued"
    from sqlalchemy import select

    async with agent.stack.sf() as session:
        tasks = list((await session.scalars(select(Task))).all())
    assert len(tasks) == 1 and tasks[0].name == "AI 冒烟"
    # 重复处理同一张卡 → 拒绝
    with pytest.raises(ValueError):
        await agent.svc.confirm(sid, card["id"], approved=True)


async def test_reject_confirmation(agent):
    s = await agent.svc.create_session()
    sid = uuid.UUID(s["id"])
    agent.glm.script = [tool_call_msg("launch_task", {"kind": "fake", "name": "不该跑", "params": {}})]
    turn = await agent.svc.handle_message(sid, "发起任务")
    card = turn["confirmations"][0]
    result = await agent.svc.confirm(sid, card["id"], approved=False)
    assert result["status"] == "rejected"
    from sqlalchemy import select

    async with agent.stack.sf() as session:
        tasks = list((await session.scalars(select(Task))).all())
    assert tasks == []


async def test_deploy_policy_confirmation_flow(agent):
    from app.models import Policy

    async with agent.stack.sf() as session:
        p = Policy(name="m4_ppo_v1", algorithm="PPO", device_kind="quadruped")
        session.add(p)
        await session.commit()
        pid = str(p.id)
    s = await agent.svc.create_session()
    sid = uuid.UUID(s["id"])
    agent.glm.script = [tool_call_msg("deploy_policy", {"policy_id": pid, "gateway": "mock-8420"}, "call_d")]
    turn = await agent.svc.handle_message(sid, "把策略下发到网关")
    card = turn["confirmations"][0]
    assert card["tool"] == "deploy_policy"
    await agent.svc.confirm(sid, card["id"], approved=True)
    async with agent.stack.sf() as session:
        policy = await session.get(Policy, p.id)
    assert len(policy.meta["deploys"]) == 1 and policy.meta["deploys"][0]["gateway"] == "mock-8420"


async def test_get_task_tool(agent):
    from app.services.orchestrator import Orchestrator

    task = await agent.stack.orch.submit("fake", "查询目标", {}, [])
    agent.glm.script = [tool_call_msg("get_task", {"task_id": str(task.id)}, "call_g"), {"content": "任务在跑。"}]
    s = await agent.svc.create_session()
    turn = await agent.svc.handle_message(uuid.UUID(s["id"]), "任务状态如何")
    assert turn["reply"] == "任务在跑。"
    tool_msg = [m for m in agent.glm.calls[1]["messages"] if m.get("role") == "tool"]
    payload = json.loads(tool_msg[0]["content"])
    assert payload["tasks"][0]["id"] == str(task.id)


async def test_daily_report(agent):
    s = await agent.svc.create_session()
    agent.glm.script = [{"content": "【任务】一切正常。"}]
    report = await agent.svc.daily_report()
    assert "【任务】" in report["report"]
    assert report["stats"]["任务总数"] >= 0


async def test_scene_annotation_and_apply(agent):
    async with agent.stack.sf() as session:
        sc = SceneAsset(name="replica_office0", source="reconstructed", status="ready")
        session.add(sc)
        await session.commit()
        scid = str(sc.id)
    agent.glm.script = [
        {"content": json.dumps({"scene_type": "办公室", "summary": "室内走廊", "elements": [], "materials": ["混凝土"]}, ensure_ascii=False)}
    ]
    draft = await agent.svc.annotate_scene(scid, "aGVsbG8=" * 8)
    assert draft["status"] == "draft" and draft["annotation"]["scene_type"] == "办公室"
    applied = await agent.svc.apply_scene_annotation(scid, draft["annotation"])
    assert applied["applied"]
    async with agent.stack.sf() as session:
        row = await session.get(SceneAsset, sc.id)
    assert row.meta["ai_annotation"]["annotation"]["scene_type"] == "办公室"


async def test_material_suggest_matches_local_table(agent):
    agent.glm.script = [
        {"content": json.dumps({"materials": [{"name": "混凝土墙面", "where": "左侧墙体"}]}, ensure_ascii=False)}
    ]
    out = await agent.svc.material_suggest("aGVsbG8=" * 8)
    sug = out["suggestions"][0]
    assert sug["matched"] == "concrete" and sug["physics"]["friction"] == 0.7


async def test_scene_sync_preserves_ai_annotation(stack):
    """M4′ 实飞实锤回归：场景同步 upsert 不得抹掉人工入库的 ai_annotation。"""
    from app.models import SceneAsset
    from app.services.scene_registry import sync_scene_assets

    async with stack.sf() as session:
        row = SceneAsset(
            name="电力走廊（程序化）",
            source="procedural",
            status="ready",
            meta={"renderer": "corridor", "ai_annotation": {"annotation": {"scene_type": "输电走廊"}}},
        )
        session.add(row)
        await session.commit()
    async with stack.sf() as session:
        rows = await sync_scene_assets(session)
    target = next(r for r in rows if r.name == "电力走廊（程序化）")
    assert target.meta["renderer"] == "corridor"  # 扫描基座字段正常刷新
    assert target.meta["ai_annotation"]["annotation"]["scene_type"] == "输电走廊"  # 人工字段保留
