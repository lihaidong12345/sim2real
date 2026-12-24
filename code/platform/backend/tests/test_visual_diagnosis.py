"""票据 26 / P1⑥：视觉诊断三函数 + ③入库 + 同步保留回归（GLM 全 Fake，不打真 API）。"""
import json
import uuid
from types import SimpleNamespace

import pytest
from sqlalchemy import text

from app.models import SceneAsset
from app.services.visual_diagnosis import VisualDiagnosisService, compute_scene_metrics


class FakeGlm:
    def __init__(self, script=None):
        self.script = list(script or [])
        self.chat_model = "fake-chat"
        self.vision_model = "fake-vision"
        self.calls: list[dict] = []

    async def chat(self, messages, tools=None, model=None, **kw):
        self.calls.append({"messages": messages, "model": model})
        if self.script:
            return self.script.pop(0)
        return {"role": "assistant", "content": "{}"}

    async def aclose(self):
        pass


@pytest.fixture
async def visual(stack):
    async with stack.sf() as session:
        await session.execute(
            text("TRUNCATE agent_sessions, scene_assets, policies, devices RESTART IDENTITY CASCADE")
        )
        await session.commit()
    glm = FakeGlm()
    svc = VisualDiagnosisService(stack.sf, glm)
    yield SimpleNamespace(svc=svc, glm=glm, stack=stack)


async def _add_scene(stack, **kwargs) -> str:
    async with stack.sf() as session:
        sc = SceneAsset(name=kwargs.pop("name", "replica_office_0"), source="reconstructed", status="ready", **kwargs)
        session.add(sc)
        await session.commit()
        return str(sc.id)


def _ok_content() -> str:
    return json.dumps(
        {
            "overall": "pass",
            "score_1to10": 8,
            "findings": [{"metric": "网格面数", "value": "150000", "comment": "减面后规模适中"}],
            "risks": [],
            "suggestions": ["碰撞凸包较密，巡检航线保持 0.5m 净空"],
        },
        ensure_ascii=False,
    )


def test_compute_scene_metrics_derives_fields():
    meta = {
        "mesh_faces": 150000,
        "mesh_faces_original": 2193298,
        "mesh_vertices": 75054,
        "collision_chunks": 21,
        "glb_bytes": 30 * 2**20,
        "category": "indoor",
        "bbox_local_m": {"dims": [10.0, 20.0, 3.0]},
        "collision_filter": {"kept": 15, "dropped": 26, "dropped_volume_m3": 66.9},
    }
    m = compute_scene_metrics(meta)
    assert m["减面率"].startswith("93%")
    assert m["包围盒尺寸m"] == [10.0, 20.0, 3.0]
    assert m["碰撞密度块每百m2"] == pytest.approx(21 / 200 * 100)
    assert m["碰撞过滤"]["保留"] == 15
    assert m["资产大小MB"] == 30.0
    # 无产物场景 → 空字典（服务侧降级为仅截图解读）
    assert compute_scene_metrics({"renderer": "corridor"}) == {}


async def test_scene_quality_draft_and_apply(visual):
    scid = await _add_scene(
        visual.stack,
        meta={"mesh_faces": 150000, "mesh_faces_original": 2193298, "collision_chunks": 21},
    )
    visual.glm.script = [{"content": f"```json\n{_ok_content()}\n```"}]
    draft = await visual.svc.scene_quality(scid, "aGVsbG8=" * 8)
    assert draft["status"] == "draft" and draft["model"] == "fake-vision"
    assert draft["report"]["overall"] == "pass"
    assert draft["metrics"]["碰撞凸包数"] == 21
    # 视觉调用：模型走 vision 档，content 为 image_url + text 双通道
    call = visual.glm.calls[0]
    assert call["model"] == "fake-vision"
    content = call["messages"][0]["content"]
    assert content[0]["type"] == "image_url" and "指标数据" in content[1]["text"]
    applied = await visual.svc.apply_scene_quality(scid, draft["report"])
    assert applied["applied"]
    from app.models import SceneAsset as SA

    async with visual.stack.sf() as session:
        row = await session.get(SA, uuid.UUID(scid))
    assert row.meta["quality_report"]["report"]["overall"] == "pass"
    assert row.meta["quality_report"]["source"] == "agent-glm-quality"


async def test_scene_quality_missing_scene(visual):
    with pytest.raises(LookupError):
        await visual.svc.scene_quality(str(uuid.uuid4()), "aGVsbG8=" * 8)


async def test_scene_sync_preserves_quality_report(stack):
    """票据 26 回归：场景同步 upsert 不得抹掉人工入库的 quality_report（PRESERVED_META_KEYS）。"""
    from app.services.scene_registry import sync_scene_assets

    async with stack.sf() as session:
        row = SceneAsset(
            name="电力走廊（程序化）",
            source="procedural",
            status="ready",
            meta={
                "renderer": "corridor",
                "quality_report": {"report": {"overall": "warn"}, "source": "agent-glm-quality"},
            },
        )
        session.add(row)
        await session.commit()
    async with stack.sf() as session:
        rows = await sync_scene_assets(session)
    target = next(r for r in rows if r.name == "电力走廊（程序化）")
    assert target.meta["renderer"] == "corridor"  # 基座字段正常刷新
    assert target.meta["quality_report"]["report"]["overall"] == "warn"  # 人工字段保留


async def test_training_diagnosis_with_task(visual):
    task = await visual.stack.orch.submit("fake", "诊断目标", {}, [])
    visual.glm.script = [
        {
            "content": json.dumps(
                {
                    "situation": "无人机沿走廊巡航，姿态平稳",
                    "assessment": "normal",
                    "anomalies": [],
                    "advice": ["维持当前航线"],
                },
                ensure_ascii=False,
            )
        }
    ]
    hud = {"phase": "fly", "speed": 2.4, "alt": 1.2, "t": 42.0, "hdg": 91, "fps": 120, "live": True}
    out = await visual.svc.training_diagnosis(str(task.id), "aGVsbG8=" * 8, hud)
    assert out["interpretation"]["assessment"] == "normal" and out["task_id"] == str(task.id)
    text_ = visual.glm.calls[0]["messages"][0]["content"][1]["text"]
    assert "诊断目标" in text_ and "fly" in text_  # 任务上下文与 HUD 双通道同传


async def test_training_diagnosis_without_task_and_missing_task(visual):
    visual.glm.script = [{"content": json.dumps({"situation": "演示巡航", "assessment": "normal", "anomalies": [], "advice": []}, ensure_ascii=False)}]
    out = await visual.svc.training_diagnosis(None, "aGVsbG8=" * 8, {"phase": "演示巡航"})
    assert out["task_id"] is None
    with pytest.raises(LookupError):
        await visual.svc.training_diagnosis(str(uuid.uuid4()), "aGVsbG8=" * 8, {})


async def test_chart_interpret(visual):
    visual.glm.script = [
        {
            "content": json.dumps(
                {
                    "headline": "训练后通过率显著高于随机基线",
                    "key_findings": ["整体 98% vs 0%"],
                    "anomalies": ["narrow 档 0%"],
                    "conclusion": "策略可下发，窄梁地形需专项训练",
                },
                ensure_ascii=False,
            )
        }
    ]
    data = {"tag": "eval-v1", "rows": [{"feature": "low_friction", "pass": 98, "fall": 0}]}
    out = await visual.svc.chart_interpret("效果对比 · m4_ppo_v1", data, "aGVsbG8=" * 8)
    assert out["interpretation"]["headline"].startswith("训练后")
    text_ = visual.glm.calls[0]["messages"][0]["content"][1]["text"]
    assert "效果对比 · m4_ppo_v1" in text_ and "low_friction" in text_


async def test_bad_json_raises_agent_error(visual):
    from app.services.agent import AgentError

    scid = await _add_scene(visual.stack)
    visual.glm.script = [{"content": "这不是 JSON"}]
    with pytest.raises(AgentError):
        await visual.svc.scene_quality(scid, "aGVsbG8=" * 8)
