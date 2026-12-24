"""Agent 视觉面：多模态①场景语义标注 / ②材质→物理参数建议（票据 26 GLM 视觉）。

项6/S3 自 agent.py 拆出：AgentService 保留同名门面方法（装配与测试面不变），
实态在本模块。GLM 输出经 _parse_json_loose 容错解析；①②均为「草稿→人工确认
落库」两段式（design-spec：AI 产物须标注来源）。
"""
import json
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path

from app.models import SceneAsset
from app.services.agent import AgentError  # 域错误正典在 agent.py(本模块经 AgentService 延迟导入,无加载环)
from app.services.glm_client import GlmClient, build_image_content

ANNOTATE_PROMPT = """你是电力/园区巡检场景标注专家。请分析这张仿真场景截图，输出严格 JSON（不要 markdown 围栏、不要多余文字），结构：
{
  "scene_type": "场景类型（如 变电站/园区/室内走廊/输电走廊）",
  "summary": "一句话场景概述",
  "elements": [{"label": "要素名", "count": 数量, "location": "方位描述", "inspection_hint": "巡检要点"}],
  "materials": ["画面中主要材质（中文）"],
  "inspection_suggestions": ["巡检建议 2-4 条"],
  "risks": ["风险提示 1-3 条"]
}"""

MATERIAL_PROMPT = """你是材质识别助手。识别图中物体表面材质，输出严格 JSON（不要围栏）：{"materials": [{"name": "中文材质名", "where": "位置描述"}]}。只列主要材质，最多 5 种。"""


def load_material_table() -> dict:
    """本地材质表（多模态②：材质 → 物理参数建议，标准手册量级值/示意口径）。"""
    raw = Path(__file__).with_name("materials.json").read_text(encoding="utf-8")
    return json.loads(raw)


def match_material(name_zh: str, table: dict) -> dict | None:
    """中文识别名 → 材质表条目（包含式匹配：如「混凝土墙面」命中 concrete）。"""
    for key, entry in table.items():
        if key.startswith("_"):
            continue
        if entry["name_zh"] in name_zh or name_zh in entry["name_zh"]:
            return {"key": key, "name_zh": entry["name_zh"], "physics": entry["physics"]}
    return None


def _parse_json_loose(text: str) -> dict:
    """容错提取 GLM 输出中的 JSON 对象（剥 ```json 围栏 / 前后杂文本）。"""
    text = text.strip()
    text = re.sub(r"^```(?:json)?\s*", "", text)
    text = re.sub(r"\s*```$", "", text)
    start, end = text.find("{"), text.rfind("}")
    if start < 0 or end <= start:
        raise ValueError(f"GLM 输出中未找到 JSON：{text[:120]}")
    return json.loads(text[start : end + 1])


class AgentVision:
    """多模态视觉面：标注/材质建议草稿生成 + 人工确认后落库。"""

    def __init__(self, session_factory, bus, glm: GlmClient, settings):
        self._sf = session_factory
        self._bus = bus
        self._glm = glm
        self._settings = settings

    async def annotate_scene(self, scene_id: str, image_b64: str) -> dict:
        """①语义标注：GLM 视觉结构化输出 → 草稿（人工确认后才入库 apply_scene_annotation）。"""
        self._require_key()
        async with self._sf() as session:
            scene = await session.get(SceneAsset, uuid.UUID(scene_id))
        if scene is None:
            raise LookupError(f"场景资产不存在: {scene_id}")
        msg = await self._glm.chat(
            [{"role": "user", "content": build_image_content(image_b64, ANNOTATE_PROMPT)}],
            model=self._glm.vision_model,
            temperature=0.2,
            max_tokens=1024,  # glm-4v-flash 上限 1024
        )
        try:
            annotation = _parse_json_loose(str(msg.get("content") or ""))
        except (ValueError, json.JSONDecodeError) as exc:
            raise AgentError(f"语义标注输出解析失败：{exc}") from exc
        return {
            "scene_id": scene_id, "scene_name": scene.name,
            "annotation": annotation, "model": self._glm.vision_model,
            "status": "draft",  # 人工确认后由 apply_scene_annotation 落库
        }

    async def apply_scene_annotation(self, scene_id: str, annotation: dict) -> dict:
        """①人工确认入库：写入 scene_assets.meta.ai_annotation（监控页 SEMANTIC 覆层数据源）。"""
        async with self._sf() as session:
            scene = await session.get(SceneAsset, uuid.UUID(scene_id))
            if scene is None:
                raise LookupError(f"场景资产不存在: {scene_id}")
            meta = dict(scene.meta or {})
            meta["ai_annotation"] = {
                "annotation": annotation,
                "model": self._glm.vision_model,
                "applied_at": datetime.now(timezone.utc).isoformat(),
                "source": "agent-glm-annotated",  # 演示/示意数据须标注（design-spec 规范）——这是真实 GLM 产物，标注来源即可
            }
            scene.meta = meta
            await session.commit()
            name = scene.name
        await self._broadcast(uuid.UUID(scene_id), "agent.annotation.applied", {"scene_id": scene_id, "scene": name})
        return {"scene_id": scene_id, "scene": name, "applied": True}

    async def material_suggest(self, image_b64: str) -> dict:
        """②材质→物理参数建议：GLM 识别材质 → 查本地材质表 → 建议参数（人工确认绑定）。"""
        self._require_key()
        msg = await self._glm.chat(
            [{"role": "user", "content": build_image_content(image_b64, MATERIAL_PROMPT)}],
            model=self._glm.vision_model,
            temperature=0.2,
            max_tokens=512,
        )
        try:
            data = _parse_json_loose(str(msg.get("content") or ""))
        except (ValueError, json.JSONDecodeError) as exc:
            raise AgentError(f"材质识别输出解析失败：{exc}") from exc
        table = load_material_table()
        suggestions = []
        for m in data.get("materials", [])[:5]:
            hit = match_material(str(m.get("name", "")), table)
            suggestions.append({
                "identified": m.get("name"),
                "where": m.get("where", ""),
                "matched": hit["key"] if hit else None,
                "physics": hit["physics"] if hit else None,
                "note": "已匹配本地材质表" if hit else "本地材质表未收录，仅记录识别结果",
            })
        return {"suggestions": suggestions, "model": self._glm.vision_model, "status": "draft"}

    async def apply_material_bindings(self, scene_id: str, bindings: list[dict]) -> dict:
        """②人工确认绑定：写入 scene_assets.meta.material_bindings。"""
        async with self._sf() as session:
            scene = await session.get(SceneAsset, uuid.UUID(scene_id))
            if scene is None:
                raise LookupError(f"场景资产不存在: {scene_id}")
            meta = dict(scene.meta or {})
            meta["material_bindings"] = {
                "bindings": bindings,
                "applied_at": datetime.now(timezone.utc).isoformat(),
            }
            scene.meta = meta
            await session.commit()
            name = scene.name
        return {"scene_id": scene_id, "scene": name, "bindings": bindings, "applied": True}

    def _require_key(self) -> None:
        if not self._settings.glm_api_key:
            raise AgentError("GLM Key 未配置（backend/.env SIM2REAL_GLM_API_KEY）")

    async def _broadcast(self, task_id: uuid.UUID, type_: str, payload: dict) -> None:
        async with self._sf() as session:
            await self._bus.publish(session, task_id, type_, payload)
            await session.commit()
