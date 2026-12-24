"""多模态视觉诊断服务（票据 26 / P1⑥）：③场景质检 ④训练过程诊断 ⑥图表解读。

统一「视觉+数据双通道」口径（切票拍板③）：glm-4v-flash 看图（V 档不支持 tools，
纯视觉单轮）+ 平台算好的结构化数据同传 prompt——免费档读图小字不稳，数值以数据
通道为准。定位「AI 辅助建议」：解读就地展示、不生成下发类确认卡；唯③写回场景
资产（meta.quality_report）走人工确认，与①SEMANTIC 入库同构（PRESERVED_META_KEYS）。
"""
import json
import uuid
from datetime import datetime, timezone

from sqlalchemy.ext.asyncio import async_sessionmaker

from app.models import SceneAsset, Task
from app.services.agent import AgentError
from app.services.agent_vision import _parse_json_loose  # 项6/S3:解析件正典在 agent_vision
from app.services.glm_client import GlmClient, build_image_content

SCENE_QUALITY_PROMPT = (
    "你是仿真场景质检专家。以下是场景资产的几何指标（平台从重建/导入产物实算）"
    "与该场景的 3D 预览截图。请综合数值与图像给出质检解读，只输出一个 JSON 对象（中文）：\n"
    '{"overall": "pass|warn|fail 之一", "score_1to10": 整数, '
    '"findings": [{"metric": "指标名", "value": "值", "comment": "一句话解读"}], '
    '"risks": ["飞行/训练风险提示"], "suggestions": ["可操作建议"]}\n'
    "findings 需覆盖 mesh 规模/减面率/碰撞分解/包围盒尺度（数据缺失的指标跳过并说明）；"
    "risks 重点关注碰撞漏检、出生点安全、穿模风险。\n几何指标数据：\n{metrics}"
)

TRAINING_PROMPT = (
    "你是无人机/机器人仿真训练与飞行过程诊断专家。以下是仿真监控 3D 双视图截图"
    "（左俯视右第一人称）与任务实时上下文（HUD 遥测 + 任务状态）。请判断当前过程"
    "是否正常、有无异常征兆，只输出一个 JSON 对象（中文）：\n"
    '{"situation": "一句话现状", "assessment": "normal|suspect|abnormal 之一", '
    '"anomalies": ["异常或风险征兆，无则空数组"], "advice": ["可操作建议"]}\n'
    "注意：相位长时间停滞、速度/高度异常、轨迹贴地或穿入障碍都属可疑征兆。\n上下文数据：\n{context}"
)

CHART_PROMPT = (
    "你是数据图表解读专家。以下是平台页面图表区域的截图，以及生成该图表的结构化数据"
    "（数值以结构化数据为准，截图小字可能不清晰）。请解读图表反映的现状与结论，"
    "只输出一个 JSON 对象（中文）：\n"
    '{"headline": "一句话总结", "key_findings": ["数据要点"], '
    '"anomalies": ["异常或需关注的项，无则空数组"], "conclusion": "结论与建议"}\n'
    "图表标题：{title}\n图表数据：\n{data}"
)


def compute_scene_metrics(meta: dict) -> dict:
    """③几何指标算数：scene_assets.meta（scene_import 基座字段，票据 21/24 数据链）→ 质检指标。"""
    out: dict = {}
    for key, label in (
        ("mesh_faces", "网格面数"),
        ("mesh_vertices", "网格顶点数"),
        ("collision_chunks", "碰撞凸包数"),
        ("category", "品类"),
    ):
        if meta.get(key) is not None:
            out[label] = meta[key]
    size = meta.get("glb_bytes") or meta.get("mesh_bytes")
    if size:
        out["资产大小MB"] = round(size / 2**20, 1)
    orig, faces = meta.get("mesh_faces_original"), meta.get("mesh_faces")
    if orig and faces and orig > faces:
        out["减面率"] = f"{(1 - faces / orig) * 100:.0f}%（{orig} → {faces}）"
    bbox = meta.get("bbox_local_m") or {}
    dims = bbox.get("dims")
    if dims and len(dims) == 3:
        out["包围盒尺寸m"] = [round(d, 1) for d in dims]
        chunks = meta.get("collision_chunks")
        footprint = dims[0] * dims[1]
        if chunks and footprint > 0:
            out["碰撞密度块每百m2"] = round(chunks / footprint * 100, 2)
    cf = meta.get("collision_filter")
    if isinstance(cf, dict) and cf.get("kept") is not None:
        out["碰撞过滤"] = {
            "保留": cf.get("kept"),
            "剔除": cf.get("dropped"),
            "剔除体积m3": cf.get("dropped_volume_m3"),
        }
    return out


class VisualDiagnosisService:
    def __init__(self, session_factory: async_sessionmaker, glm: GlmClient):
        self._sf = session_factory
        self._glm = glm

    # ---- ③ 场景质检视觉诊断（几何指标 + GLM 解读混合；入库走人工确认） ----

    async def scene_quality(self, scene_id: str, image_b64: str) -> dict:
        self._require_key()
        async with self._sf() as session:
            scene = await session.get(SceneAsset, uuid.UUID(scene_id))
        if scene is None:
            raise LookupError(f"场景资产不存在: {scene_id}")
        metrics = compute_scene_metrics(scene.meta or {})
        if not metrics:
            metrics = {"note": "该场景无几何指标产物（程序化/原始数据场景），仅凭截图解读"}
        prompt = SCENE_QUALITY_PROMPT.replace("{metrics}", json.dumps(metrics, ensure_ascii=False))
        report = await self._vision_json(prompt, image_b64, "场景质检")
        return {
            "scene_id": scene_id,
            "scene_name": scene.name,
            "metrics": metrics,
            "report": report,
            "model": self._glm.vision_model,
            "status": "draft",  # 人工确认后由 apply_scene_quality 落库
        }

    async def apply_scene_quality(self, scene_id: str, report: dict) -> dict:
        """③人工确认入库：写入 scene_assets.meta.quality_report（同步不抹，见 PRESERVED_META_KEYS）。"""
        async with self._sf() as session:
            scene = await session.get(SceneAsset, uuid.UUID(scene_id))
            if scene is None:
                raise LookupError(f"场景资产不存在: {scene_id}")
            meta = dict(scene.meta or {})
            meta["quality_report"] = {
                "report": report,
                "model": self._glm.vision_model,
                "applied_at": datetime.now(timezone.utc).isoformat(),
                "source": "agent-glm-quality",
            }
            scene.meta = meta
            await session.commit()
            name = scene.name
        return {"scene_id": scene_id, "scene": name, "applied": True}

    # ---- ④ 训练过程视觉诊断（监控 3D 截图 + HUD 上下文） ----

    async def training_diagnosis(self, task_id: str | None, image_b64: str, hud: dict) -> dict:
        self._require_key()
        context: dict = {"hud": hud}
        task_row = None
        if task_id:
            async with self._sf() as session:
                task_row = await session.get(Task, uuid.UUID(task_id))
            if task_row is None:
                raise LookupError(f"任务不存在: {task_id}")
            context["task"] = {
                "kind": task_row.kind,
                "name": task_row.name,
                "status": task_row.status.value if hasattr(task_row.status, "value") else str(task_row.status),
                "progress": task_row.progress,
                "error": (task_row.error or "")[:160],
            }
        prompt = TRAINING_PROMPT.replace("{context}", json.dumps(context, ensure_ascii=False, default=str))
        interpretation = await self._vision_json(prompt, image_b64, "训练过程诊断")
        return {"task_id": task_id, "interpretation": interpretation, "model": self._glm.vision_model}

    # ---- ⑥ 图表视觉解读（截图 + 结构化数据同传） ----

    async def chart_interpret(self, title: str, data, image_b64: str) -> dict:
        self._require_key()
        prompt = (
            CHART_PROMPT.replace("{title}", title)
            .replace("{data}", json.dumps(data, ensure_ascii=False, default=str)[:4000])
        )
        interpretation = await self._vision_json(prompt, image_b64, "图表解读")
        return {"title": title, "interpretation": interpretation, "model": self._glm.vision_model}

    # ---- 内部 ----

    async def _vision_json(self, prompt: str, image_b64: str, label: str) -> dict:
        msg = await self._glm.chat(
            [{"role": "user", "content": build_image_content(image_b64, prompt)}],
            model=self._glm.vision_model,
            temperature=0.2,
            max_tokens=1024,  # glm-4v-flash 上限 1024
        )
        try:
            return _parse_json_loose(str(msg.get("content") or ""))
        except (ValueError, json.JSONDecodeError) as exc:
            raise AgentError(f"{label}输出解析失败：{exc}") from exc

    def _require_key(self) -> None:
        from app.core.config import get_settings

        if not get_settings().glm_api_key:
            raise AgentError("GLM Key 未配置（backend/.env SIM2REAL_GLM_API_KEY）")
