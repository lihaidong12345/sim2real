"""行业中心：行业模板包本地 JSON（app/data/industry/）。

故障模式库直接关联平台任务类型（task_kind + params）——「关联训练用例」为真接线，
前端可从故障模式一键发起真实链路任务；规程文档等知识库内容按规范标注示意。
"""
import json
from pathlib import Path

DATA_DIR = Path(__file__).resolve().parent.parent / "data" / "industry"


def list_packs() -> list[dict]:
    out = []
    for p in sorted(DATA_DIR.glob("*.json")):
        try:
            pack = json.loads(p.read_text(encoding="utf-8"))
        except ValueError:
            continue
        out.append(
            {
                "id": p.stem,
                "name": pack.get("name", p.stem),
                "current": pack.get("current", False),
                "summary": pack.get("summary", {}),
            }
        )
    return out


def load_pack(pack_id: str) -> dict:
    p = DATA_DIR / f"{Path(pack_id).stem}.json"
    if not p.is_file():
        raise LookupError(f"行业包不存在: {pack_id}")
    return json.loads(p.read_text(encoding="utf-8"))
