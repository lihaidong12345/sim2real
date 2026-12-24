"""REST：M4 狗训练曲线聚合 + 网关任务回放数据（票88 刀1/刀3/刀4）。

数据源 = 纯文件系统扫描（只读，不改训练/网关产物）：
- 训练 runs：code/m4/runs/*（default profile，v1 闭环）与
  code/platform/backend/app/runners/assets/m4_platform/runs/*（velocity profile）；
  每个目录读 progress.csv（列自适应：旧 5 列 / 票88 起 7 列含 ep_rew_mean/loss）+ train_meta.json。
- 回放 rollout：code/m4/rollouts/<run>/<ckpt>/（collect_ckpts.py 按 ckpt 采集落盘，票88 刀3）与
  code/m4/gateway_runs/<task_id>/（网关任务结束自动落盘，票88 刀2）；
  目录契约 = log.csv + meta.json（columns 在 meta 里声明）。

票 112.2.1 实验管理：run_notes.json 边车（命名/标签/备注，独立于训练产物的新文件，不改
既有产物）+ 超参表（train_meta.json 已有字段透出）+ ?q= 检索（name/label/tags/robot/profile）。
"""
import csv
import json
from datetime import datetime, timezone
from pathlib import Path

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

from app.core.config import get_settings

router = APIRouter(prefix="/api/m4", tags=["m4-stats"])

# 数值列（进度曲线画图直接消费；缺列/空串 → null）
_CURVE_COLS = ["success_rate", "fall_rate", "mean_progress", "ep_rew_mean", "loss"]

# 票 112.2.1：notes 边车（run 目录内新文件；目录名不动 = G-05 口径，命名走 label 字段）
NOTES_FILE = "run_notes.json"
_LABEL_MAX = 64
_TAG_MAX_LEN = 24
_TAG_MAX_N = 8
_NOTE_MAX = 2000


class RunNotesIn(BaseModel):
    """票 112.2.1：run 命名/标签/备注写入体（全字段可选 = 局部更新）。
    长度校验统一在 _merge_notes（422 + 明确中文报错），Field 只管类型。"""

    label: str | None = None
    tags: list[str] | None = None
    note: str | None = None


def _notes_defaults() -> dict:
    return {"label": None, "tags": [], "note": None, "updated_at": None}


def _read_notes(run_dir: Path) -> dict:
    """run_notes.json → {label, tags, note, updated_at}；缺文件/坏 JSON → 默认（不抛）。"""
    out = _notes_defaults()
    f = run_dir / NOTES_FILE
    if not f.is_file():
        return out
    try:
        raw = json.loads(f.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return out
    if isinstance(raw, dict):
        out["label"] = raw.get("label")
        out["tags"] = [str(t) for t in raw.get("tags", []) if isinstance(t, (str, int, float))][:_TAG_MAX_N]
        out["note"] = raw.get("note")
        out["updated_at"] = raw.get("updated_at")
    return out


def _write_notes(run_dir: Path, notes: dict) -> None:
    """写边车（updated_at 统一 UTC ISO；字段序固定便于 diff）。"""
    payload = {"label": notes["label"], "tags": notes["tags"], "note": notes["note"],
               "updated_at": notes["updated_at"]}
    (run_dir / NOTES_FILE).write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def _merge_notes(current: dict, patch: RunNotesIn) -> dict:
    """局部更新 + 校验（label 截断不静默：越界即 422）。返回合并后的 notes dict。"""
    label = current["label"] if patch.label is None else patch.label.strip()
    if label == "":
        label = None
    if label is not None and len(label) > _LABEL_MAX:
        raise HTTPException(status_code=422, detail=f"label 超长（≤{_LABEL_MAX} 字符）")
    tags = current["tags"] if patch.tags is None else patch.tags
    if len(tags) > _TAG_MAX_N:
        raise HTTPException(status_code=422, detail=f"标签最多 {_TAG_MAX_N} 个")
    clean: list[str] = []
    for t in tags:
        s = str(t).strip()
        if not s:
            continue
        if len(s) > _TAG_MAX_LEN:
            raise HTTPException(status_code=422, detail=f"标签 {s!r} 超长（≤{_TAG_MAX_LEN} 字符）")
        if s not in clean:
            clean.append(s)
    note = current["note"] if patch.note is None else patch.note.strip() or None
    if note is not None and len(note) > _NOTE_MAX:
        raise HTTPException(status_code=422, detail=f"note 超长（≤{_NOTE_MAX} 字符）")
    return {"label": label, "tags": clean, "note": note,
            "updated_at": datetime.now(timezone.utc).isoformat(timespec="seconds")}


def _find_run(name: str) -> tuple[str, str, Path] | None:
    for source, profile, base in _runs_roots():
        d = base / name
        if d.is_dir():
            return source, profile, d
    return None


def _runs_roots() -> list[tuple[str, str, Path]]:
    """(source, profile, 目录根)。platform 根在 backend 包 assets 下，按仓库布局定位。"""
    root = Path(get_settings().project_root_win)
    return [
        ("v1", "default", root / "code" / "m4" / "runs"),
        ("platform", "velocity",
         root / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform" / "runs"),
        ("platform", "yolo", root / "code" / "yolo" / "runs"),  # 票90 刀2:缺陷分割微调曲线
    ]


def _read_progress(csv_path: Path) -> tuple[list[str], list[list[float | None]]]:
    """progress.csv → (列名, 数值行)。空串/非数值 → None（旧 CSV 无 ep_rew/loss 列同此）。"""
    try:
        text = csv_path.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return [], []
    lines = [ln for ln in text.splitlines() if ln.strip()]
    if len(lines) < 2:
        return [], []
    cols = next(csv.reader([lines[0]]))
    rows: list[list[float | None]] = []
    for ln in lines[1:]:
        cells = next(csv.reader([ln]))
        rec: list[float | None] = []
        for c in cells:
            try:
                rec.append(float(c))
            except ValueError:
                rec.append(None)
        rows.append(rec)
    return cols, rows


def _run_summary(source: str, profile: str, run_dir: Path) -> dict | None:
    csv_path = run_dir / "progress.csv"
    if not csv_path.is_file():
        return None
    cols, rows = _read_progress(csv_path)
    meta: dict = {}
    meta_path = run_dir / "train_meta.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            meta = {}
    robot = str(meta.get("robot") or ("go2" if "go2" in run_dir.name else "b2"))
    last: dict | None = None
    if rows and cols:
        rec = dict(zip(cols, rows[-1]))
        last = {c: rec.get(c) for c in (["t_s", "episodes"] + _CURVE_COLS)}
    # 票 112.2.1：超参表透出（票 111 起全量落 train_meta.json；缺字段 = 旧 run → null 容忍）
    hyper = {k: meta.get(k) for k in ("seed", "learning_rate", "feature_probs", "reward", "dr")}
    notes = _read_notes(run_dir)
    return {
        "name": run_dir.name,
        "source": source,
        "profile": profile,
        "robot": robot,
        "steps": meta.get("steps"),
        "episodes": last.get("episodes") if last else None,
        "wall_time_s": meta.get("wall_time_s"),
        "cols": cols,
        "curve_cols": [c for c in _CURVE_COLS if c in cols],
        "rows": len(rows),
        "last": last,
        "hyper": hyper,
        "label": notes["label"],
        "tags": notes["tags"],
        "note": notes["note"],
    }


def _match_query(s: dict, q: str) -> bool:
    """票 112.2.1 检索：name/label/tags/note/robot/profile 子串（大小写不敏感）。"""
    hay = " ".join(filter(None, [s["name"], s["label"], s["robot"], s["profile"],
                                 " ".join(s["tags"]), s["note"]]))
    return q.lower() in hay.lower()


@router.get("/runs")
async def list_runs(q: str = "") -> list[dict]:
    """训练 runs 清单（曲线监控数据源；票88 刀1）。

    票 112.2.1：每项含超参表（hyper）+ 命名/标签/备注（label/tags/notes 边车）；
    ?q= 按 name/label/tags/note/robot/profile 子串检索。
    """
    out = []
    for source, profile, base in _runs_roots():
        if not base.is_dir():
            continue
        for d in sorted(base.iterdir()):
            if not d.is_dir():
                continue
            s = _run_summary(source, profile, d)
            if s and (not q or _match_query(s, q)):
                out.append(s)
    return out


@router.get("/runs/{name}/notes")
async def get_run_notes(name: str) -> dict:
    """票 112.2.1：读单个 run 的命名/标签/备注（无 notes 时返回默认空值）。"""
    hit = _find_run(name)
    if hit is None:
        raise HTTPException(status_code=404, detail=f"run 不存在: {name}")
    return _read_notes(hit[2])


@router.put("/runs/{name}/notes")
async def put_run_notes(name: str, body: RunNotesIn) -> dict:
    """票 112.2.1：写 run 命名/标签/备注（run_notes.json 边车，局部更新；不改训练产物）。"""
    hit = _find_run(name)
    if hit is None:
        raise HTTPException(status_code=404, detail=f"run 不存在: {name}")
    notes = _merge_notes(_read_notes(hit[2]), body)
    _write_notes(hit[2], notes)
    return notes


@router.get("/runs/{name}/progress")
async def run_progress(name: str) -> dict:
    """单个 run 的 progress 全量行（前端趋势图；行数量级 ~百，不抽稀）。"""
    for _, _, base in _runs_roots():
        d = base / name
        if d.is_dir():
            cols, rows = _read_progress(d / "progress.csv")
            if not cols:
                raise HTTPException(status_code=404, detail=f"{name}: progress.csv 无数据")
            return {"name": name, "cols": cols, "rows": rows}
    raise HTTPException(status_code=404, detail=f"run 不存在: {name}")


# ---------- 回放 rollout（刀3 ckpt 采集 + 刀4 网关任务通用） ----------

def _rollout_roots() -> list[Path]:
    root = Path(get_settings().project_root_win)
    return [root / "code" / "m4" / "rollouts", root / "code" / "m4" / "gateway_runs"]


def _read_meta(d: Path) -> dict | None:
    mf = d / "meta.json"
    if not mf.is_file():
        return None
    try:
        return json.loads(mf.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


@router.get("/rollouts")
async def list_rollouts() -> list[dict]:
    """可回放 run 清单：ckpt 采集（run=训练 run 名）+ 网关任务产物（run=_gateway）。"""
    out = []
    for base in _rollout_roots():
        if not base.is_dir():
            continue
        run_name = "_gateway" if base.name == "gateway_runs" else None
        for d in sorted(base.iterdir()):
            if not d.is_dir():
                continue
            name = run_name or d.name
            ckpt = d.name if run_name else None
            for sub in ([d] if run_name else sorted(p for p in d.iterdir() if p.is_dir())):
                meta = _read_meta(sub)
                if meta is None:
                    continue
                out.append({
                    "run": name,
                    "ckpt": ckpt or sub.name,
                    "id": f"{name}/{ckpt or sub.name}",
                    "result": meta.get("result"),
                    "progress": meta.get("progress"),
                    "rows": meta.get("rows"),
                    "steps": meta.get("steps"),
                    "policy": meta.get("policy"),
                    "robot": meta.get("robot"),
                    "ended_at": meta.get("ended_at"),
                })
    return out


@router.get("/rollouts/{run}/{ckpt}")
async def rollout_detail(run: str, ckpt: str) -> dict:
    """单个 rollout 全量数据（meta + log.csv 按值解析；50Hz×20s ≈ 千行级，不抽稀）。"""
    if run == "_gateway":
        base = _rollout_roots()[1] / ckpt
        if not base.is_dir():
            raise HTTPException(status_code=404, detail=f"网关任务产物不存在: {ckpt}")
    else:
        base = _rollout_roots()[0] / run / ckpt
        if not base.is_dir():
            raise HTTPException(status_code=404, detail=f"rollout 不存在: {run}/{ckpt}")
    meta = _read_meta(base)
    if meta is None:
        raise HTTPException(status_code=404, detail=f"缺 meta.json: {run}/{ckpt}")
    cols, rows = _read_progress(base / "log.csv")
    if not cols:
        raise HTTPException(status_code=404, detail=f"log.csv 无数据: {run}/{ckpt}")
    return {"run": run, "ckpt": ckpt, "meta": meta, "cols": cols, "rows": rows}
