"""票91 刀7:YOLO 训练效果页 API——run 目录白名单产物图 → dataURL(防路径穿越)。

run 目录 = code/yolo/runs/<task_id>(ultralytics 产物:val_batch 样本并排 .jpg/混淆矩阵/PR 族
曲线 .png 已在盘上,缺的只是安全取图口);曲线数据走 /api/m4/runs/{name}/progress
(progress.csv 列名已对齐 m4stats 口径,票90 刀2 定案,本文件不重复提供)。
"""
import base64
import re
from pathlib import Path

from fastapi import APIRouter, HTTPException

from app.core.config import get_settings

router = APIRouter(tags=["yolo"])

# 白名单全等匹配(无分隔符可容身=路径穿越面为零):
# val_batch 样本并排(ultralytics 实存 .jpg,实勘)/混淆矩阵/Box|Mask 曲线族(.png)
_PLOT_RE = re.compile(
    r"^(val_batch\d+_(labels|pred)\.jpg$"
    r"|confusion_matrix(_normalized)?\.png$"
    r"|(Box|Mask)(P|R|F1|PR|MCC|TP|FP|FN|TN)_curve\.png$)"
)
# run 名=task id 或手动名(如 defects_v1_e40):不含点——“..” 虽无分隔符也能指上层目录,直接禁掉
_NAME_RE = re.compile(r"^[\w-]+$")
_MIME = {".png": "image/png", ".jpg": "image/jpeg"}


def _run_dir(name: str) -> Path:
    if not _NAME_RE.fullmatch(name):
        raise HTTPException(status_code=400, detail="非法 run 名")
    d = Path(get_settings().project_root_win) / "code" / "yolo" / "runs" / name
    if not d.is_dir():
        raise HTTPException(status_code=404, detail=f"run 不存在:{name}")
    return d


@router.get("/api/yolo/runs/{name}/plots")
async def list_yolo_plots(name: str) -> dict:
    """该 run 可展示的产物图清单(白名单过滤)。"""
    plots = sorted(
        p.name for ext in ("*.png", "*.jpg") for p in _run_dir(name).glob(ext) if _PLOT_RE.fullmatch(p.name)
    )
    return {"name": name, "plots": plots}


@router.get("/api/yolo/runs/{name}/plot")
async def yolo_plot(name: str, file: str) -> dict:
    """单张产物图 → dataURL(前端 <img> 直接消费;assets 静态挂载不覆盖 code/yolo)。"""
    if not _PLOT_RE.fullmatch(file):
        raise HTTPException(status_code=400, detail="非法文件名")
    path = _run_dir(name) / file
    if not path.is_file():
        raise HTTPException(status_code=404, detail=f"无产物:{file}")
    b64 = base64.b64encode(path.read_bytes()).decode()
    return {"file": file, "data_url": f"data:{_MIME[path.suffix]};base64,{b64}"}
