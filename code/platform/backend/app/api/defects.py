"""票90 刀2/刀3 + 票91 刀8:缺陷检出 API——YOLO 推理 + 检出回 3D(ENU)+ 报告数据源 + 实拍回灌。

POST /api/defects/detect   {scene, refresh?} → 逐拍摄点检出(类别/置信度/ENU/实例匹配)
GET  /api/defects/detect/{scene} → 缓存结果(编辑器 3D 标注/报告页同源)
POST /api/defects/ingest   {scene, image, pos_enu, dir_enu, vfov_deg?} → 遥测实拍回灌(刀8)
"""
from pathlib import Path

from fastapi import APIRouter, Depends, HTTPException, Response
from pydantic import BaseModel
from sqlalchemy.ext.asyncio import AsyncSession

from app.core.db import get_session
from app.services.defects import defect_service as _service  # 票92:进程级单例(runner 共用缓存)
from app.core.runtime import require_host_runtime
from app.core.config import get_settings

router = APIRouter()


class DetectBody(BaseModel):
    scene: str
    weights: str | None = None
    refresh: bool = False


class IngestBody(BaseModel):
    """刀8:遥测实拍回灌(image=dataURL 或裸 base64 PNG;pos/dir=拍摄相机 ENU)。"""
    scene: str
    image: str
    pos_enu: list[float]
    dir_enu: list[float]
    vfov_deg: float = 60.0


@router.post("/api/defects/ingest")
async def ingest_defect(body: IngestBody, session: AsyncSession = Depends(get_session)):
    require_host_runtime("defects-ingest")  # 本机 GPU 推理
    import base64
    import json
    import re

    if not re.fullmatch(r"[\w-]+", body.scene):
        raise HTTPException(status_code=400, detail="非法场景名")
    # 票115:JPEG dataURL 同通道放行(解码器 cv2.imdecode 本就支持 JPEG,票 101 G-03——
    # 原正则前缀写死 image/png 致 teleop JPEG 帧回灌 400)
    m = re.fullmatch(r"(?:data:image/(?:png|jpe?g);base64,)?([A-Za-z0-9+/=\s]+)", body.image.strip())
    if not m:
        raise HTTPException(status_code=400, detail="image 须为 PNG/JPEG dataURL 或 base64")
    png = base64.b64decode(m.group(1))
    if len(png) > 20 * 1024 * 1024:
        raise HTTPException(status_code=413, detail="图像过大(>20MB)")
    try:
        out = _service.ingest(Path(get_settings().project_root_win), body.scene, png,
                              body.pos_enu, body.dir_enu, body.vfov_deg)
    except RuntimeError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except (FileNotFoundError, ValueError, json.JSONDecodeError) as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
    return out


@router.post("/api/defects/detect")
async def detect_defects(body: DetectBody, session: AsyncSession = Depends(get_session)):
    require_host_runtime("defects-detect")  # 本机 GPU 推理,容器编排面不提供
    try:
        out = _service.detect(Path(get_settings().project_root_win), body.scene, body.weights, body.refresh)
    except RuntimeError as exc:
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    except FileNotFoundError as exc:
        raise HTTPException(status_code=404, detail=f"场景无缺陷演示渲染:{exc}") from exc
    return out


@router.get("/api/defects/detect/{scene}")
async def cached_detect(scene: str):
    cached = _service._cache.get(scene)  # noqa: SLF001 — 只读缓存直取(报告页/编辑器同源)
    if cached is None:
        raise HTTPException(status_code=404, detail="该场景尚未跑过检出(POST /api/defects/detect)")
    return cached


@router.get("/api/defects/photo/{scene}/{photo_id}")
async def defect_photo(scene: str, photo_id: str):
    """拍摄点渲染图 → dataURL(assets/scenes 无静态挂载;报告显示与 HTML 导出共用 base64)。
    票91 刀5:检出缓存命中时后端 cv2 叠 bbox+mask 轮廓+类/置信度标签(前端不画,两处消费
    同源);缓存缺失/无检出 → 回退原图。"""
    import base64
    import re

    if not re.fullmatch(r"[\w-]+", scene) or not re.fullmatch(r"[\w-]+", photo_id):
        raise HTTPException(status_code=400, detail="非法路径参数")
    path = Path(get_settings().project_root_win) / "assets" / "scenes" / scene / "defect_demo" / f"{photo_id}.rgb.png"
    if not path.is_file():
        raise HTTPException(status_code=404, detail=f"无渲染图:{path.name}")
    raw = path.read_bytes()
    b64 = base64.b64encode(_annotate_photo(scene, photo_id, raw) or raw).decode()
    return {"photo_id": photo_id, "data_url": f"data:image/png;base64,{b64}"}


# 类→BGR(c cv2 颜色序):裂缝红/剥落橙/渗水蓝
_BGR = {"crack": (0, 0, 255), "spall": (0, 165, 255), "seepage": (255, 144, 30)}
# 测试问题修复轮 2026-10-03(票90 域):锚框标签中文(与报告页 CLS_LABEL 同源口径)
_CLS_ZH = {"crack": "裂缝", "spall": "剥落", "seepage": "渗水"}


def _cjk_font(size: int = 20):
    """中文标签字体(cv2 Hershey 族无 CJK,直接 putText 中文=乱码问号);Windows 微软雅黑→
    黑体逐个试,全缺回退 None=调用方走 ASCII 旧径(报告口径不因环境缺字体而坏)。"""
    import functools

    from PIL import ImageFont

    @functools.lru_cache(maxsize=8)
    def _load(path: str, size: int):
        return ImageFont.truetype(path, size)

    for p in ("C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simhei.ttf",
              "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
              "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"):
        try:
            return _load(p, size)
        except Exception:
            continue
    return None


def _annotate_photo(scene: str, photo_id: str, raw_png: bytes) -> bytes | None:
    """检出缓存叠加标注;无缓存/无检出/解码失败一律返回 None(调用方回退原图)。
    2026-10-03 反馈轮:框/mask 轮廓仍 cv2;标签 chip 改中文——cv2 全画完后一次转 PIL 批量写
    (顺序不可反:PIL 拿的是画框后的快照,先转后画框会丢框),无 CJK 字体回退 ASCII。"""
    import cv2
    import numpy as np

    cached = _service._cache.get(scene)
    if cached is None:
        return None
    ph = next((p for p in cached["photos"] if p["photo_id"] == photo_id), None)
    if ph is None or not ph["detections"]:
        return None
    img = cv2.imdecode(np.frombuffer(raw_png, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return None
    chips: list[tuple[str, tuple, int, int, int, int]] = []
    for d in ph["detections"]:
        color = _BGR.get(d["class"], (255, 255, 255))
        x1, y1, x2, y2 = (int(round(v)) for v in d.get("box") or (0, 0, 0, 0))
        poly = np.array(d.get("mask_poly") or [], np.int32).reshape(-1, 1, 2)
        if len(poly) >= 3:
            cv2.polylines(img, [poly], True, color, 2, cv2.LINE_AA)
        if x2 > x1 and y2 > y1:
            cv2.rectangle(img, (x1, y1), (x2, y2), color, 2)
            text = f"{_CLS_ZH.get(d['class'], d['class'])} {d['conf']:.2f}" + (
                f" {d['instance_id']}" if d.get("instance_id") else "")
            chips.append((text, (color[2], color[1], color[0]), x1, y1, x2, y2))
    if chips:
        font = _cjk_font()
        if font is not None:
            from PIL import Image, ImageDraw

            pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            draw = ImageDraw.Draw(pil)
            for text, rgb, x1, y1, x2, y2 in chips:
                l, t, r, b = draw.textbbox((0, 0), text, font=font)
                ty = y1 - (b - t) - 10 if y1 - (b - t) - 10 > 0 else y2 + 4  # 框顶放不下放框底
                draw.rectangle((x1, ty, x1 + (r - l) + 6, ty + (b - t) + 6), fill=(20, 20, 20))
                draw.text((x1 + 3, ty + 2), text, font=font, fill=rgb)
            img = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
        else:
            for text, _, x1, y1, x2, y2 in chips:
                text = text.encode("ascii", "ignore").decode() or "det"
                (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                ly = y1 - 6 if y1 - th - 10 > 0 else y2 + th + 6
                cv2.rectangle(img, (x1, ly - th - 4), (x1 + tw + 6, ly + 4), (20, 20, 20), -1)
                cv2.putText(img, text, (x1 + 3, ly), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
    ok, buf = cv2.imencode(".png", img)
    return buf.tobytes() if ok else None


@router.get("/api/defects/report/{scene}")
async def defect_report(scene: str):
    """刀3 报告数据源:检出缓存 → 逐拍摄点(每类 top-1)+ 逐实例命中 + 汇总。"""
    cached = _service._cache.get(scene)
    if cached is None:
        raise HTTPException(status_code=404, detail="该场景尚未跑过检出(POST /api/defects/detect)")
    photos = []
    inst_hits: dict[str, dict] = {}
    for ph in cached["photos"]:
        top_by_cls: dict[str, dict] = {}
        for d in ph["detections"]:
            if d["class"] not in top_by_cls or d["conf"] > top_by_cls[d["class"]]["conf"]:
                top_by_cls[d["class"]] = d
        for d in top_by_cls.values():
            if d["instance_id"]:
                h = inst_hits.setdefault(d["instance_id"], {"instance_id": d["instance_id"], "class": d["class"],
                                                            "hits": [], "best_conf": 0.0})
                h["hits"].append(ph["photo_id"])
                h["best_conf"] = max(h["best_conf"], d["conf"])
        photos.append({
            "photo_id": ph["photo_id"],
            "pos_enu": ph["pos_enu"],
            "source": ph.get("source", "render"),
            "n_raw": len(ph["detections"]),
            "top": sorted(top_by_cls.values(), key=lambda d: -d["conf"]),
        })
    return {
        "scene": scene,
        "model": cached.get("model"),
        "photos": photos,
        "instances": sorted(inst_hits.values(), key=lambda h: h["instance_id"]),
        "totals": cached.get("totals", {}),
        "totals_top1": {
            k: sum(1 for p in photos for d in p["top"] if d["class"] == k) for k in cached.get("totals", {})
        },
    }


@router.get("/api/defects/scenes/{scene}/instances")
async def defect_instances(scene: str):
    """票95 刀1:场景合成缺陷实例清单(meta.defects)——贴花层在前端的布点数据源。"""
    import json
    import re

    if not re.fullmatch(r"[\w-]+", scene):
        raise HTTPException(status_code=400, detail="非法场景名")
    meta_path = Path(get_settings().project_root_win) / "assets" / "scenes" / scene / "meta.json"
    if not meta_path.is_file():
        raise HTTPException(status_code=404, detail=f"场景不存在:{scene}")
    try:
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise HTTPException(status_code=500, detail=f"meta 读取失败:{exc}") from exc
    return {"scene": scene, "instances": (meta.get("defects") or {}).get("instances") or []}


@router.get("/api/defects/scenes/{scene}/decals/{iid}.png")
async def defect_decal_png(scene: str, iid: str):
    """票95 刀1:实例贴花 PNG——gen_texture(kind, seed) 同口径出图(defect_render 单源,
    YOLO 训练渲染同观感,检出才能对上)。首访生成落盘缓存,之后直读。"""
    import importlib.util
    import re

    import cv2

    if not re.fullmatch(r"[\w-]+", scene) or not re.fullmatch(r"[\w-]+", iid):
        raise HTTPException(status_code=400, detail="非法场景/实例名")
    root = Path(get_settings().project_root_win)
    meta_path = root / "assets" / "scenes" / scene / "meta.json"
    if not meta_path.is_file():
        raise HTTPException(status_code=404, detail=f"场景不存在:{scene}")
    cache_dir = meta_path.parent / "defects" / "decals"
    cache_path = cache_dir / f"{iid}.png"
    if cache_path.is_file():
        return Response(content=cache_path.read_bytes(), media_type="image/png")
    try:
        import json

        meta = json.loads(meta_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise HTTPException(status_code=500, detail=f"meta 读取失败:{exc}") from exc
    inst = next((i for i in (meta.get("defects") or {}).get("instances") or [] if i.get("id") == iid), None)
    if inst is None:
        raise HTTPException(status_code=404, detail=f"实例不存在:{iid}")
    spec = importlib.util.spec_from_file_location(
        "defect_texture_core", root / "tools" / "defect_render" / "texture_core.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    rgba = mod.gen_texture(str(inst["type"]), int(inst["seed"]))  # (res,res,4) float32,行0=图顶
    png = cv2.imencode(".png", (rgba * 255.0).round().astype("uint8"))[1].tobytes()
    try:
        cache_dir.mkdir(parents=True, exist_ok=True)
        cache_path.write_bytes(png)
    except OSError:
        pass  # 缓存写失败不伤出图
    return Response(content=png, media_type="image/png")
