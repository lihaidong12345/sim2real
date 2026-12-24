"""检出 → 训练标签 L2 待确认队列（票 115 §5；票 101 §2 定案）。

检出实例进「待确认队列」，逐条/多选批量 人工复核——接受/驳回/改类别/删除；
只有确认后的条目写数据集 labels/*.txt（YOLO-seg 多边形，类 id 对齐 data.yaml），
带血缘（source 文件/模型版本/置信度/复核人时间/原框掩码）；驳回留痕；**不做阈值自动接受**。

队列按场景一份 JSON（assets/backflow/label_queue/<scene>.json），与检出缓存
（defect_service，进程级单例）双向对齐：sync() 把缓存里的新检出补进队列（幂等键
= photo_id + 像素指纹），既有复核状态不回退。数据集目录 assets/backflow/datasets/
<name>/（images/ + labels/ + data.yaml + labels_lineage.json）——yolo_finetune
的 data.yaml 目录契约直接可吃（回流数据集与合成数据集同格式）。

外部标注文件（上传的 YOLO-seg txt）同样进队列（source=file），接受时并入数据集。
"""
import hashlib
import json
import re
import time
from pathlib import Path

from app.core.config import get_settings

CLASSES = ["crack", "spall", "seepage"]  # 与 services.defects.CLASSES 同序（YOLO 类 id）
QUEUE_ROOT = Path("assets") / "backflow" / "label_queue"
DATASETS_ROOT = Path("assets") / "backflow" / "datasets"
SAFE_NAME_RE = re.compile(r"^[\w-]+$")  # 场景/伪场景名（与 defects.ingest 同口径）


def is_safe_name(name: str) -> bool:
    """整串都是字母、数字、下划线、连字符才算合法。必须用 fullmatch：`$` 会放过结尾的换行，
    带换行的文件名在 Windows 上写不出去。"""
    return SAFE_NAME_RE.fullmatch(name) is not None


def queue_path(scene: str) -> Path:
    """场景队列文件路径。scene 来自请求，直接进路径拼接：唯一出口处过白名单，
    带 ../ 或分隔符的名字在这里被拒，不可能写到队列目录之外。"""
    if not is_safe_name(scene):
        raise ValueError(f"场景名非法:{scene!r}(仅字母/数字/下划线/连字符)")
    return Path(get_settings().project_root_win) / QUEUE_ROOT / f"{scene}.json"


def _load(scene: str) -> dict:
    p = queue_path(scene)
    if not p.is_file():
        return {"scene": scene, "items": []}
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {"scene": scene, "items": []}
    if not isinstance(data.get("items"), list):
        data["items"] = []
    return data


def _save(scene: str, data: dict) -> None:
    p = queue_path(scene)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")


def _det_fingerprint(photo_id: str, det: dict) -> str:
    """检出像素指纹（幂等键）：photo + 类/置信度/框/掩码轮廓——同帧重复 sync 不重挂。"""
    raw = json.dumps({"p": photo_id, "c": det.get("class"), "f": det.get("conf"),
                      "b": det.get("box"), "m": det.get("mask_poly")}, sort_keys=True)
    return hashlib.sha1(raw.encode()).hexdigest()[:12]


def sync_from_cache(scene: str, cache: dict | None) -> dict:
    """检出缓存 → 队列补挂（新检出 pending；已复核条目不回退）。返回队列数据。

    photo 字典可带显式 image_rel（统一入口上传的照片不在场景 defect_demo 下，票 115）；
    缺省按场景 demo 目录拼。"""
    data = _load(scene)
    known = {i["fingerprint"] for i in data["items"]}
    for photo in (cache or {}).get("photos", []):
        for det in photo.get("detections", []):
            fp = _det_fingerprint(photo["photo_id"], det)
            if fp in known:
                continue
            known.add(fp)
            image_rel = photo.get("image_rel") or f"assets/scenes/{scene}/defect_demo/{photo['rgb']}"
            data["items"].append({
                "qid": f"{fp}",
                "fingerprint": fp,
                "origin": "cache",
                "photo_id": photo["photo_id"],
                "image_rel": image_rel,
                "source": photo.get("source", "render"),  # render / real（真机回灌）/ upload
                "class": det["class"],
                "conf": det.get("conf"),
                "box": det.get("box"),
                "mask_poly": det.get("mask_poly"),
                "status": "pending",
                "history": [],
            })
    _save(scene, data)
    return data


def add_file_label(scene: str, path_rel: str, lines: list[str], classes: list[str]) -> dict:
    """外部标注文件 → 队列（origin=file；接受时整文件并入数据集）。

    幂等键 = 标注内容哈希（非文件路径）——同一份标注经不同批次重复上传只挂一条
    （血缘 path 记首次），避免队列被同内容条目刷屏。"""
    data = _load(scene)
    fp = hashlib.sha1(("\n".join(lines)).encode()).hexdigest()[:12]
    if any(i["fingerprint"] == fp for i in data["items"]):
        return data
    data["items"].append({
        "qid": fp, "fingerprint": fp, "origin": "file",
        "photo_id": Path(path_rel).stem, "image_rel": None,
        "source": "file", "class": None, "conf": None,
        "box": None, "mask_poly": None,
        "file_rel": path_rel, "lines": lines, "file_classes": classes,
        "status": "pending", "history": [],
    })
    _save(scene, data)
    return data


def _ensure_dataset(root: Path, name: str) -> Path:
    """数据集目录自举：images/ labels/ data.yaml（yolo_finetune 契约）。已存在不动。

    name 防呆（用户输入直进路径拼接）：仅字母/数字/下划线/连字符。"""
    if not SAFE_NAME_RE.match(name):
        raise ValueError(f"数据集名非法:{name!r}(仅字母/数字/下划线/连字符)")
    ds = root / DATASETS_ROOT / name
    (ds / "images").mkdir(parents=True, exist_ok=True)
    (ds / "labels").mkdir(parents=True, exist_ok=True)
    yaml_p = ds / "data.yaml"
    if not yaml_p.is_file():
        yaml_p.write_text(
            "path: .\ntrain: images\nval: images\nnames:\n"
            + "".join(f"  {i}: {c}\n" for i, c in enumerate(CLASSES)),
            encoding="utf-8")
    return ds


def _write_label_lines(ds: Path, photo_stem: str, lines: list[str]) -> str:
    """labels/<stem>.txt 追加（同图多次确认的检出逐行并入，去重按整行）。"""
    lf = ds / "labels" / f"{photo_stem}.txt"
    existing = lf.read_text(encoding="utf-8").splitlines() if lf.is_file() else []
    merged = list(existing)
    for ln in lines:
        if ln not in merged:
            merged.append(ln)
    lf.write_text("\n".join(merged) + ("\n" if merged else ""), encoding="utf-8")
    return str(lf.relative_to(get_settings().project_root_win)).replace("\\", "/")


def _polygon_to_yolo_line(cls_id: int, mask_poly: list, img_w: int, img_h: int,
                          box: list | None = None) -> str:
    """掩码轮廓 → YOLO-seg 行：class x1 y1 x2 y2 ...（归一化到 0-1）。

    掩码缺失（<3 点）回退 bbox 四角（YOLO-seg 合法：盒=4 点多边形）；两者皆缺 →
    ValueError（调用方拒绝该条，不写垃圾行）。"""
    pts_src = mask_poly if len(mask_poly) >= 3 else (
        [[box[0], box[1]], [box[2], box[1]], [box[2], box[3]], [box[0], box[3]]]
        if box and len(box) == 4 else [])
    if len(pts_src) < 3:
        raise ValueError("检出无掩码且无可用框，不能写 YOLO-seg 行")
    pts = [(x / img_w, y / img_h) for x, y in pts_src]
    coords = " ".join(f"{min(max(x, 0.0), 1.0):.6f} {min(max(y, 0.0), 1.0):.6f}" for x, y in pts)
    return f"{cls_id} {coords}"


def _image_size(path: Path) -> tuple[int, int]:
    import cv2

    img = cv2.imread(str(path))
    if img is None:
        raise ValueError(f"图像读取失败:{path.name}")
    h, w = img.shape[:2]
    return w, h


def review(scene: str, action: str, qids: list[str], target_class: str | None = None,
           reviewer: str = "", dataset: str = "defect_backflow") -> dict:
    """批量复核。action: accept / reject / reclassify / delete。

    accept：确认检出 → 数据集（图像复制 + labels/*.txt 追加 + 血缘落 lineage json）；
    外部标注文件（origin=file）→ 整文件并入 labels/。reclassify 只对 pending 生效
    （类别必须 ∈ CLASSES）。驳回/删除留痕（history + 终态），不伪造通过。
    """
    import shutil

    root = Path(get_settings().project_root_win)
    if action not in ("accept", "reject", "reclassify", "delete"):
        raise ValueError(f"非法 action:{action!r}(accept/reject/reclassify/delete)")
    data = _load(scene)
    by_qid = {i["qid"]: i for i in data["items"]}
    unknown = [q for q in qids if q not in by_qid]
    if unknown:
        raise ValueError(f"未知队列条目:{unknown[:3]}")
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    ds: Path | None = None
    accepted_lines: list[dict] = []

    if action == "accept":
        ds = _ensure_dataset(root, dataset)
    if action == "reclassify":
        if target_class not in CLASSES:
            raise ValueError(f"目标类别非法:{target_class!r}(须 ∈ {CLASSES})")

    lineage_path = (ds / "labels_lineage.json") if ds is not None else None
    lineage: list[dict] = []
    if lineage_path is not None and lineage_path.is_file():
        try:
            lineage = json.loads(lineage_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            lineage = []

    model = ""
    if action == "accept":
        try:
            from app.services.defects import defect_service

            model = (defect_service._cache.get(scene) or {}).get("model") or ""  # noqa: SLF001
        except Exception:  # noqa: BLE001 — 模型名尽力获取
            model = ""

    touched = 0
    for qid in qids:
        item = by_qid[qid]
        if action == "reclassify":
            if item["status"] != "pending":
                continue  # 已复核条目类别变更属二次决策——本票不做（票 101 §2 口径）
            item["history"].append({"at": now, "action": "reclassify",
                                    "from": item["class"], "to": target_class, "reviewer": reviewer})
            item["class"] = target_class
            touched += 1
            continue
        if item["status"] != "pending":
            continue  # 幂等：重复提交同 qid 不重复写标签
        if action == "accept":
            if item.get("origin") == "file":
                lf_rel = _write_label_lines(ds, Path(item["file_rel"]).stem, item["lines"])
                image_rel = None
            else:
                img_src = root / item["image_rel"]
                img_dst = ds / "images" / img_src.name
                if not img_dst.is_file():
                    shutil.copyfile(img_src, img_dst)
                w, h = _image_size(img_src)
                cls_id = CLASSES.index(item["class"])
                line = _polygon_to_yolo_line(cls_id, item["mask_poly"] or [], w, h, item.get("box"))
                lf_rel = _write_label_lines(ds, img_src.stem, [line])
                image_rel = str(img_dst.relative_to(root)).replace("\\", "/")
            item["status"] = "accepted"
            item["dataset"] = dataset
            item["label_file"] = lf_rel
            item["reviewed_at"] = now
            item["reviewer"] = reviewer
            item["history"].append({"at": now, "action": "accept", "dataset": dataset,
                                    "label_file": lf_rel, "reviewer": reviewer})
            lineage.append({
                "qid": qid, "scene": scene, "photo_id": item["photo_id"],
                "source_file": item.get("image_rel") or item.get("file_rel"),
                "model": model, "conf": item.get("conf"),
                "class": item["class"], "box": item.get("box"),
                "mask_poly": item.get("mask_poly"),
                "reviewer": reviewer, "reviewed_at": now,
                "dataset": dataset, "label_file": lf_rel,
            })
            accepted_lines.append({"qid": qid, "label_file": lf_rel})
            touched += 1
        elif action == "reject":
            item["status"] = "rejected"
            item["reviewed_at"] = now
            item["reviewer"] = reviewer
            item["history"].append({"at": now, "action": "reject", "reviewer": reviewer})
            touched += 1
        elif action == "delete":
            item["status"] = "deleted"
            item["reviewed_at"] = now
            item["reviewer"] = reviewer
            item["history"].append({"at": now, "action": "delete", "reviewer": reviewer})
            touched += 1

    _save(scene, data)
    if lineage_path is not None and lineage:
        lineage_path.write_text(json.dumps(lineage, ensure_ascii=False, indent=2), encoding="utf-8")
    counts: dict[str, int] = {}
    for i in data["items"]:
        counts[i["status"]] = counts.get(i["status"], 0) + 1
    return {"scene": scene, "touched": touched, "counts": counts,
            "accepted": accepted_lines, "dataset": dataset if action == "accept" else None}
