"""票90 刀2/刀3 + 票91 刀5/8/9:缺陷检出服务——YOLO11-seg 推理 + 检出像素反投影回 3D ENU。

输入 = 场景包 defect_demo/(首靶/演示渲染:*.rgb.png + manifest.json,含拍摄点位姿与
已注册缺陷实例)+ code/yolo/runs 最新 best.pt;输出 = 逐拍摄点检出(类别/置信度/像素/
ENU/匹配实例)。反投影口径 = 相机位姿(manifest dir_enu,+X 右 +Y 上由世界 up 正交化)
+ 针孔模型(lens 24mm/sensor 36mm,与 defect_render 同参数)重建射线,与所配实例的
贴花平面求交——检出回 3D 与编辑器/报告引用同一实例 id(场景 meta.defects 常驻注册)。

票91 刀9:单质心射线 → mask 全轮廓多射线∩所配实例贴花平面取交点簇中心(斜视角/小目标
的质心偏差被轮廓约束摊平),输出实例级对齐误差 align_err_m(簇中心 vs 注册实例位)与
ray_spread_m(交点离散度=该次反投影的量测一致性)。
票91 刀8:ingest()=遥测实拍回灌(teleop 拍照 dataURL+state 位姿 → 推理 → 同一反投影
路径 → 匹配 meta 常驻实例 → 检出缓存并入,photo 落盘 defect_demo/live_*.rgb.png 供
报告/叠框取图口复用,来源标记 real;离线 demo 检出=render)。
"""
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

CLASSES = {0: "crack", 1: "spall", 2: "seepage"}
MAX_RAY_PTS = 32  # 刀9:轮廓采样上限(全轮廓几百点 → 均匀抽稀)


def _camera_basis(pos, fwd):
    """→ (fwd, right, up) 单位基(pos 仅作射线起点原样透传)。"""
    fwd = np.array(fwd, dtype=float)
    fwd = fwd / np.linalg.norm(fwd)
    up_hint = np.array([0.0, 0.0, 1.0])
    right = np.cross(fwd, up_hint)
    if np.linalg.norm(right) < 1e-6:
        right = np.cross(fwd, np.array([1.0, 0.0, 0.0]))
    right = right / np.linalg.norm(right)
    up = np.cross(right, fwd)
    return fwd, right, up


def _px_ray(px, py, w_img, h_img, f_px, fwd, right, up):
    """像素 → 单位射线(针孔;y 轴向下)。"""
    dx = (px - w_img / 2) / f_px
    dy = -(py - h_img / 2) / f_px
    ray = fwd + right * dx + up * dy
    return ray / np.linalg.norm(ray)


def _plane_hit(pos, ray, p0, nrm, t_min=0.5):
    """射线∩平面;返回交点或 None(t≤t_min=背后/过近)。"""
    denom = float(np.dot(ray, nrm))
    if abs(denom) < 1e-6:
        return None
    t = float(np.dot(p0 - pos, nrm) / denom)
    if t <= t_min:
        return None
    return pos + ray * t


def _backproject(px, py, poly, pos, fwd, right, up, f_px, w_img, h_img, cands):
    """质心射线选实例(匹配半径 2.5×size 且 ≥2.5m)→ 所配实例贴花平面上全轮廓多射线
    交点簇中心(刀9);返回 (enu, instance_id, align_err_m, ray_spread_m)。
    无实例匹配 → 落 8m 示意点;轮廓缺失 → 退化为质心单射线(刀9 前口径)。"""
    pos = np.asarray(pos, dtype=float)
    ray0 = _px_ray(px, py, w_img, h_img, f_px, fwd, right, up)
    hit_inst = None
    cand_hit = None
    for inst in cands:
        p0 = np.array(inst["pos"], dtype=float)
        cand = _plane_hit(pos, ray0, p0, np.array(inst["normal"], dtype=float))
        if cand is None:
            continue
        # 匹配半径:2.5×size 且 ≥2.5m(小目标/斜视角的像素-射线误差容忍,首靶实测)
        if np.linalg.norm(cand - p0) < max(max(inst["size"]) * 2.5, 2.5):
            hit_inst, cand_hit = inst, cand
            break
    if hit_inst is None:
        return [round(v, 2) for v in (pos + ray0 * 8.0)], None, None, None
    p0 = np.array(hit_inst["pos"], dtype=float)
    nrm = np.array(hit_inst["normal"], dtype=float)
    # 刀9:轮廓均匀抽稀 + 质心,逐点射线∩同平面;仅收匹配半径内的交点(野射线=遮挡/框到邻实例)
    pts_px = [(float(x), float(y)) for x, y in poly]
    if len(pts_px) > MAX_RAY_PTS:
        step = len(pts_px) / MAX_RAY_PTS
        pts_px = [pts_px[int(i * step)] for i in range(MAX_RAY_PTS)]
    pts_px.append((float(px), float(py)))
    hits = []
    for hx, hy in pts_px:
        c = _plane_hit(pos, _px_ray(hx, hy, w_img, h_img, f_px, fwd, right, up), p0, nrm)
        if c is not None and np.linalg.norm(c - p0) < max(max(hit_inst["size"]) * 2.5, 2.5):
            hits.append(c)
    center = cand_hit if not hits else np.mean(hits, axis=0)
    spread = float(np.mean([np.linalg.norm(h - center) for h in hits])) if hits else 0.0
    align = float(np.linalg.norm(center - p0))
    return [round(v, 2) for v in center], hit_inst["id"], round(align, 2), round(spread, 2)


class DefectService:
    """按场景缓存推理结果;模型懒加载(首个 detect 请求时)。"""

    def __init__(self) -> None:
        self._model = None
        self._model_path: str | None = None
        self._cache: dict[str, dict] = {}

    def _latest_weights(self, root: Path) -> Path | None:
        """最新在役权重(按 run mtime)。票 184 口径:狗视角权重隔离在 runs/dog_view/
        子目录(184 微调单样本回归,不进缺省检出面防污染无人机报告);显式 weights
        路径不受此限。"""
        runs = root / "code" / "yolo" / "runs"
        if not runs.is_dir():
            return None
        cands = sorted(
            (d for d in runs.iterdir() if (d / "weights" / "best.pt").is_file()),
            key=lambda d: d.stat().st_mtime,
            reverse=True,
        )
        return cands[0] / "weights" / "best.pt" if cands else None

    def _resolve_weights(self, root: Path, weights: str | None) -> Path:
        path = Path(weights) if weights else self._latest_weights(root)
        if path is None or not path.is_file():
            raise RuntimeError("无可用 YOLO 权重(code/yolo/runs/*/weights/best.pt)——先跑微调")
        return path

    def _ensure_model(self, root: Path, weights: str | None):
        path = self._resolve_weights(root, weights)
        if self._model is None or self._model_path != str(path):
            from ultralytics import YOLO

            self._model = YOLO(str(path))
            self._model_path = str(path)
        return self._model

    def _dets_from_res(self, res, f_px, pos, fwd, right, up, cands) -> list[dict]:
        """推理结果 → 检出列表(类/置信度/质心像素/bbox/轮廓/ENU/实例/对齐误差)。"""
        w_img, h_img = res.orig_shape[1], res.orig_shape[0]
        boxes = res.boxes
        masks = res.masks
        mask_polys = masks.xy if masks is not None else []  # 逐实例像素轮廓([[x,y],...],报告叠框用)
        dets = []
        for i in range(len(boxes)):
            cls = CLASSES.get(int(boxes.cls[i]), str(int(boxes.cls[i])))
            conf = float(boxes.conf[i])
            # 检出质心像素:优先实例 mask 质心,退化到 bbox 中心
            poly: list[list[float]] = []
            if masks is not None:
                m = masks.data[i].cpu().numpy()
                ys, xs = np.nonzero(m > 0.5)
                if len(xs) == 0:
                    continue
                px, py = float(xs.mean()), float(ys.mean())
                if i < len(mask_polys):
                    poly = [[round(float(x), 1), round(float(y), 1)] for x, y in mask_polys[i]]
            else:
                xywh = boxes.xywh[i].cpu().numpy()
                px, py = float(xywh[0]), float(xywh[1])
            box_xyxy = [round(float(v), 1) for v in boxes.xyxy[i].cpu().numpy()]
            enu, inst_id, align, spread = _backproject(
                px, py, poly, pos, fwd, right, up, f_px, w_img, h_img, cands
            )
            dets.append({
                "class": cls, "conf": round(conf, 3),
                "pixel": [round(px, 1), round(py, 1)],
                "box": box_xyxy, "mask_poly": poly,
                "enu": enu, "instance_id": inst_id,
                "align_err_m": align, "ray_spread_m": spread,
            })
        return dets

    def detect(self, root: Path, scene: str, weights: str | None = None, refresh: bool = False) -> dict:
        """对场景 demo 渲染逐图推理 + 反投影;结果按 (场景, 权重路径) 缓存(票 184:
        键含权重——在役/狗视角两套权重可并存不互踩;切换权重不再清空他键)。"""
        wpath = self._resolve_weights(root, weights)
        key = (scene, str(wpath.resolve()))
        if not refresh and key in self._cache:
            return self._cache[key]
        demo_dir = root / "assets" / "scenes" / scene / "defect_demo"
        manifest = json.loads((demo_dir / "manifest.json").read_text(encoding="utf-8"))
        cam_cfg = manifest["camera"]
        f_px = (cam_cfg["res"][0] / 2) / math.tan(
            math.atan(cam_cfg["sensor_mm"] / (2 * cam_cfg["lens_mm"]))
        )
        inst_by_photo: dict[str, list[dict]] = {}
        # 实例源=demo manifest 自带 instances(渲染与检出同源;场景 meta 是常驻注册的另一时间线)
        for inst in manifest.get("instances") or []:
            inst_by_photo.setdefault(inst.get("from_photo") or "", []).append(inst)

        model = self._ensure_model(root, weights)
        # 票 184:来源标=run 目录名带 dog → dog_render(狗视角),否则 render
        # (无人机);取已解析权重路径的 run 目录派生(权重文件恒名 best.pt)。
        run_name = wpath.parent.parent.name
        src_tag = "dog_render" if "dog" in run_name.lower() else "render"
        photos = []
        for ph in manifest["photos"]:
            img_path = demo_dir / ph["rgb"]
            res = model.predict(source=str(img_path), conf=0.25, verbose=False)[0]
            pos = np.array(ph["pos_enu"], dtype=float)
            fwd, right, up = _camera_basis(pos, ph["dir_enu"])
            dets = self._dets_from_res(res, f_px, pos, fwd, right, up, inst_by_photo.get(ph["id"], []))
            photos.append({
                "photo_id": ph["id"], "rgb": ph["rgb"],
                "pos_enu": ph["pos_enu"], "detections": dets, "source": src_tag,
            })
        out = {
            "scene": scene,
            "model": run_name,
            "photos": photos,
            "totals": {k: sum(1 for p in photos for d in p["detections"] if d["class"] == k)
                       for k in CLASSES.values()},
        }
        self._cache[key] = out
        return out

    def ingest(
        self, root: Path, scene: str, png: bytes, pos_enu, dir_enu, vfov_deg: float = 60.0
    ) -> dict:
        """票91 刀8:遥测实拍回灌——PNG + 机位 ENU → 推理 → 同一反投影路径 → 缓存并入。

        与离线 detect 的差异:实例源=meta.defects 常驻注册(不绑拍摄点,全实例参与匹配);
        f_px 由实测竖直 FOV 与图高导出(teleop photoCam fov=60°,与 24/36mm 渲染相机不同);
        图落盘 defect_demo/<photo_id>.rgb.png——报告取图/后端叠框/导出 HTML 零改动复用。
        """
        import cv2

        meta_path = root / "assets" / "scenes" / scene / "meta.json"
        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        insts = (meta.get("defects") or {}).get("instances") or []
        img = cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError("图像解码失败(须 PNG/JPEG)")
        h_img, w_img = img.shape[:2]
        f_px = (h_img / 2) / math.tan(math.radians(vfov_deg) / 2)
        model = self._ensure_model(root, None)
        cache_key = (scene, str(self._model_path))  # 票 184:缓存键含权重(与 detect 同口径)
        res = model.predict(source=img, conf=0.25, verbose=False)[0]
        pos = np.array(pos_enu, dtype=float)
        fwd, right, up = _camera_basis(pos, dir_enu)
        dets = self._dets_from_res(res, f_px, pos, fwd, right, up, insts)

        photo_id = f"live_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        demo_dir = root / "assets" / "scenes" / scene / "defect_demo"
        demo_dir.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(demo_dir / f"{photo_id}.rgb.png"), img)

        cached = self._cache.get(cache_key)
        if cached is None:
            cached = {"scene": scene,
                      "model": Path(self._model_path).parent.parent.name if self._model_path else None,
                      "photos": [], "totals": {k: 0 for k in CLASSES.values()}}
            self._cache[cache_key] = cached
        cached["photos"].append({
            "photo_id": photo_id, "rgb": f"{photo_id}.rgb.png",
            "pos_enu": [round(float(v), 2) for v in pos_enu],
            "detections": dets, "source": "real",
        })
        for d in dets:
            cached["totals"][d["class"]] = cached["totals"].get(d["class"], 0) + 1
        return {"photo_id": photo_id, "detections": dets, "totals": cached["totals"]}

    def invalidate(self) -> None:
        self._cache.clear()

    def refresh_ready_scenes(self, root: Path) -> dict[str, dict]:
        """票92:重训后刷新——对全部带 defect_demo 的场景以最新权重(_latest_weights,按
        run mtime)重跑检出并重建报告缓存(报告页/3D 标注同源)。单场景失败(无渲染图/
        模型加载失败)只记录 reason 不爆炸——训练任务本身已成功,报告刷新是尽力而为。"""
        out: dict[str, dict] = {}
        demos = sorted((root / "assets" / "scenes").glob("*/defect_demo/manifest.json"))
        for manifest in demos:
            scene = manifest.parent.parent.name
            try:
                res = self.detect(root, scene, refresh=True)
                out[scene] = {"ok": True, "totals": res["totals"], "model": res.get("model")}
            except Exception as exc:  # noqa: BLE001 — 逐场景隔离,失败不拖垮其余场景
                out[scene] = {"ok": False, "reason": str(exc)}
        return out


defect_service = DefectService()
"""进程级单例:api/defects 与 yolo_finetune runner 共用同一份检出缓存(票92
报告自动刷新——runner 写入的缓存就是报告页读到的缓存)。"""
