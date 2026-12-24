"""数据回流统一入口服务（票 115；票 101 §定案契约）。

职责链：扩展名白名单 + magic 嗅探 → multipart 流式落盘 staging（sha256 边写边算）→
按类型分级路由：L0 仅登记/下载（点云、rar、USD、HDF5、bag/mcap、未知）；L1 轻链
内联优化（遥测 csv/json→指标、ulog→pyulog 指标、视频→cv2 抽帧、zip/7z→安全解压
按内容路由）；L1 重链走编排器（YOLO 数据集→yolo_finetune、COLMAP 目录→复制进
datasets/ 后 scene_reconstruct；网格全链=scene_import mesh 模式，票 115 刀 2 接线）；
L2 标注文件登记为待人工（pending_review）。全部动作落 backflow_items 血缘表。

「真机数据回流」不做（硬件缺位）；本服务承载的是 Mock 执行产物/外部文件的真回流。
"""
import csv
import hashlib
import json
import re
import shutil
import stat
import uuid
import zipfile
from pathlib import Path, PurePosixPath

from app.core.config import get_settings

BACKFLOW_ROOT = Path("assets") / "backflow"
DERIVED_ROOT = BACKFLOW_ROOT / "derived"
DATASETS_ROOT = Path("datasets")

# 单文件上限（流式落盘不驻内存，上限只是防呆；>100MB 的 glb/日志可过，20MB base64 上限不适用）
MAX_UPLOAD_BYTES = 2 * 1024 * 1024 * 1024
# 解压防炸：条目数 / 解压后总字节 / 单文件字节
MAX_ARCHIVE_ENTRIES = 2000
MAX_ARCHIVE_TOTAL_BYTES = 8 * 1024 * 1024 * 1024
MAX_ARCHIVE_ENTRY_BYTES = 2 * 1024 * 1024 * 1024
# 压缩包解压后逐文件登记的子项上限（超出部分留在盘上、meta 记数，不静默假装不存在）
MAX_ARCHIVE_CHILD_ITEMS = 200
# 视频抽帧上限（张）
MAX_VIDEO_FRAMES = 100

# L0 仅索引（票 101 拍板：点云不解析不预览不转网格；rar/USD/HDF5 不引依赖；bag/mcap 只索引）
LEVEL_L0_KINDS = {"pointcloud", "log_bag", "usd", "hdf5", "rar", "unknown"}
LEVEL_L2_KINDS = {"label"}  # 并入数据集前必须人工复核（不做阈值自动接受）

# kind 纳入白名单（扩展名 → kind）；不在表内 → unknown（仍可上传，L0 登记）
EXT_KINDS: dict[str, str] = {
    ".png": "photo", ".jpg": "photo", ".jpeg": "photo", ".webp": "photo",
    ".mp4": "video", ".mov": "video",
    ".glb": "mesh", ".gltf": "mesh", ".obj": "mesh", ".stl": "mesh",
    ".ply": "mesh",  # 纯点云 PLY 由 classify_ply 二分为 pointcloud（L0）
    ".las": "pointcloud", ".laz": "pointcloud", ".e57": "pointcloud", ".pcd": "pointcloud",
    ".ulg": "ulog", ".mcap": "log_bag",
    ".csv": "telemetry", ".json": "telemetry",
    ".zip": "archive", ".7z": "archive",
    ".rar": "rar",
    ".usd": "usd", ".usdz": "usd",
    ".hdf5": "hdf5", ".h5": "hdf5",
    ".txt": "label",  # YOLO-seg txt（内容嗅探失败按 label L2 待人工，不静默当未知）
}

_ULOG_MAGIC = b"ULog\x01\x12\x35"
_MCAP_MAGIC = b"\x89MCAP0"


def _rel(p: Path) -> str:
    return str(p.resolve().relative_to(Path(get_settings().project_root_win).resolve())).replace("\\", "/")


def sniff(head: bytes, ext: str) -> tuple[str, str, bool]:
    """(kind, sniffed_type, trusted)。head=文件头 ≤64B。trusted=内容与扩展名口径一致。

    二进制格式强校验（魔数不符 → trusted=False，调用方拒绝）；文本格式（csv/json/
    obj/txt 标注）软校验（只看结构特征，不咬文嚼字）。
    """
    kind = EXT_KINDS.get(ext, "unknown")
    if kind == "unknown":
        return "unknown", f"unknown{ext}", False
    if kind == "photo":
        if head.startswith(b"\x89PNG\r\n\x1a\n"):
            return kind, "image/png", True
        if head.startswith(b"\xff\xd8\xff"):
            return kind, "image/jpeg", True
        if head[:4] == b"RIFF" and head[8:12] == b"WEBP":
            return kind, "image/webp", True
        return kind, "image?", False
    if kind == "video":
        # mp4/mov：ftyp box（偏移 4）
        if head[4:8] == b"ftyp":
            return kind, f"video/{head[8:12].decode('ascii', 'replace').strip()}", True
        return kind, "video?", False
    if kind == "mesh":
        if head[:4] == b"glTF":
            return kind, "model/gltf-binary", True
        if head[:3].lower() == b"ply":
            return kind, "mesh/ply", True
        if head.startswith(b"solid"):
            return kind, "model/stl-ascii", True
        if len(head) >= 84:  # 二进制 STL：80B 头 + u32 三角数（大小自洽在抽帧/构建层校验）
            return kind, "model/stl-binary", True
        if ext == ".gltf" and head.lstrip()[:1] == b"{":
            return kind, "model/gltf-json", True  # glTF JSON 文本形态
        if re.search(rb"\b(v(t|n)? [-\d]|\bf \d|mtllib|usemtl)", head):
            return kind, "model/obj", True  # obj 文本形态（头几行常是 # 注释）
        return kind, "model?", False
    if kind == "ulog":
        return kind, "px4/ulog", head.startswith(_ULOG_MAGIC)
    if kind == "log_bag":
        return kind, "application/x-mcap", head.startswith(_MCAP_MAGIC)
    if kind == "archive":
        if ext == ".7z":
            return kind, "application/x-7z-compressed", head[:6] == b"7z\xbc\xaf\x27\x1c"
        if head[:4] in (b"PK\x03\x04", b"PK\x05\x06"):
            return kind, "application/zip", True
        return kind, "application/zip?", False
    if kind == "rar":
        return kind, "application/x-rar", head[:6] == b"Rar!\x1a\x07"
    if kind == "usd":
        # crate(usd) 魔数 PXR-USDC；usdz 是 zip 容器；usda 文本变体软过
        if head[:8] == b"PXR-USDC":
            return kind, "model/usd-crate", True
        if head[:4] == b"PK\x03\x04" or head[:6] == b"#usda ":
            return kind, "model/usd", True
        return kind, "model/usd?", False
    if kind == "hdf5":
        return kind, "application/x-hdf5", head.startswith(b"\x89HDF\r\n\x1a\n")
    if kind == "pointcloud":
        if head[:3].lower() == b"ply":
            return kind, "cloud/ply", True  # 点/面裁决在 classify_ply
        return kind, f"cloud{ext}", True  # las/e57/pcd 不引解析栈，L0 登记不做内容强校验
    if kind == "label":
        head_text = head.decode("utf-8", "replace")
        if head_text.lstrip().startswith("{") and ("images" in head_text or "annotations" in head_text):
            return kind, "label/coco", True
        if re.match(r"^\s*\d(\.\d+)?\s", head_text) or head_text.lstrip() == "":
            return kind, "label/yolo-seg", True
        return kind, "text?", False
    # telemetry
    if ext == ".json":
        head_text = head.decode("utf-8", "replace").lstrip()
        if head_text.startswith("{") or head_text.startswith("["):
            # COCO 标注与遥测 json 同扩展名——COCO 特征键裁决（票 101 契约表 #9/#12）
            if '"categories"' in head_text or '"annotations"' in head_text:
                return "label", "label/coco", True
            return kind, "application/json", True
        return kind, "json?", False
    if ext == ".csv":
        head_text = head.decode("utf-8", "replace")
        first_line = head_text.splitlines()[0] if head_text.splitlines() else ""
        return kind, "text/csv", ("," in first_line)
    return kind, f"unknown{ext}", False


def classify_ply(path: Path) -> str:
    """PLY 二分：有 faces 元素 → mesh（走 scene_import 全链）；纯点 → pointcloud（L0）。"""
    try:
        with path.open("rb") as f:
            header = f.read(4096).decode("ascii", "replace")
    except OSError:
        return "pointcloud"
    return _ply_kind_from_header(header)


def _ply_kind_from_header(header: str) -> str:
    if not header.startswith("ply"):
        return "pointcloud"
    header = header.split("end_header", 1)[0]
    if re.search(r"element\s+faces?\s+\d+", header):
        return "mesh"
    return "pointcloud"


def classify_file(path: Path, head: bytes) -> tuple[str, str, bool]:
    """落地文件的最终 kind/sniffed/trusted（PLY 点/面、COCO/遥测 json 裁决收口，
    upload 与解压路由同口径）。"""
    ext = path.suffix.lower()
    kind, sniffed, trusted = sniff(head, ext)
    if ext == ".ply" and kind == "mesh" and trusted:
        kind = classify_ply(path)
        sniffed = f"{'mesh' if kind == 'mesh' else 'cloud'}/ply"
    if ext == ".json" and kind == "telemetry" and trusted:
        # COCO 特征键可能超出 64B head——补读 4KB 裁决（遥测 json 无此键，维持 telemetry）
        try:
            probe = (head + path.open("rb").read(4096)).decode("utf-8", "replace")
        except OSError:
            probe = head.decode("utf-8", "replace")
        if '"annotations"' in probe or '"categories"' in probe:
            kind, sniffed = "label", "label/coco"
    return kind, sniffed, trusted


def _safe_name(filename: str) -> str:
    """上传文件名防呆：去目录成分/控制字符，空名兜底。"""
    name = PurePosixPath(filename.replace("\\", "/")).name
    name = re.sub(r"[\x00-\x1f<>:\"|?*]", "_", name).strip().lstrip(".")
    return name or "unnamed"


class StagedWriter:
    """流式落盘 + sha256/size 边写边算；finish() 嗅探裁决，不符/超限删档并抛 ValueError。

    用法（async 上传循环内逐块 write，本地盘 1MB 级块写耗时可忽略）。
    """

    def __init__(self, batch_dir: Path, filename: str):
        self.batch_dir = batch_dir
        name = _safe_name(filename)
        target = batch_dir / name
        if target.exists():  # 同批次重名：序号后缀，不静默覆盖
            i = 1
            while (batch_dir / f"{target.stem}_{i}{target.suffix}").exists():
                i += 1
            target = batch_dir / f"{target.stem}_{i}{target.suffix}"
        self.target = target
        self._sha = hashlib.sha256()
        self._size = 0
        self._head = b""
        self._closed = False
        self._fh = target.open("wb")

    def write(self, chunk: bytes) -> None:
        if not chunk:
            return
        if len(self._head) < 64:
            self._head = (self._head + chunk)[:64]
        self._size += len(chunk)
        if self._size > MAX_UPLOAD_BYTES:
            self.abort()
            raise ValueError(f"文件超过大小上限:{self.target.name}(>{MAX_UPLOAD_BYTES // (1 << 30)}GB)")
        self._sha.update(chunk)
        self._fh.write(chunk)

    def abort(self) -> None:
        if not self._closed:
            self._closed = True
            self._fh.close()
            self.target.unlink(missing_ok=True)

    def finish(self) -> dict:
        self._closed = True
        self._fh.close()
        kind, sniffed, trusted = classify_file(self.target, self._head)
        # 拒绝面：白名单内类型但内容不符（防伪装）。白名单外 ext → unknown 仍收（契约
        # #16 未知/其他 = L0 仅索引），label 嗅探失败也收（L2 待人工裁决，不静默丢弃）。
        if not trusted and kind not in ("label", "unknown"):
            self.abort()
            raise ValueError(f"内容与扩展名不符:{self.target.name}(嗅探 {sniffed})")
        return {"path": self.target, "rel": _rel(self.target), "name": self.target.name,
                "kind": kind, "sniffed": sniffed, "sha256": self._sha.hexdigest(),
                "size": self._size, "head": self._head}

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc is not None:
            self.abort()
        return False


def level_of(kind: str) -> str:
    if kind in LEVEL_L0_KINDS:
        return "L0"
    if kind in LEVEL_L2_KINDS:
        return "L2"
    return "L1"


# ---- 压缩包安全解压（票 101 G-05：防路径穿越） ----


def _guard_archive_name(name: str) -> bool:
    """条目名安全：拒绝绝对路径 / 上跳 / Windows 盘符。"""
    p = PurePosixPath(name.replace("\\", "/"))
    if p.is_absolute() or ".." in p.parts or (len(p.parts[0]) >= 2 and p.parts[0][1] == ":"):
        return False
    return True


def safe_extract_zip(src: Path, dest_dir: Path) -> list[Path]:
    """zip 安全解压：逐条目校验名 + 解压后位置必须仍含在 dest 内（双保险）。

    目录项/软链接跳过（不落符号链接——逃逸向量）；条目数/总字节/单文件三重上限。
    """
    out: list[Path] = []
    root = dest_dir.resolve()
    with zipfile.ZipFile(src) as zf:
        names = zf.namelist()
        if len(names) > MAX_ARCHIVE_ENTRIES:
            raise ValueError(f"压缩包条目过多:{len(names)}(>{MAX_ARCHIVE_ENTRIES})")
        total = sum(i.file_size for i in zf.infolist())
        if total > MAX_ARCHIVE_TOTAL_BYTES:
            raise ValueError(f"压缩包解压后超过大小上限:{total}(>{MAX_ARCHIVE_TOTAL_BYTES // (1 << 30)}GB)")
        for info in zf.infolist():
            if not _guard_archive_name(info.filename):
                raise ValueError(f"压缩包含不安全路径:{info.filename!r}")
            if info.file_size > MAX_ARCHIVE_ENTRY_BYTES:
                raise ValueError(f"条目超过单文件上限:{info.filename}")
            if info.is_dir():
                continue
            if (info.external_attr >> 16) & stat.S_IFLNK == stat.S_IFLNK:
                continue
            target = root / info.filename
            if not (target == root or root in target.resolve().parents):
                raise ValueError(f"解压目标越出目录:{info.filename!r}")
            target.parent.mkdir(parents=True, exist_ok=True)
            with zf.open(info) as fsrc, target.open("wb") as fdst:
                shutil.copyfileobj(fsrc, fdst)
            out.append(target)
    return out


def safe_extract_7z(src: Path, dest_dir: Path) -> list[Path]:
    """7z 安全解压（py7zr；票 101 拍板：rar 不接 unrar）。"""
    import py7zr

    root = dest_dir.resolve()
    with py7zr.SevenZipFile(src, mode="r") as zf:
        names = zf.getnames()
        if len(names) > MAX_ARCHIVE_ENTRIES:
            raise ValueError(f"压缩包条目过多:{len(names)}(>{MAX_ARCHIVE_ENTRIES})")
        for name in names:
            if not _guard_archive_name(name):
                raise ValueError(f"压缩包含不安全路径:{name!r}")
        zf.extractall(dest_dir)
    out = [p for p in root.rglob("*") if p.is_file() and not p.is_symlink()]
    total = sum(p.stat().st_size for p in out)
    if total > MAX_ARCHIVE_TOTAL_BYTES:
        raise ValueError(f"压缩包解压后超过大小上限:{total}")
    return out


def classify_directory(d: Path) -> str | None:
    """目录内容识别（单层判定，不含下探；解压根的 <name>/ 一层根目录由调用方处理）：
    YOLO data.yaml 目录 / COLMAP 数据集目录；否则 None。"""
    if not d.is_dir():
        return None
    if (d / "data.yaml").is_file():
        return "dataset_yolo"
    if (d / "images").is_dir() and (
        (d / "cameras.txt").is_file() or (d / "images.txt").is_file()
        or (d / "points3D.txt").is_file() or (d / "dslr_calibration_undistorted").is_dir()
    ):
        return "dataset_colmap"
    return None


def route_extracted(extract_dir: Path) -> dict:
    """解压目录内容路由（票 101 #15：解压 → 按内容路由）。

    优先整目录识别（YOLO/COLMAP 数据集目录 → 单个子项重链路）；否则逐文件分类
    （上限 MAX_ARCHIVE_CHILD_ITEMS，超出记数不伪造子项）。
    """
    files = [p for p in extract_dir.rglob("*") if p.is_file() and not p.is_symlink()]
    ds_kind = classify_directory(extract_dir)
    ds_path = extract_dir
    if ds_kind is None:
        subs = [p for p in extract_dir.iterdir() if p.is_dir()]
        if len(subs) == 1:
            ds_kind = classify_directory(subs[0])
            ds_path = subs[0]
    if ds_kind is not None:
        return {"dataset": {"kind": ds_kind, "path": ds_path}, "files": files}
    return {"dataset": None, "files": files}


# ---- L1 轻优化器（内联，秒级） ----


def telemetry_metrics(path: Path) -> dict:
    """csv/json 遥测 → 指标聚合（列级 min/max/mean/last + 行数/时长）。

    csv 按表头解析（数值列聚合；t/time/timestamp 列给时长）；json 顶层给结构摘要
    （dict=键集/list=长度），不递归全量。
    """
    out: dict = {"kind": "telemetry", "columns": {}}
    if path.suffix.lower() == ".json":
        if path.stat().st_size > 64 * 1024 * 1024:
            raise ValueError(f"json 超过指标聚合上限(>64MB):{path.name}——按 L0 下载使用")
        with path.open("r", encoding="utf-8", errors="replace") as f:
            data = json.load(f)
        if isinstance(data, dict):
            out["json_type"] = "object"
            out["json_keys"] = sorted(data.keys())[:64]
        elif isinstance(data, list):
            out["json_type"] = "array"
            out["json_rows"] = len(data)
        else:
            out["json_type"] = type(data).__name__
        return out
    with path.open("r", encoding="utf-8", errors="replace", newline="") as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError("csv 无表头（指标聚合需要列名）")
        stats: dict[str, list[float]] = {c: [] for c in reader.fieldnames}
        rows = 0
        truncated = False
        first_t = last_t = None
        for row in reader:
            rows += 1
            if rows > 2_000_000:
                truncated = True
                break
            for c, v in row.items():
                if c not in stats or v is None or v == "":
                    continue
                try:
                    x = float(v)
                except ValueError:
                    continue
                stats[c].append(x)
            for tc in ("t", "time", "timestamp", "time_s"):
                raw = row.get(tc)
                if raw not in (None, ""):
                    try:
                        x = float(raw)
                        first_t = x if first_t is None else first_t
                        last_t = x
                    except ValueError:
                        pass
        out["rows"] = rows
        if truncated:
            out["rows_truncated"] = True  # 诚实标记：指标基于前 200 万行
        if first_t is not None:
            out["duration_s"] = round(max(last_t - first_t, 0.0), 3)
        for c, vals in stats.items():
            if not vals:
                continue
            out["columns"][c] = {
                "min": round(min(vals), 6), "max": round(max(vals), 6),
                "mean": round(sum(vals) / len(vals), 6), "last": round(vals[-1], 6),
                "n": len(vals),
            }
    return out


def ulog_metrics(path: Path) -> dict:
    """ulog → pyulog 指标（票 101 G-06 盘活死格式）：话题清单/时长/数值话题列级统计。"""
    import numpy as np
    from pyulog import ULog

    ulog = ULog(str(path))
    duration = (ulog.last_timestamp - ulog.start_timestamp) / 1e6 if ulog.data_list else 0.0
    out: dict = {"kind": "ulog", "duration_s": round(max(duration, 0.0), 3),
                 "topics": [], "columns": {}}
    topics = sorted(ulog.data_list, key=lambda d: -len(d.data.get("timestamp", [])))
    for ds in topics[:20]:
        name = ds.name
        out["topics"].append({"name": name, "samples": len(ds.data.get("timestamp", [])),
                              "multi_id": ds.multi_id})
        for col, vals in ds.data.items():
            if col.startswith("timestamp") or not len(vals) or len(out["columns"]) >= 120:
                continue
            try:
                a = np.asarray(vals, dtype=float)
            except (TypeError, ValueError):
                continue
            out["columns"][f"{name}.{col}"] = {
                "min": round(float(a.min()), 6), "max": round(float(a.max()), 6),
                "mean": round(float(a.mean()), 6), "n": int(a.size),
            }
    return out


def extract_frames(path: Path, out_dir: Path, max_frames: int = MAX_VIDEO_FRAMES) -> list[Path]:
    """mp4/mov 抽帧（cv2；帧序列原样出图不调色——2026-10-20 内容素材不调色口径）。
    均匀抽 ≤max_frames 张（长视频不按固定 fps 洪泛）；返回帧文件列表。"""
    import cv2

    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        raise ValueError(f"视频无法打开:{path.name}")
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    if total <= 0:
        cap.release()
        raise ValueError(f"视频无帧:{path.name}")
    stride = max(1, total // max_frames)
    frames: list[Path] = []
    try:
        idx = 0
        while len(frames) < max_frames:
            want = idx * stride
            cap.set(cv2.CAP_PROP_POS_FRAMES, want)
            ok, frame = cap.read()
            if not ok:
                break
            out = out_dir / f"frame_{len(frames):04d}.jpg"
            cv2.imwrite(str(out), frame)
            frames.append(out)
            idx += 1
            if want + stride >= total:
                break
    finally:
        cap.release()
    if not frames:
        raise ValueError(f"视频抽帧为空:{path.name}")
    return frames


def default_scene_name(mesh_path: Path) -> str:
    """回流网格 → 缺省场景名（与 scene_import runner mesh 模式同形推导，两处注释互指）。"""
    stem = re.sub(r"[^a-z0-9_-]", "_", mesh_path.stem.lower()).strip("_-")
    stem = re.sub(r"_+", "_", stem) or "imported"
    return stem if re.match(r"^[a-z]", stem) else f"mesh_{stem}"


def dispatch_dataset_colmap(src_dir: Path) -> tuple[str, Path]:
    """COLMAP 目录 → 复制进 datasets/<name>（scene_reconstruct 只认 datasets/，契约不动）
    → 返回 (dataset 名, 落位目录)。已存在同名 → 后缀序号。"""
    root = Path(get_settings().project_root_win)
    name = re.sub(r"[^A-Za-z0-9_-]", "_", src_dir.name) or "backflow_ds"
    dest = root / DATASETS_ROOT / name
    i = 1
    while dest.exists():
        dest = root / DATASETS_ROOT / f"{name}_{i}"
        i += 1
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(src_dir, dest)
    return dest.name, dest
