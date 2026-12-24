"""证据中心服务：浏览 `.scratch/evidence/`（v1 证据目录，平台索引不搬移，票据 08）。

文本文件预览截断，图片转 data URL；路径严格限制在证据根内（防目录穿越）。
"""
from pathlib import Path

from app.core.config import get_settings

# 票据 31：.ulog 是 PX4 二进制日志，按文本预览只会出乱码——移出 TEXT_EXTS（下载查看）
TEXT_EXTS = {".txt", ".log", ".json", ".csv", ".md", ".yaml", ".yml", ".xml"}
IMAGE_EXTS = {".png", ".jpg", ".jpeg", ".webp"}
MAX_TEXT_BYTES = 512 * 1024
MAX_IMAGE_BYTES = 3 * 1024 * 1024


def evidence_root() -> Path:
    return Path(get_settings().project_root_win) / ".scratch" / "evidence"


def _safe_join(rel: str) -> Path:
    root = evidence_root().resolve()
    p = (root / rel).resolve()
    if not (p == root or root in p.parents):
        raise ValueError("路径越出证据目录")
    return p


def _entry(p: Path, root: Path) -> dict:
    st = p.stat()
    return {
        "name": p.name,
        "rel": str(p.relative_to(root)).replace("\\", "/"),
        "is_dir": p.is_dir(),
        "size": st.st_size,
        "mtime": st.st_mtime,
    }


def list_dir(rel: str = "") -> dict:
    root = evidence_root().resolve()
    target = _safe_join(rel) if rel else root
    if not target.exists():
        raise LookupError(f"证据路径不存在: {rel}")
    dirs = sorted((p for p in target.iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime, reverse=True)
    files = sorted((p for p in target.iterdir() if p.is_file()), key=lambda p: p.stat().st_mtime, reverse=True)
    return {
        "rel": rel,
        "entries": [_entry(p, root) for p in [*dirs, *files]],
    }


def download_path(rel: str) -> Path:
    """票据 31：完整文件下载（原样回传，不经截断）；路径安全同 read_file。"""
    p = _safe_join(rel)
    if not p.is_file():
        raise LookupError(f"证据文件不存在: {rel}")
    return p


def read_file(rel: str) -> dict:
    """预览一个文件：文本截断返回；图片转 data URL；其他类型仅回元信息。"""
    p = _safe_join(rel)
    if not p.is_file():
        raise LookupError(f"证据文件不存在: {rel}")
    ext = p.suffix.lower()
    size = p.stat().st_size
    if ext in IMAGE_EXTS:
        if size > MAX_IMAGE_BYTES:
            return {"rel": rel, "kind": "image_too_large", "size": size}
        import base64

        mime = "image/png" if ext == ".png" else "image/jpeg"
        data = base64.b64encode(p.read_bytes()).decode("ascii")
        return {"rel": rel, "kind": "image", "size": size, "data_url": f"data:{mime};base64,{data}"}
    if ext in TEXT_EXTS:
        with p.open("r", encoding="utf-8", errors="replace") as f:
            content = f.read(MAX_TEXT_BYTES + 1)
        return {
            "rel": rel,
            "kind": "text",
            "size": size,
            "truncated": len(content) > MAX_TEXT_BYTES,
            "content": content[:MAX_TEXT_BYTES],
        }
    return {"rel": rel, "kind": "binary", "size": size}
