"""前端静态资产 dist 同步（票 93 / 票 99-S1）。

三副本口径：`assets/scenes/<scene>/` 是源，`frontend/public` 是前端源资产，
`frontend/dist` 是后端静态托管副本（`app.main` 把 `/assets` 挂到 `dist/assets`）。
Vite build 会把 public 整拷进 dist，但 runner 运行期只写 public——新入库场景在
后端（:8421）预览 404。入库/转换收尾调用 `sync_public_to_dist` 做单文件增量同步。
"""
import shutil
from pathlib import Path

FRONTEND_REL = Path("code") / "platform" / "frontend"


def sync_public_to_dist(root: Path, src: Path) -> Path | None:
    """把 public 下的文件同步到 dist 同相对路径；返回 dist 目标。

    - `frontend/dist` 不存在（未构建）→ None，调用方记录跳过；
    - 源不在 `frontend/public` 下 → ValueError（调用方传错路径，属编程错误）；
    - 目标同尺寸同 mtime（copy2 保 mtime）→ 视为已同步，不重复拷贝。
    """
    public = (root / FRONTEND_REL / "public").resolve()
    dist = (root / FRONTEND_REL / "dist").resolve()
    try:
        rel = src.resolve().relative_to(public)
    except ValueError:
        raise ValueError(f"源不在 frontend/public 下：{src}") from None
    if not dist.is_dir():
        return None
    dest = dist / rel
    st_src = src.stat()
    if dest.is_file():
        st_dst = dest.stat()
        if st_dst.st_size == st_src.st_size and st_dst.st_mtime_ns == st_src.st_mtime_ns:
            return dest
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dest)
    return dest
