"""前端 public→dist 资产批量同步（票 99-S1 / 票 93）。

Vite build 会整拷 public，但运行期写入（scene_import / scene_convert / mill19 等）
只落 public；后端 :8421 的 /assets 挂 frontend/dist。runner 收尾已自动同步，
本脚本用于批量补跑与既有资产校对。

用法（backend venv，仓库根目录）:
  python code/platform/backend/scripts/sync_frontend_assets.py
"""
import sys
from pathlib import Path

_BACKEND = Path(__file__).resolve().parents[1]
if str(_BACKEND) not in sys.path:
    sys.path.insert(0, str(_BACKEND))

from app.services.frontend_assets import sync_public_to_dist  # noqa: E402

ROOT = Path(__file__).resolve().parents[4]
PUBLIC = ROOT / "code" / "platform" / "frontend" / "public"
DIST = ROOT / "code" / "platform" / "frontend" / "dist"


def main() -> int:
    if not DIST.is_dir():
        print("dist 未构建：先 cd code/platform/frontend && npm run build")
        return 1
    files = sorted(p for p in PUBLIC.rglob("*") if p.is_file())
    for src in files:
        sync_public_to_dist(ROOT, src)
    print(f"已核对 {len(files)} 个 public 资产；dist 副本就位（未变文件未重复拷贝）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
