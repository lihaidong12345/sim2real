"""compose 里训练结果目录的挂载。

训练回放页和 YOLO 效果页读取仓库里的训练结果。后端按仓库相对路径找这些目录
（app/api/m4stats.py、app/api/yolo.py），所以每个目录都要挂到容器里同样的位置，
否则页面是空的。容器面只查看训练结果，一律只读挂载。
"""
from pathlib import Path

import yaml

BACKEND_DIR = Path(__file__).resolve().parents[1]
COMPOSE_FILE = BACKEND_DIR.parents[2] / "docker" / "compose.platform.yml"

# 仓库相对路径。scripts/migrate/pack.sh 的 --with-training 带上其中的训练结果目录。
TRAINING_DIRS = [
    "code/m4/runs",
    "code/m4/rollouts",
    "code/m4/gateway_runs",
    "code/yolo/runs",
    "code/platform/backend/app/runners/assets/m4_platform/runs",
]


def test_compose_mounts_training_dirs_read_only():
    services = yaml.safe_load(COMPOSE_FILE.read_text(encoding="utf-8"))["services"]
    volumes = services["backend"]["volumes"]
    for rel in TRAINING_DIRS:
        expected = f"../{rel}:/sim2real/{rel}:ro"
        assert expected in volumes, (rel, volumes)
