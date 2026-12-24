#!/usr/bin/env python3
"""用当前 build_world_sdf 模板重写 assets/scenes/<scene>/worlds/<scene>.sdf。

C33/票39：world 模板新增 PosePublisher 插件（GT 位姿发布，ev_pose_node 数据源）后，
对已入库场景按模板重生成 world——不动 model/碰撞/flight_plan/meta（那些走完整
scene_import 管线）。模板与资产保持同源：本脚本是模板→资产的唯一重写路径，禁止手改 world。

用法（backend venv）:
    python scripts/regen_scene_worlds.py              # 全部 ready 场景
    python scripts/regen_scene_worlds.sce hotel office  # 指定场景
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts import scene_import_build as build  # noqa: E402


def main() -> int:
    scenes_root = Path(__file__).resolve().parents[4] / "assets" / "scenes"
    wanted = [a for a in sys.argv[1:] if not a.startswith("-")]
    names = wanted or sorted(p.name for p in scenes_root.iterdir() if p.is_dir())
    changed = 0
    for name in names:
        world_path = scenes_root / name / "worlds" / f"{name}.sdf"
        if not world_path.is_file():
            print(f"[skip] {name}: {world_path.name} 不存在（非 scene_import 产物）")
            continue
        world_path.write_text(build.build_world_sdf(name, name), encoding="utf-8")
        changed += 1
        print(f"[ok] {name}: world 已按模板重写")
    print(f"done, {changed}/{len(names)} 个 world 已重写")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
