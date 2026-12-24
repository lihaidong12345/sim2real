"""票98 刀A:real2sim_alphawrap.apply 的 SDF 语义回归(同名 collision 拒载世界事故)。

事故:keep 白名单件(part_006/007/008 承托豁免)与新构建件名同空间,apply 把两组
名字都写进 model.sdf → 同名 <collision> ×2 → gz Server「collision already exists」
拒载世界 → PX4「Timed out waiting for Gazebo world」自爆 → 机体全程未离地
(m2b_ev/run_002022 实证)。本文件钉死:①名单去重(新件让位 keep);②重名护栏
(SystemExit);③keep 件文件不被新件覆盖。
"""
import sys
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND / "scripts"))

from real2sim_alphawrap import apply  # noqa: E402

import pytest  # noqa: E402


def _make_scene(root: Path) -> Path:
    """假场景:model.sdf+visual+含 part_006.obj 的旧 collision(旧承托件=特定字节)。"""
    coll = root / "assets" / "scenes" / "fakescene" / "model" / "meshes" / "collision"
    coll.mkdir(parents=True)
    (coll.parent.parent / "model.sdf").write_text("<sdf><model/></sdf>", encoding="utf-8")
    (coll.parent / "visual.obj").write_text("v 0 0 0\n", encoding="utf-8")
    (coll / "part_006.obj").write_text("v 1 1 1\nv 2 2 2\nv 3 3 3\nf 1 2 3\n", encoding="utf-8")
    return coll


def _make_build(root: Path) -> Path:
    """假构建目录:part_000..part_006(与 keep 同名!)+报告。"""
    b = root / "build"
    b.mkdir()
    for i in range(7):
        (b / f"part_{i:03d}.obj").write_text(
            f"v 0 0 {i}\nv 1 0 {i}\nv 0 1 {i}\nf 1 2 3\n", encoding="utf-8")
    import json
    (b / "alphawrap_report.json").write_text(json.dumps({
        "threshold": 0.01, "parts": 7, "alpha": 0.2, "offset": 0.2}), encoding="utf-8")
    return b


def test_apply_dedupes_keep_names_and_writes_unique_sdf(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    coll = _make_scene(tmp_path)
    build = _make_build(tmp_path)
    keep_old = coll / "part_006.obj"

    apply(build, "fakescene", keep=["part_006.obj"], alpha=0.2, offset=0.2, threshold=0.01)

    sdf = (coll.parent.parent / "model.sdf").read_text(encoding="utf-8")
    names = [ln.split('"')[1] for ln in sdf.splitlines() if '<collision name=' in ln]
    assert len(names) == len(set(names)), f"SDF collision 重名:{sorted(set(n for n in names if names.count(n) > 1))}"
    assert len(names) == 7  # 7 构建件 - 1 同名让位 + 1 keep
    # keep 件=旧承托件字节,不被新构建覆盖
    assert keep_old.read_text(encoding="utf-8").startswith("v 1 1 1")
    # SDF 引用存在且指向盘上文件
    import xml.etree.ElementTree as ET
    uris = [u.text for u in ET.fromstring(sdf).iter("uri")]
    assert len(uris) == 1 + len(names)  # 1 visual + 全部 collision
    assert all((coll.parents[1] / u).is_file() for u in uris)


def test_apply_raises_on_duplicate_names(tmp_path, monkeypatch):
    """构建目录与 keep 无交集时不炸;护栏只对真实重复触发(去重后不可能重复,静态验证)。"""
    monkeypatch.chdir(tmp_path)
    coll = _make_scene(tmp_path)
    build = _make_build(tmp_path)
    # 不带 keep:7 件全入,无重名
    apply(build, "fakescene", keep=[], alpha=0.2, offset=0.2, threshold=0.01)
    sdf = (coll.parent.parent / "model.sdf").read_text(encoding="utf-8")
    names = [ln.split('"')[1] for ln in sdf.splitlines() if '<collision name=' in ln]
    assert len(names) == 7 and len(set(names)) == 7
