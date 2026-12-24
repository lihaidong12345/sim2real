"""票50 回归:碰撞体叠加图层服务——tmp_path 造假场景的分类/安全校验 + 真仓 hotel 冒烟。

分类口径(scene_import_build.py):保留=part_*/shell_*,停用=airfiller_*。
"""

import pytest

from app.services import collision_manifest


def _fake_scene(root, scene="replica_fake_0", report=True):
    col = root / "assets" / "scenes" / scene / "model" / "meshes" / "collision"
    col.mkdir(parents=True)
    for name in ("part_000.obj", "part_001.obj", "shell_top.obj",
                 "airfiller_part_000.obj", "airfiller_part_001.obj"):
        (col / name).write_bytes(b"v 0 0 0\n")
    if report:
        # 非 obj 不入清单;报告侧车并入 manifest(票52)
        (col / "coacd_report.json").write_text(
            '{"parts": 5, "air_filler_filter": {"kept": 3, "dropped": 2, "dropped_volume_m3": 1.5},'
            ' "shell_hulls": ["shell_top.obj"]}',
            encoding="utf-8",
        )
    return col


class TestListChunks:
    def test_classification_and_counts(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        _fake_scene(tmp_path)

        m = collision_manifest.list_chunks("replica_fake_0")

        assert m["scene"] == "replica_fake_0"
        assert m["counts"] == {"kept": 3, "airfiller": 2, "total": 5}
        assert m["report"] == {"parts": 5, "kept": 3, "dropped": 2,
                               "dropped_volume_m3": 1.5, "shell_hulls": 1}
        by_name = {c["name"]: c for c in m["chunks"]}
        assert by_name["part_000.obj"]["kind"] == "kept"
        assert by_name["shell_top.obj"]["kind"] == "kept"
        assert by_name["airfiller_part_000.obj"]["kind"] == "airfiller"
        assert all(c["url"].startswith("/api/scenes/replica_fake_0/collision-file?name=")
                   for c in m["chunks"])

    def test_missing_collision_dir_404(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        (tmp_path / "assets" / "scenes" / "bare_scene").mkdir(parents=True)
        with pytest.raises(LookupError):
            collision_manifest.list_chunks("bare_scene")

    def test_no_report_sidecar_returns_none(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        _fake_scene(tmp_path, report=False)
        assert collision_manifest.list_chunks("replica_fake_0")["report"] is None

    def test_bad_scene_name_422(self):
        with pytest.raises(ValueError):
            collision_manifest.list_chunks("../etc")
        with pytest.raises(ValueError):
            collision_manifest.list_chunks("")


class TestFilePath:
    def test_roundtrip(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        _fake_scene(tmp_path)
        p = collision_manifest.file_path("replica_fake_0", "part_000.obj")
        assert p.is_file() and p.name == "part_000.obj"

    def test_traversal_rejected(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        _fake_scene(tmp_path)
        for bad in ("..%2F..%2Fsecret.obj", "a/b.obj", "a\\b.obj", "secret.txt", ".obj"):
            with pytest.raises(ValueError):
                collision_manifest.file_path("replica_fake_0", bad)

    def test_missing_file_404(self, tmp_path, monkeypatch):
        monkeypatch.setattr(collision_manifest.scene_registry, "project_root", lambda: tmp_path)
        _fake_scene(tmp_path)
        with pytest.raises(LookupError):
            collision_manifest.file_path("replica_fake_0", "nope.obj")


class TestRealRepo:
    def test_hotel_manifest_smoke(self):
        """真仓 hotel:15 part(kept) + 6 shell(kept) + 26 airfiller(C33 实况口径)。"""
        m = collision_manifest.list_chunks("replica_hotel_0")
        assert m["counts"] == {"kept": 21, "airfiller": 26, "total": 47}
        kinds = {c["name"]: c["kind"] for c in m["chunks"]}
        assert kinds["airfiller_part_000.obj"] == "airfiller"
        assert sum(1 for v in kinds.values() if v == "kept") == 21
        # 票52:报告联动(hotel 实况,C33 同源)
        assert m["report"] == {"parts": 41, "kept": 15, "dropped": 26,
                               "dropped_volume_m3": 66.9, "shell_hulls": 6}
