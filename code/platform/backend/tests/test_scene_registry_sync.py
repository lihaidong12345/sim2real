"""票据 29 回归：local Replica 副本被平台重建条目取代——扫描跳过 + 同步迁移保留字段后清理旧行。"""

from sqlalchemy import delete

from app.models import SceneAsset
from app.services import scene_registry


class TestSupersededScan:
    def test_scan_real_repo_dedup(self):
        entries = scene_registry.scan_all()
        names = {e["name"] for e in entries}
        assert "replica_office_0" in names  # 平台重建条目在
        assert "Replica office_0" not in names  # local 副本不再注册
        assert "Replica hotel_0" not in names
        assert scene_registry.PROCEDURAL_CORRIDOR in names
        assert any(e["status"] == "raw" for e in entries)

    def test_not_superseded_when_no_recon(self, tmp_path, monkeypatch):
        monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
        rep = tmp_path / "datasets" / "replica" / "office_0"
        rep.mkdir(parents=True)
        (rep / "mesh.ply").write_bytes(b"x")
        entries = scene_registry.scan_replica_datasets()
        assert [e["name"] for e in entries] == ["Replica office_0"]

    def test_superseded_by_recon_dir(self, tmp_path, monkeypatch):
        monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
        rep = tmp_path / "datasets" / "replica" / "office_0"
        rep.mkdir(parents=True)
        (rep / "mesh.ply").write_bytes(b"x")
        (tmp_path / "assets" / "scenes" / "replica_office_0").mkdir(parents=True)
        assert scene_registry.scan_replica_datasets() == []


class TestSyncMigration:
    async def test_local_row_migrated_then_removed(self, stack):
        """旧 local 行的 GLM① 标注等保留字段迁入重建条目（不覆盖已有值），随后旧行删除。"""
        async with stack.sf() as session:
            await session.execute(delete(SceneAsset))
            session.add(
                SceneAsset(
                    name="Replica office_0",
                    source="local",
                    path="datasets/replica/office_0",
                    status="ready",
                    meta={
                        "renderer": "replica",
                        "glb": "/assets/replica/visual.glb",
                        "ai_annotation": {"annotation": {"summary": "办公场景"}, "applied_at": "t0"},
                        "material_bindings": {"wood": "friction=0.8"},
                    },
                )
            )
            session.add(
                SceneAsset(
                    name="replica_office_0",
                    source="reconstructed",
                    path="assets/scenes/replica_office_0",
                    status="ready",
                    meta={"renderer": "replica", "glb": "/assets/replica/replica_office_0.glb"},
                )
            )
            await session.commit()

        async with stack.sf() as session:
            rows = await scene_registry.sync_scene_assets(session)

        names = {r.name for r in rows}
        assert "Replica office_0" not in names
        target = next(r for r in rows if r.name == "replica_office_0")
        assert target.meta["ai_annotation"]["annotation"]["summary"] == "办公场景"
        assert target.meta["material_bindings"] == {"wood": "friction=0.8"}
        assert target.meta["glb"] == "/assets/replica/replica_office_0.glb"  # 扫描基座值不被迁移覆盖

    async def test_local_annotation_not_overwritten_by_recon(self, stack):
        """重建条目已有标注时迁移不覆盖（双向以既有值为准）。"""
        async with stack.sf() as session:
            await session.execute(delete(SceneAsset))
            session.add(
                SceneAsset(
                    name="Replica hotel_0",
                    source="local",
                    path="datasets/replica/hotel_0",
                    status="ready",
                    meta={"renderer": "replica", "glb": "/assets/replica/hotel_0.glb", "ai_annotation": {"annotation": {"summary": "旧"}}},
                )
            )
            session.add(
                SceneAsset(
                    name="replica_hotel_0",
                    source="reconstructed",
                    path="assets/scenes/replica_hotel_0",
                    status="ready",
                    meta={"renderer": "replica", "glb": "/assets/replica/replica_hotel_0.glb", "ai_annotation": {"annotation": {"summary": "新"}}},
                )
            )
            await session.commit()

        async with stack.sf() as session:
            rows = await scene_registry.sync_scene_assets(session)

        assert "Replica hotel_0" not in {r.name for r in rows}
        target = next(r for r in rows if r.name == "replica_hotel_0")
        assert target.meta["ai_annotation"]["annotation"]["summary"] == "新"

    async def test_unsuperseded_local_kept_but_marked_missing(self, stack):
        """无对应重建条目的 local 行保留不删，但扫描不覆盖（目录不存在）→ 标 missing（票据 32）。"""
        async with stack.sf() as session:
            await session.execute(delete(SceneAsset))
            session.add(
                SceneAsset(
                    name="Replica room_9",
                    source="local",
                    path="datasets/replica/room_9",
                    status="ready",
                    meta={"renderer": "replica", "glb": "/assets/replica/room_9.glb"},
                )
            )
            await session.commit()

        async with stack.sf() as session:
            rows = await scene_registry.sync_scene_assets(session)

        row = next(r for r in rows if r.name == "Replica room_9")
        assert row.status == "missing"  # 行保留、标注产物缺失

    async def test_missing_row_recovers_when_scan_returns(self, stack, tmp_path, monkeypatch):
        """目录恢复后（扫描重新覆盖）missing 行自动回 ready（upsert 刷新 status）。"""
        monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
        rep = tmp_path / "datasets" / "replica" / "room_9"
        rep.mkdir(parents=True)
        (rep / "mesh.ply").write_bytes(b"x")
        pub = tmp_path / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
        pub.mkdir(parents=True)
        (pub / "room_9.glb").write_bytes(b"glb")

        async with stack.sf() as session:
            await session.execute(delete(SceneAsset))
            session.add(
                SceneAsset(
                    name="Replica room_9",
                    source="local",
                    path="datasets/replica/room_9",
                    status="missing",
                    meta={"renderer": "replica", "glb": "/assets/replica/room_9.glb"},
                )
            )
            await session.commit()

        async with stack.sf() as session:
            rows = await scene_registry.sync_scene_assets(session)

        row = next(r for r in rows if r.name == "Replica room_9")
        assert row.status == "ready"  # 扫描恢复 → 自动回 ready
