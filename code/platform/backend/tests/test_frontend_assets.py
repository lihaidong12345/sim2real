"""票 99-S1：前端 public→dist 副本同步（票 93 收尾）+ glb no-cache。"""
from pathlib import Path

import pytest

from app.services.frontend_assets import sync_public_to_dist


def _dirs(root: Path) -> tuple[Path, Path]:
    pub = root / "code" / "platform" / "frontend" / "public" / "assets" / "replica"
    dist = root / "code" / "platform" / "frontend" / "dist" / "assets" / "replica"
    return pub, dist


def test_sync_copies_and_is_idempotent(tmp_path):
    pub, dist = _dirs(tmp_path)
    pub.mkdir(parents=True)
    dist.mkdir(parents=True)
    src = pub / "new_scene.glb"
    src.write_bytes(b"glTF-new")

    dest = sync_public_to_dist(tmp_path, src)
    assert dest == dist / "new_scene.glb"
    assert dest.read_bytes() == b"glTF-new"

    mtime = dest.stat().st_mtime_ns
    assert sync_public_to_dist(tmp_path, src) == dest
    assert dest.stat().st_mtime_ns == mtime  # 同尺寸同 mtime 不重复拷贝


def test_sync_skips_without_dist(tmp_path):
    pub, dist = _dirs(tmp_path)
    pub.mkdir(parents=True)
    src = pub / "x.glb"
    src.write_bytes(b"x")

    assert sync_public_to_dist(tmp_path, src) is None
    assert not dist.exists()


def test_sync_refuses_source_outside_public(tmp_path):
    pub, dist = _dirs(tmp_path)
    pub.mkdir(parents=True)
    dist.mkdir(parents=True)
    outside = tmp_path / "elsewhere.glb"
    outside.write_bytes(b"x")

    with pytest.raises(ValueError, match="frontend/public"):
        sync_public_to_dist(tmp_path, outside)
    assert not list(dist.iterdir())


def test_glb_static_no_cache(tmp_path):
    from fastapi import FastAPI
    from fastapi.testclient import TestClient

    from app.main import _AssetStaticFiles

    (tmp_path / "go2.glb").write_bytes(b"glTF")
    (tmp_path / "bundle-abc.js").write_text("console.log(1)")
    app = FastAPI()
    app.mount("/assets", _AssetStaticFiles(directory=tmp_path), name="assets")
    client = TestClient(app)

    r = client.get("/assets/go2.glb")
    assert r.status_code == 200
    assert r.headers["cache-control"] == "no-cache"

    r2 = client.get("/assets/bundle-abc.js")
    assert r2.status_code == 200
    assert "no-cache" not in r2.headers.get("cache-control", "")
