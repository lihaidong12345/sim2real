"""票 119 刀4 · 策略中心 runtime 侧车暴露（scan 读取 + 已存在行 meta 刷新保留 deploys）。"""
import json
import uuid

import pytest
from sqlalchemy import delete

from app.models import Policy

pytestmark = pytest.mark.asyncio


def _mk_run(tmp_path, with_runtime=True):
    run = tmp_path / "m4_vel_t_v1"
    run.mkdir()
    (run / "policy.npz").write_bytes(b"x")
    (run / "policy_manifest.json").write_text(
        json.dumps({"name": "m4_vel_t_v1", "robot": "unitree_b2"}), encoding="utf-8")
    if with_runtime:
        (run / "policy_runtime.json").write_text(
            json.dumps({"schema_version": 1, "robot": "unitree_b2",
                        "control": {"ctrl_dt_s": 0.02, "control_hz": 50}}), encoding="utf-8")
    return run


def test_scan_run_dir_exposes_runtime(tmp_path):
    from app.services.catalog_seed import _scan_run_dir
    item = _scan_run_dir(_mk_run(tmp_path), "test")
    assert item["meta"]["runtime"]["schema_version"] == 1
    assert item["meta"]["runtime"]["control"]["control_hz"] == 50
    assert item["meta"]["manifest"]["robot"] == "unitree_b2"  # manifest 展示不回归


def test_scan_run_dir_runtime_absent_is_none(tmp_path):
    from app.services.catalog_seed import _scan_run_dir
    item = _scan_run_dir(_mk_run(tmp_path, with_runtime=False), "test")
    assert item["meta"]["runtime"] is None
    assert "manifest" in item["meta"]


async def test_ensure_policies_refreshes_meta_but_keeps_deploys(tmp_path, monkeypatch):
    """票119：旧 run 已入库（无 runtime）→ 盘上回填后重扫，meta.runtime 出现且 deploys 保留。"""
    from app.core.db import create_engine, make_session_factory
    from app.services import catalog_seed

    item = catalog_seed._scan_run_dir(_mk_run(tmp_path), "test")
    monkeypatch.setattr(catalog_seed, "scan_policy_runs", lambda: [item])
    engine = create_engine()
    sf = make_session_factory(engine)
    row_id = uuid.uuid4()
    try:
        async with sf() as session:
            await session.execute(delete(Policy).where(Policy.name == item["name"]))
            await session.commit()
        # 第一轮：入库（无 runtime 的旧 meta，带一条 deploy 登记）
        legacy_meta = dict(item["meta"])
        legacy_meta.pop("runtime")
        legacy_meta["deploys"] = [{"gateway": "mock-8420", "at": "2026-10-24 00:00:00"}]
        async with sf() as session:
            session.add(Policy(id=row_id, name=item["name"], algorithm="PPO",
                               device_kind="quadruped", checkpoint_path=item["checkpoint_path"],
                               meta=legacy_meta))
            await session.commit()
        # 第二轮：盘上出现 runtime → 刷新
        async with sf() as session:
            rows = await catalog_seed.ensure_policies(session)
            row = next(p for p in rows if p.name == item["name"])
            assert row.meta["runtime"]["schema_version"] == 1
            assert row.meta["deploys"] == legacy_meta["deploys"]  # 登记不覆盖
    finally:
        async with sf() as session:
            await session.execute(delete(Policy).where(Policy.name == item["name"]))
            await session.commit()
        await engine.dispose()
