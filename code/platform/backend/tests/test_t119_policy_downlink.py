"""票 119 刀2 · 策略包下发模块单测（load 一致性校验 + deploy 依序 POST + npz-only 降级）。

httpx.MockTransport 顶替网关记录请求序，不依赖 MuJoCo/真网关。
"""
import json
from pathlib import Path

import httpx
import pytest

from app.services.policy_downlink import (
    PolicyPkgError,
    check_pkg_consistency,
    deploy_policy_pkg,
    load_policy_pkg,
)

MANIFEST = {"name": "m4_vel_t_v1", "robot": "unitree_b2", "ctrl_dt": 0.02,
            "act_scale": 0.4, "action_clip": 1.0}
RUNTIME = {"schema_version": 1, "name": "m4_vel_t_v1", "robot": "unitree_b2",
           "control": {"ctrl_dt_s": 0.02, "control_hz": 50, "act_scale": 0.4, "action_clip": 1.0}}


def _mk_run(tmp_path, with_manifest=True, with_runtime=True, runtime=None) -> Path:
    run = tmp_path / "m4_vel_t_v1"
    run.mkdir()
    (run / "policy.npz").write_bytes(b"NPZBYTES")
    if with_manifest:
        (run / "policy_manifest.json").write_text(json.dumps(MANIFEST), encoding="utf-8")
    if with_runtime:
        (run / "policy_runtime.json").write_text(json.dumps(runtime or RUNTIME), encoding="utf-8")
    return run


def _mock_gw(record: list, meta_status: int = 200) -> httpx.AsyncClient:
    def handler(request: httpx.Request) -> httpx.Response:
        record.append((request.method, request.url.path, str(request.url.params.get("name")),
                       request.content if request.url.path != "/api/v1/policy/meta" else None))
        if request.url.path == "/api/v1/policy/meta" and meta_status != 200:
            return httpx.Response(meta_status, json={"error": "not found"})
        return httpx.Response(200, json={"ok": True})

    return httpx.AsyncClient(transport=httpx.MockTransport(handler))


async def test_full_pkg_deploys_npz_then_meta(tmp_path):
    run = _mk_run(tmp_path)
    pkg = load_policy_pkg(run)
    assert pkg.manifest == MANIFEST and pkg.runtime == RUNTIME
    record: list = []
    async with _mock_gw(record) as client:
        r = await deploy_policy_pkg(client, "http://gw", pkg, deploy_name="teleop/m4_vel_t_v1")
    assert r == {"name": "teleop/m4_vel_t_v1", "deployed": ["policy.npz", "policy/meta"], "meta_sent": True,
                "gateway_deploy_sha256": None}  # 票123:stub 网关无 sha256 回执(None=对账如实 failed)
    assert [(m, p) for m, p, _, _ in record] == [
        ("POST", "/api/v1/policy/deploy"), ("POST", "/api/v1/policy/meta")]
    assert record[0][2] == "teleop/m4_vel_t_v1" and record[0][3] == b"NPZBYTES"  # npz 原始字节


async def test_npz_only_pkg_skips_meta(tmp_path):
    pkg = load_policy_pkg(_mk_run(tmp_path, with_manifest=False, with_runtime=False))
    assert pkg.manifest is None and pkg.runtime is None
    record: list = []
    async with _mock_gw(record) as client:
        r = await deploy_policy_pkg(client, "http://gw", pkg)
    assert r["meta_sent"] is False and r["deployed"] == ["policy.npz"]
    assert all(p != "/api/v1/policy/meta" for _, p, _, _ in record)  # 旧协议不发 meta


async def test_meta_404_legacy_gateway_degrades(tmp_path):
    """旧网关无 meta 端点：npz 已部署成功 → 容忍降级（npz-only 语义）。"""
    pkg = load_policy_pkg(_mk_run(tmp_path))
    record: list = []
    async with _mock_gw(record, meta_status=404) as client:
        r = await deploy_policy_pkg(client, "http://gw", pkg)
    assert r == {"name": "teleop/m4_vel_t_v1", "deployed": ["policy.npz"], "meta_sent": False,
                "gateway_deploy_sha256": None}


async def test_missing_npz_rejected(tmp_path):
    run = _mk_run(tmp_path)
    (run / "policy.npz").unlink()
    with pytest.raises(PolicyPkgError, match="策略包不存在"):
        load_policy_pkg(run)


def test_carrier_mismatch_rejected():
    rt = {**RUNTIME, "robot": "unitree_go2"}
    with pytest.raises(PolicyPkgError, match="载体不一致"):
        check_pkg_consistency(MANIFEST, rt)


def test_version_and_control_mismatch_rejected():
    with pytest.raises(PolicyPkgError, match="版本不一致"):
        check_pkg_consistency(MANIFEST, {**RUNTIME, "name": "m4_vel_other_v1"})
    rt = {**RUNTIME, "control": {**RUNTIME["control"], "action_clip": 0.5}}
    with pytest.raises(PolicyPkgError, match="action_clip"):
        check_pkg_consistency(MANIFEST, rt)


async def test_load_rejects_inconsistent_sidecars(tmp_path):
    rt = {**RUNTIME, "robot": "unitree_go2"}
    _mk_run(tmp_path, runtime=rt)
    with pytest.raises(PolicyPkgError, match="载体不一致"):
        load_policy_pkg(tmp_path / "m4_vel_t_v1")
