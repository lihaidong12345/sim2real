"""票110：策略产物品类推断（修复 _scan_run_dir 硬编码 quadruped）。"""
import json
from pathlib import Path

from app.core.config import get_settings
from app.services.catalog_seed import _scan_run_dir, infer_device_kind


def test_manifest_explicit_device_kind_wins(tmp_path):
    assert infer_device_kind(tmp_path / "whatever", {"device_kind": "drone"}) == "drone"
    assert infer_device_kind(tmp_path / "whatever", {"device": "机器狗"}) == "quadruped"


def test_robot_field_maps_to_category():
    assert infer_device_kind(Path("m4_ppo_v1"), {"robot": "unitree_b2"}) == "quadruped"
    assert infer_device_kind(Path("m4_vel_go2_v1"), {"robot": "unitree_go2"}) == "quadruped"
    assert infer_device_kind(Path("m3_ring"), {"robot": "x500"}) == "drone"


def test_run_name_tokens_when_manifest_silent():
    assert infer_device_kind(Path("m4_vel_b2_v1"), {}) == "quadruped"
    assert infer_device_kind(Path("m2b_avoid_v1"), {}) == "drone"
    assert infer_device_kind(Path("m4f_battery_rtl"), {}) == "drone"


def test_fallback_is_configurable(monkeypatch):
    assert infer_device_kind(Path("unknown_run"), {}, default="drone") == "drone"
    monkeypatch.setenv("SIM2REAL_POLICY_DEFAULT_DEVICE_KIND", "drone")
    get_settings.cache_clear()
    try:
        assert infer_device_kind(Path("unknown_run"), {}) == "drone"
    finally:
        get_settings.cache_clear()


def test_scan_run_dir_uses_inference(tmp_path):
    run = tmp_path / "m3_ring_v1"
    run.mkdir()
    (run / "policy.npz").write_bytes(b"x")
    (run / "policy_manifest.json").write_text(
        json.dumps({"robot": "x500", "algo": "PPO"}), encoding="utf-8"
    )
    item = _scan_run_dir(run, "test")
    assert item is not None
    assert item["device_kind"] == "drone"
    assert item["algorithm"] == "PPO"
