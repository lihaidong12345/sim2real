"""票 119 刀1 · policy_runtime.json 产物测试（builder 轻模块 + 现役 run 回填一致性）。

builder 只依赖轻模块（policy_runtime ← cmds/robots，无 mujoco），importlib 按路径加载
（同 test_m4_platform.py 约定）；盘上现役 run 的回填文件做 manifest/机器人定义一致性断言。
"""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[4]
M4P = ROOT / "code" / "platform" / "backend" / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:  # policy_runtime import 兄弟模块（cmds/robots），需包目录在 path
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"t119_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"t119_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def pr():
    return _load("policy_runtime")


@pytest.fixture(scope="module")
def robots():
    return _load("robots")


CASES = {
    "b2": dict(kp=[150.0, 300.0, 400.0] * 4, kd=[5.0, 8.0, 8.0] * 4, fall_z=0.18, title="unitree_b2"),
    "go2": dict(kp=[40.0, 80.0, 120.0] * 4, kd=[2.0, 4.0, 5.0] * 4, fall_z=0.12, title="unitree_go2"),
}


@pytest.mark.parametrize("key", ["b2", "go2"])
def test_builder_fields_from_authoritative_sources(pr, robots, key):
    """字段值=今日硬编码口径（gateway 0.02 循环 / env act_scale / cmds 适配域 / robots PD）。"""
    rt = pr.build_policy_runtime(key, f"m4_vel_{key}_v1")
    r = robots.get_robot(key)
    assert rt["schema_version"] == pr.SCHEMA_VERSION == 1
    assert rt["robot"] == r.title == CASES[key]["title"]
    assert rt["name"] == f"m4_vel_{key}_v1"
    assert rt["control"] == {"ctrl_dt_s": 0.02, "control_hz": 50, "act_scale": 0.4, "action_clip": 1.0}
    assert rt["command"]["axes"] == ["vx", "vy", "wyaw"]
    assert rt["command"]["cmd_low"] == [0.0, -0.4, -0.6]
    assert rt["command"]["cmd_high"] == [1.0, 0.4, 0.6]
    assert rt["joint_pd"]["kp"] == CASES[key]["kp"]
    assert rt["joint_pd"]["kd"] == CASES[key]["kd"]
    assert len(rt["joint_pd"]["joint_order"]) == 12
    assert rt["joint_pd"]["carrier_only"] is True  # 只随包携带，不改仿真 PD（票 119 边界）
    assert rt["safety"] == {"watchdog_timeout_s": 0.5, "fence_default_m": 0.0, "max_task_s": 30.0,
                            "fall_z_m": CASES[key]["fall_z"], "fall_tilt_deg": 50.0}
    assert rt["io"]["obs_layout_ref"] == "policy_manifest.json#obs_layout"  # 不重复定义布局


@pytest.mark.parametrize("key", ["b2", "go2"])
def test_backfilled_runs_consistent_with_manifest(key):
    run = M4P / "runs" / f"m4_vel_{key}_v1"
    mf, rt_path = run / "policy_manifest.json", run / "policy_runtime.json"
    if not mf.is_file() or not rt_path.is_file():
        pytest.skip("现役 run 产物不在盘上（未回填）")
    manifest = json.loads(mf.read_text(encoding="utf-8"))
    runtime = json.loads(rt_path.read_text(encoding="utf-8"))
    assert runtime["name"] == manifest["name"]
    assert runtime["robot"] == manifest["robot"]
    assert runtime["control"]["ctrl_dt_s"] == manifest["ctrl_dt"]
    assert runtime["control"]["act_scale"] == manifest["act_scale"]
    assert runtime["control"]["action_clip"] == manifest["action_clip"]
    dom = manifest["cmd_domain"]
    axes = ("vx", "vy", "wyaw")
    assert runtime["command"]["cmd_low"] == [dom[a][0] for a in axes]
    assert runtime["command"]["cmd_high"] == [dom[a][1] for a in axes]
