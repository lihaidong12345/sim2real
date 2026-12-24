"""M4 runner profile 分流与策略扫描测试（票据 22 批 2）——只测校验/扫描单元，不跑真实训练。"""
import importlib.util
import json
import sys
import uuid
from pathlib import Path

import numpy as np
import pytest

from app.services.catalog_seed import _scan_run_dir, scan_policy_runs

BACKEND = Path(__file__).resolve().parents[1]


def _make_run(run_dir: Path, *, with_npz=True, manifest=None, model_zip=False):
    run_dir.mkdir(parents=True)
    if with_npz:
        np.savez(run_dir / "policy.npz", W0=np.zeros((1, 1)), b0=np.zeros(1),
                 W1=np.zeros((1, 1)), b1=np.zeros(1), W2=np.zeros((1, 1)), b2=np.zeros(1))
    if manifest is not None:
        (run_dir / "policy_manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    if model_zip:
        (run_dir / "model.zip").write_bytes(b"zip")
    return run_dir


def test_scan_run_dir_full(tmp_path):
    rd = _make_run(tmp_path / "m4_vel_b2_v1",
                   manifest={"robot": "unitree_b2", "task": "velocity-tracking"})
    item = _scan_run_dir(rd, "m4-platform-velocity")
    assert item["name"] == "m4_vel_b2_v1"
    assert item["algorithm"] == "PPO"  # manifest 无 algo 字段时默认
    assert item["device_kind"] == "quadruped"
    assert item["meta"]["origin"] == "m4-platform-velocity"
    assert item["meta"]["manifest"]["robot"] == "unitree_b2"
    assert item["meta"]["model_zip"] is None


def test_scan_run_dir_rejects_missing_npz_and_bad_manifest(tmp_path):
    empty = tmp_path / "empty_run"
    empty.mkdir()
    assert _scan_run_dir(empty, "m4-run") is None
    bad = _make_run(tmp_path / "bad_manifest", with_npz=True)
    (bad / "policy_manifest.json").write_text("{not json", encoding="utf-8")
    item = _scan_run_dir(bad, "m4-run")
    assert item is not None and item["meta"]["manifest"] == {}


def test_scan_policy_runs_includes_platform_dir(tmp_path, monkeypatch):
    """两个根目录都进扫描；origin 分别标注（m4-run / m4-platform-velocity）。"""
    real_layout = tmp_path / "root"
    _make_run(real_layout / "code" / "m4" / "runs" / "m4_ppo_v1", with_npz=True)
    _make_run(real_layout / "code" / "platform" / "backend" / "app" / "runners" / "assets"
              / "m4_platform" / "runs" / "m4_vel_go2_v1",
              manifest={"robot": "unitree_go2", "task": "velocity-tracking"})
    monkeypatch.setattr("app.services.catalog_seed.get_settings",
                        lambda: type("S", (), {"project_root_win": str(real_layout)})())
    items = scan_policy_runs()
    names = {i["name"]: i["meta"]["origin"] for i in items}
    assert names == {"m4_ppo_v1": "m4-run", "m4_vel_go2_v1": "m4-platform-velocity"}


class _Ctx:
    def __init__(self, params, tokens):
        self.params = params
        self.resource_tokens = tokens
        self.lines = []
        # 训练遥测循环按 task_id 发布。排在前面且有测试启动过应用时 telemetry_hub 已就位，
        # runner 会走到这条路径，替身缺了它就报 AttributeError
        self.task_id = uuid.uuid4()

    async def log(self, message, level="info"):
        self.lines.append(message)

    async def progress(self, pct, stage=""):
        pass

    @property
    def cancelled(self):
        return False


async def test_m4_velocity_rejects_unknown_robot():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="robot"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "g1"}, ["gpu"]))


async def test_m4_velocity_rejects_bad_steps():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="训练步数"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2", "steps": 100}, ["gpu"]))


async def test_m4_velocity_requires_gpu_token():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="gpu"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2"}, []))


async def test_m4_default_rejects_bad_steps_and_gpu():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="训练步数"):
        await run_m4(_Ctx({"profile": "default", "steps": 10}, ["gpu"]))
    with pytest.raises(ValueError, match="gpu"):
        await run_m4(_Ctx({"profile": "default", "steps": 400_000}, []))


# ---- 票 111：seed / 训练配置前置校验（fail-fast 于任务发起，训练子进程未启动）----

async def test_m4_velocity_rejects_bad_seed():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="seed"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2", "seed": -1}, ["gpu"]))
    with pytest.raises(ValueError, match="seed"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2", "seed": "x"}, ["gpu"]))


async def test_m4_velocity_rejects_out_of_bounds_reward():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="训练配置校验失败"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2",
                           "reward": {"w_track_lin": -0.5}}, ["gpu"]))
    with pytest.raises(ValueError, match="同时为 0"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2",
                           "reward": {"w_track_lin": 0, "w_track_ang": 0}}, ["gpu"]))


async def test_m4_velocity_rejects_bad_feature_probs_dr_lr():
    from app.runners.m4 import run_m4

    with pytest.raises(ValueError, match="未知地形"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2",
                           "feature_probs": {"flats": 1.0}}, ["gpu"]))
    with pytest.raises(ValueError, match="区间倒置"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2",
                           "dr": {"pd": [1.2, 0.8]}}, ["gpu"]))
    with pytest.raises(ValueError, match="learning_rate"):
        await run_m4(_Ctx({"profile": "velocity", "robot": "b2",
                           "learning_rate": 0.5}, ["gpu"]))


async def test_m4_wrapper_script_follows_platform(monkeypatch):
    """两个 profile 的包装层：Windows 走 powershell -File，Linux 宿主走同参数名的 bash 版；
    包装脚本之后的 argv 两个平台相同。"""
    from app.core import runtime
    from app.runners import m4 as m4mod

    class _Sentinel(Exception):
        pass

    seen: dict = {}

    async def _fake_run_command(ctx, argv, timeout_s=0):
        seen["argv"] = argv
        raise _Sentinel

    monkeypatch.setattr(m4mod, "run_command", _fake_run_command)
    params = {"velocity": {"profile": "velocity", "robot": "b2", "steps": 60_000},
              "default": {"profile": "default", "steps": 60_000}}
    for linux in (False, True):
        monkeypatch.setattr(runtime, "is_native_linux_host", lambda linux=linux: linux)
        # Linux 的 default profile 用平台自持脚本（v1 没有 run_m4.ps1 的 bash 版），文件名不同
        names = ({"velocity": "run_velocity.sh", "default": "m4_default.sh"} if linux
                 else {"velocity": "run_velocity.ps1", "default": "run_m4.ps1"})
        for profile in ("velocity", "default"):
            with pytest.raises(_Sentinel):
                await m4mod.run_m4(_Ctx(params[profile], ["gpu"]))
            argv = seen["argv"]
            prefix = 2 if linux else 5
            script = Path(argv[prefix - 1])
            assert script.is_file() and script.name == names[profile], script
            expected = ["bash", str(script)] if linux else \
                ["powershell", "-ExecutionPolicy", "Bypass", "-File", str(script)]
            assert argv[:prefix] == expected
            assert argv[argv.index("-Steps") + 1] == "60000"


async def test_m4_velocity_valid_cfg_passes_seed_and_cfg_b64(monkeypatch):
    """合法配置应通过前置校验并以 -Seed/-CfgB64 进 argv；b64 载荷回读 = 已定值配置。"""
    import base64
    import json

    from app.runners import m4 as m4mod

    class _Sentinel(Exception):
        pass

    captured: dict = {}

    async def _fake_run_command(ctx, argv, timeout_s=0):
        captured["argv"] = argv
        raise _Sentinel

    monkeypatch.setattr(m4mod, "run_command", _fake_run_command)
    with pytest.raises(_Sentinel):
        await m4mod.run_m4(_Ctx({"profile": "velocity", "robot": "b2", "seed": 42,
                                 "feature_probs": {"flat": 1.0},
                                 "reward": {"w_track_lin": 1.5},
                                 "dr": {"friction": None, "mass": None, "pd": None, "torque": None},
                                 "learning_rate": 0.001}, ["gpu"]))
    argv = captured["argv"]
    assert argv[argv.index("-Seed") + 1] == "42"
    cfg = json.loads(base64.b64decode(argv[argv.index("-CfgB64") + 1]).decode("utf-8"))
    assert cfg["feature_probs"] == {"flat": 1.0}
    assert cfg["reward"]["w_track_lin"] == 1.5  # 未提项保持默认
    assert cfg["reward"]["w_track_ang"] == 0.5
    # 票 197：dr 键集扩至七轴——三补件缺省 None 随 parse_cfg 显式化（语义零变化）
    # 票 189 刀 21：f1_p 开关缺省 1.0（恒开 = 既有路径零变化）
    # 票 189 刀 37：mirror_p 开关缺省 0.0（恒关不抽 = 既有路径零变化）
    # 票 189 刀 47：mirror_sched 课程退火 schedule 缺省 None（零回调零推送 = 零变化）
    assert cfg["dr"] == {"friction": None, "mass": None, "pd": None, "torque": None,
                         "com": None, "armature": None, "frictionloss": None,
                         "f1_p": 1.0, "mirror_p": 0.0, "mirror_sched": None}
    assert cfg["learning_rate"] == 0.001


async def test_m4_velocity_default_params_no_cfg_payload(monkeypatch):
    """未传配置时 argv 不带 -CfgB64（默认路径零开销），-Seed 恒传（缺省 0 = 既有行为）。"""
    from app.runners import m4 as m4mod

    class _Sentinel(Exception):
        pass

    captured: dict = {}

    async def _fake_run_command(ctx, argv, timeout_s=0):
        captured["argv"] = argv
        raise _Sentinel

    monkeypatch.setattr(m4mod, "run_command", _fake_run_command)
    with pytest.raises(_Sentinel):
        await m4mod.run_m4(_Ctx({"profile": "velocity", "robot": "go2", "steps": 60_000}, ["gpu"]))
    argv = captured["argv"]
    assert "-CfgB64" not in argv
    assert argv[argv.index("-Seed") + 1] == "0"
