"""M4F 故障注入扩展测试（票据 23 批 2）——只测校验/脚本一致性/断言纯逻辑，不跑真实 SITL。"""
import importlib.util
import json
from pathlib import Path

import pytest

from app.runners import m4f
from app.services import industry

ASSETS = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4f_ext"


def _load_metrics_ext():
    spec = importlib.util.spec_from_file_location(
        "fault_metrics_ext", ASSETS / "fault_metrics_ext.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class _Ctx:
    def __init__(self, params, tokens):
        self.params = params
        self.resource_tokens = tokens
        self.lines = []

    async def log(self, message, level="info"):
        self.lines.append(message)

    async def progress(self, pct, stage=""):
        pass

    @property
    def cancelled(self):
        return False


async def test_m4f_rejects_unknown_case():
    from app.runners.m4f import run_m4f

    with pytest.raises(ValueError, match="case"):
        await run_m4f(_Ctx({"case": "nonsense"}, ["gz-14540"]))


async def test_m4f_requires_gz_token():
    from app.runners.m4f import run_m4f

    with pytest.raises(ValueError, match="gz-14540"):
        await run_m4f(_Ctx({"case": "gps"}, []))


def test_m4f_case_pool():
    assert m4f.BASE_CASES == ("gps", "motor", "battery", "mag", "baro", "rc_loss", "battery_rtl")
    assert m4f.CASES[-1] == "all"
    assert m4f.M4F_EXT_SCRIPT_REL.endswith("assets/m4f_ext/run_m4f_ext.sh")


def test_m4f_ext_scripts_present_and_consistent():
    fly = (ASSETS / "fly_fault_case_ext.py").read_text(encoding="utf-8")
    run = (ASSETS / "run_m4f_ext.sh").read_text(encoding="utf-8")
    assert (ASSETS / "fault_metrics_ext.py").is_file()
    for c in m4f.BASE_CASES:
        assert f'"{c}"' in fly, f"fly 脚本缺 case {c}"
        assert c in run, f"run 脚本缺 case {c}"
    # 双时钟与 failsafe 断言要素在位
    assert "status_texts" in fly and "set_manual_control_input" in fly
    assert "SYS_FAILURE_EN 1" in run and "param save" in run
    assert "COM_LOW_BAT_ACT 3" in run and "COM_RC_LOSS_T 2.0" in run and "EKF2_MAG_TYPE 5" in run


def test_m4f_ext_param_preset_covers_all_cases():
    """每轮全量钉扎防污染：默认段 + 用例覆盖段 + save 均存在。"""
    run = (ASSETS / "run_m4f_ext.sh").read_text(encoding="utf-8")
    for p in ("EKF2_GPS_CTRL 7", "COM_RC_IN_MODE 1", "EKF2_MAG_TYPE 0", "EKF2_BARO_CTRL 1",
              "COM_RC_LOSS_T 0.5", "NAV_RCL_ACT 2", "COM_RCL_EXCEPT 0", "COM_LOW_BAT_ACT 0"):
        assert p in run
    assert run.count('echo "param save"') == 1  # preset_params 单一定义处


def test_metrics_ext_assertion_pure_logic():
    mod = _load_metrics_ext()

    def mk(events, outcome, texts, failsafe_ever=True, case="rc_loss", nav_rtl=False):
        ulog = {"failsafe_ever": failsafe_ever,
                "nav_state_changes": [(28.9, 14), (57.6, 5)] if nav_rtl else []}
        markers = [{"event": e} for e in events] + [{"event": "outcome", "value": outcome}]
        texts = [{"text": t} for t in texts]
        return mod.assert_case(case, ulog, markers, texts)

    # rc_loss：nav_state RTL(5) + failsafe + 落地（STATUSTEXT 为辅助证据）
    a = mod.assert_case("rc_loss",
                        {"failsafe_ever": True, "nav_state_changes": [(28.9, 14), (57.6, 5)]},
                        [{"event": "inject_rc_stream_stop"}, {"event": "outcome", "value": "ok"}],
                        [{"text": "Failsafe enabled: RC lost, Returning to launch"}])
    assert a["passed"] is True
    assert mod.assert_case("rc_loss", {"failsafe_ever": True, "nav_state_changes": [(28.9, 14)]},
                           [{"event": "inject_rc_stream_stop"}, {"event": "outcome", "value": "ok"}],
                           [{"text": "Returning to launch"}])["passed"] is False
    assert mk(["inject_rc_stream_stop"], "incomplete", ["Returning to launch"], True,
              nav_rtl=True)["passed"] is False
    # battery_rtl：critical 文本 + nav RTL + failsafe + 落地
    a = mod.assert_case("battery_rtl",
                        {"failsafe_ever": True, "nav_state_changes": [(28.9, 14), (60.0, 5)]},
                        [{"event": "inject_battery_off_rtl_preset"}, {"event": "outcome", "value": "ok"}],
                        [{"text": "Battery is critical"}, {"text": "Returning to launch"}])
    assert a["passed"] is True
    assert mod.assert_case("battery_rtl", {"failsafe_ever": False, "nav_state_changes": []},
                           [{"event": "outcome", "value": "ok"}],
                           [{"text": "Battery is critical"}])["passed"] is False
    # baro：注入+恢复+完成
    a = mod.assert_case("baro", {"failsafe_ever": False},
                        [{"event": "inject_baro_disable"}, {"event": "inject_baro_restore"},
                         {"event": "outcome", "value": "ok"}], [])
    assert a["passed"] is True
    # mag：预置标记 + 完成
    a = mod.assert_case("mag", {"failsafe_ever": False},
                        [{"event": "mag_preset_disabled"}, {"event": "outcome", "value": "ok"}], [])
    assert a["passed"] is True
    # v1 基线三用例：无硬断言
    for c in ("gps", "motor", "battery"):
        assert mod.assert_case(c, {}, [{"event": "outcome", "value": "ok"}], [])["passed"] is None


def test_metrics_ext_align_statustexts():
    mod = _load_metrics_ext()
    host = [{"text": "armed", "t_monotonic": 10.0, "_t0": 0.0},
            {"text": "landed", "t_monotonic": 110.0, "_t0": 0.0}]
    ulog = [{"t_rel_s": 12.0, "text": "armed"}, {"t_rel_s": 112.0, "text": "landed"}]
    res = mod.align_statustexts(host, ulog)
    assert res["paired"] == 2 and res["rate"] == 1.0 and res["rate_ok"] is True
    assert res["events"][0] == {"text": "armed", "t_host_s": 10.0, "t_sim_s": 12.0, "delta_s": 2.0}


def test_power_pack_new_fault_modes():
    pack = industry.load_pack("power_inspection")
    kinds = {(m["task_kind"], m["task_params"].get("case")) for m in pack["fault_modes"]}
    assert len(pack["fault_modes"]) == 8
    for c in ("mag", "baro", "rc_loss", "battery_rtl"):
        assert ("m4f", c) in kinds
    cov = {m["task_params"].get("case"): m["coverage"] for m in pack["fault_modes"] if m["task_kind"] == "m4f"}
    # 票据 23 收官 all 7 连跑实飞后 7 case 全部「已覆盖」(原断言 mag=待验证 为批1时点,收官漏更)
    for c in ("gps", "motor", "mag", "baro", "rc_loss", "battery_rtl"):
        assert cov[c] == "已覆盖"


def test_power_pack_json_valid():
    raw = json.loads((Path(industry.DATA_DIR) / "power_inspection.json").read_text(encoding="utf-8"))
    assert raw["summary"]["fault_modes"] == 8
