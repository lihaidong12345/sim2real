"""票71 姿态翻滚看门狗 一致性测试——纯逻辑单测 + 管线源断言，不跑 SITL。

依据（票69 seg3 实锤）：PX4 failure_detector 需持续判据，翻滚 4.5s 期间链路唯一
statustext 触发器迟到到坠机后；且 mavsdk_io 遥测四元数硬编码 identity——真实姿态
从未外流，链路侧无从看门狗。本票：真实 q 外流 + mavsdk_io 侧倾角驻留看门狗
（45°/1s，正常飞行最大倾角 26.4° 的 1.7× 裕度；ENGAGED/TRACK 状态门=介入前无
failsafe 通路）。续（gz-14540 实飞实锤）：初版倾角公式 acos(2w²−1) 是四元数旋转
总角，EKF 启动 yaw 对齐 81.4°（roll=pitch=0）被误读为倾角误停——公式改
acos(1−2(x²+y²))（机体 z 轴与竖直夹角，纯 yaw 恒 0），本文件补纯 yaw/事故回放
用例。trip 走既有 failsafe 通路（offboard.stop+land+16102 事件→桥接 F, 冻结→
脚本 FAILSAFE_ABORT exit 42，桥接与脚本零改动）。
"""
import importlib.util
import sys
from pathlib import Path

BACKEND = Path(__file__).resolve().parents[1]
M2B = BACKEND.parent.parent / "m2b"
assert (M2B / "attitude_watchdog.py").is_file(), M2B


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _q_from_tilt_deg(tilt_deg: float):
    """构造机体绕横滚轴倾斜 tilt_deg 的单位四元数 (w,x,y,z)。"""
    import math
    half = math.radians(tilt_deg) / 2.0
    return (math.cos(half), math.sin(half), 0.0, 0.0)


def _fresh(**kw):
    mod = _load("attitude_watchdog_t71", M2B / "attitude_watchdog.py")
    return mod.AttitudeWatchdog(**kw)


def test_tilt_formula_covers_inverted():
    # 倾角 = acos(1−2(x²+y²))：水平悬停 0°、90° 倾斜、倒扣 180°——覆盖全量程
    assert abs(_fresh().tilt_deg((1.0, 0, 0, 0)) - 0.0) < 1e-9
    assert abs(_fresh().tilt_deg(_q_from_tilt_deg(90.0)) - 90.0) < 1e-6
    assert abs(_fresh().tilt_deg((0.0, 1.0, 0, 0)) - 180.0) < 1e-9


def test_tilt_formula_ignores_yaw():
    # gz-14540 实锤：acos(2w²−1) 是四元数旋转总角，纯偏航全被误读为倾角——
    # EKF 启动 yaw 对齐 81.4°（roll=pitch=0，机体静止地面）驻留 1s 误停。
    # 真倾角（机体 z 轴与竖直夹角）下纯 yaw 恒 0°；pitch 与 roll 同权。
    import math

    def q_yaw(deg):
        h = math.radians(deg) / 2.0
        return (math.cos(h), 0.0, 0.0, math.sin(h))

    wd = _fresh()
    assert abs(wd.tilt_deg(q_yaw(81.4)) - 0.0) < 1e-6     # 本次事故角
    assert abs(wd.tilt_deg(q_yaw(90.0)) - 0.0) < 1e-9
    assert abs(wd.tilt_deg(q_yaw(180.0)) - 0.0) < 1e-9
    s = math.sqrt(0.5)
    assert abs(wd.tilt_deg((s, 0.0, s, 0.0)) - 90.0) < 1e-9  # pitch 90°
    # 复合 roll30°+yaw90°：只取 roll 分量
    cr, sr = math.cos(math.radians(15)), math.sin(math.radians(15))
    cy, sy = math.cos(math.radians(45)), math.sin(math.radians(45))
    w = cy * cr
    x = cy * sr
    y = sy * sr
    z = sy * cr
    assert abs(wd.tilt_deg((w, x, y, z)) - 30.0) < 1e-4


def test_watchdog_ekf_yaw_align_no_trip():
    # gz-14540 事故序列回放：EKF quat_reset 瞬间 yaw 0→81.4°（t=18.128 ulog 实测
    # 分量 (0.758,0,0,0.652)），机体静止地面——长喂 3s 不得 trip；
    # 同一会话 roll 方向真倾斜 50° 仍必须 trip（修误报不修漏报）。
    wd = _fresh()
    ekf_aligned = (0.758, 0.0, 0.0, 0.652)
    for i in range(30):
        q = (1.0, 0.0, 0.0, 0.0) if i < 10 else ekf_aligned
        assert wd.update(q, i * 0.1) is None
    assert wd.update(_q_from_tilt_deg(50.0), 10.0) is None
    assert wd.update(_q_from_tilt_deg(50.0), 11.0) is not None


def test_omega_gate_dwell_and_latch():
    # 票71 续二 失控角速度门：>150°/s 持续 1s trip（seg3 型自旋主导失控兜底），
    # 闩锁与倾角门共享终态（failsafe 唯一），恢复不清除。
    wd = _fresh()
    assert wd.update_omega(100.0, 0.0) is None       # 正常机动包络内
    assert wd.update_omega(200.0, 10.0) is None      # 越阈起算,未满 dwell
    assert wd.update_omega(200.0, 10.6) is None
    reason = wd.update_omega(200.0, 11.0)            # 满 1s → trip
    assert reason is not None and "失控角速度看门狗" in reason and "150" in reason
    assert wd.update_omega(5.0, 12.0) is None        # 闩住不受恢复影响
    assert wd.update_tilt(_q_from_tilt_deg(80.0), 13.0) is None  # 倾角门同被闩住


def test_omega_gate_normal_envelope_no_trip():
    # 标定口径（2026-09-28 三份正常任务 ulog 全窗扫描）：瞬时 |ω| max
    # 111.5/116.4/112.2°/s 且无持续 ≥0.8s 的 >150°/s 窗口——长喂 145°/s 不得 trip。
    wd = _fresh()
    for i in range(0, 200):
        assert wd.update_omega(145.0, i * 0.1) is None


def test_omega_gate_recovers_resets_dwell():
    # 瞬时机动尖峰(>150°/s 但 <1s)不得 trip;恢复重置驻留后再失控重新起算。
    wd = _fresh()
    assert wd.update_omega(160.0, 0.0) is None
    assert wd.update_omega(160.0, 0.7) is None       # 0.7s 未满
    assert wd.update_omega(60.0, 0.8) is None        # 尖峰结束,驻留清零
    assert wd.update_omega(160.0, 0.9) is None       # 重新起算
    assert wd.update_omega(160.0, 1.5) is None       # 0.6s 仍未满
    assert wd.update_omega(160.0, 2.0) is not None   # 满 1s trip


def test_tilt_and_omega_gates_independent_dwell():
    # 双门驻留状态互不干扰：倾角门起算中恢复不影响角速度门计数,反之亦然;
    # 任一门 trip 即终态(先到先得),另一门喂什么都不再出原因串。
    wd = _fresh()
    assert wd.update_tilt(_q_from_tilt_deg(50.0), 0.0) is None   # 倾角门起算
    assert wd.update_omega(200.0, 0.2) is None                   # 角速度门独立起算
    assert wd.update_tilt(_q_from_tilt_deg(10.0), 0.4) is None   # 倾角恢复清零
    reason = wd.update_omega(200.0, 1.2) is not None             # 角速度门满 1s trip
    assert reason
    assert wd.update_tilt(_q_from_tilt_deg(60.0), 1.4) is None   # 共享闩锁


def test_watchdog_dwell_and_latch():
    wd = _fresh(threshold_deg=45.0, dwell_s=1.0)
    assert wd.update(_q_from_tilt_deg(0.0), 0.0) is None          # 正常悬停
    assert wd.update(_q_from_tilt_deg(50.0), 10.0) is None        # 越阈起算,未满 dwell
    assert wd.update(_q_from_tilt_deg(50.0), 10.5) is None        # 0.5s 仍未满
    reason = wd.update(_q_from_tilt_deg(50.0), 11.0)              # 满 1s → trip
    assert reason is not None and "姿态翻滚看门狗" in reason and "45" in reason
    assert wd.update(_q_from_tilt_deg(50.0), 12.0) is None        # trip 后闩住
    assert wd.update(_q_from_tilt_deg(0.0), 13.0) is None         # 闩住不受恢复影响


def test_watchdog_recover_resets_dwell():
    wd = _fresh(threshold_deg=45.0, dwell_s=1.0)
    assert wd.update(_q_from_tilt_deg(60.0), 0.0) is None
    assert wd.update(_q_from_tilt_deg(60.0), 0.9) is None
    assert wd.update(_q_from_tilt_deg(20.0), 1.0) is None         # 恢复清零驻留
    assert wd.update(_q_from_tilt_deg(60.0), 1.1) is None         # 重新起算
    assert wd.update(_q_from_tilt_deg(60.0), 1.9) is None         # 0.8s 仍不满
    assert wd.update(_q_from_tilt_deg(60.0), 2.1) is not None     # 满 1s trip


def test_watchdog_normal_flight_envelope_no_trip():
    # seg3 正常段最大倾角 26.4°:全程喂 25° 不得误触发(1.7× 裕度)
    wd = _fresh()
    for i in range(0, 120):
        assert wd.update(_q_from_tilt_deg(25.0), i * 0.1) is None


def test_t71_pipeline_source_wiring():
    io_src = (M2B / "mavsdk_io.py").read_text(encoding="utf-8")
    # 真实姿态外流(原硬编码 identity 必须消失)
    assert "attitude_quaternion" in io_src
    assert "fsm.q or (1.0, 0.0, 0.0, 0.0)" in io_src
    assert "[1.0, 0.0, 0.0, 0.0]" not in io_src
    # 看门狗接线:阈值常量 + 状态门(boot 伪倾角隔离) + 既有 failsafe 通路复用
    for frag in ("TILT_TRIP_DEG = 45.0", "TILT_DWELL_S = 1.0",
                 "AttitudeWatchdog(", "att_stream", "'ENGAGED', 'TRACK'",
                 "姿态翻滚看门狗"):
        assert frag in io_src, f"mavsdk_io.py 缺 {frag}"
    # 票71 续二 失控角速度门:订流+常量+gather 接线+双门喂狗
    for frag in ("OMEGA_TRIP_DPS = 150.0", "OMEGA_DWELL_S = 1.0",
                 "attitude_angular_velocity", "set_rate_attitude_angular_velocity",
                 "omega_stream", "update_omega", "update_tilt",
                 "pos_stream(), att_stream(), omega_stream()"):
        assert frag in io_src, f"mavsdk_io.py 缺 {frag}"
    # 桥接零改动仍复用:16102 failsafe 事件 → trace F, 冻结(票60 既有通路)
    bridge = (M2B / "ros_udp_bridge.py").read_text(encoding="utf-8")
    assert "pkt.get('event') == 'failsafe'" in bridge
    assert "f'" in bridge and "F," in bridge
    script = (BACKEND / "app" / "runners" / "assets" / "m2b_route_flight.sh"
              ).read_text(encoding="utf-8")
    assert "grep -q '^F,'" in script and "FAILSAFE_RC=42" in script
    # runner 文案中性化(看门狗也是 failsafe 中止源)
    m2b_py = (BACKEND / "app" / "runners" / "m2b.py").read_text(encoding="utf-8")
    assert "撞机翻滚或健康失效" in m2b_py
