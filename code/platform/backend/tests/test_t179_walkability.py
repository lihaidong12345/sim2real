"""票 179 · 自动航点策略域可走性单测(纯几何:倒弧单步转向≤45°按构造/曲率审计
口径/分级 verdict/spawn yaw 定向;不拉仿真,合成场景夹具同 t175 模式)。"""
import json
import math

import numpy as np
import pytest

from app.services import patrol_plan as pp


def _turns_deg(wps: list, loop: bool = True) -> list:
    """独立实现的逐航点转向角(与被测审计互为交叉验证)。"""
    n = len(wps)
    dirs = []
    m = n if loop else n - 1
    for i in range(m):
        a, b = wps[i], wps[(i + 1) % n]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        if d > 1e-9:
            dirs.append(math.atan2(b[1] - a[1], b[0] - a[0]))
    return [abs(math.degrees((dirs[i] - dirs[i - 1] + math.pi) % (2 * math.pi) - math.pi))
            for i in range(1, len(dirs))]


def test_fillet_square_90deg():
    """90° 方环:每角倒弧 3 段(30°/步),全路径单步转向 ≤45°(按构造)。"""
    ring = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]]
    out = pp._fillet_ring(ring)
    assert len(out) > len(ring)                       # 每角产出弧点
    turns = _turns_deg(out, loop=True)
    assert max(turns) <= pp.CURV_STEP_MAX_DEG + 1e-6
    audit = pp._curvature_audit(out, loop=True)
    assert audit["n_over_domain"] == 0
    assert audit["max_turn_deg"] == pytest.approx(max(turns), abs=0.2)


def test_fillet_obtuse_132deg():
    """132° 转向(175 E2E 极限环几何量级):旧 2 段倒角=2×66° 超域,倒弧后 ≤45°。"""
    a = math.radians(132.0)
    ring = [[0.0, 0.0], [12.0, 0.0], [12.0 + 12.0 * math.cos(a), 12.0 * math.sin(a)]]
    out = pp._fillet_ring(ring)                       # 闭链口径(环线本就闭环)
    turns = _turns_deg(out, loop=True)
    assert max(turns) <= pp.CURV_STEP_MAX_DEG + 1e-6
    assert max(turns) > 20.0                          # 倒弧确有转向(非被抹平)


def test_fillet_dense_pentagon():
    """177① 密集小环(2.5m 边正五边形,单角 72°):倒弧后单步 ≤45°,min_seg 如实。"""
    r = 2.5 / (2 * math.sin(math.pi / 5))
    ring = [[r * math.cos(2 * math.pi * k / 5), r * math.sin(2 * math.pi * k / 5)]
            for k in range(5)]
    out = pp._fillet_ring(ring)
    assert len(out) >= 5
    turns = _turns_deg(out, loop=True)
    assert max(turns) <= pp.CURV_STEP_MAX_DEG + 1e-6
    audit = pp._curvature_audit(out, loop=True)
    assert audit["min_seg_m"] >= 0.2                  # 去重下限之上,如实报密


def test_fillet_keeps_over_150_and_flags():
    """>150° 折返角保顶点(切圆退化),审计 n_over_domain 如实计数不静默裁剪。"""
    ring = [[0.0, 0.0], [10.0, 0.0], [0.5, 0.8]]      # (10,0) 处 ~175° 折返
    out = pp._fillet_ring(ring)
    audit = pp._curvature_audit(out, loop=True)
    assert audit["n_over_domain"] >= 1
    assert audit["max_turn_deg"] > pp.CURV_FILLET_MAX_DEG


def test_audit_octagon_45_in_domain():
    """117 八角环口径:45°/步整环审计=域内零超域(边界值 45 不算超)。"""
    octagon = [[5.0 * math.cos(2 * math.pi * k / 8), 5.0 * math.sin(2 * math.pi * k / 8)]
               for k in range(8)]
    audit = pp._curvature_audit(octagon, loop=True)
    assert audit["n_over_domain"] == 0
    assert audit["max_turn_deg"] == pytest.approx(45.0, abs=0.5)


def test_audit_l_shape():
    """L 形开路径:单个 90° 转向被审计捕获,最小段长=短边。"""
    wps = [[0.0, 0.0], [10.0, 0.0], [10.0, 6.0]]
    audit = pp._curvature_audit(wps, loop=False)
    assert audit["max_turn_deg"] == pytest.approx(90.0, abs=0.1)
    assert audit["n_over_domain"] == 1
    assert audit["min_seg_m"] == pytest.approx(6.0, abs=0.01)


def test_orient_ring_spawn_yaw():
    """spawn yaw 定向(票 179 修):同环同 spawn,朝向 0°→东缘起步,朝向 180°→
    西缘起步——接近差按实际 yaw 度量。"""
    ring = [[2.0, 2.0], [18.0, 2.0], [18.0, 8.0], [2.0, 8.0]]
    spawn = [10.0, 5.0]
    east = pp._orient_ring(ring, spawn, 0.0)
    west = pp._orient_ring(ring, spawn, math.pi)
    assert east[0][0] > 10.0                          # 朝东→东缘起步
    assert west[0][0] < 10.0                          # 朝西→西缘起步


@pytest.fixture()
def scene_root(tmp_path, monkeypatch):
    """合成场景库:big=30×40m 全可走(spawn yaw 可换装);narrow=4m 可走带。"""
    root = tmp_path / "scenes"
    big = root / "big"
    big.mkdir(parents=True)
    np.savez(big / "coverage_walk.npz", walk=np.ones((61, 81), dtype=bool),
             meta_res=np.float64(0.5), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
    (big / "dog_loop.json").write_text(json.dumps(
        {"spawn_enu": [5.0, 5.0, 0.0], "waypoints_enu": [[5, 5]], "loop": True}), encoding="utf-8")
    narrow = root / "narrow"
    narrow.mkdir(parents=True)
    walk2 = np.zeros((13, 81), dtype=bool)
    walk2[2:10, :] = True  # 4m 可走带
    np.savez(narrow / "coverage_walk.npz", walk=walk2,
             meta_res=np.float64(0.5), meta_x0=np.float64(0.0), meta_y0=np.float64(0.0))
    (narrow / "dog_loop.json").write_text(json.dumps(
        {"spawn_enu": [5.0, 2.0, 0.0], "waypoints_enu": [[5, 2]], "loop": True}), encoding="utf-8")
    monkeypatch.setattr(pp, "scenes_root", lambda: root)
    return root


def test_plan_perimeter_curvature_keys(scene_root):
    """周界环计划:曲率审计键齐+单步 ≤45°(倒弧生效)+航点仍全落可走域
    (t175 验收硬条件在倒弧下保持)。"""
    poly = [[4.0, 0.5], [30.0, 0.5], [30.0, 5.0], [4.0, 5.0]]
    plan = pp.plan_custom_range("narrow", poly)
    assert plan["mode"] == "perimeter" and plan["loop"] is True
    curv = plan["curvature"]
    assert set(curv) >= {"max_turn_deg", "min_seg_m", "n_over_domain",
                         "entry_bend_deg", "spawn_err_deg", "verdict"}
    assert curv["n_over_domain"] == 0 and curv["max_turn_deg"] <= pp.CURV_STEP_MAX_DEG
    assert curv["verdict"] in ("ok", "dense", "entry_sharp")
    walk = np.load(scene_root / "narrow" / "coverage_walk.npz")["walk"]
    for x, y in plan["waypoints_enu"]:
        ix, iy = int(x / 0.5), int(y / 0.5)
        assert walk[iy, ix]


def test_plan_serpentine_curvature_keys(scene_root):
    """蛇形主案(几何零改动):审计键随 plan 下发,U 掉头 30°/步域内零超域。"""
    poly = [[4.0, 4.0], [30.0, 4.0], [30.0, 22.0], [4.0, 22.0]]
    plan = pp.plan_custom_range("big", poly, spacing=6.0)
    assert plan["mode"] == "serpentine"
    curv = plan["curvature"]
    assert curv["n_over_domain"] == 0
    assert curv["max_turn_deg"] <= pp.CURV_STEP_MAX_DEG + 1e-6
    assert curv["verdict"] in ("ok", "dense", "entry_sharp")


def test_plan_scan_spawn_yaw_orientates(scene_root, monkeypatch):
    """scan 场景 spawn yaw≠0:周界环起步随 yaw 翻边(接近差按实际朝向度量)。"""
    poly = [[4.0, 2.0], [28.0, 2.0], [28.0, 24.0], [4.0, 24.0]]
    monkeypatch.setattr(pp, "_scene_spawn", lambda s: [15.0, 12.0, math.pi])
    west = pp.plan_custom_range("big", poly, spacing=40.0)   # 强制周界环回退
    monkeypatch.setattr(pp, "_scene_spawn", lambda s: [15.0, 12.0, 0.0])
    east = pp.plan_custom_range("big", poly, spacing=40.0)
    assert west["mode"] == "perimeter" and east["mode"] == "perimeter"
    assert west["waypoints_enu"][0][0] < 12.0    # 朝西(yaw=180°)→西缘起步
    assert east["waypoints_enu"][0][0] > 20.0    # 朝东(yaw=0°)→东缘起步


def test_gateway_yaw_extract_no_fold():
    """票 179 刀 3 E2E 发现:网关旧内联 yaw 式 den=x²+y² 把 |yaw|>90° 折回锐角——
    W1 实证:体朝 -163.6° 被读成 -15.8°,err 恒入不了转体阈,指令平稳原地打滑
    300s。quat_yaw 单一来源钉扎:锐角不漂移/钝角不折叠/W1 停滞四元数三例。"""
    import importlib.util
    import sys
    from pathlib import Path

    m4p = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
    if str(m4p) not in sys.path:
        sys.path.insert(0, str(m4p))
    spec = importlib.util.spec_from_file_location("m4p_waypoint_nav_t179", m4p / "waypoint_nav.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["m4p_waypoint_nav_t179"] = mod
    spec.loader.exec_module(mod)
    qy = mod.quat_yaw
    # 纯 yaw 45°:quat=(cos22.5,0,0,sin22.5) → 45°(旧式读 35.3°=-9.7° 漂移)
    half = math.radians(22.5)
    assert qy(math.cos(half), 0.0, 0.0, math.sin(half)) == pytest.approx(math.radians(45.0), abs=1e-9)
    # 纯 yaw 196°(=W1 折角区):主值应读 -164°(≡196°),旧式折叠为 -15.4°
    h2 = math.radians(98.0)
    got = qy(math.cos(h2), 0.0, 0.0, math.sin(h2))
    assert got == pytest.approx(math.radians(-164.0), abs=1e-9)
    # W1 停滞实测四元数(w,x,y,z):真值 -163.6°,旧式 -15.8°(折角=盲区根因)
    stall = qy(-0.1436, 0.0204, 0.0431, 0.9885)
    assert stall == pytest.approx(math.radians(-163.6), abs=0.02)


def _load_nav_mod():
    import importlib.util
    import sys
    from pathlib import Path

    m4p = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
    if str(m4p) not in sys.path:
        sys.path.insert(0, str(m4p))
    spec = importlib.util.spec_from_file_location("m4p_waypoint_nav_t179", m4p / "waypoint_nav.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["m4p_waypoint_nav_t179"] = mod
    spec.loader.exec_module(mod)
    return mod


def test_crab_turn_entry_speed_gated():
    """票 179 刀 3:转体入口速度门——行走中(speed≥0.1)速度航向噪声瞬态 |err|>100°
    不得触发枢转(kannonzaki 基线 6 圈级→0/8 徊徊的根因,oracle 复跑实证);真死锁
    (speed<0.1=psi_v 退回体朝向)保留 v2 脱困语义。"""
    mod = _load_nav_mod()
    # ① 行走中(0.3 m/s 向东)+目标体后(err=180°)→ 纯 strafe,不得进转体
    f = mod.WaypointFollower([[-5.0, 0.0]], cfg=mod.PursuitConfig(v_cmd=0.5), loop=False)
    f.reset(0.0, 0.0, 0.0)
    f.set_start_segment([0.0, 0.0])
    for _ in range(15):
        out = f.update(0.0, 0.0, 0.0, 0.3, 0.0)
    assert not f._crab_turning
    assert out["cmd"][2] == 0.0 and out["cmd"][1] != 0.0      # strafe 通道
    # ② 噪声瞬态(速度航向 +135°,err=142°>100°)→ 同样不得触发
    out = f.update(0.0, 0.0, 0.0, -0.21, 0.21)
    assert not f._crab_turning
    # ③ 静止+体后目标 → v2 脱困保留(转体指令)
    f2 = mod.WaypointFollower([[-5.0, 0.0]], cfg=mod.PursuitConfig(v_cmd=0.5), loop=False)
    f2.reset(0.0, 0.0, 0.0)
    f2.set_start_segment([0.0, 0.0])
    for _ in range(15):
        out = f2.update(0.0, 0.0, 0.0, 0.0, 0.0)
    assert f2._crab_turning and abs(out["cmd"][2]) > 0.4
