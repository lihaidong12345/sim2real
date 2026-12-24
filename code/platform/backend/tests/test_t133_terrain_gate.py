"""票 133 刀 1b · 地形符合性闸门单测（terrain_gate.py 五层 + eval_coverage --terrain-gate 预检契约）。

覆盖契约：
  1. verdict 序（PASS/WARN/FAIL）与路线归一化（嵌套 dict 展开 / 非坐标键跳过）。
  2. Dijkstra 距离场——4 邻米制距离已知值 / 不连通域 inf / 吸附失败=全 inf。
  3. 合成网格逐层——平地全过 PASS；墙段走廊绊点（obstacle reason+区间合并）WARN/FAIL；
     多网络支持（独立基准环 standalone=True 不误判 FAIL）；口袋（起点吸附失败）FAIL。
  4. 层③双层一致性——预注册偏移命中不 WARN / 超容差 WARN / 未注册带占比。
  5. 层④训练包络——0.25m 台阶（>stairs 0.23 / ≤threshold 0.30）矩阵行如实、verdict 不动；
     坡 35°（>25.8°）WARN。
  6. 真资产 CLI——route_final.json（含隔离口袋+钩尖障碍）exit 2、逐段 verdict 留账。
  7. eval_coverage --terrain-gate FAIL 预检不开跑（stub gate→exit 2+coverage_eval.json 契约）。

合成网格为主（无资产依赖）；真资产项 mujoco 无关（terrain_gate/scene_l0 纯 numpy，
cache 命中不触发射线采样——base venv 实勘可跑）。
"""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"


def _load(name: str):
    if str(M4P) not in sys.path:
        sys.path.insert(0, str(M4P))
    spec = importlib.util.spec_from_file_location(f"m4p_t133tg_{name}", M4P / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[f"m4p_t133tg_{name}"] = mod
    spec.loader.exec_module(mod)
    return mod


tg = _load("terrain_gate")


def mk_grid(z, res=0.2, x0=0.0, y0=0.0):
    z = np.asarray(z, float)
    return {"z": z, "x0": x0, "y0": y0, "resx": res, "resy": res}


# ---- 1. verdict 序 / 路线归一化 ----

def test_worst_verdict_order():
    assert tg.worst_verdict("PASS", "WARN") == "WARN"
    assert tg.worst_verdict("WARN", "FAIL") == "FAIL"
    assert tg.worst_verdict("FAIL", "PASS") == "FAIL"
    assert tg.worst_verdict("PASS", "PASS") == "PASS"


def test_normalize_route_nested_and_skip():
    route = {"main": {"L1": [[0, 0], [1, 0]], "L2": [[1, 0], [1, 1]]},
             "note": "非坐标键跳过", "gate": "描述串",
             "spur": [[2, 2], [3, 3]]}
    segs = tg.normalize_route(route)
    names = [s["name"] for s in segs]
    assert names == ["main.L1", "main.L2", "spur"]
    assert segs[0]["pts"] == [[0.0, 0.0], [1.0, 0.0]]


def test_route_from_plan_includes_spawn():
    plan = {"waypoints_enu": [[1, 0], [2, 0]]}
    segs = tg.route_from_plan(plan, [0.0, 0.0, 0.7])
    assert segs[0]["pts"][0] == [0.0, 0.0]
    assert len(segs[0]["pts"]) == 3


# ---- 2. Dijkstra ----

def test_dijkstra_metric_and_disconnected():
    walk = np.ones((6, 6), bool)
    walk[3, :] = False  # 横墙：上下两半不连通
    dist = tg.dijkstra_dist(walk, 0, 0, 0.2, 0.2)
    assert dist[0, 0] == 0.0
    assert dist[0, 4] == pytest.approx(0.8)
    assert dist[2, 2] == pytest.approx(0.4 * np.sqrt(2) * 0 + 0.8)  # 4 邻：2 行 2 列
    assert np.isinf(dist[4:, :]).all()


def test_dijkstra_snap_fail_all_inf():
    walk = np.zeros((4, 4), bool)
    dist = tg.dijkstra_dist(walk, 1, 1, 0.2, 0.2)
    assert np.isinf(dist).all()


# ---- 3. 合成网格逐层 ----

def _flat():
    z = np.zeros((50, 50))
    return mk_grid(z)


def test_flat_route_pass():
    g = _flat()
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "flat", "pts": [[1.0, 1.0], [9.0, 1.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    assert rep["verdict"] == "PASS"
    assert seg["gate"] == pytest.approx(1.0)
    assert seg["stumble_intervals"] == []
    assert seg["envelope"]["verdict"] == "PASS"
    assert seg["envelope"]["need_step_subset_stairs"] is True


def test_wall_corridor_obstacle_fail():
    z = np.zeros((50, 50))
    z[25, :] = 1.0  # 全宽 1 格墙（step4=1.0>0.3 / 坡 78°）
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "cross", "pts": [[1.0, 5.0], [9.0, 5.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    assert rep["verdict"] == "FAIL"  # 走廊全断 gate<0.6
    assert seg["pct_corridor_obstacle"] > 0.3
    assert seg["stumble_intervals"][0]["reason"] == "obstacle"


def test_wall_patch_warn_and_interval_merge():
    z = np.zeros((50, 50))
    z[25, 21:29] = 1.0  # 局部墙 x∈[4.2,5.6]（1 格高单行墙=全邻 Δ1.0 障碍）
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "cross", "pts": [[1.0, 5.0], [9.0, 5.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    assert 0.6 <= seg["gate"] < 0.95
    assert seg["verdict"] == "WARN"
    assert seg["stumble_intervals"][0]["reason"] == "obstacle"
    # 两段 0.3m 间隔内失败点合并为一个区间
    assert seg["stumble_intervals"][0]["s1_m"] - seg["stumble_intervals"][0]["s0_m"] >= 0.5


def test_multinetwork_standalone_not_fail():
    z = np.zeros((60, 60))
    z[:, 22] = 1.0  # 竖墙把世界分两半（x≈4.4m）
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([
        {"name": "main", "pts": [[1.0, 1.0], [3.5, 1.0]]},
        {"name": "island", "pts": [[6.0, 1.0], [9.0, 1.0]]},
    ], g, feat, None, None)
    main, island = rep["segments"]
    assert main["standalone_network"] is False
    assert island["standalone_network"] is True  # 独立网（不因挂不上主网误判）
    assert island["verdict"] == "PASS"
    assert rep["n_networks"] == 2


def test_pocket_origin_snap_fail():
    # 2.5D 语义下大块台地内部=平的可走（吸附会成功）——「无处可站」须全域陡坡：
    # 45° 等坡，每个格 slope>40° 不可走 → 起点 1.0m 内无可走格 → 吸附失败=真不可达。
    z = np.tile(np.arange(50) * 0.2, (50, 1))
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "trapped", "pts": [[5.0, 5.0], [5.0, 4.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    assert seg["origin_snap_ok"] is False
    assert seg["verdict"] == "FAIL"  # 起点不在可走网=真不可达


# ---- 4. 层③ 双层一致性 ----

def test_bilayer_prereg_offset_hit_no_warn():
    z = np.full((40, 40), 3.0)  # dogZ 台地带
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rz = {"z": np.full((40, 40), 3.0 - tg.ZONE_OFFSETS["terrace"]),
          "x0": 0.0, "y0": 0.0, "res": 0.2, "note": "t"}
    rep = tg.run_gate([{"name": "ter", "pts": [[1.0, 1.0], [7.0, 1.0]]}],
                      g, feat, None, rz)
    seg = rep["segments"][0]
    assert seg["bilayer"]["zones"]["terrace"]["n"] > 0
    assert abs(seg["bilayer"]["zones"]["terrace"]["offset_dev"]) <= tg.ZONE_TOL
    assert seg["verdict"] == "PASS"


def test_bilayer_offset_drift_warn():
    z = np.full((40, 40), 3.0)
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rz = {"z": np.full((40, 40), 2.0), "x0": 0.0, "y0": 0.0, "res": 0.2, "note": "t"}
    rep = tg.run_gate([{"name": "ter", "pts": [[1.0, 1.0], [7.0, 1.0]]}],
                      g, feat, None, rz)
    seg = rep["segments"][0]
    assert abs(seg["bilayer"]["zones"]["terrace"]["offset_dev"]) > tg.ZONE_TOL
    assert seg["verdict"] == "WARN"


# ---- 5. 层④ 训练包络 ----

def test_envelope_matrix_on_shoulder_slope_carries_signal():
    """0.25m 直台肩：step4（min 出格步）在 0.2m 网格上恒 0（边界列的 y 邻同高），
    边界信号由坡度承载（atan(0.25/0.2)=51°>40°→障碍格）——与实产 hautefort 账一致
    （step_p95=0.0、slope_p95 21~87°）；包络矩阵坡行如实越 stairs/threshold 域。"""
    z = np.zeros((50, 50))
    z[:, 25:] = 0.25
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "shoulder", "pts": [[1.0, 5.0], [9.0, 5.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    env = seg["envelope"]
    assert env["corridor_step_p95_m"] <= tg.ENV_STAIRS_STEP   # min 出格步语义（如实）
    assert env["corridor_slope_p95_deg"] > tg.ENV_SLOPE_DEG   # 坡行承载边界信号
    assert env["need_slope_subset"] is False
    assert env["verdict"] == "WARN"
    assert seg["verdict"] == "WARN"


def test_envelope_steep_slope_warn():
    z = np.tile(np.tan(np.radians(35.0)) * np.arange(50) * 0.2, (50, 1))  # 35° 等坡
    g = mk_grid(z)
    feat = tg.grid_features(g)
    rep = tg.run_gate([{"name": "ramp", "pts": [[1.0, 5.0], [9.0, 5.0]]}],
                      g, feat, None, None)
    seg = rep["segments"][0]
    assert seg["envelope"]["need_slope_subset"] is False
    assert seg["envelope"]["verdict"] == "WARN"
    assert seg["verdict"] == "WARN"  # 35°<闸门 40° 可走、但超课程顶档 25.8°


# ---- 6. 真资产 CLI（票 135 台地重建后重基准:主环/西支全 PASS,口袋残留障碍 WARN） ----
# 路线文件是票 133 的 route_final.json（原在 .scratch/scripts/t133）；2026-12-10 旧线归档移出仓库，
# 测试目录自带一份副本。

def test_cli_route_final_rebuilt_world():
    """旧凸包世界本测=FAIL/exit2(L1 77.5%/L4 钩尖 20%/口袋 unreach 82%);票 135 混合世界
    (地面=npz 视觉主源)后红路线 10 段 gate=1.0,口袋仍有 24% 走廊障碍 → WARN/exit 0。"""
    out = Path(__file__).parent / "_t133_gate_cli_out.json"
    r = subprocess.run(
        [sys.executable, "-I", "-X", "utf8", str(M4P / "terrain_gate.py"),
         "--scene", "hautefort",
         "--route", str(Path(__file__).parent / "t133_route_final.json"),
         "--out", str(out)],
        capture_output=True, text=True, timeout=240)
    assert r.returncode == 0, r.stdout[-500:] + r.stderr[-500:]
    rep = json.loads(out.read_text(encoding="utf-8"))
    assert rep["verdict"] == "WARN"
    names = {s["name"]: s["verdict"] for s in rep["segments"]}
    for seg in ("main_loop.L1", "main_loop.L2", "main_loop.L3", "main_loop.L6",
                "west_spur.L3w", "west_spur.L4"):
        assert names[seg] == "PASS", (seg, names)  # 票 135:旧世界 FAIL/WARN 段全清
    pocket = next(s for s in rep["segments"] if s["name"] == "isolated_pocket_E")
    assert pocket["verdict"] in ("WARN", "FAIL")   # 口袋 24% 走廊障碍如实,不再隔离
    assert pocket["gate"] < 0.95
    out.unlink(missing_ok=True)


# ---- 7. eval_coverage 预检契约（stub gate FAIL → 不开跑） ----

def test_eval_coverage_gate_fail_abort(tmp_path, monkeypatch):
    ec = _load("eval_coverage")

    class _StubGate:
        @staticmethod
        def route_from_plan(plan, spawn):
            return [{"name": "plan_route", "pts": [[0, 0]]}]

        @staticmethod
        def load_dog_grid(scene):
            return {"z": np.zeros((4, 4)), "x0": 0, "y0": 0, "resx": 0.2, "resy": 0.2,
                    "bbox": ([0, 0, 0], [1, 1, 1])}

        @staticmethod
        def grid_features(g):
            return {"step4": np.zeros((4, 4)), "slope": np.zeros((4, 4))}

        @staticmethod
        def load_src_grid(scene):
            return None

        @staticmethod
        def load_render_z(p):
            return None

        @staticmethod
        def run_gate(segments, g, feat, srcg, rz):
            return {"verdict": "FAIL", "snap": {"origin_xy": [0, 0], "snap_ok": False},
                    "segments": [{"name": "plan_route", "verdict": "FAIL", "gate": 0.0}]}

    monkeypatch.setitem(sys.modules, "terrain_gate", _StubGate)
    monkeypatch.setattr(sys, "argv", [
        "eval_coverage.py", "--scene", "hautefort",
        "--policy", str(M4P / "runs" / "m4_vel_b2_t124gp" / "policy.npz"),
        "--budget", "6", "--terrain-gate", "--out", str(tmp_path / "gate_abort")])
    out_dir = tmp_path / "gate_abort"
    with pytest.raises(SystemExit) as ei:
        ec.main()
    assert ei.value.code == 2
    summary = json.loads((out_dir / "coverage_eval.json").read_text(encoding="utf-8"))
    assert summary["aborted"].startswith("terrain_gate FAIL")
    assert summary["episodes"] == []
    assert summary["terrain_gate"]["verdict"] == "FAIL"
