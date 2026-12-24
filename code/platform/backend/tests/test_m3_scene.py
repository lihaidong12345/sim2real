"""M3 场景飞行单测(票据 21):参数校验/flight_plan 结构/ENU-NED 变换与原点自标定。
票据 24 追加:evidence_name 证据分目录 + 穿模检测(m3_collision_margin)量化口径。"""
import csv
import json
import re
from pathlib import Path

import pytest
import trimesh

from app.runners.m3 import load_flight_plan, validate_params
from app.runners.m3_collision_margin import analyze, load_hulls, load_trace
from app.runners.m3_frames import OriginCalib, enu_to_ned_world, ring_waypoints


class TestValidateParams:
    def test_default_v1_path(self, tmp_path: Path):
        duration, cfg = validate_params({"duration_s": 120}, tmp_path)
        assert duration == 120 and cfg is None  # 无 scene → v1 run_m3.sh 路线

    def test_duration_bounds(self, tmp_path: Path):
        with pytest.raises(ValueError, match="60-1200"):
            validate_params({"duration_s": 30}, tmp_path)

    def test_scene_missing_assets(self, tmp_path: Path):
        with pytest.raises(ValueError, match="场景资产缺失"):
            validate_params({"scene": "nope_recon"}, tmp_path)

    def test_bad_name(self, tmp_path: Path):
        with pytest.raises(ValueError, match="scene 参数非法"):
            validate_params({"scene": "Bad Scene"}, tmp_path)

    @pytest.fixture
    def scene_dir(self, tmp_path: Path) -> Path:
        sd = tmp_path / "assets" / "scenes" / "box_recon"
        (sd / "model").mkdir(parents=True)
        (sd / "worlds").mkdir()
        (sd / "model" / "model.sdf").write_text("<sdf/>", encoding="utf-8")
        (sd / "worlds" / "box_recon.sdf").write_text("<sdf/>", encoding="utf-8")
        (sd / "flight_plan.json").write_text(json.dumps({
            "scene": "box_recon",
            "spawn_enu": [0.0, 0.0, 1.2],
            "ring_center_enu": [0.0, 0.0],
            "waypoints_enu": [[5.0, 0.0, 2.5], [0.0, -5.0, 2.5], [-5.0, 0.0, 2.5], [0.0, 5.0, 2.5],
                              [3.5, -3.5, 2.5], [-3.5, -3.5, 2.5], [-3.5, 3.5, 2.5], [3.5, 3.5, 2.5]],
            "wall_probe": {"target_enu": [8.0, 0.0, 2.5], "hit_distance_m": 3.0},
        }), encoding="utf-8")
        return sd

    def test_scene_ok(self, tmp_path: Path, scene_dir: Path):
        duration, cfg = validate_params({"scene": "box_recon"}, tmp_path)
        assert duration == 180
        assert cfg is not None and cfg.scene == "box_recon" and cfg.flight_mode == "ring"

    def test_wall_probe_requires_target(self, tmp_path: Path, scene_dir: Path):
        plan = json.loads((scene_dir / "flight_plan.json").read_text(encoding="utf-8"))
        del plan["wall_probe"]
        (scene_dir / "flight_plan.json").write_text(json.dumps(plan), encoding="utf-8")
        with pytest.raises(ValueError, match="无碰撞冒烟靶点"):
            validate_params({"scene": "box_recon", "flight_mode": "wall_probe"}, tmp_path)

    def test_bad_flight_mode(self, tmp_path: Path, scene_dir: Path):
        with pytest.raises(ValueError, match="flight_mode 非法"):
            validate_params({"scene": "box_recon", "flight_mode": "free"}, tmp_path)


class TestEvidenceName:
    """票据 24:多场景/多轮实飞证据分目录;票45 起默认=基名+时间戳(每跑唯一),显式参数仍可覆盖。"""

    @pytest.fixture
    def scene_dir(self, tmp_path: Path) -> Path:
        sd = tmp_path / "assets" / "scenes" / "box_recon"
        (sd / "model").mkdir(parents=True)
        (sd / "worlds").mkdir()
        (sd / "model" / "model.sdf").write_text("<sdf/>", encoding="utf-8")
        (sd / "worlds" / "box_recon.sdf").write_text("<sdf/>", encoding="utf-8")
        (sd / "flight_plan.json").write_text(json.dumps({
            "spawn_enu": [0.0, 0.0, 1.2],
            "waypoints_enu": [[5.0, 0.0, 2.5], [0.0, -5.0, 2.5], [-5.0, 0.0, 2.5], [0.0, 5.0, 2.5]],
        }), encoding="utf-8")
        return sd

    def test_default_stamped_m3_scene(self, tmp_path: Path, scene_dir: Path):
        """票45:默认证据目录=m3_scene-<月日>-<时分秒>,每跑唯一不再覆盖上一轮。"""
        _, cfg = validate_params({"scene": "box_recon"}, tmp_path)
        assert re.match(r"^m3_scene-\d{4}-\d{6}$", cfg.evidence_name)

    def test_custom_subdir(self, tmp_path: Path, scene_dir: Path):
        _, cfg = validate_params({"scene": "box_recon", "evidence_name": "t24-mesh-collision/office_0_ring"}, tmp_path)
        assert cfg.evidence_name == "t24-mesh-collision/office_0_ring"

    def test_bad_name(self, tmp_path: Path, scene_dir: Path):
        with pytest.raises(ValueError, match="evidence_name 非法"):
            validate_params({"scene": "box_recon", "evidence_name": "Bad/Evil"}, tmp_path)


# ================= 票据 24:穿模检测 =================


@pytest.fixture
def margin_scene(tmp_path: Path) -> Path:
    """单凸包场景:单位盒(中心 (0,0,0.5),即 x/y ∈ [-0.5,0.5]、z ∈ [0,1])。"""
    sd = tmp_path / "assets" / "scenes" / "box_recon"
    coll = sd / "model" / "meshes" / "collision"
    coll.mkdir(parents=True)
    m = trimesh.creation.box(extents=[1.0, 1.0, 1.0])
    m.apply_translation([0.0, 0.0, 0.5])
    m.export(coll / "part_000.obj")
    return sd


def _write_trace(path: Path, rows: list[tuple[float, str, float, float, float]]) -> None:
    """rows: (t_s, phase, x_ned=北, y_ned=东, z_ned=下) — 世界系 NED 口径。"""
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "phase", "x_ned", "y_ned", "z_ned", "seq"])
        for i, (t, ph, n, e, d) in enumerate(rows):
            w.writerow([t, ph, n, e, d, i])


def _ned_of(x_e: float, y_n: float, z_u: float) -> tuple[float, float, float]:
    n, e, d = enu_to_ned_world(x_e, y_n, z_u)
    return n, e, d


class TestCollisionMargin:
    def test_load_trace_converts_and_excludes(self, tmp_path: Path):
        tr = tmp_path / "trace.csv"
        _write_trace(tr, [
            (0.0, "idle", *_ned_of(0.0, 0.0, 0.1)),      # 地面段:应被排除
            (1.0, "ring", *_ned_of(5.0, 5.0, 1.2)),      # 空中
            (2.0, "land", *_ned_of(0.0, 0.0, 0.05)),     # 触地:应被排除
        ])
        pts, phases, times = load_trace(tr)
        assert len(pts) == 1 and phases == ["ring"] and times == [1.0]
        assert pts[0] == pytest.approx((5.0, 5.0, 1.2))

    def test_load_trace_empty_raises(self, tmp_path: Path):
        tr = tmp_path / "trace.csv"
        _write_trace(tr, [(0.0, "idle", 0, 0, 0.1)])
        with pytest.raises(ValueError, match="无可用飞行点"):
            load_trace(tr)

    def test_load_hulls_missing(self, tmp_path: Path):
        with pytest.raises(FileNotFoundError, match="碰撞 chunk 缺失"):
            load_hulls(tmp_path)

    def test_analyze_penetration_and_clearance(self, tmp_path: Path, margin_scene: Path):
        tr = tmp_path / "trace.csv"
        _write_trace(tr, [
            (0.0, "idle", *_ned_of(0.0, 0.0, 0.1)),
            (1.0, "ring", *_ned_of(5.0, 5.0, 1.2)),    # 空外
            (2.0, "ring", *_ned_of(0.0, 0.0, 0.5)),    # 盒内(穿模)
            (3.0, "ring", *_ned_of(0.7, 0.0, 1.0)),    # 距 x=0.5 面 0.2m(接近,<0.3 半径)
            (4.0, "land", *_ned_of(0.0, 0.0, 0.05)),
        ])
        rep = analyze(tr, margin_scene, body_radius_m=0.3)
        assert rep["points_total"] == 3
        assert rep["penetration_count"] == 1
        assert rep["penetrations"][0]["phase"] == "ring"
        assert rep["penetration_max_depth_m"] == pytest.approx(0.5, abs=0.05)
        assert rep["min_clearance_m"] == pytest.approx(0.2, abs=0.06)  # 表面采样 5cm 近似
        assert rep["close_approach_count"] == 1
        assert rep["verdict"] == "penetration"
        assert rep["hulls"]["count"] == 1 and rep["hulls"]["convex"] == 1

    def test_analyze_no_penetration(self, tmp_path: Path, margin_scene: Path):
        tr = tmp_path / "trace.csv"
        _write_trace(tr, [(1.0, "ring", *_ned_of(2.0, 0.0, 1.2)),
                          (2.0, "ring", *_ned_of(2.5, 0.5, 1.2))])
        rep = analyze(tr, margin_scene, body_radius_m=0.3)
        assert rep["penetration_count"] == 0
        assert rep["verdict"] == "no_penetration"
        assert rep["min_clearance_m"] >= 0.9


class TestFlightPlanLoad:
    def test_missing_file(self, tmp_path: Path):
        with pytest.raises(ValueError, match="不可读"):
            load_flight_plan(tmp_path / "none.json")

    def test_missing_keys(self, tmp_path: Path):
        p = tmp_path / "plan.json"
        p.write_text(json.dumps({"spawn_enu": [0, 0, 1]}), encoding="utf-8")
        with pytest.raises(ValueError, match="waypoints_enu"):
            load_flight_plan(p)

    def test_bad_vector(self, tmp_path: Path):
        p = tmp_path / "plan.json"
        p.write_text(json.dumps({"spawn_enu": [0, 0], "waypoints_enu": [[0, 0, 1], [1, 1, 1], [2, 2, 2], [3, 3, 3]]}), encoding="utf-8")
        with pytest.raises(ValueError, match="x,y,z"):
            load_flight_plan(p)


class TestFrames:
    def test_enu_to_ned_world(self):
        # 东 3 / 北 4 / 上 5 → 北 3 / 东 4 / 下 -5(gt_metrics 与 v1 映射一致)
        assert enu_to_ned_world(3.0, 4.0, 5.0) == (4.0, 3.0, -5.0)

    def test_origin_calibration_world_origin_convention(self):
        """EKF local = 世界系 NED 时:boot ned 即 spawn 的世界 NED,origin_world=(0,0,0)。"""
        calib = OriginCalib([2.0, -1.0, 1.2])
        n, e, d = enu_to_ned_world(2.0, -1.0, 1.2)
        calib.calibrate((n, e, d))
        assert calib.origin_world == pytest.approx((0.0, 0.0, 0.0))
        # 目标世界点 → local NED 应等于其世界 NED
        assert calib.to_local(5.0, 3.0, 2.5) == pytest.approx(enu_to_ned_world(5.0, 3.0, 2.5))

    def test_origin_calibration_spawn_origin_convention(self):
        """EKF local 原点=出生点时:boot ned=(0,0,0),origin_world=spawn;目标换算自洽。"""
        calib = OriginCalib([2.0, -1.0, 1.2])
        calib.calibrate((0.0, 0.0, 0.0))
        assert calib.origin_world == pytest.approx((2.0, -1.0, 1.2))
        # 环心=出生点正上方 → local NED 应为 (0,0,-相对高)
        n, e, d = calib.to_local(2.0, -1.0, 2.2)
        assert (n, e, d) == pytest.approx((0.0, 0.0, -1.0))

    def test_roundtrip(self):
        calib = OriginCalib([0.1, 0.2, 1.0])
        calib.calibrate((0.5, -0.3, -0.7))
        n, e, d = calib.to_local(3.0, 4.0, 2.0)
        assert calib.to_world(n, e, d) == pytest.approx((3.0, 4.0, 2.0))
