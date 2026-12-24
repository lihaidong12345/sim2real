"""票 129 · P0 数据管线修正回归（127 复盘的两个 bug）。

覆盖:
  1. 自遮挡: B2 视觉 geom 必须在 group 2（雷达掩码 group 1）；空旷场景站定 2m 内
     零回波、5m 墙体可命中；ground_z 探针不再打到狗自身。（需 mujoco，base 跳过）
  2. 时间基: eval_coverage.run_episode 一行 = 一次 env.step = CTRL_DT；sim_s ==
     steps×0.02、扫描严格 rate_hz、扫描间隔 ≈1/rate_hz、平均速度与 cmd 同量级。
     （假 env，无 mujoco，base 直跑）
"""
import sys
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(PKG))

import eval_coverage  # noqa: E402
from grid_map import GridMap  # noqa: E402
from lidar_sim import CloudAccumulator, LidarParams, RAY_GROUP_SCENE, scan  # noqa: E402
from slam_io import ScanDumper  # noqa: E402
from waypoint_nav import PursuitConfig, WaypointFollower  # noqa: E402


# ---- 1. 自遮挡（mujoco） ----

def test_b2_visual_geoms_excluded_from_scene_ray_mask():
    mujoco = pytest.importorskip("mujoco")
    from robots import STANCE_Q, get_robot, write_scene

    robot = get_robot("b2")
    extra = (
        '    <geom name="m4p_test_floor" type="plane" size="0 0 0.05" group="1"'
        ' rgba="0.5 0.5 0.5 1"/>\n'
        '    <geom name="m4p_test_wall" type="box" size="0.2 5 1" pos="5 0 1" group="1"'
        ' rgba="0.7 0.7 0.7 1"/>\n'
    )
    path = write_scene(robot, "m4p_t129_open", extra, floor=False)
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    kid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    mujoco.mj_resetDataKeyframe(model, data, kid)
    data.qpos[0:2] = [0.0, 0.0]
    data.qpos[2] = robot.spawn_z
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[7:] = STANCE_Q
    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)

    # 雷达掩码里的 group 1 只能有场景静态几何（狗自身视觉 geom 必须已移出）
    g1 = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)
          for g in range(model.ngeom) if model.geom_group[g] == 1]
    assert sorted(n for n in g1 if n) == ["m4p_test_floor", "m4p_test_wall"]

    params = LidarParams(rays=360, layers=(0.3, 0.8, -0.25), range_m=12.0)
    fr = scan(model, data, params, 0.0, 0.0, robot.spawn_z, 0.0)
    d = fr["dists"][fr["dists"] > 0]
    assert d.size > 0, "5m 墙体应可见"
    assert float(d.min()) > 2.0, f"2m 内出现回波（自遮挡回归）: min={float(d.min()):.3f}m"
    assert np.any((d > 4.5) & (d < 5.5)), "墙体命中缺失"

    # ground_z 探头（group 1 向下）不再命中狗自身
    import scene_l0

    assert scene_l0.ray_ground(model, data, 0.0, 0.0, 5.0,
                               geomgroup=RAY_GROUP_SCENE) == pytest.approx(0.0, abs=1e-6)


# ---- 2. 时间基（假 env，无 mujoco） ----

class _Data:
    def __init__(self):
        self.qpos = np.zeros(7)
        self.qpos[2] = 0.45
        self.qpos[3] = 1.0
        self.sensordata = np.array([0.0, 0.0, 1.0])  # 假陀螺：z 轴 1 rad/s


class _FakeEnv:
    """每次 step 前进 0.02s（与 CTRL_DT 同口径），按当前 cmd 积分平面位置。"""

    gyro_adr = 0

    def __init__(self):
        self.data = _Data()
        self.model = None
        self._cmd = np.zeros(3)

    def reset(self, seed=None, options=None):
        self.data = _Data()
        self._cmd = np.zeros(3)
        return np.zeros(3, dtype=np.float32), {"spawn": [0.0, 0.0, 0.0]}

    def set_cmd(self, cmd):
        self._cmd = np.asarray(cmd, dtype=np.float64).copy()

    def step(self, action):
        dt = 0.02
        self.data.qpos[0] += self._cmd[0] * dt
        self.data.qpos[1] += self._cmd[1] * dt
        info = {"vx": float(self._cmd[0]), "vy": float(self._cmd[1]), "wz": 0.0,
                "tilt_deg": 0.0, "x": float(self.data.qpos[0]),
                "y": float(self.data.qpos[1])}
        return np.zeros(3, dtype=np.float32), 0.0, False, False, info


def test_imu_sim_bias_and_noise():
    a = eval_coverage.ImuSim({"bias_deg_s": 0.5, "noise_deg_s": 0.1}, seed=3)
    b = eval_coverage.ImuSim({"bias_deg_s": 0.5, "noise_deg_s": 0.1}, seed=3)
    assert np.allclose(a.bias, b.bias)  # 同种子零偏可复现
    assert np.any(a.bias != 0.0)
    samples = np.array([a.measure(np.zeros(3)) for _ in range(200)])
    assert np.all(samples.std(axis=0) > 0.0)  # 白噪声非零
    noiseless = eval_coverage.ImuSim({"bias_deg_s": 0.0, "noise_deg_s": 0.0}, seed=0)
    assert np.allclose(noiseless.measure(np.array([1.0, 2.0, 3.0])), [1.0, 2.0, 3.0])


def test_eval_coverage_time_base_and_scan_rate(monkeypatch):
    monkeypatch.setattr(eval_coverage, "forward_npz", lambda npz, obs: np.zeros(12))
    n_rays = 36

    def fake_scan(model, data, params, x, y, z_base, yaw, geomgroup=None):
        ns = params.rays * len(params.layers)
        dists = np.full(ns, -1.0, dtype=np.float32)
        end = np.zeros((ns, 3), dtype=np.float32)
        return {"dists": dists, "endpoints": end, "hit_xyz": np.zeros((0, 3), np.float32),
                "elapsed_ms": 0.0}

    monkeypatch.setattr(eval_coverage, "lidar_scan", fake_scan)

    env = _FakeEnv()
    follower = WaypointFollower([[2.0, 0.0]],
                                cfg=PursuitConfig(v_cmd=0.5, tolerance=0.6, steer="crab"),
                                loop=False)
    params = LidarParams(rays=n_rays, layers=(0.3,), rate_hz=10.0)
    gmap = GridMap.from_bbox(res=0.25, bbox=(-5.0, -5.0, 5.0, 5.0))
    cloud = CloudAccumulator()
    dumper = ScanDumper(params, meta={"row_dt": 0.02})
    imu = eval_coverage.ImuSim({"bias_deg_s": 0.0, "noise_deg_s": 0.0}, seed=0)

    res, rows = eval_coverage.run_episode(env, follower, {}, params, seed=0, budget_s=6.0,
                                          gmap=gmap, cloud=cloud, dumper=dumper, imu=imu)

    assert res["result"] == "completed"
    assert res["steps"] == len(rows)
    # 时间基：一行一次 step = 0.02s（旧双步 bug 会得到 steps×0.04）
    assert res["sim_s"] == pytest.approx(res["steps"] * 0.02, abs=1e-6)
    assert res["sim_s"] < 6.0

    # 扫描严格 10Hz：间隔 0.1s，数量 ≈ 仿真时长×rate
    t_scan = np.asarray(dumper._t)
    assert len(t_scan) >= 3
    assert np.allclose(np.diff(t_scan), 0.1, atol=1e-6)
    assert abs(len(t_scan) / res["sim_s"] - params.rate_hz) <= 0.6

    # IMU 通道：区间均值 = 假陀螺 z=1 rad/s（无零偏/噪声时逐位一致）
    g = np.asarray(dumper._gyro)
    assert len(g) == len(t_scan) and np.allclose(g, [0.0, 0.0, 1.0], atol=1e-6)

    # 实际速度与 cmd 同量级（假 env 一阶跟踪）
    v = np.array([np.hypot(r["vx"], r["vy"]) for r in rows])
    c = np.array([np.hypot(r["cmd_vx"], r["cmd_vy"]) for r in rows])
    ratio = float(v.mean() / max(c.mean(), 1e-9))
    assert 0.8 <= ratio <= 1.2
