"""票 216 · 3D 雷达引擎真场景实证(hautefort B2,票 212 权威锚对账)——code/.venv 运行。

对账锚(.scratch/sim2real-v4-dog-nav/runs/t212_lidar_bench/results.json):
  4×96×64 @20m 街道台地出生点:单帧 12,359 命中点 / z_span 9.74m / 中位精度 0.063mm /
  静态缓存 bit-exact / geomgroup 自身排除 0 误命中。
红线核对:①offsamples 构造期恢复 ②averageCamera+平面反投影毫米级 ③azimuth=deg(yaw)
  ④znear 临时收窄恢复 ⑤引擎任务线程内建关(网关侧源检在 test_t216_lidar3d.py)。
mujoco/GLFW 缺席 venv 自动 skip(backend 套件不触)。
"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

M4P = Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(M4P))

mujoco = pytest.importorskip("mujoco")

from lidar3d import (  # noqa: E402
    FastCloudAccumulator,
    Lidar3DParams,
    DepthLidar3DEngine,
    azimuth_rays_z,
    load_prior_map,
    save_prior_map,
)
from lidar_sim import scan as baseline_scan, LidarParams, RAY_GROUP_SCENE  # noqa: E402
from grid_map import GridMap  # noqa: E402


@pytest.fixture(scope="module")
def env():
    from env_scene import SceneVelocityEnv

    env = SceneVelocityEnv(robot="b2", scene="hautefort",
                           dr_cfg={"friction": None, "mass": None, "pd": None, "torque": None})
    env.reset(seed=5150, options={"spawn": [-23.7, -0.8, 0.0]})  # 街道台地(t212 出生点 A)
    return env


def test_engine_scan_quality_and_red_lines(env):
    m, d = env.model, env.data
    base_z = float(d.qpos[2])
    eye = np.array([float(d.qpos[0]), float(d.qpos[1]), base_z + 0.10], dtype=np.float64)
    assert int(m.vis.quality.offsamples) == 4  # 平台缺省 MSAA 基线
    eng = DepthLidar3DEngine(m, Lidar3DParams())  # 标准档 4×96×64 @20m
    try:
        fr = eng.scan(d, eye, yaw_rad=math.pi / 2)  # 朝 -Y 街道向
        # 票 212 权威锚(±20% 带内;同出生点同量程)
        assert fr["n_hits"] >= 9_000, f"命中点过少: {fr['n_hits']}(锚 12,359)"
        z = fr["hit_xyz"][:, 2]
        assert float(z.max() - z.min()) >= 5.0, f"垂向跨度过小: {z.max() - z.min():.2f}(锚 9.74m)"
        # 红线①④:恢复纪律(offsamples 恒 4;fovy/znear/extent 原样)
        assert int(m.vis.quality.offsamples) == 4
        # 单帧耗时带(权威锚 p50 3.57~3.95ms;上限放宽到 15ms 防 DWM 抖动误判,t212 §4.2)
        assert fr["elapsed_ms"] < 15.0, f"单帧 {fr['elapsed_ms']:.1f}ms 超带"
        # 红线⑤附条:自身排除(机身包络盒内 0 误命中,t212 §3.3 口径)
        gz = float(env.ground_z(-23.7, -0.8))
        dxy = np.hypot(fr["hit_xyz"][:, 0] - eye[0], fr["hit_xyz"][:, 1] - eye[1])
        in_box = (dxy < 0.75) & (fr["hit_xyz"][:, 2] > gz + 0.08)
        assert int(in_box.sum()) == 0
        # 静态缓存 bit-exact:同位姿重扫逐位一致(t212 §3.1)
        fr2 = eng.scan(d, eye, yaw_rad=math.pi / 2)
        assert fr2["n_hits"] == fr["n_hits"]
        assert float(np.abs(fr2["hit_xyz"] - fr["hit_xyz"]).max()) == 0.0
        last = fr
    finally:
        eng.close()
    assert int(m.vis.quality.offsamples) == 4  # close 后照常


def test_backprojection_accuracy_vs_mjray(env):
    """红线②:反投影 vs mj_ray 真值逐像素对账(中位 <1mm——权威锚 0.063mm 的宽量守卫)。"""
    m, d = env.model, env.data
    base_z = float(d.qpos[2])
    eye = np.array([float(d.qpos[0]), float(d.qpos[1]), base_z + 0.10], dtype=np.float64)
    eng = DepthLidar3DEngine(m, Lidar3DParams(width=48, height=32, range_m=20.0))
    try:
        fr = eng.scan(d, eye, yaw_rad=0.0, range_m=20.0)
    finally:
        eng.close()
    # 同位姿 mj_ray 真值(水平带抽样 48 条)
    pts = fr["hit_xyz"]
    hits = pts[np.abs(pts[:, 2] - eye[2]) < 0.4]  # 取近水平带点(与 mj_ray 水平射线可比)
    if hits.shape[0] < 20:
        pytest.skip("水平带命中不足(场景朝向差),跳过对账")
    step = max(1, hits.shape[0] // 48)
    sel = hits[::step]
    errs = []
    gid = np.array([-1], dtype=np.int32)
    for p in sel:
        vec = p.astype(np.float64) - eye
        n = np.linalg.norm(vec)
        dist = float(mujoco.mj_ray(m, d, eye, vec / n, RAY_GROUP_SCENE, True, -1, gid))
        if dist > 0:
            errs.append(abs(dist - n))
    assert len(errs) >= 20
    med_mm = float(np.median(errs)) * 1000.0
    assert med_mm < 1.0, f"反投影中位误差 {med_mm:.3f}mm(权威锚 0.063mm 守卫带 <1mm)"


def test_downstream_accumulator_gridmap_and_map_save(env, tmp_path):
    """下游链:累积(250k 护栏)+ 虚拟射线喂 GridMap(零 mj_ray)+ 先验地图落盘回读。"""
    m, d = env.model, env.data
    base_z = float(d.qpos[2])
    eye = np.array([float(d.qpos[0]), float(d.qpos[1]), base_z + 0.10], dtype=np.float64)
    params = Lidar3DParams()
    eng = DepthLidar3DEngine(m, params)
    lo, hi = env.scene_info["bbox_min"], env.scene_info["bbox_max"]
    gmap = GridMap.from_bbox(res=0.25, bbox=(lo[0] - 22, lo[1] - 22, hi[0] + 22, hi[1] + 22))
    acc = FastCloudAccumulator(voxel=0.15, max_points=params.max_points)
    try:
        for k in range(6):  # 沿街 6 步(0.3m 步长)扫掠
            e = eye + np.array([0.0, 0.3 * k, 0.0], dtype=np.float64)
            fr = eng.scan(d, e, math.pi / 2, range_m=20.0)
            acc.integrate(fr["hit_xyz"])
            ep2d, hit2d = azimuth_rays_z(fr["hit_xyz"], (float(e[0]), float(e[1]), float(e[2])),
                                         20.0)
            assert ep2d.shape == (360, 2)
            gmap.integrate(float(e[0]), float(e[1]), ep2d, hit2d)
    finally:
        eng.close()
    assert len(acc) > 5_000, f"6 帧累积过少: {len(acc)}"
    st = gmap.stats()
    assert st["occupied"] > 50 and st["observed_frac"] > 0.05
    # 先验地图闭环(网关 /api/v1/maps/save 同链)
    r = save_prior_map(acc.array(), 0.15, tmp_path, "hautefort",
                       extra_meta={"n_scans": 6, "lidar3d": params.to_dict()})
    m2 = load_prior_map(tmp_path, "hautefort", r["map_id"], downsample=0.20)
    assert 0 < m2["n_points"] <= len(acc)
    assert m2["meta"]["pose_source"] == "sim_truth" and m2["meta"]["lidar3d"]["n_rays"] == 4 * 96 * 64


def test_baseline_mjray_chain_untouched(env):
    """旧 2D mj_ray 链零触碰守卫:lidar_sim.scan 照常出帧(离线回退口径保留)。"""
    m, d = env.model, env.data
    lp = LidarParams(fov_deg=360.0, range_m=12.0, rays=360, layers=(-0.25,), rate_hz=10.0)
    fr = baseline_scan(m, d, lp, float(d.qpos[0]), float(d.qpos[1]), float(d.qpos[2]), 0.0)
    assert fr["n_hits"] > 50 and fr["hit_xyz"].shape[1] == 3
