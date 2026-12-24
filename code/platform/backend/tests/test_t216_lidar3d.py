"""票 216 · lidar3d 单测(GPU 深度 4×90° 反投影 3D 雷达——票 215 定案 1/2/5/7 + 五条红线)。

纯 numpy 面(参数/预设/像素栅格/体素去重/累积器 250k 上限/虚拟射线/先验地图存取)
backend venv 直跑;引擎段(mujoco+GL)缺席自动 skip——在册引擎实证走 code/.venv
(test_t216_engine_hautefort.py 真场景档)。
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from lidar3d import (  # noqa: E402
    FastCloudAccumulator,
    LIDAR3D_PRESETS,
    MAP_POSE_SOURCE,
    Lidar3DParams,
    azimuth_rays_z,
    delete_prior_map,
    list_prior_maps,
    load_prior_map,
    make_map_id,
    pixel_grid_rays_cam_frame,
    save_prior_map,
    voxel_dedup,
    voxel_tag,
)


# ---- 参数与三档预设(票 215 定案 2) ----

def test_params_defaults_and_tiers():
    p = Lidar3DParams()
    assert (p.width, p.height) == (96, 64) and p.range_m == 20.0
    assert p.rate_hz == 5.0 and p.voxel == 0.15 and p.max_points == 250_000
    assert p.n_faces == 4
    assert set(LIDAR3D_PRESETS) == {"mapping_std", "mapping_fine", "patrol_light"}
    assert LIDAR3D_PRESETS["mapping_std"]["width"] == 96
    assert LIDAR3D_PRESETS["patrol_light"]["elev_clip_deg"] == [-30.0, 35.0]


def test_params_fovy_square_pixels():
    # 方像素精确 fovy:96×64→67.38°(垂直覆盖 -31.2°..+36.2°);64×64→90°;128×86→67.80°
    assert abs(Lidar3DParams(96, 64).fovy_deg - 67.38) < 0.01
    assert abs(Lidar3DParams(64, 64).fovy_deg - 90.0) < 0.01
    assert abs(Lidar3DParams(128, 86).fovy_deg - 67.80) < 0.01


def test_params_from_json_tier_and_override():
    p = Lidar3DParams.from_json('{"tier": "mapping_fine"}')
    assert (p.width, p.height, p.voxel) == (128, 86, 0.10)
    p2 = Lidar3DParams.from_json({"tier": "patrol_light", "rate_hz": 8.0})
    assert p2.rate_hz == 8.0 and p2.range_m == 12.0 and p2.elev_clip_deg == (-30.0, 35.0)
    # 未知键白名单丢弃(tier/notice 扩展字段透传零影响——同 LidarParams 口径)
    p3 = Lidar3DParams.from_json({"tier": "mapping_std", "notice": "x", "tier_note": 1})
    assert p3.width == 96
    with pytest.raises(ValueError):
        Lidar3DParams.from_json({"width": 4})       # 域下限
    with pytest.raises(ValueError):
        Lidar3DParams.from_json({"range_m": 100})   # 超量程域
    with pytest.raises(ValueError):
        Lidar3DParams.from_json({"voxel": 0.01})    # 超体素域


def test_params_to_dict_shape():
    d = Lidar3DParams().to_dict()
    for k in ("width", "height", "n_faces", "fovy_deg", "range_m", "rate_hz", "voxel",
              "max_points", "n_rays"):
        assert k in d
    assert d["n_rays"] == 4 * 96 * 64


# ---- 平面反投影系数(红线②) ----

def test_pixel_grid_offsets_and_range_scale():
    w, h = 96, 64
    fovy = math.degrees(2.0 * math.atan(h / w))
    offsets, rs = pixel_grid_rays_cam_frame(w, h, fovy)
    assert offsets.shape == (h * w, 3) and rs.shape == (h * w,)
    tan_hy = math.tan(math.radians(fovy) * 0.5)
    tan_hx = tan_hy * (w / h)
    # 中心像素偏移≈半像素量化(偶数宽中心列 w/2 偏 0.5px);四角 |ox|≈tan(hfov/2)
    c = (h // 2) * w + (w // 2)
    assert abs(offsets[c, 1]) <= tan_hx / w * 1.01 and abs(offsets[c, 2]) <= tan_hy / h * 1.01
    corner = 0
    # NDC 全幅 2:角像素 ox = tan_hx·(1 − 1/w)(u=0.5px → ndc_x = 1/w − 1)
    assert abs(abs(offsets[corner, 1]) - tan_hx * (1 - 1.0 / w)) < 1e-3
    assert abs(offsets[corner, 0] - 1.0) < 1e-6           # [1, ox, oy] 首元恒 1(平面深度)
    assert np.all(rs >= 1.0) and rs.max() > math.hypot(tan_hx, tan_hy) * 0.98


# ---- 体素去重与累积器(250k 硬上限护栏) ----

def test_voxel_dedup():
    pts = np.array([[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [1.0, 1.0, 1.0]], np.float32)
    d = voxel_dedup(pts, 0.15)
    assert d.shape[0] == 2  # 前两点同体素
    assert voxel_dedup(np.zeros((0, 3), np.float32), 0.15).shape[0] == 0


def test_accumulator_dedup_and_cap():
    acc = FastCloudAccumulator(voxel=0.15, max_points=5)
    rng = np.random.default_rng(0)
    pts = rng.uniform(0, 10, (1000, 3)).astype(np.float32)
    n1 = acc.integrate(pts)
    assert n1 == 5 and len(acc) == 5 and acc.full  # 截到 cap 且置位
    assert acc.integrate(pts) == 0                 # 满额短路
    a = acc.array()
    assert a.shape == (5, 3) and a.dtype == np.float32
    # 正常容量:跨帧体素去重
    acc2 = FastCloudAccumulator(voxel=0.5, max_points=100_000)
    k = acc2.integrate(pts)
    assert acc2.integrate(pts) == 0                # 同一帧重复=零新增
    assert len(acc2) == k == len(np.unique(np.floor(pts * np.float32(2.0)).astype(np.int64),
                                           axis=0))
    with pytest.raises(ValueError):
        FastCloudAccumulator(voxel=0)
    with pytest.raises(ValueError):
        FastCloudAccumulator(voxel=0.15, max_points=0)


# ---- 虚拟射线(GridMap 兼容,零额外 mj_ray) ----

def test_azimuth_rays_wall_ring():
    # 合成环墙:半径 6m 全方位命中 + 高度带外点(应被 band 滤除不干扰)
    eye = (1.0, 2.0, 1.0)
    az = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    wall = np.stack([eye[0] + 6.0 * np.cos(az), eye[1] + 6.0 * np.sin(az),
                     np.full_like(az, eye[2])], axis=-1).astype(np.float32)
    ep, hm = azimuth_rays_z(wall, eye, 12.0, n_rays=360, band_half_m=0.35)
    assert ep.shape == (360, 2) and hm.all()
    r = np.hypot(ep[:, 0] - eye[0], ep[:, 1] - eye[1])
    assert np.allclose(r, 6.0, atol=0.12)  # 1° 分箱角量化误差 ≤ 6·sin(0.5°)≈0.05+浮点
    # 全空场景:端点=量程端点(hit=False,free 语义)
    ep2, hm2 = azimuth_rays_z(np.zeros((0, 3), np.float32), eye, 12.0, n_rays=360)
    assert not hm2.any()
    assert np.allclose(np.hypot(ep2[:, 0] - eye[0], ep2[:, 1] - eye[1]), 12.0)
    # band 外(距传感器 ±0.35m 之外)的点不进 2D 射线
    low = np.array([[eye[0] + 3.0, eye[1], eye[2] - 2.0]], np.float32)
    _, hm3 = azimuth_rays_z(np.vstack([wall, low]), eye, 12.0, n_rays=360, band_half_m=0.35)
    assert hm3.sum() == 360  # low 点被滤除,环墙照常全覆盖


# ---- 先验地图契约(票 215 定案 5/7) ----

def test_map_id_and_voxel_tag():
    assert voxel_tag(0.15) == "vox150" and voxel_tag(0.10) == "vox100"  # 千分位米
    mid = make_map_id(0.15, ts=1764561600)
    assert mid == "v20251201_1200_vox150"


def test_prior_map_roundtrip_and_pose_source_lock(tmp_path):
    rng = np.random.default_rng(1)
    pts = rng.uniform(-5, 5, (800, 3)).astype(np.float32)
    r = save_prior_map(pts, 0.15, tmp_path, "hautefort",
                       extra_meta={"pose_source": "slam_lidar_inertial",  # 越权尝试被锁
                                   "n_scans": 7, "trajectory": [[0, 0, 0, 0]]},
                       ts=1764561600)
    assert r["map_id"] == "v20251201_1200_vox150"
    m = load_prior_map(tmp_path, "hautefort", r["map_id"])
    # 同量化口径体素键多重集精确一致(还原一致性)
    origin = np.floor(pts.min(axis=0).astype(np.float64))
    keys = lambda a: set(map(tuple, np.floor(
        (a.astype(np.float64) - origin) / 0.15).astype(np.int64).tolist()))
    assert keys(m["points"]) == keys(pts)
    assert m["meta"]["pose_source"] == MAP_POSE_SOURCE == "sim_truth"  # 强制诚实标注
    assert m["meta"]["n_scans"] == 7 and m["meta"]["schema"] == "prior_map_v1"
    # 0.20m 降采样(巡检先验层轻量档)
    m2 = load_prior_map(tmp_path, "hautefort", r["map_id"], downsample=0.20)
    assert 0 < m2["n_points"] < m["n_points"]
    # 列表/删除
    lst = list_prior_maps(tmp_path, "hautefort")
    assert len(lst) == 1 and lst[0]["n_points"] == r["n_points"]
    with pytest.raises(FileNotFoundError):
        load_prior_map(tmp_path, "hautefort", "v19700101_0000_vox150")
    with pytest.raises(ValueError):
        save_prior_map(np.zeros((0, 3), np.float32), 0.15, tmp_path, "hautefort")
    assert delete_prior_map(tmp_path, "hautefort", r["map_id"])
    assert list_prior_maps(tmp_path) == []


# ---- 引擎段(mujoco+GL 缺席 skip;真场景实证走 code/.venv 档) ----

def test_engine_red_lines_on_tiny_world():
    """红线①④恢复纪律 + 红线②③几何正确性:微型 MJCF(一面墙)上反投影距离对账。"""
    mujoco = pytest.importorskip("mujoco")
    from lidar3d import DepthLidar3DEngine

    xml = """
    <mujoco>
      <worldbody>
        <geom name="floor" type="plane" size="20 20 0.1" pos="0 0 0" group="1"/>
        <geom name="wall" type="box" size="0.1 5 2.0" pos="5 0 2.0" group="1"/>
      </worldbody>
    </mujoco>
    """
    # (geomgroup 红线:引擎仅见场景组 1——scene_l0 装配约定,真实场景全部在组 1)
    m = mujoco.MjModel.from_xml_string(xml)
    m.vis.quality.offsamples = 4  # 模拟平台缺省 MSAA(构造后须恢复)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    params = Lidar3DParams(width=32, height=24, range_m=10.0, rate_hz=5.0, znear_m=0.10)
    eng = DepthLidar3DEngine(m, params)
    try:
        assert int(m.vis.quality.offsamples) == 4  # 红线①:构造期 offsamples=0 已恢复
        eye = np.array([0.0, 0.0, 1.0])
        fr = eng.scan(d, eye, 0.0)
        assert int(m.vis.global_.fovy) != 0        # fovy 已恢复(float;非 67.38 残留)
        assert fr["n_hits"] > 0
        pts = fr["hit_xyz"]
        # 红线②③:+X 面墙 x=4.9(墙面内侧)——face_yaw=0 的命中 x≈4.9;地面命中 z≈0
        wall_pts = pts[np.abs(pts[:, 0] - 4.9) < 0.05]
        floor_pts = pts[np.abs(pts[:, 2]) < 0.03]
        assert wall_pts.shape[0] > 10 and floor_pts.shape[0] > 10
        assert abs(np.median(wall_pts[:, 0]) - 4.9) < 0.02  # 毫米级平面距离(平面公式正确)
        assert fr["n_rays"] == 4 * 32 * 24
        assert fr["elapsed_ms"] > 0
    finally:
        eng.close()


def test_gateway_source_red_line_five():
    """红线⑤静态守卫:网关不再持有 _cam_renderer 跨任务缓存;3D 端点/帧环/free_roam 在位。
    (AST/源检——gateway 模块顶层 import mujoco,backend venv 不导入本体)"""
    src = (Path(__file__).resolve().parents[1] / "app" / "runners" / "assets"
           / "m4_platform" / "gateway_velocity.py").read_text(encoding="utf-8")
    import ast
    tree = ast.parse(src)
    # 红线⑤:AST 级守卫——不再存在 self._cam_renderer 属性读写(注释提及不算)
    attrs = [n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)]
    assert "_cam_renderer" not in attrs
    fns = {n.name: n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))}
    assert "_lidar3d_tick" in fns
    st = fns["start_task"]
    kwargs = [a.arg for a in st.args.kwonlyargs] + [a.arg for a in st.args.args]
    assert "free_roam" in kwargs
    for ep in ("/api/v1/lidar3d", "/api/v1/lidar3d/frames", "/api/v1/lidar3d/cloud",
               "/api/v1/lidar3d/map", "/api/v1/maps/save", "--lidar3d"):
        assert ep in src
    assert "DepthLidar3DEngine(env.model, self.lidar3d_params)" in src  # 任务线程内构造
    assert "lidar3d_engine.close()" in src                              # finally 收口


def test_platform_presets_mirror_gateway_tiers():
    """平台 LIDAR3D_PRESETS(展示镜像)与网关 lidar3d 单一来源 tier 对齐。"""
    pytest.importorskip("httpx")  # app.services.mapping 依赖 backend venv 依赖面
    from app.services.mapping import LIDAR3D_PRESETS as PLAT
    tiers = {v["tier"] for v in PLAT.values()}
    assert tiers == set(LIDAR3D_PRESETS)
    for v in PLAT.values():
        gw = Lidar3DParams.from_json({"tier": v["tier"]})
        assert gw.width == v["width"] and gw.height == v["height"]
        assert gw.range_m == v["range_m"] and gw.rate_hz == v["rate_hz"]
        assert gw.voxel == v["voxel"]
