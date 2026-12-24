"""票 118 · lidar_sim 纯逻辑单测（参数域/角度布局/JSON 解析/体素点云——无 mujoco，base 直跑）。"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "app" / "runners" / "assets" / "m4_platform"))

from lidar_sim import CloudAccumulator, LidarParams  # noqa: E402


def test_params_defaults_and_domain():
    p = LidarParams()
    assert p.fov_deg == 360.0 and p.range_m == 12.0 and p.rays == 360
    assert p.layers == (-0.25,) and p.rate_hz == 10.0
    with pytest.raises(ValueError):
        LidarParams(fov_deg=400)
    with pytest.raises(ValueError):
        LidarParams(range_m=0.5)
    with pytest.raises(ValueError):
        LidarParams(rays=4)
    with pytest.raises(ValueError):
        LidarParams(layers=(-0.1, -0.2, -0.3, -0.4, -0.5))  # 5 层超限
    with pytest.raises(ValueError):
        LidarParams(rate_hz=100)


def test_params_layers_sorted_and_scalar():
    p = LidarParams(layers=(-0.35, -0.15))
    assert p.layers == (-0.35, -0.15)  # 排序归一
    p2 = LidarParams(layers=-0.25)     # 标量 → 单层
    assert p2.layers == (-0.25,)


def test_from_json_roundtrip_and_unknown_keys_ignored():
    p = LidarParams.from_json('{"fov_deg":270,"range_m":16,"rays":180,"layers":[-0.2],"rate_hz":20,"x":1}')
    assert (p.fov_deg, p.range_m, p.rays, p.layers, p.rate_hz) == (270.0, 16.0, 180, (-0.2,), 20.0)
    assert p.to_dict() == {"fov_deg": 270.0, "range_m": 16.0, "rays": 180,
                           "layers": [-0.2], "rate_hz": 20.0}
    p2 = LidarParams.from_json(p.to_dict())  # dict 直入
    assert p2.to_dict() == p.to_dict()


def test_ray_angles_full_circle_no_duplicate():
    p = LidarParams(fov_deg=360, rays=360)
    a = p.ray_angles(yaw=0.0)
    assert a.shape == (360,)
    assert abs(a[1] - a[0] - np.deg2rad(1.0)) < 1e-9     # 1° 步进
    gap = (a[0] - a[-1]) % (2 * np.pi)                   # 首尾衔接 = 一步(无重复 0°)
    assert min(gap, 2 * np.pi - gap) < 1e-6 or abs(gap - np.deg2rad(1.0)) < 1e-6
    # yaw 平移:全部角 +yaw
    b = p.ray_angles(yaw=0.7)
    assert np.allclose((b - a) % (2 * np.pi), 0.7, atol=1e-9)


def test_ray_angles_sector_centered_on_yaw():
    p = LidarParams(fov_deg=90, rays=181)
    a = p.ray_angles(yaw=0.0)
    assert a.shape == (181,)
    assert abs(a[0] - (2 * np.pi - np.pi / 4)) < 1e-9 and abs(a[-1] - np.pi / 4) < 1e-9  # ±45°
    b = p.ray_angles(yaw=np.pi / 2)
    assert np.allclose((b - a - np.pi / 2 + np.pi) % (2 * np.pi) - np.pi, 0.0, atol=1e-9)


def test_cloud_accumulator_voxel_dedup():
    acc = CloudAccumulator(voxel=0.5)
    pts = np.array([[0.1, 0.1, 0.1], [0.2, 0.2, 0.2],   # 同体素
                    [10.0, 0.0, 0.0],                    # 异体素
                    [-0.1, -0.1, -0.1]])                 # 与首点同体素(int 截断)
    assert acc.integrate(pts) == 2
    assert len(acc) == 2
    assert acc.integrate(np.array([[0.3, 0.3, 0.3]])) == 0  # 已占体素不增
    arr = acc.array()
    assert arr.shape == (2, 3)
    assert 9.9 < arr[:, 0].max() < 10.1


def test_cloud_accumulator_empty():
    acc = CloudAccumulator()
    assert len(acc) == 0
    assert acc.array().shape == (0, 3)
    assert acc.integrate(np.zeros((0, 3))) == 0
