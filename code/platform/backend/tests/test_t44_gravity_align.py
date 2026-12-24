"""票44 real2sim_gravity_align 单测:合成倾斜楼体点云 → 重力/尺度恢复。"""
import numpy as np
import pytest

from scripts.real2sim_gravity_align import estimate_similarity


def _building_points(n: int = 40_000, seed: int = 3) -> np.ndarray:
    """合成楼体壳:26×14 铺装(大于屋顶,真实不对称) + 20×10 楼体 + z=8 屋面 + 四面墙。"""
    rng = np.random.default_rng(seed)
    x, y = rng.uniform(-10, 10, n), rng.uniform(-5, 5, n)
    gx, gy = rng.uniform(-13, 13, n), rng.uniform(-7, 7, n)
    pick = rng.uniform(0, 6, n).astype(int)
    pts = np.empty((n, 3))
    pts[pick == 0] = np.stack([gx, gy, np.zeros(n)], axis=1)[pick == 0]      # 铺装(最大)
    pts[pick == 1] = np.stack([x * 0.8, y * 0.8, np.full(n, 8.0)], axis=1)[pick == 1]  # 屋面
    pts[pick == 2] = np.stack([np.full(n, -10.0), y, x / 4 + 4], axis=1)[pick == 2]  # 墙 x-
    pts[pick == 3] = np.stack([np.full(n, 10.0), y, x / 4 + 4], axis=1)[pick == 3]   # 墙 x+
    pts[pick == 4] = np.stack([x, np.full(n, -5.0), y / 2 + 4], axis=1)[pick == 4]   # 墙 y-
    pts[pick == 5] = np.stack([x, np.full(n, 5.0), y / 2 + 4], axis=1)[pick == 5]    # 墙 y+
    return pts


def _rotAxis(axis: np.ndarray, deg: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    t = np.radians(deg)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * (K @ K)


def _tilt() -> np.ndarray:
    return _rotAxis(np.array([0.0, 0.0, 1.0]), 35.0) @ _rotAxis(np.array([1.0, 0.0, 0.0]), 22.0)


def test_recovers_gravity_and_scale():
    pts = _building_points() @ _tilt().T  # 任意倾斜
    rep = estimate_similarity(pts, target_height_m=16.0, seed=42)
    R, s = np.asarray(rep["R"]), rep["scale"]
    aligned = (pts @ R.T) * s

    lo, hi = np.percentile(aligned[:, 2], [1, 99])
    assert (hi - lo) == pytest.approx(16.0, rel=0.05)  # 高度恢复到目标

    # 竖直性:最低大平面(地面)法线 ≈ +Z → 地面点 z 方差极小
    ground = aligned[aligned[:, 2] < lo + 0.05 * (hi - lo)]
    assert ground[:, 2].std() < 0.02 * s

    # 极性:楼体在地面之上(质心高于地面)
    assert aligned[:, 2].mean() > lo


def test_polarity_flips_when_inverted():
    inv = _rotAxis(np.array([1.0, 0.0, 0.0]), 180.0)  # 倒置(屋顶朝下,铺装朝上)
    pts = _building_points() @ (inv @ _tilt()).T
    rep = estimate_similarity(pts, target_height_m=16.0, seed=42)
    R, s = np.asarray(rep["R"]), rep["scale"]
    aligned = (pts @ R.T) * s
    lo, hi = np.percentile(aligned[:, 2], [1, 99])
    # 无论输入极性,输出楼体总在地面之上
    assert aligned[:, 2].mean() > lo
    assert (hi - lo) == pytest.approx(16.0, rel=0.05)


def test_no_planes_raises():
    rng = np.random.default_rng(0)
    blob = rng.normal(size=(5000, 3)) * 10.0  # 各向同性团块,无大平面
    with pytest.raises(ValueError):
        estimate_similarity(blob, target_height_m=16.0)
