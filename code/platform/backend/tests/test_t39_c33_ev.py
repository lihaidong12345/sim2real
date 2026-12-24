"""票39/C33 室内定位清偿单测:is_indoor_plan 门控 + EV 注入器帧变换 + world 模板零插件守卫。"""
import math
import sys
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
REPO = BACKEND.parent.parent
sys.path.insert(0, str(BACKEND))
sys.path.insert(0, str(BACKEND / "app" / "runners" / "assets"))

from app.runners.scene_support import is_indoor_plan  # noqa: E402
import c33_ev_inject as inj  # noqa: E402


def quat_rotate(q, v):
    """Hamilton (w,x,y,z) 四元数旋转作用量:v' = q ⊗ v ⊗ q*。"""
    w, x, y, z = q
    u = (x, y, z)
    uv = (u[0] * v[0] + u[1] * v[1] + u[2] * v[2],)
    cross = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    return (
        v[0] + 2 * w * cross[0] + 2 * (u[1] * cross[2] - u[2] * cross[1]),
        v[1] + 2 * w * cross[1] + 2 * (u[2] * cross[0] - u[0] * cross[2]),
        v[2] + 2 * w * cross[2] + 2 * (u[0] * cross[1] - u[1] * cross[0]),
    )


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


class TestIsIndoorPlan:
    def test_indoor(self):
        assert is_indoor_plan({"ring_kind": "indoor"}) is True

    def test_outdoor_envelope(self):
        assert is_indoor_plan({"ring_kind": "envelope"}) is False

    def test_missing_kind_is_outdoor(self):
        assert is_indoor_plan({}) is False


class TestGzPoseToNed:
    def test_position_axes_swap(self):
        # ENU(x=东,y=北,z=上) → NED(x=北,y=东,z=-上)
        (n, e, d), _ = inj.gz_pose_to_ned((1.0, 2.0, 3.0), (1.0, 0.0, 0.0, 0.0))
        assert (n, e, d) == pytest.approx((2.0, 1.0, -3.0))

    def test_identity_gz_body_is_yaw90_level(self):
        # ev15 实锤回归守卫:gz identity 出生(机头朝东)必须喂成 NED yaw≈90° 水平,
        # 三明治共轭旧实现给 0°(90° 航向错 → 位置控制错向推飞机体)
        _, q = inj.gz_pose_to_ned((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        assert abs(abs(yaw_deg(q)) - 90.0) < 1e-6
        assert abs(yaw_deg(q)) != 0.0

    def test_body_axes_map_frd(self):
        # 机体 FRD 元组映射:前=(1,0,0)→东(0,1,0)NED;右=(0,1,0)→南(-1,0,0);下=(0,0,1)→下(0,0,1)
        _, q = inj.gz_pose_to_ned((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        assert quat_rotate(q, (1, 0, 0)) == pytest.approx((0, 1, 0), abs=1e-6)
        assert quat_rotate(q, (0, 1, 0)) == pytest.approx((-1, 0, 0), abs=1e-6)
        assert quat_rotate(q, (0, 0, 1)) == pytest.approx((0, 0, 1), abs=1e-6)

    def test_enu_yawed_body_keeps_true_heading(self):
        # gz 机头朝北(ENU yaw=90°)→ NED 真值航向应为 0°(北),ev16 实锤 err≈0 口径
        q_gz = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        _, q = inj.gz_pose_to_ned((0.0, 0.0, 0.0), q_gz)
        assert abs(yaw_deg(q)) < 1e-6

    def test_yawed_body_level(self):
        q_gz = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
        _, q = inj.gz_pose_to_ned((0.0, 0.0, 0.0), q_gz)
        roll = math.degrees(math.atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q[0] * q[2] - q[3] * q[1])))))
        assert abs(roll) < 1e-6 and abs(pitch) < 1e-6


class TestEmaVec:
    def test_converges_toward_raw(self):
        v = (0.0, 0.0, 0.0)
        for _ in range(30):
            v = inj.ema_vec(v, (1.0, 0.0, 0.0))
        assert v[0] == pytest.approx(1.0, abs=1e-3)

    def test_alpha_semantics(self):
        assert inj.ema_vec((0.0,), (2.0,), alpha=1.0)[0] == 2.0
        assert inj.ema_vec((0.0,), (2.0,), alpha=0.0)[0] == 0.0


class TestQuatHelpers:
    def test_mul_identity(self):
        assert inj.quat_mul((1, 0, 0, 0), (0.6, 0.8, 0.0, 0.0)) == pytest.approx(
            (0.6, 0.8, 0.0, 0.0))

    def test_conj_inverse(self):
        q = inj.quat_normalize((1, 2, 3, 4))
        assert inj.quat_mul(q, inj.quat_conj(q)) == pytest.approx((1, 0, 0, 0), abs=1e-12)

    def test_normalize_unit(self):
        assert sum(c * c for c in inj.quat_normalize((1, 2, 3, 4))) == pytest.approx(1.0)


@pytest.mark.parametrize("scene", ["replica_hotel_0", "replica_office_0"])
def test_scene_worlds_zero_plugins(scene):
    """C33 world 模板回归守卫:显式 <plugin> 会让 gz 跳过 server.config 自动挂载,
    传感器系统全缺(PX4 全盲,票39 实锤)。出厂场景 world 必须零插件。"""
    for sdf in (REPO / "assets" / "scenes" / scene / "worlds").glob("*.sdf"):
        text = sdf.read_text(encoding="utf-8")
        assert "<plugin" not in text, f"{sdf.name} 含 <plugin>,gz 传感器系统将被跳过"
