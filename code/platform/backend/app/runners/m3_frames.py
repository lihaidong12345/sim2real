"""M3 场景飞行的纯数学件（票据 21）：世界 ENU↔NED 变换 + EKF 原点自标定。

无 mavsdk 依赖（Windows 后端 venv 可导入、可单测）；WSL 飞行脚本
m3_fly_offboard.py 经 __file__ 引导 sys.path 复用同一实现。

帧约定（v1 gt_metrics.py 实锤的 PX4-gz 桥映射）：
  世界 ENU（scene_import flight_plan 口径：x=东,y=北,z=up,地板 0）
  世界 NED：x=北=世界 y，y=东=世界 x，z=down=-世界 z
  EKF local NED 原点：SITL 下两种约定均出现过（世界原点 / 上电出生点），
  由 OriginCalib 用「出生点世界坐标 + 上电首帧位置」反推，两种都能正确飞。
"""


def enu_to_ned_world(x_e: float, y_n: float, z_u: float) -> tuple[float, float, float]:
    """世界 ENU → 世界 NED。"""
    return y_n, x_e, -z_u


def ned_to_enu_world(n: float, e: float, d: float) -> tuple[float, float, float]:
    """世界 NED → 世界 ENU。"""
    return e, n, -d


class OriginCalib:
    """EKF local 原点的世界坐标自标定：boot 时机体在 spawn（世界 ENU 已知）。

    local_ned(v_world) = enu_to_ned_world(v_world - origin_world)
    上电读一帧位置即得 origin_world = spawn_world - ned_to_enu_world(local_ned)。
    """

    def __init__(self, spawn_enu) -> None:
        self.spawn_enu = tuple(float(v) for v in spawn_enu)
        self.origin_world: tuple[float, float, float] | None = None

    def calibrate(self, cur_ned) -> None:
        n, e, d = cur_ned
        cur_world = ned_to_enu_world(n, e, d)
        self.origin_world = tuple(round(s - c, 6) for s, c in zip(self.spawn_enu, cur_world))

    @property
    def ok(self) -> bool:
        return self.origin_world is not None

    def to_local(self, x_e: float, y_n: float, z_u: float) -> tuple[float, float, float]:
        assert self.origin_world is not None
        ox, oy, oz = self.origin_world
        return enu_to_ned_world(x_e - ox, y_n - oy, z_u - oz)

    def to_world(self, n: float, e: float, d: float) -> tuple[float, float, float]:
        assert self.origin_world is not None
        ox, oy, oz = self.origin_world
        wx, wy, wz = ned_to_enu_world(n, e, d)
        return wx + ox, wy + oy, wz + oz


def ring_waypoints(center_x: float, center_y: float, radius: float, height: float) -> list[tuple[float, float, float]]:
    """8 点环（v1 fly_ring_offboard 同款方位序列）。"""
    return [(center_x + radius * i, center_y + radius * j, height)
            for i, j in ((1.0, 0.0), (0.7071, -0.7071), (0.0, -1.0), (-0.7071, -0.7071),
                         (-1.0, 0.0), (-0.7071, 0.7071), (0.0, 1.0), (0.7071, 0.7071))]
