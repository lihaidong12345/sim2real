# M4 平台自持训练包 · 雷达扫描模拟（票 118 L1 · 真射线扫描）
# 2D 多线雷达模拟：LidararParams 全参数化（FOV/量程/线数/层高/频率），mujoco.mj_ray 逐线
# 水平射线（世界系 = 场景 ENU，z-up），返回命中点 + 每线距离（miss=-1）+ 端点（miss=量程端点，
# 供 L2 栅格 free-space 积分）。扫描与策略观测解耦（票 118 设计点 3：雷达不进 obs，m4 盲走
# 策略不改）——只做感知模拟/建图/可视化。
# 几何可见性 = group 1（场景静态 geom，scene_l0 约定）——机器人视觉 geom 在 group 2、
# 碰撞 geom 在 group 3，均天然排除（127 复盘自遮挡修复：B2 官方视觉 geom 原为 group 1，
# 与场景同组 → 近场回波 81% 是狗自身腿/机身；见 robots.py 同步补丁）。
# 天花板 group 5 不参与（水平射线与地面导航正交，同 ray_ground 口径）。
# 纯 numpy 部分可后端 pytest 直接单测（mujoco 仅 scan() 内 import）。
import time
from dataclasses import dataclass, field

import numpy as np

# 参数域（票面分级表：FOV 90/180/270/360、量程 8/12/16m、线数 90/180/360、层 1-4、频率 10/20Hz
# 为典型档；域校验放宽到连续区间，档位由前端预设收敛）
FOV_RANGE = (1.0, 360.0)
RANGE_RANGE = (1.0, 64.0)
RAYS_RANGE = (8, 1080)
LAYERS_RANGE = (1, 4)
RATE_RANGE = (1.0, 50.0)

# 场景静态 geom 掩码（group 1 = 地面导航可见；scene_l0.RAY_GROUP_SCENE 同口径）
RAY_GROUP_SCENE = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)


@dataclass
class LidarParams:
    """扫描参数（票 118 设计点 1：与 111 训练配置同风格全参数化）。"""

    fov_deg: float = 360.0          # 水平视场（<360 时以体朝向为中心）
    range_m: float = 12.0           # 量程 m
    rays: int = 360                 # 每层射线数
    layers: tuple = (-0.25,)        # 扫描层高（相对 base 的 z 偏移，负=向下）
    rate_hz: float = 10.0           # 扫描频率

    def __post_init__(self):
        self.fov_deg = float(self.fov_deg)
        self.range_m = float(self.range_m)
        self.rays = int(self.rays)
        self.rate_hz = float(self.rate_hz)
        if isinstance(self.layers, (int, float)):
            self.layers = (float(self.layers),)
        self.layers = tuple(sorted(float(v) for v in self.layers))
        lo, hi = FOV_RANGE
        if not lo <= self.fov_deg <= hi:
            raise ValueError(f"fov_deg ∈ {FOV_RANGE}，收到 {self.fov_deg}")
        lo, hi = RANGE_RANGE
        if not lo <= self.range_m <= hi:
            raise ValueError(f"range_m ∈ {RANGE_RANGE}，收到 {self.range_m}")
        lo, hi = RAYS_RANGE
        if not lo <= self.rays <= hi:
            raise ValueError(f"rays ∈ {RAYS_RANGE}，收到 {self.rays}")
        lo, hi = LAYERS_RANGE
        if not lo <= len(self.layers) <= hi:
            raise ValueError(f"层数 ∈ {LAYERS_RANGE}，收到 {len(self.layers)}")
        lo, hi = RATE_RANGE
        if not lo <= self.rate_hz <= hi:
            raise ValueError(f"rate_hz ∈ {RATE_RANGE}，收到 {self.rate_hz}")

    @classmethod
    def from_json(cls, s: str | dict) -> "LidarParams":
        import json

        d = s if isinstance(s, dict) else json.loads(s)
        known = {k: v for k, v in d.items() if k in cls.__dataclass_fields__}
        return cls(**known)

    def to_dict(self) -> dict:
        return {"fov_deg": self.fov_deg, "range_m": self.range_m, "rays": self.rays,
                "layers": list(self.layers), "rate_hz": self.rate_hz}

    def ray_angles(self, yaw: float = 0.0) -> np.ndarray:
        """每层射线方位角（rad，世界系）。360° = 均分不闭环节点；<360° = 以 yaw 为中心的前向扇面。"""
        if self.fov_deg >= 360.0:
            a = 2.0 * np.pi * np.arange(self.rays) / self.rays
        else:
            span = np.deg2rad(self.fov_deg)
            a = -span / 2.0 + span * np.arange(self.rays) / max(self.rays - 1, 1)
        return (a + yaw) % (2.0 * np.pi)


def scan(model, data, params: LidarParams, x: float, y: float, z_base: float,
         yaw: float, geomgroup=None) -> dict:
    """一帧扫描：逐线 mj_ray（水平射线，层高 = z_base + layer）。

    返回 dict（全部世界系）：
      dists      (N,)   每线距离（miss = -1.0），N = rays × 层数
      endpoints  (N,3)  miss = 量程端点；hit = 命中点（L2 free-space 积分用）
      hit_xyz    (M,3)  仅命中点（前端点云）
      n_scans 计时 elapsed_ms 与 n_hits 一并返回。
    """
    import mujoco

    t0 = time.perf_counter()
    angles = params.ray_angles(yaw)
    cos_a, sin_a = np.cos(angles), np.sin(angles)
    dists: list[float] = []
    endpoints: list[tuple[float, float, float]] = []
    hits: list[tuple[float, float, float]] = []
    gid = np.array([-1], dtype=np.int32)
    grp = RAY_GROUP_SCENE if geomgroup is None else geomgroup
    for dz in params.layers:
        pnt = np.array([x, y, z_base + dz])
        for k in range(params.rays):
            vec = np.array([cos_a[k], sin_a[k], 0.0])
            d = float(mujoco.mj_ray(model, data, pnt, vec, grp, True, -1, gid))
            # 传感器量程语义:mj_ray 无界首命中,超 range_m 的命中=miss(端点=量程端点,
            # 不进点云/不进占据栅格——否则观测域被远处墙面撑爆,cov_obs 虚高实测踩坑)
            if d < 0.0 or d > params.range_m:
                d = -1.0
                pe = (x + params.range_m * cos_a[k], y + params.range_m * sin_a[k], pnt[2])
            else:
                pe = (x + d * cos_a[k], y + d * sin_a[k], pnt[2])
                hits.append(pe)
            dists.append(d)
            endpoints.append(pe)
    return {
        "params": params,
        "dists": np.asarray(dists, dtype=np.float32),
        "endpoints": np.asarray(endpoints, dtype=np.float32),
        "hit_xyz": np.asarray(hits, dtype=np.float32) if hits else np.zeros((0, 3), np.float32),
        "n_hits": len(hits),
        "n_rays": len(dists),
        "elapsed_ms": round((time.perf_counter() - t0) * 1000.0, 3),
    }


# ---- 点云累积（体素抽稀，票 118 设计点 2：回传降采样命中点，避免 JSON 膨胀） ----

@dataclass
class CloudAccumulator:
    """世界系点云累积：voxel 体素去重（每体素留首个命中点），序号随帧递增。"""

    voxel: float = 0.15
    _vox: dict = field(default_factory=dict, repr=False)

    def integrate(self, points: np.ndarray) -> int:
        """并入一帧命中点，返回新增体素数。"""
        add = 0
        inv = 1.0 / self.voxel
        for p in np.asarray(points, dtype=np.float64).reshape(-1, 3):
            key = (int(p[0] * inv), int(p[1] * inv), int(p[2] * inv))
            if key not in self._vox:
                self._vox[key] = (float(p[0]), float(p[1]), float(p[2]))
                add += 1
        return add

    def array(self) -> np.ndarray:
        """全量点云（N,3）float32。"""
        if not self._vox:
            return np.zeros((0, 3), np.float32)
        return np.asarray(list(self._vox.values()), np.float32)

    def __len__(self) -> int:
        return len(self._vox)
