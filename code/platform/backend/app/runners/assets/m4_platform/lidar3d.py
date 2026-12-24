# M4 平台自持训练包 · GPU 深度相机 4×90° 反投影 3D 雷达引擎（票 216 · M2 主引擎）
# 权威实现 = 票 212 实测基准 bench_3d_lidar.py 的 DepthLidar4Cam / FastCloudAccumulator /
# voxel_dedup 三件平移入仓（t212_lidar_bench results.json 为验收锚），几何/时序口径逐字保留：
#   默认档 4×96×64（offsamples=0）hautefort 单帧 3.57~3.95 ms / 1.17~1.41 万点 /
#   相对 mj_ray 中位精度 0.063 mm（见 .scratch/sim2real-v4-dog-nav/research/212-*.md §3/§4）。
# 五条工程红线（票 215 带入票 216 的核对清单，实现处逐条留痕）：
#   ①深度 Renderer 构造期临时 offsamples=0 并恢复（MSAA 子像素解析偏置 16~263 mm——
#     构造完立即恢复原值，不影响 RGB 狗眼相机 4×MSAA 抗锯齿）；
#   ②反投影用 mjv_averageCamera（camera[0] 带 ipd/2=34 mm 双目左眼偏移）+ 平面深度公式
#     p = eye + Z·(fwd + ox·right + oy·up)，欧氏裁剪 r = Z·√(1+ox²+oy²) ≤ range
#     （误作径向距离 = 90° 广角四角中位畸变 446 mm / p95 1773 mm）；
#   ③自由相机 azimuth = deg(yaw)（mjCAMERA_FREE 实证 0°=+X/+90°=+Y；勿照搬网关旧
#     _cam_tick 的 az=-deg(yaw)-90，其依赖自定义 fwd，直接组合位姿偏移 ~1.4 m）；
#   ④大场景渲染前临时 znear = 0.10 / extent 并 finally 恢复（默认 near=0.01·extent，
#     hautefort extent 39.9 m → 0.40 m 近墙裁切；Reverse-Z 下收窄实测精度零降级）；
#   ⑤禁止跨线程复用 Renderer（Windows 线程退出销毁其创建的隐藏 GLFW HWND → WGL 上下文
#     永久失效且静默损坏，t212 T2/T2b 实证）——引擎实例只在任务线程 _run 内构造/关闭；
#     + geomgroup=[0,1,0,0,0,0] 自身排除（机器人视觉/碰撞=组 2/3；室内扫天花板开组 5）。
# 旧单层 2D mj_ray 链（lidar_sim.py）零触碰保留：离线单元测试与无 GPU 环境回退用
# （票 215 定案 1）；GridMap 兼容走虚拟射线（azimuth_bins_rays，零额外 mj_ray）。
# 纯 numpy 部分（参数/像素栅格/体素去重/累积器/虚拟射线/先验地图存取）可后端 pytest
# 直接单测（mujoco 仅引擎方法内 import，同 lidar_sim.py 纪律）。
import hashlib
import json
import math
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# ---- 三档预设（票 215 定案 2；platform services/mapping.py LIDAR3D_PRESETS 同源镜像） ----
#   标准建图(默认) 4×96×64 / 20 m / 体素 0.15 / 5 Hz
#   精细建图       4×128×86 / 20 m / 体素 0.10 / 5 Hz
#   轻量巡检       4×64×64(裁 -30°..+35°) / 12 m / 体素 0.15 / 10 Hz
LIDAR3D_PRESETS: dict[str, dict] = {
    "mapping_std": {
        "width": 96, "height": 64, "range_m": 20.0, "rate_hz": 5.0, "voxel": 0.15,
    },
    "mapping_fine": {
        "width": 128, "height": 86, "range_m": 20.0, "rate_hz": 5.0, "voxel": 0.10,
    },
    "patrol_light": {
        "width": 64, "height": 64, "range_m": 12.0, "rate_hz": 10.0, "voxel": 0.15,
        "elev_clip_deg": [-30.0, 35.0],
    },
}

WIDTH_RANGE = (16, 512)
HEIGHT_RANGE = (16, 512)
LIDAR3D_RANGE_RANGE = (1.0, 64.0)      # 与 LidarParams.RANGE_RANGE 同口径
RATE_RANGE = (1.0, 50.0)
VOXEL_RANGE = (0.02, 1.0)
MAX_POINTS_DEFAULT = 250_000           # 票 215 定案 2 护栏：点云累积硬上限
MAX_POINTS_RANGE = (10_000, 2_000_000)


@dataclass
class Lidar3DParams:
    """3D 深度反投影扫描参数（票 215 定案 1/2：三档全参数化，前端/网关可选）。"""

    width: int = 96                  # 单视口宽（4 视口水平 90° 拼接 = 360°）
    height: int = 64                 # 单视口高（fovy = 2·atan(h/w) 保证方像素）
    range_m: float = 20.0            # 量程 m（欧氏裁剪）
    rate_hz: float = 5.0             # 扫描频率（仿真时钟节流）
    voxel: float = 0.15              # 累积体素分辨率 m
    elev_deg: float = 2.5            # 相机仰角（96×64 → 垂直覆盖 -31.2°..+36.2°）
    elev_clip_deg: tuple | None = None   # 命中点仰角裁剪（如轻量档 (-30, 35)）；None=不裁
    min_range_m: float = 0.15        # 近距盲区 m
    max_points: int = MAX_POINTS_DEFAULT  # 累积点数硬上限（满额停止新增，如实透出 cloud_full）
    include_ceiling: bool = False    # 室内扫天花板（geomgroup 组 5）
    static_scene_cache: bool = True  # mjCAT_STATIC 场景缓存 + mjv_updateCamera（t212 实证 bit-exact）
    znear_m: float = 0.10            # 红线④：渲染期临时近裁剪面（米）

    def __post_init__(self):
        self.width = int(self.width)
        self.height = int(self.height)
        self.range_m = float(self.range_m)
        self.rate_hz = float(self.rate_hz)
        self.voxel = float(self.voxel)
        self.elev_deg = float(self.elev_deg)
        self.min_range_m = float(self.min_range_m)
        self.max_points = int(self.max_points)
        if isinstance(self.elev_clip_deg, (list, tuple)) and len(self.elev_clip_deg) == 2:
            self.elev_clip_deg = tuple(float(v) for v in self.elev_clip_deg)
        else:
            self.elev_clip_deg = None
        lo, hi = WIDTH_RANGE
        if not lo <= self.width <= hi:
            raise ValueError(f"width ∈ {lo}..{hi}，收到 {self.width}")
        lo, hi = HEIGHT_RANGE
        if not lo <= self.height <= hi:
            raise ValueError(f"height ∈ {lo}..{hi}，收到 {self.height}")
        lo, hi = LIDAR3D_RANGE_RANGE
        if not lo <= self.range_m <= hi:
            raise ValueError(f"range_m ∈ {LIDAR3D_RANGE_RANGE}，收到 {self.range_m}")
        lo, hi = RATE_RANGE
        if not lo <= self.rate_hz <= hi:
            raise ValueError(f"rate_hz ∈ {RATE_RANGE}，收到 {self.rate_hz}")
        lo, hi = VOXEL_RANGE
        if not lo <= self.voxel <= hi:
            raise ValueError(f"voxel ∈ {VOXEL_RANGE}，收到 {self.voxel}")
        lo, hi = MAX_POINTS_RANGE
        if not lo <= self.max_points <= hi:
            raise ValueError(f"max_points ∈ {MAX_POINTS_RANGE}，收到 {self.max_points}")

    @property
    def n_faces(self) -> int:
        return 4

    @property
    def fovy_deg(self) -> float:
        """方像素精确 fovy：tan(fovy/2) = h / w（96×64 → 67.38°，水平视场恰 90°）。"""
        return math.degrees(2.0 * math.atan(self.height / self.width))

    @classmethod
    def from_json(cls, s: str | dict) -> "Lidar3DParams":
        """tier 预设 + 显式键覆盖（未知键白名单丢弃，扩展字段透传零影响——同 LidarParams 口径）。"""
        d = s if isinstance(s, dict) else json.loads(s)
        kw = dict(LIDAR3D_PRESETS.get(str(d.get("tier", "")), {}))
        known = {k: v for k, v in d.items() if k in cls.__dataclass_fields__}
        kw.update(known)
        kw.pop("tier", None)
        return cls(**kw)

    def to_dict(self) -> dict:
        return {"width": self.width, "height": self.height, "n_faces": self.n_faces,
                "fovy_deg": round(self.fovy_deg, 2), "range_m": self.range_m,
                "rate_hz": self.rate_hz, "voxel": self.voxel, "elev_deg": self.elev_deg,
                "elev_clip_deg": list(self.elev_clip_deg) if self.elev_clip_deg else None,
                "min_range_m": self.min_range_m, "max_points": self.max_points,
                "include_ceiling": self.include_ceiling, "n_rays": self.n_faces * self.width * self.height}


def pixel_grid_rays_cam_frame(w: int, h: int, fovy_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """平面深度反投影系数（相机局部系 [1, ox, oy]，预计算一次复用）。

    OpenGL 视口像素中心（Renderer 输出 flipud 后 u 右增 / v 下增）：
      ox = ((u+0.5)/W·2 − 1)·tan(hfov/2)，oy = (1 − (v+0.5)/H·2)·tan(fovy/2)
      point = eye + Z·(fwd + ox·right + oy·up)（红线②平面公式）
      range_scale = √(1+ox²+oy²)（欧氏量程裁剪 r = Z·range_scale）
    """
    tan_hy = math.tan(math.radians(fovy_deg) * 0.5)
    tan_hx = tan_hy * (w / h)
    u = (np.arange(w, dtype=np.float32) + 0.5) / w * 2.0 - 1.0
    v = 1.0 - (np.arange(h, dtype=np.float32) + 0.5) / h * 2.0
    uu, vv = np.meshgrid(u, v)
    ox = (uu * tan_hx).ravel()
    oy = (vv * tan_hy).ravel()
    offsets = np.stack([np.ones_like(ox), ox, oy], axis=-1)  # (H*W, 3)
    range_scale = np.linalg.norm(offsets, axis=-1).astype(np.float32)
    return offsets, range_scale


def voxel_dedup(pts: np.ndarray, voxel: float = 0.15) -> np.ndarray:
    """向量化体素去重（每体素留首点；int64 位打包键 + np.unique——t212 实测 ~0.3~0.5 ms/帧）。"""
    if pts.shape[0] == 0:
        return pts
    inv = np.float32(1.0 / voxel)
    idx = np.floor(pts * inv).astype(np.int64)
    bias = np.int64(1 << 19)
    keys = ((idx[:, 0] + bias) << 40) | ((idx[:, 1] + bias) << 20) | (idx[:, 2] + bias)
    _, first_idx = np.unique(keys, return_index=True)
    return pts[first_idx]


class FastCloudAccumulator:
    """向量化体素点云累积器（t212 实测首帧 0.99 ms / 稳态增量 0.71 ms，较 Python 循环 6.3~6.8×）。

    票 215 护栏：max_points 硬上限（缺省 250,000），满额后停止新增（integrate 返回 0，
    full=True 如实透出——提示保存，不做隐式淘汰）。"""

    def __init__(self, voxel: float = 0.15, max_points: int = MAX_POINTS_DEFAULT):
        if voxel <= 0:
            raise ValueError(f"voxel 须为正，收到 {voxel}")
        if max_points <= 0:
            raise ValueError(f"max_points 须为正，收到 {max_points}")
        self.voxel = float(voxel)
        self.max_points = int(max_points)
        self._seen: set[int] = set()
        self._chunks: list[np.ndarray] = []
        self._n = 0
        self.full = False

    def integrate(self, pts: np.ndarray) -> int:
        """并入一帧命中点（体素去重），返回新增体素数；满额=0 且 full 置位。"""
        if self.full or pts.shape[0] == 0:
            return 0
        pts32 = np.asarray(pts, dtype=np.float32).reshape(-1, 3)
        inv = np.float32(1.0 / self.voxel)
        idx = np.floor(pts32 * inv).astype(np.int64)
        bias = np.int64(1 << 19)
        keys = ((idx[:, 0] + bias) << 40) | ((idx[:, 1] + bias) << 20) | (idx[:, 2] + bias)
        ukeys, first_idx = np.unique(keys, return_index=True)
        seen = self._seen
        uk_list = ukeys.tolist()
        keep_pos = [i for i, k in enumerate(uk_list) if k not in seen]
        if not keep_pos:
            return 0
        # 硬上限：只收到 cap 为止，余量丢弃并置 full（下次 integrate 直接短路）
        room = self.max_points - self._n
        if room <= 0:
            self.full = True
            return 0
        if len(keep_pos) > room:
            keep_pos = keep_pos[:room]
            self.full = True
        seen.update(uk_list[i] for i in keep_pos)
        new_pts = pts32[first_idx[keep_pos]]
        self._chunks.append(new_pts)
        self._n += new_pts.shape[0]
        return int(new_pts.shape[0])

    def array(self) -> np.ndarray:
        if not self._chunks:
            return np.zeros((0, 3), np.float32)
        if len(self._chunks) > 1:
            self._chunks = [np.concatenate(self._chunks, axis=0)]
        return self._chunks[0]

    def __len__(self) -> int:
        return self._n


def azimuth_rays_z(hit_xyz: np.ndarray, eye: tuple[float, float, float], range_m: float,
                   n_rays: int = 360, band_half_m: float = 0.35) -> tuple[np.ndarray, np.ndarray]:
    """GridMap 兼容虚拟射线（票 215 定案 2：零额外 mj_ray，复用旧 2D 栅格接口口径）。

    从 3D 命中点按方位角 1° 分箱取「机身高度带内」最近平面距离聚合（t212 §5 最佳实践，
    band = |z − eye_z| ≤ band_half_m）；命中箱端点=最近表面（occupied），空箱端点=量程
    端点（free——与 lidar_sim miss 语义一致）。返回 (endpoints (N,2), hit_mask (N,) bool)。
    """
    angles = 2.0 * np.pi * np.arange(n_rays) / n_rays
    endpoints = np.stack([eye[0] + range_m * np.cos(angles),
                          eye[1] + range_m * np.sin(angles)], axis=-1).astype(np.float32)
    hit_mask = np.zeros(n_rays, dtype=bool)
    if hit_xyz.shape[0] == 0:
        return endpoints, hit_mask
    pts = np.asarray(hit_xyz, dtype=np.float32)
    dxy = pts[:, :2] - np.asarray(eye[:2], dtype=np.float32)[None, :]
    r = np.hypot(dxy[:, 0], dxy[:, 1])
    in_band = np.abs(pts[:, 2] - eye[2]) <= band_half_m
    ok = in_band & (r > 1e-3) & (r <= range_m)
    if not np.any(ok):
        return endpoints, hit_mask
    az = (np.arctan2(dxy[ok, 1], dxy[ok, 0]) + 2.0 * np.pi) % (2.0 * np.pi)
    bins = np.minimum((az / (2.0 * np.pi) * n_rays).astype(np.int64), n_rays - 1)
    r_ok = r[ok]
    best = np.full(n_rays, np.inf, dtype=np.float32)
    np.minimum.at(best, bins, r_ok.astype(np.float32))
    hit_bins = np.isfinite(best)
    endpoints[hit_bins, 0] = eye[0] + best[hit_bins] * np.cos(angles[hit_bins])
    endpoints[hit_bins, 1] = eye[1] + best[hit_bins] * np.sin(angles[hit_bins])
    hit_mask[hit_bins] = True
    return endpoints, hit_mask


class DepthLidar3DEngine:
    """GPU 深度相机 4×90° 反投影引擎（=t212 bench DepthLidar4Cam 权威实现平移）。

    生命周期红线⑤：实例只在任务线程内构造与 close()（GLFW/WGL 上下文随创建线程，
    跨 threading.Thread 复用静默损坏——t212 T2/T2b 实证）；构造 ~300~375 ms 为任务
    启动一次性开销（T3 四连任务全过实测口径）。
    """

    def __init__(self, model, params: Lidar3DParams):
        import mujoco  # 后端 pytest 纯 numpy 面不触引擎（同 lidar_sim 纪律）

        self.params = params
        self.model = model
        self.fovy_deg = params.fovy_deg
        # 红线①：构造期临时关 MSAA（子像素解析深度偏置 16~263 mm），构造完立即恢复，
        # 不影响 RGB 狗眼相机的 4×MSAA（各自独立 FBO，恢复后其他渲染器照常抗锯齿）。
        orig_samples = int(model.vis.quality.offsamples)
        model.vis.quality.offsamples = 0
        try:
            self.renderer = mujoco.Renderer(model, height=params.height, width=params.width)
            self.renderer.enable_depth_rendering()
        finally:
            model.vis.quality.offsamples = orig_samples
        # 红线⑤附条：geomgroup=[0,1,0,0,0,0] 仅场景组 1（机器人=组 2/3 天然排除，
        # t212 §3.3 实测 0 自身误命中；未隐藏时自遮挡高达 78.8%）；室内扫天花板开组 5。
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[:] = [0, 1, 0, 0, 0, 1 if params.include_ceiling else 0]
        self.offsets, self.range_scale = pixel_grid_rays_cam_frame(
            params.width, params.height, self.fovy_deg)
        self._buf = np.empty((params.height, params.width), dtype=np.float32)
        self._scene_initialized = False

    def close(self) -> None:
        self.renderer.close()

    def scan(self, data, eye, yaw_rad: float, range_m: float | None = None) -> dict:
        """一帧 360° 扫描：4 视口渲染 + 平面深度反投影（红线②③④逐条落在本方法）。"""
        import mujoco

        p = self.params
        range_m = p.range_m if range_m is None else float(range_m)
        t0 = time.perf_counter()
        m = self.model
        orig_fovy = float(m.vis.global_.fovy)
        orig_znear = float(m.vis.map.znear)
        # 红线③④：渲染期临时 fovy/znear，finally 恢复（Reverse-Z 下 znear=0.10 m 精度零降级）
        m.vis.global_.fovy = self.fovy_deg
        if p.znear_m is not None:
            m.vis.map.znear = p.znear_m / float(m.stat.extent)
        far_m = float(m.vis.map.zfar * m.stat.extent)

        t_upd = t_ren = t_bp = 0.0
        pts_list: list[np.ndarray] = []
        try:
            for k in range(p.n_faces):
                face_yaw = yaw_rad + k * (math.pi * 0.5)   # 红线③：水平 4×90° 拼接
                cam = mujoco.MjvCamera()
                cam.type = mujoco.mjtCamera.mjCAMERA_FREE
                el = math.radians(p.elev_deg)
                fwd = np.array([math.cos(face_yaw) * math.cos(el),
                                math.sin(face_yaw) * math.cos(el),
                                math.sin(el)], dtype=np.float64)
                cam.lookat[:] = np.asarray(eye, dtype=np.float64) + fwd  # distance=1 前视 1 m
                cam.distance = 1.0
                cam.azimuth = math.degrees(face_yaw)   # 红线③：azimuth=deg(yaw) 实证约定
                cam.elevation = p.elev_deg

                tu0 = time.perf_counter()
                if p.static_scene_cache:
                    # t212 §3.1：mjCAT_STATIC 首建 + mjv_updateCamera 跟随 = bit-exact 零误差
                    if not self._scene_initialized:
                        mujoco.mjv_updateScene(
                            m, data, self.opt, None, cam,
                            mujoco.mjtCatBit.mjCAT_STATIC.value, self.renderer.scene)
                        self._scene_initialized = True
                    else:
                        mujoco.mjv_updateCamera(m, data, cam, self.renderer.scene)
                else:
                    self.renderer.update_scene(data, camera=cam, scene_option=self.opt)
                tu1 = time.perf_counter()
                t_upd += tu1 - tu0

                depth = self.renderer.render(out=self._buf)
                tr1 = time.perf_counter()
                t_ren += tr1 - tu1

                # 红线②：单目取 averageCamera（camera[0] 带 ipd/2=34 mm 左眼偏移）
                avg = mujoco.mjv_averageCamera(self.renderer.scene.camera[0],
                                               self.renderer.scene.camera[1])
                fwd_a = np.asarray(avg.forward, dtype=np.float32)
                up_a = np.asarray(avg.up, dtype=np.float32)
                right_a = np.cross(fwd_a, up_a).astype(np.float32)
                pos = np.asarray(avg.pos, dtype=np.float32)
                basis = np.stack([fwd_a, right_a, up_a], axis=0)

                z_flat = depth.ravel()
                r_flat = z_flat * self.range_scale
                # 红线②：欧氏量程裁剪（勿把平面深度 Z 当径向距离——四角畸变 446 mm/p95 1773 mm）
                valid = ((z_flat > 0.0) & (z_flat < far_m * 0.99)
                         & (r_flat >= p.min_range_m) & (r_flat <= range_m))
                if np.any(valid):
                    z_v = z_flat[valid][:, None]
                    dirs_v = self.offsets[valid] @ basis
                    p_world = pos[None, :] + z_v * dirs_v   # 平面反投影 p = pos + Z·dir
                    if p.elev_clip_deg is not None:
                        rel_z = p_world[:, 2] - pos[2]
                        sin_el = rel_z / np.maximum(r_flat[valid], 1e-6)
                        lo_s = math.sin(math.radians(p.elev_clip_deg[0]))
                        hi_s = math.sin(math.radians(p.elev_clip_deg[1]))
                        p_world = p_world[(sin_el >= lo_s) & (sin_el <= hi_s)]
                    pts_list.append(p_world)
                t_bp += time.perf_counter() - tr1
        finally:
            m.vis.global_.fovy = orig_fovy
            m.vis.map.znear = orig_znear

        tb0 = time.perf_counter()
        hit_xyz = (np.concatenate(pts_list, axis=0) if pts_list
                   else np.zeros((0, 3), dtype=np.float32))
        t_bp += time.perf_counter() - tb0
        return {
            "hit_xyz": hit_xyz.astype(np.float32, copy=False),
            "n_hits": int(hit_xyz.shape[0]),
            "n_rays": p.n_faces * p.width * p.height,
            "elapsed_ms": (time.perf_counter() - t0) * 1000.0,
            "update_ms": t_upd * 1000.0,
            "render_ms": t_ren * 1000.0,
            "backproj_ms": t_bp * 1000.0,
        }


# ---- 先验地图资产（票 215 定案 5：assets/maps/<scene>/<map_id>/ 版本化契约） ----
# map_id = v<yyyymmdd_HHMM>_<体素档>（如 v20261201_1530_vox015）；
# voxels.npz = int16 体素索引（origin 相对）+ origin/res 元数据；
# meta.json 强制 pose_source="sim_truth"（诚实标注，路线 B 预留 slam_lidar_inertial）。

MAP_POSE_SOURCE = "sim_truth"          # 仿真 3D 建图（已知位姿）——非真 SLAM
MAP_SLAM_POSE_SOURCE = "slam_lidar_inertial"  # 路线 B 真 SLAM 预留值（只作契约文档）
VOXEL_TAG_FMT = "vox{:03d}"            # 0.15 m → vox015


def voxel_tag(voxel: float) -> str:
    return VOXEL_TAG_FMT.format(int(round(float(voxel) * 1000)))


def make_map_id(voxel: float, ts: float | None = None) -> str:
    t = time.localtime(ts if ts is not None else time.time())
    return f"v{time.strftime('%Y%m%d_%H%M', t)}_{voxel_tag(voxel)}"


def maps_root_for(scenes_root: Path) -> Path:
    """assets/maps = assets/scenes 同级（票 215 定案 5：同口径 gitignore、可再生产物不入库）。"""
    return Path(scenes_root).parent / "maps"


def save_prior_map(points: np.ndarray, voxel: float, root: Path, scene: str,
                   extra_meta: dict | None = None, map_id: str | None = None,
                   ts: float | None = None) -> dict:
    """累积点云 → 先验地图落盘（voxels.npz int16 体素索引 + meta.json）。

    量化口径：origin = floor(min)，idx = floor((p − origin)/voxel) int16 ≥ 0，
    还原 = origin + (idx + 0.5)·voxel（体素中心，与去重语义一致）。入库物=真体素图
    （按本量化口径去重，每体素留首点）；md5 对 voxels.npz 字节。
    """
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    if pts.shape[0] == 0:
        raise ValueError("空点云不可保存（先扫描累积再保存）")
    origin = np.floor(pts.min(axis=0)).astype(np.float64)
    idx64 = np.floor((pts.astype(np.float64) - origin[None, :]) / float(voxel))
    # 本口径体素去重（每体素留首点）——入库存为体素索引图，行数=实际占用体素数
    flat = idx64[:, 0] * (1 << 40) + idx64[:, 1] * (1 << 20) + idx64[:, 2]
    _, first = np.unique(flat, return_index=True)
    idx = idx64[first].astype(np.int16)
    pts = pts[first]
    mid = map_id or make_map_id(voxel, ts)
    out_dir = Path(root) / scene / mid
    out_dir.mkdir(parents=True, exist_ok=True)
    npz_path = out_dir / "voxels.npz"
    import io as _io

    buf = _io.BytesIO()
    np.savez_compressed(buf, idx=idx, origin=origin,
                        voxel=np.float64(voxel), n=np.int64(idx.shape[0]))
    npz_bytes = buf.getvalue()
    npz_path.write_bytes(npz_bytes)
    t = time.localtime(ts if ts is not None else time.time())
    meta = {
        "schema": "prior_map_v1",
        "map_id": mid,
        "scene": scene,
        "created_at": time.strftime("%Y-%m-%dT%H:%M:%S", t),
        "pose_source": MAP_POSE_SOURCE,   # 票 215 定案 7：强制诚实标注（仿真 3D 建图·非真 SLAM）
        "voxel": float(voxel),
        "n_points": int(idx.shape[0]),
        "origin": [float(v) for v in origin],
        "voxels_md5": hashlib.sha256(npz_bytes).hexdigest(),
        "note": "仿真 3D 建图（已知位姿）· 非真 SLAM",
    }
    if extra_meta:
        meta.update(extra_meta)
    # 票 215 定案 7:pose_source 强制诚实标注——extra_meta 不可覆盖(sim_truth 锁定;
    # 路线 B 真 SLAM 走独立产物契约,不假道本字段)
    meta["pose_source"] = MAP_POSE_SOURCE
    (out_dir / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2),
                                       encoding="utf-8")
    return {"map_id": mid, "path": str(out_dir), "n_points": int(idx.shape[0]),
            "voxel": float(voxel), "md5": meta["voxels_md5"]}


def load_prior_map(root: Path, scene: str, map_id: str, downsample: float | None = None) -> dict:
    """读取先验地图 → 世界系 float32 点 + meta；downsample 给定时按体素降采样（巡检轻量层）。"""
    out_dir = Path(root) / scene / map_id
    npz_path = out_dir / "voxels.npz"
    if not npz_path.is_file():
        raise FileNotFoundError(f"先验地图不存在: {scene}/{map_id}")
    z = np.load(npz_path, allow_pickle=False)
    idx = z["idx"].astype(np.float64)
    origin = z["origin"].astype(np.float64)
    voxel = float(z["voxel"])
    pts = origin[None, :] + (idx + 0.5) * voxel
    if downsample and downsample > voxel:
        pts = voxel_dedup(pts.astype(np.float32), float(downsample))
    meta = {}
    meta_path = out_dir / "meta.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except (json.JSONDecodeError, OSError):
            meta = {}
    return {"map_id": map_id, "scene": scene, "points": pts.astype(np.float32),
            "voxel": voxel, "n_points": int(pts.shape[0]), "meta": meta,
            "pose_source": meta.get("pose_source", MAP_POSE_SOURCE)}


def list_prior_maps(root: Path, scene: str | None = None) -> list[dict]:
    """列先验地图（meta.json 摘要；新→旧；scene=None 列全场景）。"""
    base = Path(root)
    out = []
    if not base.is_dir():
        return out
    scenes = [scene] if scene else sorted(d.name for d in base.iterdir() if d.is_dir())
    for sc in scenes:
        sdir = base / sc
        if not sdir.is_dir():
            continue
        for md in sorted(sdir.iterdir(), reverse=True):
            mj = md / "meta.json"
            if not mj.is_file():
                continue
            try:
                meta = json.loads(mj.read_text(encoding="utf-8"))
            except (json.JSONDecodeError, OSError):
                continue
            out.append({"scene": sc, "map_id": md.name,
                        "n_points": meta.get("n_points"), "voxel": meta.get("voxel"),
                        "pose_source": meta.get("pose_source"),
                        "created_at": meta.get("created_at"),
                        "lidar3d": meta.get("lidar3d")})
    return out


def delete_prior_map(root: Path, scene: str, map_id: str) -> bool:
    import shutil

    out_dir = Path(root) / scene / map_id
    if not out_dir.is_dir():
        raise FileNotFoundError(f"先验地图不存在: {scene}/{map_id}")
    shutil.rmtree(out_dir)
    return True
