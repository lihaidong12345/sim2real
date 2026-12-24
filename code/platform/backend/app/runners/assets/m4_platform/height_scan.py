# M4 平台自持训练包 · 高度扫描观测（票 130 刀 3：obs 契约 v3，47→234）
# 187 点体前向高度扫描（legged_gym measured_heights 同款）：17×11 网格，x 体前向
# [-0.8,0.8]、y 体横向 [-0.5,0.5]、0.1m 点距，x-major 展平（ix 外层 / iy 内层）。
# 采样 = 活跃高程网格双线性（出界索引钳制 = 边缘外推；训练 terrain_hf 0.2m 格 /
# 部署 scene hfield 块两套网格共用同一实现，行0=-y/列0=-x 口径一致）。
# 取值 = (z(点) − z(机体正下方)) / SCAN_Z_DIV，clip ±SCAN_Z_CLIP——有意偏离
# legged_gym 的「相对根高」：① 部署场景 z 全域 0~6.7m，根高相对值会撞 clip 丢
# 信息；② 平地上扫描段恒 ≈0（同一双线路径同格常值相消）→ v3 模型 t=0 在平地/
# box 环境（扫描段全零）与 v2 逐位同函数，输入侧迁移（net2net_scan_extend）的
# 安全性依据。凸包结构（岩壁/悬挑）不在地面网格内 = 扫描盲区，如实入册。
# 双兼容（票 124 惯例）：维度即判据，obs_dim 45=v1 / 47=v2 / 234=v3，旧包零迁移。
import numpy as np

SCAN_NX, SCAN_NY = 17, 11          # 体前向 × 体横向点数
SCAN_X_EXT, SCAN_Y_EXT = 0.8, 0.5  # 半幅（m，体前向/体横向）
SCAN_RES = 0.1                     # 点距（m）
SCAN_Z_DIV = 0.5                   # 高度差缩放（m）
SCAN_Z_CLIP = 3.0                  # 扫描段 clip 半幅
SCAN_DIM = SCAN_NX * SCAN_NY       # 187

# 纯 numpy（无 mujoco/torch）：base venv 测试与平台侧均可安全 import。


def scan_offsets() -> tuple[np.ndarray, np.ndarray]:
    """机体系采样点偏移（米；x 体前向，y 体横向，x-major 展平）。"""
    xs = np.linspace(-SCAN_X_EXT, SCAN_X_EXT, SCAN_NX)
    ys = np.linspace(-SCAN_Y_EXT, SCAN_Y_EXT, SCAN_NY)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    return gx.ravel(), gy.ravel()


def scan_params() -> dict:
    """manifest.height_scan 参数块（单一来源，gait 块先例）。"""
    return {"points": int(SCAN_DIM), "grid": f"{SCAN_NX}x{SCAN_NY}",
            "x": [-SCAN_X_EXT, SCAN_X_EXT], "y": [-SCAN_Y_EXT, SCAN_Y_EXT],
            "res": SCAN_RES, "ref": "ground_at_base", "z_div": SCAN_Z_DIV,
            "z_clip": SCAN_Z_CLIP, "order": "x-major"}


def _bilinear(heights: np.ndarray, x0: float, y0: float, res_x: float, res_y: float,
              wx: np.ndarray | float, wy: np.ndarray | float) -> np.ndarray:
    """网格双线性（heights[iy, ix]，(x0,y0) = [0,0] 节点世界坐标；出界钳制外推）。"""
    h = np.asarray(heights, dtype=np.float64)
    nrow, ncol = h.shape
    fx = np.clip((np.asarray(wx, dtype=np.float64) - x0) / res_x, 0.0, ncol - 1)
    fy = np.clip((np.asarray(wy, dtype=np.float64) - y0) / res_y, 0.0, nrow - 1)
    ix = np.minimum(fx.astype(np.int64), ncol - 2)
    iy = np.minimum(fy.astype(np.int64), nrow - 2)
    tx, ty = fx - ix, fy - iy
    return ((1 - tx) * (1 - ty) * h[iy, ix] + tx * (1 - ty) * h[iy, ix + 1]
            + (1 - tx) * ty * h[iy + 1, ix] + tx * ty * h[iy + 1, ix + 1])


def scan_obs(heights, x0: float, y0: float, res_x: float, res_y: float, z_max: float,
             px: float, py: float, yaw: float) -> np.ndarray:
    """187 维扫描段（体前向格，参考 = 机体正下方地面；浮点和序差异下平地 ≈0 非
    逐位 0，~1e-9 量级）。heights 为归一化格（×z_max 回米制）或米制格（z_max=1）。"""
    dx, dy = scan_offsets()
    c, s = np.cos(yaw), np.sin(yaw)
    wx = px + c * dx - s * dy
    wy = py + s * dx + c * dy
    z = _bilinear(heights, x0, y0, res_x, res_y, wx, wy) * z_max
    z_base = float(_bilinear(heights, x0, y0, res_x, res_y, px, py)) * z_max
    return np.clip((z - z_base) / SCAN_Z_DIV, -SCAN_Z_CLIP, SCAN_Z_CLIP).astype(np.float32)


def apply_obs_switch(env, obs_dim: int) -> None:
    """维度即判据（票 124/130 惯例）：45=v1 全关 / 47=v2 开相位 / 234=v3 开相位+扫描。
    仅任务间调用（部署/评测装配时一次，网关 deploy 同纪律）；运行中切换会破坏 obs
    连续性，调用方自律。"""
    env.set_gait_phase(obs_dim >= 47)
    env.set_height_scan(obs_dim >= 47 + SCAN_DIM)
