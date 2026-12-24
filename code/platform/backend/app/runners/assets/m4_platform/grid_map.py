# M4 平台自持训练包 · 已知位姿占据栅格建图（票 118 L2）
# 诚实命名：这不是 SLAM——位姿来自 MuJoCo 真值，只做「扫描 → 三态栅格」的累积
# （unknown / free / occupied）。free = 射线穿越未命中；occupied = 射线终止（命中）；
# 纯 numpy 单调计数实现，静态场景口径：occupied = hit>0 且 hit≥pas（墙内格只会被命中，
# 开阔格只会被穿越，表面格命中占多数）。
# 数据源 = lidar_sim.scan 的 endpoints + dists（miss 线以量程端点积分 free 空间）。
# 纯 numpy，后端 pytest 可直接单测（test_t118_grid_map.py）。
from dataclasses import dataclass

import numpy as np

UNKNOWN, FREE, OCCUPIED = 0, 1, 2


@dataclass
class GridMap:
    """三态占据栅格（世界系 xy，固定 bbox，行 = y 升 / 列 = x 升）。"""

    res: float = 0.25
    x0: float = 0.0
    y0: float = 0.0
    nx: int = 0
    ny: int = 0
    hits: np.ndarray = None    # uint16 每格命中计数
    passes: np.ndarray = None  # uint16 每格穿越计数

    def __post_init__(self):
        if self.hits is None:
            self.hits = np.zeros((self.ny, self.nx), dtype=np.uint16)
            self.passes = np.zeros((self.ny, self.nx), dtype=np.uint16)
        if self.nx <= 0 or self.ny <= 0:
            raise ValueError(f"nx/ny 须为正，收到 {self.nx}x{self.ny}")
        if self.res <= 0:
            raise ValueError(f"res 须为正，收到 {self.res}")

    @classmethod
    def from_bbox(cls, res: float = 0.25, bbox: tuple = (0.0, 0.0, 10.0, 10.0)) -> "GridMap":
        """bbox = (xmin, ymin, xmax, ymax)。"""
        xmin, ymin, xmax, ymax = (float(v) for v in bbox)
        nx = int(np.ceil((xmax - xmin) / res)) + 1
        ny = int(np.ceil((ymax - ymin) / res)) + 1
        return cls(res=res, x0=xmin, y0=ymin, nx=nx, ny=ny)

    # ---- 坐标 ----

    def cell(self, x: float, y: float) -> tuple[int, int]:
        """世界坐标 → 格坐标（越界值原样返回，调用方自行判界）。"""
        return int((x - self.x0) / self.res), int((y - self.y0) / self.res)

    def world(self, ix: int, iy: int) -> tuple[float, float]:
        return self.x0 + (ix + 0.5) * self.res, self.y0 + (iy + 0.5) * self.res

    # ---- 积分 ----

    def integrate(self, ox: float, oy: float, endpoints: np.ndarray, hit_mask: np.ndarray) -> int:
        """并入一帧扫描（票 L2 数据源）。

        ox/oy = 扫描原点（真值位姿）；endpoints (N,2) = 每线终点（hit=命中点 / miss=量程端点）；
        hit_mask (N,) bool。返回本帧触碰格数。ray 逐格 Bresenham：沿途格 pas++，
        终点格 hit++（miss 线终点格 pas++——量程端点观察到的是 free）。
        """
        touched = 0
        ix0, iy0 = self._clip(*self.cell(ox, oy))
        for (ex, ey), is_hit in zip(np.asarray(endpoints, dtype=np.float64).reshape(-1, 2),
                                    np.asarray(hit_mask, dtype=bool)):
            ix1, iy1 = self.cell(ex, ey)
            for ix, iy in _bresenham(ix0, iy0, ix1, iy1):
                if not (0 <= ix < self.nx and 0 <= iy < self.ny):
                    continue
                if ix == ix1 and iy == iy1 and is_hit:
                    if self.hits[iy, ix] < 65535:
                        self.hits[iy, ix] += 1
                    touched += 1
                else:
                    if self.passes[iy, ix] < 65535:
                        self.passes[iy, ix] += 1
                    touched += 1
        return touched

    def _clip(self, ix: int, iy: int) -> tuple[int, int]:
        return min(max(ix, 0), self.nx - 1), min(max(iy, 0), self.ny - 1)

    # ---- 快照 ----

    def snapshot(self) -> np.ndarray:
        """三态图 uint8：0=unknown 1=free 2=occupied（occupied = hit>0 且 hit≥pas）。"""
        occ = (self.hits > 0) & (self.hits >= self.passes)
        free = (self.passes > self.hits)
        g = np.zeros((self.ny, self.nx), dtype=np.uint8)
        g[free] = FREE
        g[occ] = OCCUPIED
        return g

    def stats(self) -> dict:
        g = self.snapshot()
        return {"nx": self.nx, "ny": self.ny, "res": round(self.res, 3),
                "x0": self.x0, "y0": self.y0,
                "unknown": int((g == UNKNOWN).sum()), "free": int((g == FREE).sum()),
                "occupied": int((g == OCCUPIED).sum()),
                "observed_frac": round(float((g != UNKNOWN).mean()), 4)}

    def bbox(self) -> tuple[float, float, float, float]:
        return (self.x0, self.y0,
                self.x0 + (self.nx - 1) * self.res, self.y0 + (self.ny - 1) * self.res)


def _bresenham(x0: int, y0: int, x1: int, y1: int):
    """整数格线遍历（含两端）。"""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            return
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


def save_png(grid: np.ndarray, out_path, bbox: tuple = None, traj=None, title: str = "") -> None:
    """三态图落 PNG（eval/探针证据用；matplotlib 惰性 import）。"""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from matplotlib.colors import ListedColormap

    ny, nx = grid.shape
    cmap = ListedColormap(["#111418", "#3d4653", "#7ee2a8"])  # unknown/free/occupied
    fig, ax = plt.subplots(figsize=(8, 8 * ny / max(nx, 1)))
    ax.imshow(grid, cmap=cmap, vmin=0, vmax=2, origin="lower",
              extent=[0, nx, 0, ny] if bbox is None else list(bbox))
    if bbox is not None:
        ax.set_xlabel("x east (m)")
        ax.set_ylabel("y north (m)")
    if traj is not None:
        ax.plot(np.asarray(traj)[:, 0], np.asarray(traj)[:, 1], color="#e8b74a", lw=1, alpha=0.9)
    ax.set_title(title)
    fig.tight_layout()
    fig.savefig(out_path, dpi=110)
    plt.close(fig)
