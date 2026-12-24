# M4 平台自持训练包 · SLAM 回放 IO（票 127 刀 1）
# 职责两件：
#   1) ScanDumper —— eval_coverage.py --dump-scans 的落盘端：每帧扫描 dists + 行号 + 时刻
#      + 体坐标射线角存 npz（endpoints 可由 dists+位姿零损重构，不落盘省 3× 体积；
#      ~35MB/集 @24000 帧×360 线 float32；票 129 起可附 gyro (K,3) 区间均值）。
#   2) load_replay —— 回放加载端：scans npz + trajectory CSV → ReplayData。
#      **零真值物理隔离**的隔离面 = EstInput 字段集：估计器唯一可见对象只含扫描极坐标
#      + cmd 指令 + gyro 传感器 + 时间（dataclass 字段面即验收 1「估计路径不读真值」的
#      代码审查断言载体，单测钉扎）；真值列（x/y/yaw/vx/vy/wz = qpos/qvel 派生）只进
#      ReplayData.truth，评测器（eval_slam.py）专用，估计路径一律不读。
# cmd 语义（survey §0.2）：cmd_vx/cmd_vy/cmd_wyaw 是导航指令（控制输入，非真值），
# body 系（crab 律 wyaw≡0）；按扫描区间聚合（区间均值）喂估计器作运动先验。
# 纯 numpy，评测 venv（无 scipy）与后端 pytest 直跑；与 lidar_sim/grid_map 同包零依赖。
import csv
import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

TRAJ_COLUMNS = ("t", "x", "y", "z", "yaw", "cmd_vx", "cmd_vy", "cmd_wyaw",
                "vx", "vy", "wz", "wp_index", "wp_dist", "cross_track", "tilt_deg")
# 真值列（qpos/qvel 派生，估计路径禁读）与指令列（合法估计器输入）的边界声明
TRUTH_COLUMNS = ("x", "y", "z", "yaw", "vx", "vy", "wz")
CMD_COLUMNS = ("cmd_vx", "cmd_vy", "cmd_wyaw")


# ---- 落盘端 ----

class MagSim:
    """磁力计等效航向通道(票 168):mag_yaw = wrap(true_yaw + b + n)。

    零偏 b~U(−bias_deg,+bias_deg) 每回合一次(预注册 ±2°,seed0 固定);
    白噪声 n~N(0,noise_deg) 逐扫描 iid(预注册 1°);配置单位 deg,输出 rad。
    传感器等效面:通道带零偏+噪声即**非真值泄漏**(估计器禁读真值 yaw 不变);
    无磁扰/软硬铁(复开面首刀最简,票 168 出范围)。**零扰动契约**:RNG 流独立
    (default_rng(seed*104729+7),与 ImuSim 流 seed*7919+13 不相交),只读传入的
    true_yaw 标量,不触仿真 RNG/物理状态(真值 CSV 逐位同,t161/160 同款)。
    """

    def __init__(self, cfg: dict | None = None, seed: int = 0):
        cfg = {"bias_deg": 2.0, "noise_deg": 1.0} if cfg is None else cfg
        self.bias_deg = float(cfg.get("bias_deg", 0.0))
        self.noise_deg = float(cfg.get("noise_deg", 0.0))
        self.rng = np.random.default_rng(int(seed) * 104729 + 7)
        self.bias = float(np.deg2rad(self.rng.uniform(-self.bias_deg, self.bias_deg)))

    def measure(self, true_yaw: float) -> float:
        n = float(np.deg2rad(self.rng.normal(0.0, self.noise_deg)))
        return float((true_yaw + self.bias + n + np.pi) % (2 * np.pi) - np.pi)

    def meta(self) -> dict:
        return {"bias_deg": self.bias_deg, "noise_deg": self.noise_deg}

class ScanDumper:
    """逐帧扫描缓冲器：eval_coverage 扫描循环内 add()，收尾 save() 一次性落 npz。"""

    def __init__(self, params, meta: dict | None = None):
        # params = lidar_sim.LidarParams；体坐标射线角（fov≥360 均分 / <360 前向扇面）;
        # 多层时逐层同角序平铺（dists 展平序 = 层优先,与 lidar_sim.scan 一致）
        base = params.ray_angles(0.0).astype(np.float32)
        self.angles = np.tile(base, len(params.layers))
        self.range_m = float(params.range_m)
        self.meta = dict(meta or {})
        self._dists: list[np.ndarray] = []
        self._t: list[float] = []
        self._row: list[int] = []
        self._gyro: list[np.ndarray] = []
        self._att: list[np.ndarray] = []
        self._feet_c: list[np.ndarray] = []
        self._feet_xyz: list[np.ndarray] = []
        self._mag: list[float] = []

    def add(self, row_index: int, t: float, dists: np.ndarray,
            gyro: np.ndarray | None = None,
            attitude: np.ndarray | None = None,
            feet_contact: np.ndarray | None = None,
            feet_pos_body: np.ndarray | None = None,
            mag_yaw: float | None = None) -> None:
        """gyro = 本扫描区间内的 body 角速度均值 rad/s（含模拟零偏+噪声,票 129 IMU 通道）。
        attitude = 扫描时刻瞬时 (roll, pitch) rad（票 160 姿态通道,缺省不落）。
        feet_contact = 扫描时刻四足接触 (4,)（MuJoCo contact 求解态,票 161 内感通道）;
        feet_pos_body = 足端几何中心基座体系坐标 (4,3)（关节编码器 FK 等效传感器面）。
        两通道成对落盘（单边无消费方）,缺省不落=旧集键面零变化。
        mag_yaw = 扫描时刻磁力计等效航向 rad（票 168,--mag 显式开启,缺省不落）。"""
        self._row.append(int(row_index))
        self._t.append(float(t))
        self._dists.append(np.asarray(dists, dtype=np.float32))
        if gyro is not None:
            self._gyro.append(np.asarray(gyro, dtype=np.float32))
        if attitude is not None:
            self._att.append(np.asarray(attitude, dtype=np.float32))
        if feet_contact is not None and feet_pos_body is not None:
            self._feet_c.append(np.asarray(feet_contact, dtype=np.float32))
            self._feet_xyz.append(np.asarray(feet_pos_body, dtype=np.float32))
        if mag_yaw is not None:
            self._mag.append(float(mag_yaw))

    def __len__(self) -> int:
        return len(self._dists)

    def save(self, path: Path) -> Path:
        path = Path(path)
        has_gyro = bool(self._gyro) and len(self._gyro) == len(self._dists)
        has_att = bool(self._att) and len(self._att) == len(self._dists)
        has_feet = (bool(self._feet_c) and len(self._feet_c) == len(self._dists)
                    and len(self._feet_xyz) == len(self._dists))
        has_mag = bool(self._mag) and len(self._mag) == len(self._dists)
        meta = {"range_m": self.range_m, "row_dt": None, **self.meta,
                "n_scans": len(self._dists), "format": "t129-scans-v2",
                "has_gyro": has_gyro,
                "note": "endpoints 可由 dists+位姿零损重构，不落盘；gyro=区间均值 rad/s"}
        if has_att:
            meta["has_attitude"] = True
            meta["note"] += "；roll/pitch=扫描时刻瞬时姿态 rad（票 160）"
        if has_feet:
            meta["has_feet"] = True
            meta["note"] += "；feet_contact=四足接触求解态,feet_xyz_body=足端基座体系 m（票 161）"
        if has_mag:
            meta["has_mag_yaw"] = True
            meta["note"] += "；mag_yaw=磁力计等效航向 rad（票 168,真值yaw+seed0零偏U(±2°)+σ1°白噪声）"
        payload = dict(dists=np.asarray(self._dists, dtype=np.float32),
                       t=np.asarray(self._t, dtype=np.float64),
                       row_index=np.asarray(self._row, dtype=np.int64),
                       angles=self.angles,
                       meta=np.array(json.dumps(meta, ensure_ascii=False)))
        if has_gyro:
            payload["gyro"] = np.asarray(self._gyro, dtype=np.float32)
        if has_att:
            att = np.asarray(self._att, dtype=np.float32)
            payload["roll"] = att[:, 0].copy()
            payload["pitch"] = att[:, 1].copy()
        if has_feet:
            payload["feet_contact"] = np.asarray(self._feet_c, dtype=np.float32)
            payload["feet_xyz_body"] = np.asarray(self._feet_xyz, dtype=np.float32)
        if has_mag:
            payload["mag_yaw"] = np.asarray(self._mag, dtype=np.float32)
        np.savez(path, **payload)
        return path


# ---- 加载端 ----

@dataclass(frozen=True)
class EstInput:
    """估计器唯一可见输入（字段面 = 零真值隔离断言，禁增位姿/速度真值字段）。

    t          (K,)      扫描时刻（=trajectory CSV 行 t）
    row_index  (K,)      对应 CSV 行号（位姿真值对齐用，评测器专用）
    angles     (N,)      体坐标射线方位角 rad（miss 线也在列）
    dists      (K,N)     每线距离 float32（miss = -1）
    range_m    float     量程 m
    cmd_dt     (K,)      到上一扫描（首帧=回合起点）的时长 s
    cmd_twist  (K,3)     该区间平均 body 系指令 (vx, vy, wyaw)（运动先验，非真值）
    gyro       (K,3)     该区间 body 角速度均值 rad/s（票 129 IMU 通道；含模拟
                         零偏+噪声，传感器数据非真值；旧数据集为 None）
    attitude   (K,2)     扫描时刻瞬时姿态 (roll, pitch) rad（票 160 姿态通道，
                         MuJoCo 基座四元数读数=理想 AHRS 上界口径；旧数据集 None）
    feet_contact (K,4)   扫描时刻四足接触求解态（票 161 内感通道,足端接触传感器
                         等效;足序=env.foot_gids FL/FR/RL/RR;旧数据集 None）
    feet_pos_body (K,4,3) 足端几何中心基座体系坐标 m（票 161 通道,关节编码器 FK
                         等效传感器面——基座姿态旋转相消,不含世界位姿;足序同上;
                         旧数据集 None）
    mag_yaw   (K,)      扫描时刻磁力计等效航向 rad（票 168 通道:真值 yaw+每回合
                         固定零偏 U(±2°)+逐拍白噪声 σ1°——传感器等效面,带噪声即
                         非真值泄漏;--mag 显式开启;旧数据集 None）
    """

    t: np.ndarray
    row_index: np.ndarray
    angles: np.ndarray
    dists: np.ndarray
    range_m: float
    cmd_dt: np.ndarray
    cmd_twist: np.ndarray
    gyro: np.ndarray | None = None
    attitude: np.ndarray | None = None
    feet_contact: np.ndarray | None = None
    feet_pos_body: np.ndarray | None = None
    mag_yaw: np.ndarray | None = None


@dataclass
class Truth:
    """扫描时刻的真值位姿（评测器专用；估计路径禁读——物理隔离见 EstInput）。"""

    t: np.ndarray
    pose: np.ndarray          # (K,3) x/y/yaw（= CSV 行扫描同刻位姿）
    csv: dict = field(default_factory=dict)  # 全列真值轨迹（50Hz，调试/参考图用）


@dataclass
class ReplayData:
    est: EstInput
    truth: Truth
    meta: dict
    run_dir: Path

    def scan_points_body(self, k: int) -> np.ndarray:
        """第 k 帧命中点体坐标 (M,2)（miss 剔除）——估计器/建图共用。"""
        d = self.est.dists[k]
        hit = d > 0
        return d[hit, None] * np.stack([np.cos(self.est.angles[hit]),
                                        np.sin(self.est.angles[hit])], axis=1)


def load_trajectory_csv(path: Path) -> dict:
    """trajectory CSV → 列名→float 数组（wp_index 保留 float，仅作标识）。"""
    cols: dict[str, list[float]] = {c: [] for c in TRAJ_COLUMNS}
    with open(path, encoding="utf-8", newline="") as f:
        r = csv.reader(f)
        header = next(r)
        missing = [c for c in TRAJ_COLUMNS if c not in header]
        if missing:
            raise ValueError(f"trajectory CSV 缺列 {missing}（{path}）")
        idx = [header.index(c) for c in TRAJ_COLUMNS]
        for row in r:
            if not row:
                continue
            for c, i in zip(TRAJ_COLUMNS, idx):
                cols[c].append(float(row[i]))
    return {c: np.asarray(v) for c, v in cols.items()}


def load_replay(run_dir, ep: int = 0) -> ReplayData:
    """eval_coverage --dump-scans 产物目录 → ReplayData（est=估计器输入 / truth=评测）。"""
    run_dir = Path(run_dir)
    npz_path = run_dir / f"scans_ep{ep}.npz"
    csv_path = run_dir / f"trajectory_ep{ep}.csv"
    with np.load(npz_path, allow_pickle=False) as z:
        dists = z["dists"]
        t_scan = z["t"]
        row_index = z["row_index"].astype(np.int64)
        angles = z["angles"]
        meta = json.loads(str(z["meta"]))
        gyro = z["gyro"].astype(np.float64) if "gyro" in z.files else None
        if "roll" in z.files and "pitch" in z.files:
            attitude = np.stack([z["roll"].astype(np.float64),
                                 z["pitch"].astype(np.float64)], axis=1)
        else:
            attitude = None
        if "feet_contact" in z.files and "feet_xyz_body" in z.files:
            feet_contact = z["feet_contact"].astype(np.float64)
            feet_pos_body = z["feet_xyz_body"].astype(np.float64)
        else:
            feet_contact = feet_pos_body = None
        mag_yaw = z["mag_yaw"].astype(np.float64) if "mag_yaw" in z.files else None
    csv_cols = load_trajectory_csv(csv_path)
    t_csv = csv_cols["t"]

    # 扫描行必须存在于 CSV（stuck/fall 收尾迭代可能有 scan 无行，如实剔除）
    keep = row_index < len(t_csv)
    if not keep.all():
        row_index, t_scan, dists = row_index[keep], t_scan[keep], dists[keep]
        if gyro is not None:
            gyro = gyro[keep]
        if attitude is not None:
            attitude = attitude[keep]
        if feet_contact is not None:
            feet_contact, feet_pos_body = feet_contact[keep], feet_pos_body[keep]
        if mag_yaw is not None:
            mag_yaw = mag_yaw[keep]

    # cmd 指令按扫描区间聚合（区间均值；cmd 列 = 合法输入，非真值）
    starts = np.concatenate([[0], row_index[:-1] + 1])
    cmd = np.empty((len(row_index), 3), dtype=np.float64)
    for c, ci in enumerate(CMD_COLUMNS):
        col = csv_cols[ci]
        cum = np.concatenate([[0.0], np.cumsum(col)])
        cmd[:, c] = (cum[row_index + 1] - cum[starts]) / np.maximum(row_index - starts + 1, 1)
    t0 = np.concatenate([[0.0], t_scan[:-1]])
    cmd_dt = t_scan - t0

    est = EstInput(t=t_scan.astype(np.float64), row_index=row_index, angles=angles,
                   dists=dists, range_m=float(meta["range_m"]),
                   cmd_dt=cmd_dt, cmd_twist=cmd, gyro=gyro, attitude=attitude,
                   feet_contact=feet_contact, feet_pos_body=feet_pos_body,
                   mag_yaw=mag_yaw)
    pose = np.stack([csv_cols["x"][row_index], csv_cols["y"][row_index],
                     csv_cols["yaw"][row_index]], axis=1)
    truth = Truth(t=t_scan.copy(), pose=pose, csv=csv_cols)
    return ReplayData(est=est, truth=truth, meta=meta, run_dir=run_dir)
