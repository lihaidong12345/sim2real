"""Real2Sim 重建 runner(票据 20):datasets/<dataset> → COLMAP 重建 → Poisson mesh → 减面 → CoACD 碰撞分解 → GT 对标。

两种模式:
  - sfm(默认,south-building 类): database → features → exhaustive match → mapper → undistort → stereo → fusion → poisson
  - known_poses(ETH3D 类): 数据集自带 COLMAP 文本标定 → mapper 全量 SfM → model_aligner 以已知位姿做 sim3 对齐
    (坐标落到数据集世界系并恢复真实尺度,可与 dslr_scan_eval 激光真值直接对标;courtyard)。
    不走 point_triangulator:其对 db 相机与标定相机的合并校验严格(ETH3D 四相机宽度各异会触发
    reconstruction.cc width 检查失败,实飞 6fd6cf3a 实证),mapper+aligner 等价且稳。
产物落 assets/reconstruct/<dataset>-<taskid8>/,经 task_artifacts 索引(索引不搬移)。
长任务纪律(孤儿教训):运行期间不重启后端;持 gpu 令牌与 M4 训练互斥。
COLMAP 4.2 选项名:FeatureExtraction.* / FeatureMatching.*(3.x 的 SiftExtraction./SiftMatching. 已改名);
mapper/point_triangulator 的 output_path 目录须预先存在。
"""
import asyncio
import json
import re
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from app.core import host
from app.core.config import get_settings
from app.runners.win import WinProcess, tree_kill_label
from app.services.orchestrator import RunnerContext, TaskCancelledError

BACKEND_VENV = Path("code") / "platform" / "backend" / ".venv"
GT_COMPARE_SCRIPT = Path("code") / "platform" / "backend" / "scripts" / "real2sim_gt_compare.py"
COACD_SCRIPT = Path("code") / "platform" / "backend" / "scripts" / "real2sim_coacd.py"

# 阶段进度权重(总和 100)
STAGE_WEIGHTS = {
    "features": 5, "matching": 8, "map": 8, "align": 4, "undistort": 4,
    "stereo": 42, "fusion": 8, "poisson": 5, "simplify": 3,
    "coacd": 8, "gt": 4, "report": 1,
}

_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]*$")


@dataclass
class ReconConfig:
    dataset: str
    mode: str  # sfm | known_poses
    image_dir: Path
    calibration_dir: Path | None
    scan_eval_dir: Path | None
    workspace: Path
    max_image_size: int = 2000
    poisson_depth: int = 11  # 米级大场景需高 depth(8→体素~18cm/30m 场景仅 3.4 万顶点,实飞实证;11→~2cm)
    simplify_faces: int = 100_000
    run_coacd: bool = True
    coacd_threshold: float = 0.05
    gt_compare: bool = False
    timeout_s: int = 8 * 3600
    timings: dict = field(default_factory=dict)


def validate_params(params: dict, root: Path) -> ReconConfig:
    """纯参数校验(单测直测):路径/模式/素材存在性。"""
    dataset = str(params.get("dataset", "")).strip()
    if not dataset or not _NAME_RE.match(dataset):
        raise ValueError(f"dataset 参数非法:{dataset!r}(datasets/ 下已解压数据集目录名,如 courtyard / south-building)")
    ds_dir = root / "datasets" / dataset
    image_dir = ds_dir / "images"
    if not image_dir.is_dir():
        raise ValueError(f"数据集图像目录不存在:{image_dir}(scene_reconstruct 只接受已解压数据集,先做解压校验)")

    mode = str(params.get("mode", "auto")).strip().lower()
    calibration_dir = ds_dir / "dslr_calibration_undistorted"
    if mode == "auto":
        mode = "known_poses" if calibration_dir.is_dir() else "sfm"
    if mode not in ("sfm", "known_poses"):
        raise ValueError(f"mode 参数非法:{mode!r}(sfm / known_poses / auto)")
    if mode == "known_poses" and not calibration_dir.is_dir():
        raise ValueError(f"known_poses 模式需要标定目录:{calibration_dir}(COLMAP 文本格式 cameras/images/points3D.txt)")

    scan_eval_dir = ds_dir / "dslr_scan_eval"
    if not scan_eval_dir.is_dir():
        alt = root / "datasets" / f"{dataset}_scan_eval" / dataset / "dslr_scan_eval"
        scan_eval_dir = alt if alt.is_dir() else None

    task_id = str(params.get("_task_id", "manual"))
    workspace = root / "assets" / "reconstruct" / f"{dataset}-{task_id[:8]}"

    return ReconConfig(
        dataset=dataset,
        mode=mode,
        image_dir=image_dir,
        calibration_dir=calibration_dir if mode == "known_poses" else None,
        scan_eval_dir=scan_eval_dir,
        workspace=workspace,
        max_image_size=int(params.get("max_image_size", 2000)),
        poisson_depth=int(params.get("poisson_depth", 8)),
        simplify_faces=int(params.get("simplify_faces", 100_000)),
        run_coacd=bool(params.get("run_coacd", True)),
        coacd_threshold=float(params.get("coacd_threshold", 0.05)),
        gt_compare=bool(params.get("gt_compare", scan_eval_dir is not None)),
        timeout_s=int(params.get("timeout_s", 8 * 3600)),
    )


def ply_face_count(path: Path) -> int:
    """读 PLY 头部返回面数(mesh_simplifier 用比率,需按当前面数换算)。"""
    with open(path, "rb") as f:
        for _ in range(128):
            line = f.readline().decode("ascii", "ignore").strip()
            if line.startswith("element face"):
                return int(line.split()[-1])
            if line == "end_header":
                break
    return 0


def write_ref_poses(calibration_dir: Path, out_path: Path) -> int:
    """COLMAP images.txt(已知位姿)→ model_aligner 的 ref_poses.txt(name cx cy cz)。

    COLMAP 4.2 的 --ref_images_path 逐行格式 = `image_name 相机中心x y z`(ref_is_gps=0 时为笛卡尔,
    实飞 77fdbff3 实证:写 q+t 七元组会被解析成 (qw,qx,qy) 三数当位置,模型被"对齐"进单位立方体)。
    images.txt 每图两行:首行 IMAGE_ID qw qx qy qz tx ty tz CAMERA_ID NAME(q,t 为 world→camera),
    次行 2D 观测(跳过);相机中心 C = −Rᵀt。
    """
    lines = [
        ln.strip() for ln in (calibration_dir / "images.txt").read_text(encoding="ascii", errors="ignore").splitlines()
        if ln.strip() and not ln.startswith("#")
    ]
    out, n = [], 0
    for i in range(0, len(lines) - 1, 2):
        parts = lines[i].split()
        if len(parts) < 10:
            continue
        qw, qx, qy, qz, tx, ty, tz = (float(v) for v in parts[1:8])
        name = parts[9]
        q = (qw, qx, qy, qz)
        R = np.array(
            [
                [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
            ]
        )
        center = -R.T @ np.array([tx, ty, tz])
        out.append(f"{name} {center[0]:.6f} {center[1]:.6f} {center[2]:.6f}")
        n += 1
    out_path.write_text("\n".join(out) + "\n", encoding="ascii")
    return n


class _ThrottledSink:
    """COLMAP/脚本日志节流上屏 + 正则进度解析。

    单阶段日志可达数千行(glog I 前缀),逐条入库会淹没事件流:
    - E/W 开头(错误/警告)立即上屏;
    - I 行按 info_window_s 窗口聚合,只报最新一行;
    - progress_patterns 命中时改写阶段进度(不产生日志)。
    patterns: list[(compiled_regex, fn(match)->0..1)]
    """

    def __init__(self, ctx: RunnerContext, label: str, base: float, span: float,
                 patterns=None, info_window_s: float = 8.0):
        self.ctx = ctx
        self.label = label
        self.base = base
        self.span = span
        self.patterns = patterns or []
        self.info_window_s = info_window_s
        self._n_info = 0
        self._last_info = ""
        self._last_emit = time.monotonic()

    async def __call__(self, line: str) -> None:
        if not line:
            return
        for rx, fn in self.patterns:
            m = rx.search(line)
            if m:
                value = min(max(float(fn(m)), 0.0), 1.0)
                await self.ctx.progress(self.base + self.span * value, stage=self.label)
                self._last_info = line
                return
        if line[:1] in ("E", "W"):
            await self.ctx.log(f"[{self.label}] {line[:200]}", level="error" if line[0] == "E" else "warning")
            return
        self._n_info += 1
        self._last_info = line
        now = time.monotonic()
        if now - self._last_emit >= self.info_window_s:
            suffix = f"(+{self._n_info} 行未逐条上屏)" if self._n_info > 1 else ""
            await self.ctx.log(f"[{self.label}] {self._last_info[:160]} {suffix}".rstrip())
            self._n_info = 0
            self._last_emit = now


class StageRunner:
    """阶段编排:进度游标 + 耗时记账 + 统一的进程看门狗/取消。"""

    def __init__(self, ctx: RunnerContext, cfg: ReconConfig):
        self.ctx = ctx
        self.cfg = cfg
        self.cursor = 0.0
        self.timings: dict = {}

    def _window(self, stage: str) -> tuple[float, float]:
        base = self.cursor
        span = float(STAGE_WEIGHTS.get(stage, 0))
        self.cursor += span
        return base, span

    async def _drive(self, argv: list[str], sink: _ThrottledSink, timeout_s: float) -> None:
        proc = WinProcess(argv, sink)
        await proc.start()
        start = asyncio.get_event_loop().time()
        try:
            while True:
                if self.ctx.cancelled:
                    await self.ctx.log(f"[{sink.label}] 收到取消请求,{tree_kill_label()} 终止进程树…", level="warning")
                    await proc.terminate(self.ctx.log)
                    raise TaskCancelledError
                if not await proc.alive():
                    break
                if asyncio.get_event_loop().time() - start > timeout_s:
                    await self.ctx.log(f"[{sink.label}] 超时(>{timeout_s:.0f}s),终止进程树", level="error")
                    await proc.terminate(self.ctx.log)
                    raise RuntimeError(f"阶段 {sink.label} 超时")
                await asyncio.sleep(0.5)
        except asyncio.CancelledError:
            # 工作协程被外部取消(编排器关停兜底):循环内的终止走不到,这里补上
            await asyncio.shield(proc.terminate(self.ctx.log))
            raise
        finally:
            await proc.close()
        if proc.exit_code != 0:
            raise RuntimeError(f"阶段 {sink.label} 退出码 {proc.exit_code}")

    async def run(self, stage: str, argv: list[str], patterns=None, timeout_s: float | None = None) -> None:
        base, span = self._window(stage)
        await self.ctx.progress(base, stage=stage)
        await self.ctx.log(f"阶段 {stage} 开始:{Path(argv[0]).name} {' '.join(argv[1:3])}…")
        sink = _ThrottledSink(self.ctx, stage, base, span, patterns)
        started = time.time()
        await self._drive(argv, sink, timeout_s or self.cfg.timeout_s)
        self.timings[stage] = round(time.time() - started, 1)
        await self.ctx.progress(base + span, stage=stage)
        await self.ctx.log(f"阶段 {stage} 完成({self.timings[stage]}s)", level="success")


# —— 进度解析函数(COLMAP 4.2 实测日志格式,南楼/庭院通用) ——

def _pat_features(total: int):
    rx = re.compile(r"Processed file \[(\d+)/(\d+)\]")
    return [(rx, lambda m: int(m.group(1)) / max(int(m.group(2)), 1))]


def _pat_matching():
    rx = re.compile(r"Processing block \[(\d+)/(\d+), (\d+)/(\d+)\]")
    return [(rx, lambda m: ((int(m.group(1)) - 1) * int(m.group(4)) + int(m.group(3)))
                           / max(int(m.group(2)) * int(m.group(4)), 1))]


def _pat_register(total: int):
    rx = re.compile(r"Registering image #\d+ \((\d+)\)")
    return [(rx, lambda m: int(m.group(1)) / max(total, 1))]


def _pat_stereo(n_images: int):
    """stereo 阶段进度:按「Writing photometric/geometric output」行计数(每图每遍一行)。

    不能用 "Processing view i / n":geometric 遍会重置 i 导致进度回退(实飞 77fdbff3 实证)。
    """
    state = {"done": 0}
    total = max(2 * n_images, 1)

    def bump(_m) -> float:
        state["done"] += 1
        return state["done"] / total

    return [(re.compile(r"Writing (?:photometric|geometric) output for \S+"), bump)]


async def run_scene_reconstruct(ctx: RunnerContext) -> None:
    s = get_settings()
    root = Path(s.project_root_win)
    cfg = validate_params({**ctx.params, "_task_id": str(ctx.task_id)}, root)

    colmap = Path(s.colmap_bin)
    if not colmap.is_absolute():
        colmap = root / s.colmap_bin
    if not colmap.is_file():
        raise ValueError(f"COLMAP 可执行文件不存在:{colmap}(SIM2REAL_COLMAP_BIN 或默认 {host.default_colmap_bin()})")
    backend_py = host.venv_python(root / BACKEND_VENV)
    if not backend_py.is_file():
        raise ValueError(f"后端 venv python 不存在:{backend_py}(numpy/scipy/trimesh/coacd 依赖)")

    ws = cfg.workspace
    ws.mkdir(parents=True, exist_ok=True)
    sparse = ws / "sparse"

    def rel(p: Path) -> str:
        return str(p.resolve().relative_to(root)).replace("\\", "/")

    n_images = sum(1 for p in cfg.image_dir.rglob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
    await ctx.log(f"Real2Sim 重建启动:{cfg.dataset}(mode={cfg.mode},图像 {n_images},稠密分辨率上限 {cfg.max_image_size}px)")
    await ctx.log("长任务提示:重建含 GPU 稠密阶段,运行期间勿重启后端(孤儿任务教训)")

    sr = StageRunner(ctx, cfg)
    cm = str(colmap)
    common = ["--database_path", str(ws / "database.db"), "--image_path", str(cfg.image_dir)]

    await sr.run("features", [
        cm, "feature_extractor", *common,
        "--ImageReader.camera_model", "PINHOLE" if cfg.mode == "known_poses" else "SIMPLE_RADIAL",
        "--ImageReader.single_camera", "0" if cfg.mode == "known_poses" else "1",
        "--FeatureExtraction.use_gpu", "1",
    ], patterns=_pat_features(n_images))
    await sr.run("matching", [
        cm, "exhaustive_matcher", "--database_path", str(ws / "database.db"),
        "--FeatureMatching.use_gpu", "1", "--FeatureMatching.guided_matching", "1",
    ], patterns=_pat_matching())
    sparse.mkdir(parents=True, exist_ok=True)  # COLMAP 4.2 要求 output_path 已存在
    await sr.run("map", [
        cm, "mapper", *common, "--output_path", str(sparse),
    ], patterns=_pat_register(n_images))

    model_dir = sparse / "0"
    if not model_dir.is_dir():
        model_dir = sparse  # mapper 输出子模型目录,point_triangulator 系直接写根
    if not any(model_dir.glob("cameras.*")):
        raise RuntimeError(f"重建未产出模型(缺 cameras.*):{model_dir},查任务日志")

    if cfg.mode == "known_poses":
        ref_poses = ws / "ref_poses.txt"
        n_ref = write_ref_poses(cfg.calibration_dir, ref_poses)
        await ctx.log(f"已知位姿对齐:标定 {n_ref} 张 → {ref_poses.name}")
        aligned = ws / "sparse-aligned"
        aligned.mkdir(parents=True, exist_ok=True)
        await sr.run("align", [
            cm, "model_aligner",
            "--input_path", str(model_dir), "--output_path", str(aligned),
            "--ref_images_path", str(ref_poses), "--ref_is_gps", "0",
            "--alignment_max_error", "0.1",  # 4.2 要求 >0;米制 RANSAC 阈值,剔 SfM 误配准
            "--transform_path", str(ws / "align_transform.txt"),
        ])
        aligned_model = aligned / "0" if (aligned / "0").is_dir() else aligned
        if not any(aligned_model.glob("cameras.*")):
            raise RuntimeError(f"对齐未产出模型(缺 cameras.*):{aligned_model},查任务日志")
        model_dir = aligned_model
        transform_file = ws / "align_transform.txt"
        if transform_file.is_file():
            await ctx.artifact(rel(transform_file), transform_file.stat().st_size)

    dense = ws / "dense"
    await sr.run("undistort", [
        cm, "image_undistorter", "--image_path", str(cfg.image_dir), "--input_path", str(model_dir),
        "--output_path", str(dense), "--output_type", "COLMAP", "--max_image_size", str(cfg.max_image_size),
    ])
    await sr.run("stereo", [
        cm, "patch_match_stereo", "--workspace_path", str(dense), "--workspace_format", "COLMAP",
        "--PatchMatchStereo.geom_consistency", "true", "--PatchMatchStereo.max_image_size", str(cfg.max_image_size),
    ], patterns=_pat_stereo(n_images))
    fused = dense / "fused.ply"
    await sr.run("fusion", [
        cm, "stereo_fusion", "--workspace_path", str(dense), "--workspace_format", "COLMAP",
        "--input_type", "geometric", "--output_path", str(fused),
    ])
    poisson = dense / "meshed-poisson.ply"
    await sr.run("poisson", [
        cm, "poisson_mesher", "--input_path", str(fused), "--output_path", str(poisson),
        "--PoissonMeshing.depth", str(cfg.poisson_depth),
    ])
    if not poisson.is_file():
        raise RuntimeError(f"Poisson 网格未产出:{poisson}")
    await ctx.artifact(rel(fused), fused.stat().st_size)
    await ctx.artifact(rel(poisson), poisson.stat().st_size)

    collision_mesh = poisson
    simplified = dense / "meshed-poisson-simplified.ply"
    if cfg.run_coacd:
        faces = ply_face_count(poisson)
        ratio = min(1.0, cfg.simplify_faces / faces) if faces else 0.1
        await sr.run("simplify", [
            cm, "mesh_simplifier", "--input_path", str(poisson), "--output_path", str(simplified),
            "--MeshSimplification.target_face_ratio", f"{ratio:.6g}",
        ])
        if simplified.is_file() and simplified.stat().st_size > 0:
            collision_mesh = simplified
            await ctx.artifact(rel(simplified), simplified.stat().st_size)
            await ctx.log(f"减面:{faces} → {ply_face_count(simplified)} 面(目标 {cfg.simplify_faces})")

        await sr.run("coacd", [
            str(backend_py), str(root / COACD_SCRIPT),
            "--input", str(collision_mesh), "--out-dir", str(dense / "collision"),
            "--threshold", str(cfg.coacd_threshold),
        ])
        chunks = sorted((dense / "collision").glob("part_*.obj"))
        report_coacd = {"threshold": cfg.coacd_threshold, "chunks": len(chunks)}
        coacd_report = dense / "collision" / "coacd_report.json"
        if coacd_report.is_file():
            report_coacd["detail"] = json.loads(coacd_report.read_text(encoding="utf-8"))
        report_coacd["timings_s"] = sr.timings.get("coacd")
        for c in chunks[:50]:
            await ctx.artifact(rel(c), c.stat().st_size)
    else:
        report_coacd = None

    report_gt = None
    if cfg.gt_compare and cfg.scan_eval_dir is not None:
        scans = ",".join(str(p) for p in sorted(cfg.scan_eval_dir.glob("scan*.ply")))
        await ctx.log(f"激光真值对标:{scans}")
        gt_argv = [
            str(backend_py), str(root / GT_COMPARE_SCRIPT),
            "--mesh", str(collision_mesh), "--gt", scans, "--out", str(ws / "report_gt.json"),
        ]
        mlp = cfg.scan_eval_dir / "scan_alignment.mlp"
        if mlp.is_file():
            gt_argv += ["--scan-alignment", str(mlp)]  # 激光原始框→数据集系(实飞实证必需)
        await sr.run("gt", gt_argv)
        gt_out = ws / "report_gt.json"
        if gt_out.is_file():
            report_gt = json.loads(gt_out.read_text(encoding="utf-8"))
            await ctx.artifact(rel(gt_out), gt_out.stat().st_size)

    report = {
        "dataset": cfg.dataset,
        "mode": cfg.mode,
        "n_images": n_images,
        "workspace": rel(ws),
        "max_image_size": cfg.max_image_size,
        "poisson_depth": cfg.poisson_depth,
        "run_coacd": cfg.run_coacd,
        "coacd": report_coacd,
        "gt": report_gt,
        "stage_timings_s": sr.timings,
    }
    report_path = ws / "report.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    await ctx.artifact(rel(report_path), report_path.stat().st_size)
    log_copy = ws / "pipeline.log"
    if log_copy.is_file():
        await ctx.artifact(rel(log_copy), log_copy.stat().st_size)
    await ctx.log(f"Real2Sim 重建完成:{rel(ws)}(总耗时 {sum(sr.timings.values()):.0f}s)", level="success")
