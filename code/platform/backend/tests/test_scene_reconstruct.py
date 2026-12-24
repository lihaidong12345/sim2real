"""scene_reconstruct runner 单测(票据 20):参数校验/PLY 头读取/GT 对标与 CoACD 脚本。

不跑真实 COLMAP(小时级);管线正确性由批2/批4 实飞(south-building/courtyard)验证。
"""
import asyncio
import json
import struct
import subprocess
import sys
from pathlib import Path

import pytest

from app.runners.scene_reconstruct import _pat_stereo, ply_face_count, validate_params, write_ref_poses

REPO_ROOT = Path(__file__).resolve().parents[4]
SCRIPTS = REPO_ROOT / "code" / "platform" / "backend" / "scripts"


def _make_dataset(root: Path, name: str, *, images: int = 2, calibration: bool = False, scan_eval: bool = False):
    img = root / "datasets" / name / "images"
    img.mkdir(parents=True)
    for i in range(images):
        (img / f"IMG_{i:04d}.JPG").write_bytes(b"\xff\xd8fake")
    if calibration:
        cal = root / "datasets" / name / "dslr_calibration_undistorted"
        cal.mkdir()
        (cal / "cameras.txt").write_text("")
        (cal / "images.txt").write_text("")
        (cal / "points3D.txt").write_text("")
    if scan_eval:
        se = root / "datasets" / f"{name}_scan_eval" / name / "dslr_scan_eval"
        se.mkdir(parents=True)
        (se / "scan1.ply").write_bytes(b"fake")


def _write_binary_ply(path: Path, xyz: list[tuple[float, float, float]]):
    """最小 binary_little_endian PLY(x,y,z float + uchar r,g,b),无面。"""
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"element vertex {len(xyz)}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\n"
        "end_header\n"
    ).encode("ascii")
    body = b"".join(struct.pack("<fffBBB", x, y, z, 200, 200, 200) for x, y, z in xyz)
    path.write_bytes(header + body)


# ---- validate_params ----

def test_validate_rejects_bad_dataset_name(tmp_path):
    with pytest.raises(ValueError, match="dataset 参数非法"):
        validate_params({"dataset": "../escape"}, tmp_path)
    with pytest.raises(ValueError, match="dataset 参数非法"):
        validate_params({"dataset": ""}, tmp_path)


def test_validate_requires_extracted_dataset(tmp_path):
    with pytest.raises(ValueError, match="图像目录不存在"):
        validate_params({"dataset": "ghost"}, tmp_path)


def test_validate_auto_mode_detection(tmp_path):
    _make_dataset(tmp_path, "sfmset", images=1)
    cfg = validate_params({"dataset": "sfmset"}, tmp_path)
    assert cfg.mode == "sfm"
    assert cfg.calibration_dir is None

    _make_dataset(tmp_path, "calset", images=1, calibration=True)
    cfg = validate_params({"dataset": "calset"}, tmp_path)
    assert cfg.mode == "known_poses"
    assert cfg.gt_compare is False  # 无 scan_eval → 不对标


def test_validate_known_poses_requires_calibration(tmp_path):
    _make_dataset(tmp_path, "nocal", images=1)
    with pytest.raises(ValueError, match="known_poses 模式需要标定目录"):
        validate_params({"dataset": "nocal", "mode": "known_poses"}, tmp_path)


def test_validate_workspace_naming_and_gt(tmp_path):
    _make_dataset(tmp_path, "calgt", images=1, calibration=True, scan_eval=True)
    cfg = validate_params({"dataset": "calgt", "_task_id": "0123abcd-5678"}, tmp_path)
    assert cfg.workspace.name == "calgt-0123abcd"
    assert cfg.gt_compare is True
    assert cfg.scan_eval_dir is not None and cfg.scan_eval_dir.name == "dslr_scan_eval"


def test_ply_face_count(tmp_path):
    p = tmp_path / "m.ply"
    header = (
        "ply\nformat binary_little_endian 1.0\nelement vertex 4\n"
        "property float x\nelement face 2\nproperty list uchar int vertex_indices\n"
        "end_header\n"
    ).encode("ascii")
    p.write_bytes(header + b"\x00" * 16)
    assert ply_face_count(p) == 2


def test_pat_stereo_counts_both_passes_monotonic():
    rx, fn = _pat_stereo(2)[0]
    seq = [
        "I20260912 x.cc:1] Writing photometric output for a.JPG",
        "I20260912 x.cc:1] Writing photometric output for b.JPG",
        "I20260912 x.cc:1] Writing geometric output for a.JPG",
        "I20260912 x.cc:1] Writing geometric output for b.JPG",
    ]
    values = [fn(rx.search(s)) for s in seq]
    assert values == [0.25, 0.5, 0.75, 1.0]  # 双遍累计单调,不因遍切换回退


def test_parse_mlp_alignment(tmp_path):
    from app.runners.scene_reconstruct import write_ref_poses  # noqa: F401  (确保模块可导入)

    mlp = tmp_path / "scan_alignment.mlp"
    mlp.write_text(
        '<MeshLabProject><MeshGroup>'
        '<MLMesh label="scan1.ply" filename="scan1.ply"><MLMatrix44>\n'
        '0.996548 0.0830159 -5.48683e-05 3.81589\n'
        '-0.0830159 0.996548 0.000287318 -7.23808\n'
        '7.85309e-05 -0.000281772 1 1.86659\n'
        '0 0 0 1\n'
        '</MLMatrix44></MLMesh>'
        '<MLMesh label="scan2.ply" filename="scan2.ply"><MLMatrix44>\n'
        '1 0 0 3.59469\n0 1 0 0.562818\n0 0 1 1.80679\n0 0 0 1\n'
        '</MLMatrix44></MLMesh>'
        '</MeshGroup></MeshLabProject>',
        encoding="ascii",
    )
    from scripts.real2sim_gt_compare import parse_mlp_alignment

    mats = parse_mlp_alignment(str(mlp))
    assert set(mats) == {"scan1.ply", "scan2.ply"}
    assert abs(mats["scan1.ply"][0, 3] - 3.81589) < 1e-6
    assert abs(mats["scan2.ply"][1, 3] - 0.562818) < 1e-6


def test_write_ref_poses(tmp_path):
    import math

    cal = tmp_path / "dslr_calibration_undistorted"
    cal.mkdir()
    # q = 单位四元数绕 z 转 90°(qw=cos45, qz=sin45),t 任意 → 相机中心可手算
    s = math.sqrt(0.5)
    qw, qx, qy, qz = s, 0.0, 0.0, s
    tx, ty, tz = 1.0, 2.0, 3.0
    (cal / "images.txt").write_text(
        "# comment\n"
        f"38 {qw} {qx} {qy} {qz} {tx} {ty} {tz} 0 dslr_images_undistorted/DSC_0323.JPG\n"
        "1223.82 -22.4479 -1 1301.64 8.35956 -1\n",
        encoding="ascii",
    )
    out = tmp_path / "ref_poses.txt"
    n = write_ref_poses(cal, out)
    assert n == 1
    name, cx, cy, cz = out.read_text(encoding="ascii").strip().split()
    assert name == "dslr_images_undistorted/DSC_0323.JPG"
    # R = Rz(90°): [[0,-1,0],[1,0,0],[0,0,1]] → C = -Rᵀt = (-2, 1, -3)
    assert abs(float(cx) - (-2.0)) < 1e-5
    assert abs(float(cy) - 1.0) < 1e-5
    assert abs(float(cz) - (-3.0)) < 1e-5


# ---- GT 对标脚本(真实 subprocess,小数据) ----

def _cube_xyz(n=2000):
    import random

    random.seed(7)
    pts = []
    for _ in range(n):
        face = random.randint(0, 5)
        u, v = random.random() * 10, random.random() * 10
        if face == 0:
            pts.append((0, u, v))
        elif face == 1:
            pts.append((10, u, v))
        elif face == 2:
            pts.append((u, 0, v))
        elif face == 3:
            pts.append((u, 10, v))
        elif face == 4:
            pts.append((u, v, 0))
        else:
            pts.append((u, v, 10))
    return pts


def test_gt_compare_script(tmp_path):
    mesh = tmp_path / "mesh.ply"
    gt = tmp_path / "scan1.ply"
    _write_binary_ply(mesh, _cube_xyz())
    _write_binary_ply(gt, _cube_xyz(5000))  # 同一立方体:距离应近,bbox 10m
    out = tmp_path / "report.json"
    r = subprocess.run(
        [sys.executable, str(SCRIPTS / "real2sim_gt_compare.py"),
         "--mesh", str(mesh), "--gt", str(gt), "--out", str(out)],
        capture_output=True, text=True, timeout=120,
    )
    assert r.returncode == 0, r.stderr
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["mesh_bbox_dims_m"] == [10.0, 10.0, 10.0]
    assert report["nn_distance_m"]["p50"] < 0.5
    assert report["nn_distance_m"]["within_0.5m"] > 0.9


def test_gt_compare_detects_scale_error(tmp_path):
    mesh = tmp_path / "mesh.ply"
    gt = tmp_path / "scan1.ply"
    _write_binary_ply(mesh, [(x * 2, y * 2, z * 2) for x, y, z in _cube_xyz()])  # 尺度×2
    _write_binary_ply(gt, _cube_xyz(3000))
    out = tmp_path / "report.json"
    r = subprocess.run(
        [sys.executable, str(SCRIPTS / "real2sim_gt_compare.py"),
         "--mesh", str(mesh), "--gt", str(gt), "--out", str(out)],
        capture_output=True, text=True, timeout=120,
    )
    assert r.returncode == 0, r.stderr
    report = json.loads(out.read_text(encoding="utf-8"))
    assert report["mesh_bbox_dims_m"] == [20.0, 20.0, 20.0]
    assert report["nn_distance_m"]["p50"] > 1.0  # 尺度错误应显性暴露


# ---- CoACD 脚本(真实 subprocess,立方体) ----

def test_coacd_script(tmp_path):
    pytest.importorskip("coacd")
    mesh = tmp_path / "cube.obj"
    # 单位立方体 obj(12 三角面)
    lines = ["v 0 0 0", "v 1 0 0", "v 1 1 0", "v 0 1 0", "v 0 0 1", "v 1 0 1", "v 1 1 1", "v 0 1 1"]
    quads = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    for a, b, c, d in quads:
        lines.append(f"f {a+1} {b+1} {c+1}")
        lines.append(f"f {a+1} {c+1} {d+1}")
    mesh.write_text("\n".join(lines) + "\n", encoding="ascii")
    out = tmp_path / "collision"
    r = subprocess.run(
        [sys.executable, str(SCRIPTS / "real2sim_coacd.py"),
         "--input", str(mesh), "--out-dir", str(out), "--threshold", "1.0"],
        capture_output=True, text=True, timeout=300,
    )
    assert r.returncode == 0, r.stderr
    parts = sorted(out.glob("part_*.obj"))
    assert parts, "CoACD 应至少产出 1 个凸包块"
    report = json.loads((out / "coacd_report.json").read_text(encoding="utf-8"))
    assert report["parts"] == len(parts)
    assert report["in_faces"] == 12
