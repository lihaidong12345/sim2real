"""重建 mesh ↔ ETH3D 激光真值对标(票据 20 验收 A4)。

纯 numpy+scipy(后端 venv):自带最小 PLY 顶点读取(binary_little_endian / ascii),
mesh 顶点抽样 ≤200k、GT 点云抽样 ≤1M 后 cKDTree 最近邻,输出距离分位数与 bbox 尺寸对比。
坐标前提:mode=known_poses 重建产物落在数据集标定世界系;而 ETH3D dslr_scan_eval 的 ply 是
激光原始框,须经 scan_alignment.mlp(MeshLab 工程)变换后才与标定同框——实飞实证:
未变换时 fused 点云 p50≈1.6m,变换后 **p50 2.6cm**(2026-09-12,courtyard)。
调用方:runners/scene_reconstruct.py。
"""
import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def parse_mlp_alignment(path: str) -> dict:
    """MeshLab 工程 .mlp → {文件名: 4x4 变换矩阵}(把激光 ply 变到数据集公共系)。"""
    mats = {}
    for mesh in ET.parse(path).getroot().iter("MLMesh"):
        text = mesh.find("MLMatrix44").text.strip()
        rows = [[float(x) for x in line.split()] for line in text.splitlines() if line.strip()]
        mats[mesh.get("label")] = np.array(rows)
    return mats

_PROP_FMT = {
    "float": ("f4", 4), "float32": ("f4", 4), "double": ("f8", 8), "float64": ("f8", 8),
    "uchar": ("u1", 1), "uint8": ("u1", 1), "char": ("i1", 1), "int8": ("i1", 1),
    "short": ("i2", 2), "int16": ("i2", 2), "ushort": ("u2", 2), "uint16": ("u2", 2),
    "int": ("i4", 4), "int32": ("i4", 4), "uint": ("u4", 4), "uint32": ("u4", 4),
}


def _read_ply_header(path):
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"PLY 头无 end_header:{path}")
            text = line.decode("ascii", "ignore").strip()
            header.append(text)
            if text == "end_header":
                header_bytes = f.tell()
                break
    return header, header_bytes


def ply_vertices(path: str, max_points: int) -> tuple[np.ndarray, dict]:
    """读 PLY 顶点坐标(仅 vertex element 且须声明在 face 前)。返回 (N,3) 与元信息。"""
    header, data_start = _read_ply_header(path)
    fmt = None
    elements = []  # (name, count, [(prop, dtype_size)])
    for line in header:
        parts = line.split()
        if parts and parts[0] == "format":
            fmt = parts[1]
        elif parts and parts[0] == "element":
            elements.append([parts[1], int(parts[2]), []])
        elif parts and parts[0] == "property" and elements:
            if parts[1] == "list":
                elements[-1][2].append((None, None, 0, True))
            else:
                # (属性名, 类型, 字节数, 是否 list)
                elements[-1][2].append((parts[2], parts[1], _PROP_FMT[parts[1]][1], False))
    if fmt not in ("binary_little_endian", "ascii"):
        raise ValueError(f"暂不支持的 PLY 格式 {fmt}:{path}")
    vertex = next((e for e in elements if e[0] == "vertex"), None)
    if vertex is None:
        raise ValueError(f"PLY 无 vertex element:{path}")
    if any(e[0] != "vertex" for e in elements[:1]):
        raise ValueError(f"vertex 非首个 element(面数据前置,偏移不可跳过):{path}")
    names = [p[0] for p in vertex[2]]
    try:
        xi, yi, zi = names.index("x"), names.index("y"), names.index("z")
    except ValueError as exc:
        raise ValueError(f"PLY 顶点缺 x/y/z:{path}") from exc
    stride = sum(p[2] for p in vertex[2])
    count = vertex[1]

    info = {"format": fmt, "declared_vertices": count, "stride": stride}
    if fmt == "binary_little_endian":
        dt = np.dtype([(f"f{i}", f"<{_PROP_FMT[p[1]][0]}" if p[1] in _PROP_FMT else "V1")
                       for i, p in enumerate(vertex[2])])
        with open(path, "rb") as f:
            f.seek(data_start)
            raw = np.fromfile(f, dtype=dt, count=count)
        xyz = np.stack(
            [raw[f"f{xi}"].astype(np.float64), raw[f"f{yi}"].astype(np.float64), raw[f"f{zi}"].astype(np.float64)],
            axis=1,
        )
    else:
        rows = []
        # ascii 顶点:顶点数据为 end_header 后前 count 行
        with open(path, "r", errors="ignore") as f:
            started = False
            for line in f:
                if not started:
                    if line.strip() == "end_header":
                        started = True
                    continue
                parts = line.split()
                if len(parts) < max(xi, yi, zi) + 1:
                    break
                rows.append([float(parts[xi]), float(parts[yi]), float(parts[zi])])
                if len(rows) >= count:
                    break
        xyz = np.asarray(rows, dtype=np.float64)

    info["read_vertices"] = int(len(xyz))
    if max_points and len(xyz) > max_points:
        step = len(xyz) // max_points
        xyz = xyz[::step]
    return xyz, info


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mesh", required=True, help="重建网格(ply)")
    ap.add_argument("--gt", required=True, help="激光真值 ply(多个用逗号分隔)")
    ap.add_argument("--out", required=True, help="对标报告 json 输出路径")
    ap.add_argument("--scan-alignment", default=None, help="ETH3D scan_alignment.mlp(激光原始框→数据集系)")
    ap.add_argument("--max-mesh", type=int, default=200_000)
    ap.add_argument("--max-gt", type=int, default=1_000_000)
    args = ap.parse_args()

    mesh_v, mesh_info = ply_vertices(args.mesh, args.max_mesh)
    transforms = parse_mlp_alignment(args.scan_alignment) if args.scan_alignment else {}
    gt_parts, gt_infos = [], []
    for p in args.gt.split(","):
        a, info = ply_vertices(p.strip(), args.max_gt // max(len(args.gt.split(",")), 1))
        m = transforms.get(Path(p.strip()).name)
        if m is not None:
            a = (m[:3, :3] @ a.T).T + m[:3, 3]
            info["mlp_transformed"] = True
        elif transforms:
            info["mlp_transformed"] = False
        gt_parts.append(a)
        gt_infos.append(info)
    gt_v = np.vstack(gt_parts)

    tree = cKDTree(gt_v)
    dist, _ = tree.query(mesh_v, k=1)

    mb = (mesh_v.min(0), mesh_v.max(0))
    gb = (gt_v.min(0), gt_v.max(0))
    report = {
        "mesh": args.mesh,
        "gt": args.gt,
        "mesh_points_sampled": int(len(mesh_v)),
        "gt_points_sampled": int(len(gt_v)),
        "mesh_info": mesh_info,
        "gt_info": gt_infos,
        "mesh_bbox_min": [round(float(v), 3) for v in mb[0]],
        "mesh_bbox_max": [round(float(v), 3) for v in mb[1]],
        "mesh_bbox_dims_m": [round(float(a - b), 3) for a, b in zip(mb[1], mb[0])],
        "gt_bbox_dims_m": [round(float(a - b), 3) for a, b in zip(gb[1], gb[0])],
        "bbox_dims_delta_m": [round(float((a - b) - (c - d)), 3)
                              for a, b, c, d in zip(mb[1], mb[0], gb[1], gb[0])],
        "nn_distance_m": {
            "mean": round(float(dist.mean()), 4),
            "p50": round(float(np.percentile(dist, 50)), 4),
            "p90": round(float(np.percentile(dist, 90)), 4),
            "p95": round(float(np.percentile(dist, 95)), 4),
            "p99": round(float(np.percentile(dist, 99)), 4),
            "max": round(float(dist.max()), 4),
            "within_0.1m": round(float((dist <= 0.1).mean()), 4),
            "within_0.25m": round(float((dist <= 0.25).mean()), 4),
            "within_0.5m": round(float((dist <= 0.5).mean()), 4),
        },
        "note": "mesh→GT 单向最近邻;Poisson 封闭面含底面/外推,GT 为激光扫描可见面,数值供尺度/形变判读",
    }
    with open(args.out, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    print(json.dumps({k: report[k] for k in ("mesh_bbox_dims_m", "gt_bbox_dims_m", "nn_distance_m")},
                     ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
