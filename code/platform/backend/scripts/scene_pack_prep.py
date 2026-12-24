"""场景包入库备料(票78 规范工序②③;票79 Kannonzaki 首用)。

外部成品 glb(Sketchfab/摄影测量)→ workspace 备料:
  trimesh 载入(glTF Y-up→Z-up 自动归一) → 米制核验 → 减面至 ≤target →
  dense/meshed-poisson-simplified.ply + 离线 CoACD → dense/collision/part_*.obj +
  dense/source_pack.json 溯源注记。
之后走 scene_import runner(source=workspace, visual_mesh=<源档原文件>):几何/碰撞/
航线全自动,纹理走票44 visual 通道;朝向由 build_scene 的 trimesh 载入/导出归一到
平台约定(与既有场景同款,前端 RotX(-90°) 零改——票78 拍板②「入库前预烘焙」的
实现形态;「侧躺」只发生在绕过管线直拷 public 的场合)。源档与 CREDITS.md 留
datasets/glb/<pack>/ 不动(ND 派生物禁再分发,票79 红线)。
不改 scene_import 主链(票78 拍板④:增量适配,门限告警级在本脚本内实现)。

用法(backend venv):
  python scripts/scene_pack_prep.py --src datasets/glb/1k/x.glb --workspace kannonzaki-4a226cc5
"""
import argparse
import json
import struct
import sys
import time
from pathlib import Path

import numpy as np
import trimesh

_BACKEND = Path(__file__).resolve().parents[1]
if str(_BACKEND) not in sys.path:
    sys.path.insert(0, str(_BACKEND))

from scripts import scene_import_build as build  # noqa: E402
from scripts.real2sim_coacd import decompose_to_objs  # noqa: E402

REPO_ROOT = _BACKEND.parents[2]
# 米制核验(票78 拍板④):真实场景尺度界限——超过=疑似 mm/cm 单位或非场景资产,
# 低于=疑似 km 单位。告警级口径的硬下限只拦明显错单位,不约束合法超大场景。
METRIC_MAX_DIM_M = 5000.0
METRIC_MIN_DIM_M = 0.1


def load_pack(src: Path) -> trimesh.Scene:
    """源档载入(glTF Y-up 由 trimesh 按节点变换归一到 Z-up 世界系)。"""
    scene = trimesh.load(src, force="scene", process=False)
    if not scene.geometry:
        raise ValueError(f"源档无几何:{src}")
    return scene


def pack_provenance(src: Path) -> dict:
    """解析 glb 的 glTF JSON chunk,提取溯源注记(票78:源 up_axis/unit 只记录不进运行时)。

    glTF 规范 Y-up、米制;Sketchfab 根节点自带 obj→glTF 旋转。这里记录 generator/
    extensions/mesh 数与原始(Y-up 系)包围盒,供 source_pack.json 存档对质。
    """
    data = src.read_bytes()
    magic, version, length = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67:
        raise ValueError(f"非 glb 文件:{src}")
    offset, out = 12, {}
    while offset + 8 <= min(length, len(data)):
        clen, ctype = struct.unpack_from("<II", data, offset)
        chunk = data[offset + 8:offset + 8 + clen]
        if ctype == 0x4E4F534A:  # 'JSON'
            doc = json.loads(chunk.decode("utf-8"))
            asset = doc.get("asset", {})
            out = {
                "source_file": src.name,
                "source_sha256_note": "见 datasets/glb/CREDITS.md(md5)",
                "generator": asset.get("generator"),
                "gltf_version": asset.get("version"),
                "extensions_used": doc.get("extensionsUsed", []),
                "extensions_required": doc.get("extensionsRequired", []),
                "meshes": len(doc.get("meshes", [])),
                "materials": len(doc.get("materials", [])),
                "images": [img.get("mimeType") for img in doc.get("images", [])],
                "source_up_axis": "y",  # glTF 2.0 规范约定
                "source_unit": "m",  # glTF 2.0 规范约定(米制核验另做)
                "scene_nodes_root": doc.get("scenes", [{}])[0].get("nodes", []),
            }
            break
        offset += 8 + clen
    return out


def metric_check(bounds: np.ndarray) -> dict:
    """米制核验(票78 工序②):bbox 尺度必须落在真实场景量界,否则按错单位拒备料。"""
    dims = np.asarray(bounds[1]) - np.asarray(bounds[0])
    if float(dims.max()) > METRIC_MAX_DIM_M or float(dims.max()) < METRIC_MIN_DIM_M:
        raise ValueError(
            f"米制核验失败:最大维 {float(dims.max()):.2f}m 超界 "
            f"[{METRIC_MIN_DIM_M}, {METRIC_MAX_DIM_M}](疑似非米制单位)")
    return {"min": [round(float(v), 3) for v in bounds[0]],
            "max": [round(float(v), 3) for v in bounds[1]],
            "dims": [round(float(v), 3) for v in dims]}


def scene_geometry(scene: trimesh.Scene) -> trimesh.Trimesh:
    """场景几何合并为单 mesh(纹理属性丢弃:本产物只喂几何/碰撞/航线,外观走 visual 通道)。"""
    parts = [g for g in scene.geometry.values() if len(g.faces)]
    if not parts:
        raise ValueError("源档几何全部无面")
    return trimesh.util.concatenate(parts)


def bake_visual(src: Path, dst: Path) -> dict:
    """视觉 glb 预烘焙(票78 工序②的实现本体,票79 翻案修正 v2):场景包按规范声明
    glTF 标准 Y-up;本函数产出**平台约定**(obj 系:z=高度、无旋转节点,与
    courtyard/office/south 同款),前端硬编码 RotX(-90°) 恰好对此约定正确。

    实锤链(票79 用户侧躺报告+probe79 A/B 对照+盒测试):trimesh 5.1 载入不做轴
    转换(源图变换留在 scene.graph)、导出把内部坐标原样写 raw(盒测试:站立盒
    raw z=高度、0 旋转节点)。故 Sketchfab 源(obj 顶点本就是 z=高度平台约定)的
    毒点=根节点旋转矩阵:透传进产物 → GLTFLoader 应用后合规直立 → 前端再
    RotX(-90°) = 二次旋转侧躺(用户实测)。本函数:图变换烘进顶点(世界系,y=up)
    后整体施加 R_x(+90°) 回 obj 系(y=up→z=up),恒等节点重挂,多材质/UV/JPEG
    原样保留。几何/碰撞/航线取自 simplified.ply,不受影响。
    """
    scene = trimesh.load(src, force="scene", process=False)
    if not scene.geometry:
        raise ValueError(f"源档无几何:{src}")
    R_x90 = np.eye(4)
    R_x90[:3, :3] = np.array([[1.0, 0.0, 0.0],
                              [0.0, 0.0, -1.0],
                              [0.0, 1.0, 0.0]])  # 绕 X +90°:(x,y,z)→(x,-z,y),det=+1 不翻绕向
    baked = trimesh.Scene()
    n_baked = 0
    for node in scene.graph.nodes_geometry:
        transform, gname = scene.graph[node]
        M = np.asarray(transform, dtype=np.float64) if transform is not None else np.eye(4)
        M_full = R_x90 @ M
        geom = scene.geometry[gname]
        if not np.allclose(M_full, np.eye(4)):
            geom = geom.copy()
            geom.apply_transform(M_full)
            n_baked += 1
        baked.add_geometry(geom, node_name=node, geom_name=gname)
    baked.export(dst)
    return {"src": str(src), "dst": str(dst), "baked_nodes": n_baked,
            "geometries": len(baked.geometry),
            "faces": int(sum(len(g.faces) for g in baked.geometry.values()))}


def prepare_workspace(src: Path, ws_dir: Path, target_faces: int = 150_000,
                      threshold: float = 0.05, run_coacd: bool = True) -> dict:
    """场景包 → workspace 备料(票78 工序②③)。返回摘要 dict(打印/票面引用)。"""
    t0 = time.time()
    scene = load_pack(src)
    raw_bounds = scene.bounds
    metric = metric_check(raw_bounds)
    mesh = scene_geometry(scene)
    faces_before = int(len(mesh.faces))

    dec, did = build.decimate_mesh(mesh, target_faces=int(target_faces))
    if int(len(dec.faces)) > target_faces:
        raise ValueError(f"减面后 {len(dec.faces)} 面仍超门限 {target_faces}(票78 门限 ≤20万)")

    dense = ws_dir / "dense"
    dense.mkdir(parents=True, exist_ok=True)
    ply_path = dense / "meshed-poisson-simplified.ply"
    dec.export(ply_path)

    prov = pack_provenance(src)
    prov["metric_bbox_m"] = metric
    prov["faces_source"] = faces_before
    prov["faces_simplified"] = int(len(dec.faces))
    prov["vertices_simplified"] = int(len(dec.vertices))
    prov["decimated"] = did
    prov["target_faces"] = int(target_faces)
    (dense / "source_pack.json").write_text(
        json.dumps(prov, ensure_ascii=False, indent=2), encoding="utf-8")

    summary = {
        "workspace": str(ws_dir),
        "metric_bbox_m": metric,
        "faces_source": faces_before,
        "faces_simplified": int(len(dec.faces)),
        "decimated": did,
        "generator": prov.get("generator"),
    }
    if run_coacd:
        report = decompose_to_objs(dec, dense / "collision", threshold=threshold)
        summary["collision_parts"] = report["parts"]
        summary["coacd_seconds"] = report["timings_s"]
    summary["seconds"] = round(time.time() - t0, 1)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser(description="场景包入库备料(票78 工序②③)")
    ap.add_argument("--src", default="", help="源 glb(如 datasets/glb/1k/x.glb;bake 模式可省)")
    ap.add_argument("--workspace", required=True, help="assets/reconstruct/ 下工作区名")
    ap.add_argument("--target-faces", type=int, default=150_000,
                    help="减面目标(票78 门限 ≤20万;默认 15万=REPLICA 同档)")
    ap.add_argument("--threshold", type=float, default=0.05, help="CoACD 阈值")
    ap.add_argument("--skip-coacd", action="store_true", help="只出 simplified.ply(调试用)")
    ap.add_argument("--bake-visual", nargs=2, metavar=("SRC", "DST"),
                    help="只做视觉 glb 预烘焙(烘节点变换进顶点+恒等重挂,票79 修正)后退出")
    args = ap.parse_args()

    if args.bake_visual:
        src, dst = Path(args.bake_visual[0]), Path(args.bake_visual[1])
        if not src.is_absolute():
            src = REPO_ROOT / src
        if not dst.is_absolute():
            dst = REPO_ROOT / dst
        print(json.dumps(bake_visual(src, dst), ensure_ascii=False, indent=2))
        return

    src = Path(args.src)
    if not src.is_absolute():
        src = REPO_ROOT / src
    ws_dir = REPO_ROOT / "assets" / "reconstruct" / args.workspace
    summary = prepare_workspace(src, ws_dir, target_faces=args.target_faces,
                                threshold=args.threshold, run_coacd=not args.skip_coacd)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
