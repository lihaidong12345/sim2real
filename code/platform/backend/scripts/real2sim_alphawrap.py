"""票98 刀A:visual.obj → CGAL Alpha Wrap(水密收缩包裹)→ CoACD 重分块。

管线:visual.obj --trimesh--> OFF --alpha_wrap_cli--> wrap.obj --real2sim_coacd--> part_XXX.obj。
alpha_wrap_cli 为 WSL 编译的 CGAL 5.6 Alpha Wrap CLI(headers-only,同目录
build_alpha_wrap.sh;缺二进制时报错提示构建)。对 legacy(scene_import_build 直 CoACD
裸重建面)的差别:wrap 前置生成水密偏移壳,重建洞上的凸包幕帘/悬空壳生成端消失
(票97⑦⑧/票99 面级修剪治理的病灶),洞区行为=确定性桥接/卷边,西深山带从
「剪不得」变「可用」(第一实验实证:纯悬空列 913→0,α=offset=0.2)。

用法:
  构建: python real2sim_alphawrap.py --scene kannonzaki --build \
             --out-dir .scratch/tmp/t99/coacd_a02 [--alpha 0.2 --offset 0.2 --threshold 0.01]
  替换: python real2sim_alphawrap.py --scene kannonzaki --apply --parts <构建目录> \
             [--keep part_900_plaza_ground.obj]
    apply 语义:collision/ 内旧 part_*.obj 全删换新(旧态由调用方快照,pre-a 纪律);
    airfiller_*.obj 一并退役(水密后无洞腔空气件生成端,manifest 自然归零);
    --keep 白名单件原样保留(承托补丁类);model.sdf 重写 collision 清单+刀A 注释块。
"""
import argparse
import json
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).parent))
from real2sim_coacd import decompose_to_objs  # noqa: E402

SCRIPT_DIR = Path(__file__).parent
WRAP_CLI = SCRIPT_DIR / "alpha_wrap_cli"
SDF_COMMENT = """      <!-- 碰撞:刀A 管线(票98)visual.obj→CGAL Alpha Wrap(水密偏移壳,
           alpha={alpha} offset={offset})→CoACD {threshold} 重分块,{n_parts} 件;
           重建洞区=确定性桥接/卷边(西深山带纯悬空列 913→0),票97⑦⑧/票99 的
           面级修剪史(40 件去重)与 airfiller 洞腔件随水密壳退役;修剪史原文见
           git 9c181b8 及此前 SDF 注释归档 -->"""


def build(out_dir: Path, scene: str, alpha: float, offset: float, threshold: float) -> dict:
    if not WRAP_CLI.is_file():
        raise SystemExit(
            f"缺 alpha_wrap_cli 二进制:{WRAP_CLI}\n"
            "先在 WSL 构建:bash code/platform/backend/scripts/build_alpha_wrap.sh")
    t0 = time.time()
    vis_path = Path("assets") / "scenes" / scene / "model" / "meshes" / "visual.obj"
    mesh = trimesh.load(vis_path, force="mesh", process=False)
    out_dir.mkdir(parents=True, exist_ok=True)
    off_path = out_dir / "visual_wrap_input.off"
    mesh.export(off_path)
    wrap_path = out_dir / "wrap.obj"
    print(f"[alphawrap] visual {len(mesh.vertices)}v/{len(mesh.faces)}f → "
          f"wrap alpha={alpha} offset={offset}", flush=True)
    subprocess.run([str(WRAP_CLI), str(off_path), str(wrap_path),
                    str(alpha), str(offset)], check=True)
    wm = trimesh.load(wrap_path, force="mesh", process=False)
    if not (wm.is_watertight and wm.is_volume):
        raise SystemExit(f"wrap 非水密(watertight={wm.is_watertight} volume={wm.is_volume}),拒绝进入 CoACD")
    print(f"[alphawrap] wrap 水密确认 {len(wm.vertices)}v/{len(wm.faces)}f,进入 CoACD", flush=True)
    report = decompose_to_objs(wm, out_dir, threshold=threshold)
    report.update({
        "pipeline": "alphawrap_coacd",
        "alpha": alpha,
        "offset": offset,
        "wrap_faces": len(wm.faces),
        "in_vertices": len(mesh.vertices),
        "in_faces": len(mesh.faces),
    })
    (out_dir / "alphawrap_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"[alphawrap] 完成:{report['parts']} 件,总耗时 {time.time()-t0:.0f}s", flush=True)
    return report


def apply(parts_dir: Path, scene: str, keep: list[str], alpha: float, offset: float, threshold: float) -> None:
    coll = Path("assets") / "scenes" / scene / "model" / "meshes" / "collision"
    sdf_path = coll.parents[1] / "model.sdf"
    if not coll.is_dir() or not sdf_path.is_file():
        raise SystemExit(f"场景碰撞目录/SDF 不存在:{coll}")
    new_parts = sorted(parts_dir.glob("part_*.obj"))
    if not new_parts:
        raise SystemExit(f"构建目录无 part_*.obj:{parts_dir}")
    rp = parts_dir / "alphawrap_report.json"
    if rp.is_file():
        report = json.loads(rp.read_text(encoding="utf-8"))
    else:  # 旧构建目录直出 coacd_report:参数取 CLI 默认
        report = json.loads((parts_dir / "coacd_report.json").read_text(encoding="utf-8"))
        report.update({"alpha": alpha, "offset": offset, "threshold": threshold})

    removed_parts = sorted(p.name for p in coll.glob("part_*.obj")
                           if p.name not in keep)
    removed_air = sorted(p.name for p in coll.glob("airfiller_*.obj"))
    for name in removed_parts + removed_air:
        (coll / name).unlink()
    for p in new_parts:
        if p.name in keep:  # 白名单件(承托豁免)不被新件覆盖——新旧件名同空间,先回拷再 apply
            continue
        shutil.copy2(p, coll / p.name)
    for tag in ("alphawrap_report.json", "coacd_report.json"):
        src = parts_dir / tag
        if src.is_file():
            shutil.copy2(src, coll / tag)

    # keep 件与新构建件名同空间:清单里新件让位,否则 SDF 同名 collision×2,gz 拒载世界
    chunks = [p.name for p in new_parts if p.name not in keep]
    keep_objs = [k for k in keep if (coll / k).is_file()]
    all_chunks = chunks + keep_objs
    dup = sorted({c for c in all_chunks if all_chunks.count(c) > 1})
    if dup:
        raise SystemExit(f"SDF collision 名单重复:{dup}(keep 与构建件冲突)")
    cols = "\n".join(
        f'      <collision name="coacd_{Path(c).stem}">\n'
        f"        <geometry><mesh><uri>meshes/collision/{c}</uri></mesh></geometry>\n"
        f"      </collision>"
        for c in all_chunks)
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{scene}">
    <static>true</static>
    <link name="scene">
      <visual name="visual">
        <geometry><mesh><uri>meshes/visual.obj</uri></mesh></geometry>
        <material>
          <ambient>0.6 0.6 0.6 1</ambient>
          <diffuse>0.7 0.7 0.7 1</diffuse>
        </material>
      </visual>
{SDF_COMMENT.format(alpha=report['alpha'], offset=report['offset'],
                    threshold=report['threshold'], n_parts=len(chunks))}
{cols}
    </link>
  </model>
</sdf>
"""
    sdf_path.write_text(sdf, encoding="utf-8")
    print(f"[alphawrap] apply 完成:换入 {len(chunks)} 件,保留白名单 {len(keep_objs)} 件"
          f"({', '.join(keep_objs) or '无'}),退役 airfiller {len(removed_air)} 件;"
          f"model.sdf 重写", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--build", action="store_true")
    ap.add_argument("--apply", action="store_true")
    ap.add_argument("--parts", help="apply:构建目录(含 part_*.obj + alphawrap_report.json)")
    ap.add_argument("--out-dir", help="build:输出目录")
    ap.add_argument("--alpha", type=float, default=0.2, help="Alpha Wrap 特征分辨率(对齐 0.25m 规划格)")
    ap.add_argument("--offset", type=float, default=0.2, help="偏移距离(机体半径+重建噪声裕度)")
    ap.add_argument("--threshold", type=float, default=0.01, help="CoACD 阈值(legacy 同款)")
    ap.add_argument("--keep", nargs="*", default=[], help="apply:白名单保留件(承托补丁类)")
    args = ap.parse_args()
    if args.build == args.apply:
        raise SystemExit("恰选一个:--build 或 --apply")
    if args.apply:
        apply(Path(args.parts), args.scene, args.keep, args.alpha, args.offset, args.threshold)
    else:
        build(Path(args.out_dir), args.scene, args.alpha, args.offset, args.threshold)


if __name__ == "__main__":
    main()
