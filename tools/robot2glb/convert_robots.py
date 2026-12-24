# 机器人真模型转换管线（票据 34）：DAE/STL + URDF/SDF → 单文件 glb（three.js GLTFLoader 直载）。
#
# 用法（Blender 4.5 portable，tools/bin/）：
#   blender.exe --background --python tools/robot2glb/convert_robots.py -- [--only x500|b2|go2]
#
# 产物：code/platform/frontend/public/assets/robots/glb/{x500,b2,go2}.glb（入 git，可再生）。
# 坐标系口径：URDF/SDF 机器人学惯例 +X 前 +Z 上；Blender 导出 glTF 时 Z-up→Y-up，
# 得 glb 内 +X 前 +Y 上（three.js 侧机体朝向按此对齐）。
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import bpy
from mathutils import Matrix, Vector

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ROBOTS = os.path.join(ROOT, "code", "platform", "frontend", "public", "assets", "robots")
OUT_DIR = os.path.join(ROBOTS, "glb")

# 每唯一网格面数上限：超出按比例 Decimate（NXP 壳体 DAE 22MB 量级）。按"唯一文件"减面并烘回
# 共享数据，linked 实例导出时自动去重——按实例减面会让每条腿各存一份，首跑实测 x500 19.5MB。
MAX_TRIS_PER_OBJ = 6_000
# 内嵌贴图最长边：CF.png 1.5MB 4K 原图等比降到 1024
MAX_TEX_EDGE = 1024
# 尺寸哨兵（米）：导入后最大水平尺寸若与期望差整数量级（cm/mm 单位坑），按因子归一
EXPECT_SPAN_M = {"x500": 0.60, "b2": 0.95, "go2": 0.70}


def rpy_matrix(xyz, rpy):
    """URDF rpy / SDF pose 同一口径：R = Rz(yaw)·Ry(pitch)·Rx(roll)（绕固定轴）。"""
    r, p, y = rpy
    m = Matrix.Rotation(y, 4, "Z") @ Matrix.Rotation(p, 4, "Y") @ Matrix.Rotation(r, 4, "X")
    m.translation = Vector(xyz)
    return m


def parse_pose(el):
    """SDF <pose>x y z r p y</pose> 与 URDF <origin xyz=".." rpy=".."/> 两种写法通吃。"""
    if el is None:
        return Matrix.Identity(4)
    if el.text and el.text.strip():
        v = [float(x) for x in el.text.split()]
        return rpy_matrix(v[0:3], v[3:6])
    xyz = [float(x) for x in (el.get("xyz") or "0 0 0").split()]
    rpy = [float(x) for x in (el.get("rpy") or "0 0 0").split()]
    return rpy_matrix(xyz, rpy)


def import_mesh_baked(path):
    """导入一个 DAE/STL，返回网格物体列表：变换烘进网格数据（matrix 归恒等），
    非网格节点一律清掉。不依赖 join/active 等上下文敏感的 ops（后台模式可靠）。"""
    ext = os.path.splitext(path)[1].lower()
    before = set(bpy.data.objects)
    if ext == ".dae":
        bpy.ops.wm.collada_import(filepath=path)
    elif ext == ".stl":
        bpy.ops.wm.stl_import(filepath=path)
    else:
        raise ValueError(f"不支持的网格格式: {path}")
    new = [o for o in bpy.data.objects if o not in before]
    meshes = []
    for o in new:
        if o.type != "MESH":
            bpy.data.objects.remove(o)
            continue
        o.data.transform(o.matrix_world)  # 世界变换烘进网格
        o.matrix_world = Matrix.Identity(4)
        meshes.append(o)
    if not meshes:
        raise RuntimeError(f"导入无网格: {path}")
    return meshes


def gather_sdf(model_name):
    """SDF：model → link(pose) → visual(pose, mesh uri)。x500=x500/model.sdf(含旋翼)∪x500_base(机身)。"""
    files = [os.path.join(ROBOTS, model_name, "model.sdf")]
    if model_name == "x500":
        files.append(os.path.join(ROBOTS, "x500_base", "model.sdf"))
    instances = []  # (mesh_path, Matrix)
    for f in files:
        tree = ET.parse(f)
        for link in tree.iter("link"):
            link_m = parse_pose(link.find("pose"))
            for vis in link.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is None:
                    continue
                uri = (mesh.findtext("uri") or "").strip()
                if not uri.startswith("model://"):
                    continue  # file://media/... 为 gazebo 内建材质，非网格
                path = os.path.join(ROBOTS, *uri[len("model://"):].split("/"))
                instances.append((path, link_m @ parse_pose(vis.find("pose"))))
    return instances


def gather_urdf(pkg_dir, pkg_name):
    """URDF：joint 树自根累计变换；link 的 visual mesh 摆到 link 世界位姿上。"""
    urdf = ET.parse(os.path.join(pkg_dir, "urdf", f"{pkg_name}.urdf")).getroot()
    visuals = {}  # link_name -> [(path, Matrix)]
    for link in urdf.findall("link"):
        items = []
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            fn = (mesh.get("filename") or "").strip()
            if not fn.startswith("package://"):
                continue
            rel = fn[len("package://"):].split("/", 1)[1]
            items.append((os.path.join(pkg_dir, rel), parse_pose(vis.find("origin"))))
        if items:
            visuals[link.get("name")] = items
    parent_of, joint_m = {}, {}
    for j in urdf.findall("joint"):
        parent_of[j.findtext("child")] = j.findtext("parent")
        joint_m[j.findtext("child")] = parse_pose(j.find("origin"))
    world = {}
    for name in visuals:
        chain, cur = [], name
        while cur in parent_of:
            chain.append(cur)
            cur = parent_of[cur]
        m = Matrix.Identity(4)
        for c in reversed(chain):
            m = m @ joint_m[c]
        world[name] = m
    instances = []
    for name, items in visuals.items():
        for path, vm in items:
            instances.append((path, world.get(name, Matrix.Identity(4)) @ vm))
    return instances


def gather_urdf_tree(pkg_dir, pkg_name):
    """票92 层级口径：URDF joint 树原样保留 → link 节点树数据。

    返回 (root_name, links)：links[name] = {parent, joint_m(相对父 link 的变换),
    joint(joint 名或 None), axis(revolute 轴或 None), visuals([(path, link 系 Matrix)])}。
    前端消费契约：revolute 关节节点名=joint 名（如 FR_thigh_joint），userData 携带
    urdf_axis（glTF extras）；绕该局部轴旋转节点即关节驱动。
    """
    urdf = ET.parse(os.path.join(pkg_dir, "urdf", f"{pkg_name}.urdf")).getroot()
    visuals = {}
    for link in urdf.findall("link"):
        items = []
        for vis in link.findall("visual"):
            mesh = vis.find("geometry/mesh")
            if mesh is None:
                continue
            fn = (mesh.get("filename") or "").strip()
            if not fn.startswith("package://"):
                continue
            rel = fn[len("package://"):].split("/", 1)[1]
            items.append((os.path.join(pkg_dir, rel), parse_pose(vis.find("origin"))))
        if items:
            visuals[link.get("name")] = items
    links = {}
    for j in urdf.findall("joint"):
        child = j.find("child").get("link")
        axis_el = j.find("axis")
        revolute = j.get("type") in ("revolute", "continuous")
        links[child] = {
            "parent": j.find("parent").get("link"),
            "joint_m": parse_pose(j.find("origin")),
            "joint": j.get("name") if revolute else None,
            "axis": tuple(float(v) for v in (axis_el.get("xyz") if axis_el is not None else "1 0 0").split()) if revolute else None,
            "visuals": [],
        }
    roots = [n for n in set(list(parent_links(links)) + list(visuals)) if n not in links]
    # 根 link（无父）：visuals 直接挂，joint_m=恒等
    for r in roots:
        links[r] = {"parent": None, "joint_m": Matrix.Identity(4), "joint": None, "axis": None, "visuals": visuals.get(r, [])}
    for name, lk in links.items():
        if not lk["visuals"]:
            lk["visuals"] = visuals.get(name, [])
    return roots[0] if roots else None, links


def parent_links(links):
    for lk in links.values():
        if lk["parent"]:
            yield lk["parent"]


def obj_tris(obj):
    return sum(len(p.vertices) - 2 for p in obj.data.polygons) if obj.type == "MESH" else 0


def decimate_lib(lib, name):
    """按唯一网格减面一次并烘回共享数据（临时单用户物体 + Decimate + temp_override 应用）。"""
    for path, srcs in lib.items():
        for src in srcs:
            n = obj_tris(src)
            if n <= MAX_TRIS_PER_OBJ:
                continue
            ratio = MAX_TRIS_PER_OBJ / n
            tmp = src.copy()
            tmp.data = src.data.copy()  # 单用户，避免污染未减面前其他引用
            bpy.context.scene.collection.objects.link(tmp)
            mod = tmp.modifiers.new("dec", "DECIMATE")
            mod.ratio = ratio
            bpy.context.view_layer.objects.active = tmp
            tmp.hide_set(False)  # 隐藏物体上 modifier_apply 不生效（实测）
            bpy.ops.object.modifier_apply(modifier=mod.name)
            assert obj_tris(tmp) <= MAX_TRIS_PER_OBJ + 8, f"减面未生效: {path} 仍有 {obj_tris(tmp)} 面"
            src.data = tmp.data
            after = obj_tris(src)
            bpy.data.objects.remove(tmp)
            print(f"[{name}] {os.path.basename(path)}: {n} 面 → {after} 面")


def _downscale_textures(name):
    """贴图降采样（内嵌前）：4K 原图是 glb 超重的首因，强制加载后按最长边缩。"""
    for img in bpy.data.images:
        if img.name in ("Render Result", "Viewer Node"):
            continue
        w, h = img.size
        if w == 0 and img.filepath:
            img.reload()
            w, h = img.size
        if w > MAX_TEX_EDGE:
            img.scale(MAX_TEX_EDGE, max(1, round(MAX_TEX_EDGE * h / w)))
            print(f"[{name}] 贴图 {img.name} {w}x{h} → {MAX_TEX_EDGE}")
    print(
        f"[{name}] 贴图清单:",
        [(i.name, i.size[0], os.path.basename(i.filepath or "")) for i in bpy.data.images if i.name not in ("Render Result", "Viewer Node")],
    )


def _export_glb(name, objects):
    os.makedirs(OUT_DIR, exist_ok=True)
    out = os.path.join(OUT_DIR, f"{name}.glb")
    bpy.ops.object.select_all(action="DESELECT")
    for o in objects:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    bpy.ops.export_scene.gltf(
        filepath=out,
        export_format="GLB",
        use_selection=True,
        export_apply=True,
        export_yup=True,
        export_extras=True,  # 票92：节点自定义属性（urdf_joint/urdf_axis）写入 extras
        export_draco_mesh_compression_enable=True,  # ≤2MB 档的关键一档：几何 5-10× 压缩
    )
    size_mb = os.path.getsize(out) / 1e6
    print(f"[{name}] 导出 {out}（{size_mb:.2f} MB）")


def build_glb(name, instances):
    bpy.ops.wm.read_homefile(use_empty=True)
    lib = {}  # path -> 库网格列表（变换已烘进数据，隐藏；linked copy 出实例）
    root = bpy.data.objects.new(f"{name}_root", None)
    bpy.context.scene.collection.objects.link(root)
    for path, m in instances:
        if path not in lib:
            srcs = import_mesh_baked(path)
            for s in srcs:
                s.parent = root
                s.hide_set(True)
                s.hide_render = True
            lib[path] = srcs
    decimate_lib(lib, name)
    made = []
    for path, m in instances:
        for src in lib[path]:
            inst = src.copy()  # linked mesh data（已减面，导出去重）
            bpy.context.scene.collection.objects.link(inst)
            inst.hide_set(False)
            inst.hide_render = False
            inst.parent = root
            inst.matrix_basis = m  # 票92 修复：直接设 basis（旧版经 matrix_world 赋值，
            # 依赖未更新的 depsgraph，导出读回恒等变换=四腿叠位实锤）
            made.append(inst)

    # 尺寸哨兵：整数量级单位坑（cm/mm 导入）自动归一到期望跨度
    bpy.context.view_layer.update()  # 刷新 depsgraph：父链矩阵评估后再读 matrix_world
    xs, ys = [], []
    for o in made:
        for c in o.bound_box:
            w = o.matrix_world @ Vector(c)
            xs.append(w.x)
            ys.append(w.y)
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    want = EXPECT_SPAN_M[name]
    factor = want / span if span > 0 else 1.0
    log10 = math.log10(factor) if factor > 0 else 0.0
    if abs(log10 - round(log10)) < 1e-6 and round(log10) != 0:
        root.scale = (factor,) * 3
        print(f"[{name}] 单位修正 ×{10 ** round(log10):g}（实测跨度 {span:.3f}m → {want}m 量级）")
    print(f"[{name}] 装配 {len(made)} 实例，跨度 {span * factor:.3f}m（期望 {want}m 量级）")

    # 减面已在 lib 上按唯一网格完成；这里只报总量（唯一网格口径）
    unique_tris = sum(obj_tris(s) for srcs in lib.values() for s in srcs)
    inst_tris = sum(obj_tris(o) for o in made)
    print(f"[{name}] 唯一网格 {unique_tris} 面 / 实例合计 {inst_tris} 面（linked 去重按前者）")

    _downscale_textures(name)
    _export_glb(name, [root] + made)


def build_glb_tree(name, root_name, links):
    """票92：保留 URDF joint 层级的 glb——每 link 一个空节点（revolute 关节节点名=joint 名，
    userData 带轴），visual mesh 挂对应 link 节点；前端 robotActor 按关节角驱动节点旋转。"""
    children: dict[str | None, list[str]] = {}
    for lname, lk in links.items():
        children.setdefault(lk["parent"], []).append(lname)
    order, stack = [], [root_name]
    while stack:
        n = stack.pop(0)
        if n in links and n not in order:
            order.append(n)
            stack = children.get(n, []) + stack

    bpy.ops.wm.read_homefile(use_empty=True)
    root = bpy.data.objects.new(f"{name}_root", None)
    bpy.context.scene.collection.objects.link(root)
    nodes = {}
    for lname in order:
        lk = links[lname]
        node = bpy.data.objects.new(lk["joint"] or f"link_{lname}", None)
        bpy.context.scene.collection.objects.link(node)
        node.parent = root if lk["parent"] is None else nodes[lk["parent"]]
        node.matrix_basis = lk["joint_m"]  # 相对父 link 的 joint origin（parent_inverse 恒等）
        if lk["joint"]:
            node["urdf_joint"] = lk["joint"]
            node["urdf_axis"] = [float(v) for v in (lk["axis"] or (1.0, 0.0, 0.0))]
        nodes[lname] = node

    lib = {}
    for lname in order:
        for path, _vm in links[lname]["visuals"]:
            if path not in lib:
                srcs = import_mesh_baked(path)
                for s in srcs:
                    s.parent = root
                    s.hide_set(True)
                    s.hide_render = True
                lib[path] = srcs
    decimate_lib(lib, name)
    made = []
    for lname in order:
        for path, vm in links[lname]["visuals"]:
            for src in lib[path]:
                inst = src.copy()
                bpy.context.scene.collection.objects.link(inst)
                inst.hide_set(False)
                inst.hide_render = False
                inst.parent = nodes[lname]
                inst.matrix_basis = vm  # link 系 visual origin；层级变换由节点树承载
                made.append(inst)

    bpy.context.view_layer.update()
    xs, ys = [], []
    for o in made:
        for c in o.bound_box:
            w = o.matrix_world @ Vector(c)
            xs.append(w.x)
            ys.append(w.y)
    span = max(max(xs) - min(xs), max(ys) - min(ys)) if xs else 0.0
    want = EXPECT_SPAN_M[name]
    factor = want / span if span > 0 else 1.0
    log10 = math.log10(factor) if factor > 0 else 0.0
    if abs(log10 - round(log10)) < 1e-6 and round(log10) != 0:
        root.scale = (factor,) * 3
        print(f"[{name}] 单位修正 ×{10 ** round(log10):g}（实测跨度 {span:.3f}m → {want}m 量级）")
    joints = [lk["joint"] for lk in links.values() if lk["joint"]]
    print(f"[{name}] 层级装配 {len(nodes)} 节点（{len(joints)} 可驱动关节）/ {len(made)} 实例，跨度 {span * factor:.3f}m")

    _downscale_textures(name)
    _export_glb(name, [root] + [nodes[n] for n in order] + made)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=["x500", "b2", "go2"])
    ap.add_argument("--mode", choices=["tree", "flat"], default="tree",
                    help="票92：tree=保留 URDF joint 层级（b2/go2 正解，前端逐关节驱动）；flat=旧烘平版（x500 SDF 无关节树恒走此路）")
    args = ap.parse_args(argv)

    def urdf_tree(name, pkg):
        r, links = gather_urdf_tree(os.path.join(ROBOTS, pkg), pkg)
        assert r and len([n for n in links.values() if n["parent"] is None]) == 1, f"{name}: joint 树根不唯一"
        build_glb_tree(name, r, links)

    jobs = {
        "x500": lambda: build_glb("x500", gather_sdf("x500")),
        "b2": lambda: urdf_tree("b2", "b2_description") if args.mode == "tree" else build_glb("b2", gather_urdf(os.path.join(ROBOTS, "b2_description"), "b2_description")),
        "go2": lambda: urdf_tree("go2", "go2_description") if args.mode == "tree" else build_glb("go2", gather_urdf(os.path.join(ROBOTS, "go2_description"), "go2_description")),
    }
    for name, job in jobs.items():
        if args.only and name != args.only:
            continue
        job()


main()
