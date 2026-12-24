# 票90 刀1b:合成缺陷渲染(Blender 4.5 headless bpy)。
#
# 输入 = 场景 glb(kannonzaki visual_4k.glb)+ 航线文本(# PHOTO 拍摄点)+ 场景 meta.json;
# 输出 = 每拍摄点一张 RGB 合成图 + 一张实例 mask(像素级真值)+ manifest.json。
# 缺陷布设 = 场景常驻注册:--register 时由拍摄点视线 raycast 吸附表面派生实例
# (pos/normal/size,固定角偏移=可复现),写回 meta.json `defects` 键(scene_registry
# 扫描经 setdefault 透传进 /api/scene-assets,编辑器/报告引用同一实例);非 register
# 模式一律读 meta 已注册实例渲染——实例几何与纹理种子均由 meta 钉死。
#
# 轴约定(实勘结论,.scratch/tmp/t90b/axis-probe.py):场景 glb=obj 系 z=高度(CONTEXT
# 坐标换轴节),glTF 导入器把 (E,N,U) 数据转成 blender (E,-U,N),根节点整体 RotX(-90°)
# 后 blender 世界系 = 平台 ENU 米(x=E,y=N,z=U),包围盒与 meta.bbox_local_m 逐位吻合。
# 拍摄点 ENU 坐标 therefore 直读;aim 的 YAW/PITCH 罗盘角(北 0 顺时针)→ dir_enu=
# (sinψ·cosθ, cosψ·cosθ, sinθ),与前端 RouteEditorView 锥标同式。
#
# 渲染选型(前置实验 wb-alpha-probe2/3/4):EEVEE headless 全黑不可用;Workbench
# TEXTURE 模式贴图不上屏、OBJECT 模式 FLAT 也有渲染差 → RGB=Cycles(OPTIX GPU,
# 太阳光+天空),mask=Cycles 1 样本 + 材质覆写(其余全黑 diffuse、缺陷=emission 平色,
# alpha 形状与遮挡天然精确)。
#
# 跑法(Windows):
#   tools/bin/blender-4.5.13-windows-x64/blender.exe -b -P tools/defect_render/defect_render.py -- \
#     --glb assets/scenes/kannonzaki/visual_4k.glb \
#     --route tools/defect_render/demo_route_kannonzaki.waypoints \
#     --meta assets/scenes/kannonzaki/meta.json \
#     --out .scratch/tmp/t90b/ [--register] [--res 1280x960] [--samples 48]
import argparse
import json
import math
import re
import sys
import hashlib
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Vector

# 票95 刀1:纹理核心抽到 texture_core.py(纯 numpy 单源,平台贴花端点同口径复用);
# 脚本直跑兼容=同目录注入 sys.path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from texture_core import TEX_RES, _blur, _draw_disk, gen_texture, instance_seed  # noqa: E402,F401


DEFECT_TYPES = ("crack", "spall", "seepage")  # 票90 拍板:三类缺陷
TYPE_BASE_SIZE = {"crack": (3.2, 1.0), "spall": (1.6, 1.6), "seepage": (1.8, 2.4)}
# 实例派生的固定视线角偏移(rad):第 k 个实例打在拍摄点视线的 (右+, 上+) 偏移处——
# 大横向角优先=命中 5-8m 近墙(贴花在画面里足够大),小角兜底;命中距 2-80m 之外或
# 命中面法线朝下(悬挑/植被底,z<-0.35)视为脱靶换下一偏移
PICK_OFFSETS = [(0.45, -0.10), (-0.50, -0.15), (0.32, -0.22), (-0.38, -0.28),
                (0.16, -0.06), (-0.20, -0.10), (0.05, -0.18), (0.22, -0.02)]


def bsdf_of(nt):
    return next(n for n in nt.nodes if n.type == "BSDF_PRINCIPLED")


def out_of(nt):
    return next(n for n in nt.nodes if n.type == "OUTPUT_MATERIAL")


# —— 航线解析(与后端 waypoints.py/前端 RouteEditorView 同格式,括号容错=剥记号首尾) ——
def parse_route(text: str):
    route = {"takeoff_alt": 20.0, "wps": [], "photos": []}
    for raw in text.splitlines():
        s = raw.strip()
        if not s:
            continue
        if s.startswith("#"):
            head = s.lstrip("#").split()
            if not head:
                continue
            if head[0] == "SCENE" and len(head) >= 2:
                route["scene"] = head[1]
            elif head[0] == "PHOTO":
                toks = [t for t in (t.strip("()") for t in head[1:]) if t]
                ph = {"id": toks[0], "place": None, "aim": None, "trig": "arrive", "period": None}
                i = 1
                while i < len(toks):
                    k = toks[i].upper()
                    if k == "T" and i + 1 < len(toks):
                        ph["place"] = ("interp", float(toks[i + 1]))
                        i += 2
                    elif k == "FREE" and i + 3 < len(toks):
                        ph["place"] = ("free", float(toks[i + 1]), float(toks[i + 2]), float(toks[i + 3]))
                        i += 4
                    elif k == "TGT" and i + 3 < len(toks):
                        ph["aim"] = ("tgt", float(toks[i + 1]), float(toks[i + 2]), float(toks[i + 3]))
                        i += 4
                    elif k == "YAW" and i + 1 < len(toks):
                        yaw = float(toks[i + 1])
                        pitch = 0.0
                        if i + 3 < len(toks) and toks[i + 2].upper() == "PITCH":
                            pitch = float(toks[i + 3])
                            i += 4
                        else:
                            i += 2
                        ph["aim"] = ("yaw", yaw, pitch)
                    elif k == "PITCH" and i + 1 < len(toks):
                        prev = ph["aim"]
                        ph["aim"] = ("yaw", prev[1] if prev and prev[0] == "yaw" else 0.0, float(toks[i + 1]))
                        i += 2
                    elif k == "TRIG" and i + 1 < len(toks):
                        ph["trig"] = toks[i + 1].lower()
                        i += 2
                    elif k == "P" and i + 1 < len(toks):
                        ph["period"] = float(toks[i + 1])
                        i += 2
                    else:
                        i += 1
                route["photos"].append(ph)
            continue
        t = s.split("#")[0].split()
        if not t:
            continue
        if t[0] == "TAKEOFF_ALT":
            route["takeoff_alt"] = float(t[1])
        elif t[0] == "WP" and len(t) >= 5:
            route["wps"].append((float(t[1]), float(t[2]), float(t[3])))
    return route


def poly_at(route, t: float):
    """弧长参数 t∈[0,1] → 折线插值点(与前端 routePolyline 同点集:起飞点 (0,0,TA)+航点)。"""
    pts = [(0.0, 0.0, route["takeoff_alt"])] + route["wps"]
    seg = [0.0]
    for i in range(1, len(pts)):
        seg.append(seg[-1] + math.dist(pts[i - 1], pts[i]))
    total = seg[-1] or 1.0
    d = min(1.0, max(0.0, t)) * total
    i = 1
    while i < len(seg) - 1 and seg[i] < d:
        i += 1
    f = 0.0 if seg[i] == seg[i - 1] else (d - seg[i - 1]) / (seg[i] - seg[i - 1])
    return tuple(pts[i - 1][k] + (pts[i][k] - pts[i - 1][k]) * f for k in range(3))


def photo_pose(route, ph):
    """拍摄点 → (pos_enu, dir_enu 单位向量)。aim: TGT=指向目标点;YAW/PITCH=罗盘角(北0顺时针)。"""
    if ph["place"][0] == "interp":
        pos = poly_at(route, ph["place"][1])
    else:
        pos = ph["place"][1:4]
    aim = ph["aim"] or ("yaw", 0.0, 0.0)
    if aim[0] == "tgt":
        tgt = aim[1:4]
        d = Vector(tgt) - Vector(pos)
        if d.length < 1e-6:
            d = Vector((0, 1, 0))
        dirv = d.normalized()
    else:
        yaw, pitch = math.radians(aim[1]), math.radians(aim[2])
        dirv = Vector((math.sin(yaw) * math.cos(pitch), math.cos(yaw) * math.cos(pitch), math.sin(pitch)))
    return Vector(pos), dirv


# —— 程序化缺陷纹理(种子确定=可复现;纯 numpy,无 PIL/scipy 依赖) ——




def make_image(name: str, rgba: np.ndarray) -> bpy.types.Image:
    img = bpy.data.images.new(name, rgba.shape[1], rgba.shape[0], alpha=True)
    img.pixels = np.flipud(rgba).reshape(-1).tolist()  # bpy 像素自底向上
    return img


# —— 场景/贴花/相机 ——
def import_scene_glb(glb_path: str):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=glb_path)
    roots = [o for o in set(bpy.data.objects) - before if o.parent is None]
    R = Matrix.Rotation(-math.pi / 2, 4, "X")
    for r in roots:
        r.matrix_world = R @ r.matrix_world
    bpy.context.view_layer.update()
    return roots


def decal_basis(normal: Vector):
    """贴花平面基:x/y 切向(z=法线)。竖直墙面切向取水平,近水平面回退世界 x。"""
    n = normal.normalized()
    up = Vector((0.0, 0.0, 1.0))
    if abs(n.dot(up)) > 0.95:
        up = Vector((1.0, 0.0, 0.0))
    x = up.cross(n).normalized()
    y = n.cross(x).normalized()
    return x, y, n


def build_decal(inst: dict) -> bpy.types.Object:
    kind = inst["type"]
    pos = Vector(inst["pos"])
    n = Vector(inst["normal"]).normalized()
    w, h = inst["size"]
    x, y, _ = decal_basis(n)
    off = 0.03 + 0.02 * ((instance_seed("", inst["id"]) % 7) / 7)  # 3-5cm 防 z-fight
    center = pos + n * off
    mat = bpy.data.materials.new(f"decal_{inst['id']}")
    mat.use_nodes = True
    mat.blend_method = "BLEND"
    nt = mat.node_tree
    bsdf = bsdf_of(nt)
    rgba = gen_texture(kind, inst["seed"])
    img = make_image(f"decal_tex_{inst['id']}", rgba)
    texn = nt.nodes.new("ShaderNodeTexImage")
    texn.image = img
    texn.interpolation = "Linear"
    nt.links.new(texn.outputs["Color"], bsdf.inputs["Base Color"])
    nt.links.new(texn.outputs["Alpha"], bsdf.inputs["Alpha"])
    bsdf.inputs["Roughness"].default_value = 0.55 if kind == "seepage" else 0.9
    bsdf.inputs["Specular IOR Level"].default_value = 0.3 if kind == "seepage" else 0.2

    mesh = bpy.data.meshes.new(f"decal_{inst['id']}")
    hw, hh = w / 2, h / 2
    mesh.from_pydata(
        [(-hw, -hh, 0), (hw, -hh, 0), (hw, hh, 0), (-hw, hh, 0)], [], [(0, 1, 2, 3)]
    )
    uv = mesh.uv_layers.new(name="UVMap")
    for v, uvxy in zip(uv.data, [(0, 0), (1, 0), (1, 1), (0, 1)]):
        v.uv = uvxy
    mesh.update()
    ob = bpy.data.objects.new(f"decal_{inst['id']}", mesh)
    ob.matrix_world = Matrix((
        (x.x, y.x, n.x, center.x),
        (x.y, y.y, n.y, center.y),
        (x.z, y.z, n.z, center.z),
        (0.0, 0.0, 0.0, 1.0),
    ))
    ob.data.materials.append(mat)  # 贴花材质挂 mesh(漏挂=默认灰面,首靶实锤)
    bpy.context.collection.objects.link(ob)
    a = rgba[..., 3]
    print(f"[defect] decal {inst['id']} {kind} alpha[max={a.max():.2f} frac={float((a > 0.5).mean()):.3f}]", flush=True)
    return ob


def register_instances(route, meta, scene_name: str, depsgraph):
    """从各拍摄点视线 raycast 吸附表面派生缺陷实例(类型轮转,固定偏移=可复现)。"""
    instances = []
    k = 0
    for ph in route["photos"]:
        pos, dirv = photo_pose(route, ph)
        up = Vector((0.0, 0.0, 1.0))
        if abs(dirv.dot(up)) > 0.98:
            up = Vector((1.0, 0.0, 0.0))
        right = dirv.cross(up).normalized()
        upv = right.cross(dirv).normalized()
        placed = 0
        for ax, ay in PICK_OFFSETS:
            if placed >= 1:  # 每拍摄点 1 实例(首靶口径;多样例随后续票扩)
                break
            d = (dirv + right * ax + upv * ay).normalized()
            hit, loc, nrm, _idx, _obj, _mw = bpy.context.scene.ray_cast(depsgraph, pos + d * 0.5, d)
            if not hit:
                continue
            dist = (loc - pos).length
            if dist < 2.0 or dist > 80.0:
                continue
            n = Vector(nrm)
            if n.dot(d) > 0:
                n = -n  # 法线朝向相机侧
            if n.z < -0.35:
                continue  # 命中面朝下=悬挑/植被底,贴花不可控
            kind = DEFECT_TYPES[k % 3]
            max_nz = {"crack": 0.75, "seepage": 0.9, "spall": 0.95}[kind]
            if n.z > max_nz:
                continue  # 偏好立面(平地贴花观感差);spall 宽容(地面剥落常见)
            w, h = TYPE_BASE_SIZE[kind]
            s = min(1.8, max(0.6, dist / 10.0))
            iid = f"D{k + 1}"
            instances.append({
                "id": iid,
                "type": kind,
                "pos": [round(v, 2) for v in loc],
                "normal": [round(v, 3) for v in n.normalized()],
                "size": [round(w * s, 2), round(h * s, 2)],
                "from_photo": ph["id"],
                "seed": instance_seed(scene_name, iid),
            })
            k += 1
            placed += 1
        if placed < 1:
            raise RuntimeError(f"拍摄点 {ph['id']} 五个偏移全部脱靶,无法派生缺陷实例——调整机位/朝向")
    meta["defects"] = {
        "version": 1,
        "note": "票90 刀1b 合成缺陷实例(常驻注册;pos/normal=表面吸附 ENU,size=[w,h] m,seed=纹理种子;render=tools/defect_render/defect_render.py)",
        "types": list(DEFECT_TYPES),
        "instances": instances,
    }
    return instances


MASK_PALETTE = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0),
                (1.0, 1.0, 0.0), (1.0, 0.0, 1.0), (0.0, 1.0, 1.0)]


# —— 票 170A:狗视角近地缺陷(0~1.5m 带;additive,无人机侧口径零触碰) ——

DOG_DIST_RANGE = (1.0, 10.0)   # 狗视角命中距(机载 2-80 的狗尺度对应)
DOG_WALL_Z_MIN = 0.7           # 墙基带下限=hfield 壳顶(壳遮挡 0-0.7m 视线,贴花
                               # 会被壳切片成条纹伪影——E2E 实勘;射线命中即通视)
DOG_WALL_Z_MAX = 1.5           # 墙基带上限(票面 0~1.5m 带的可视子带)
DOG_GROUND_NZ = 0.95           # 地面判定(路面裂缝贴地;hautefort 街面 z≈0.35-0.4)


def register_dog_instances(route, meta, scene_name: str, depsgraph):
    """狗视角近地缺陷实例派生(票 170A 刀 2):路面裂缝(贴地,kind 钉 crack)+
    墙基剥落/渗水(立面 0~1.5m 带)。id 前缀 G 独立编号,写 meta['defects_dog']
    独立键(无人机侧 defects 键零触碰,编辑器/报告仍走原键)。约束:命中距
    DOG_DIST_RANGE(狗视角尺度);每拍摄点 1 实例(首靶口径);固定偏移表=可复现。"""
    instances = []
    k = 0
    for ph in route["photos"]:
        pos, dirv = photo_pose(route, ph)
        up = Vector((0.0, 0.0, 1.0))
        if abs(dirv.dot(up)) > 0.98:
            up = Vector((1.0, 0.0, 0.0))
        right = dirv.cross(up).normalized()
        upv = right.cross(dirv).normalized()
        placed = 0
        for ax, ay in PICK_OFFSETS:
            if placed >= 1:
                break
            d = (dirv + right * ax + upv * ay).normalized()
            hit, loc, nrm, _idx, _obj, _mw = bpy.context.scene.ray_cast(depsgraph, pos + d * 0.5, d)
            if not hit:
                continue
            dist = (loc - pos).length
            if not (DOG_DIST_RANGE[0] <= dist <= DOG_DIST_RANGE[1]):
                continue
            n = Vector(nrm)
            if n.dot(d) > 0:
                n = -n
            if n.z < -0.35:
                continue
            if n.z > DOG_GROUND_NZ:
                kind, w, h = "crack", *TYPE_BASE_SIZE["crack"]     # 路面裂缝(贴地)
            elif DOG_WALL_Z_MIN <= loc.z <= DOG_WALL_Z_MAX and n.z <= 0.75:
                kind = ("spall", "seepage")[k % 2]                 # 墙基剥落/渗水
                w, h = TYPE_BASE_SIZE[kind]
            else:
                continue  # 高处立面/悬挑斜面=狗视角不可及,换下一偏移
            s = min(1.8, max(0.6, dist / 10.0))
            iid = f"G{k + 1}"
            instances.append({
                "id": iid, "type": kind,
                "pos": [round(v, 2) for v in loc],
                "normal": [round(v, 3) for v in n.normalized()],
                "size": [round(w * s, 2), round(h * s, 2)],
                "from_photo": ph["id"], "band": "ground" if n.z > DOG_GROUND_NZ else "wall_base",
                "seed": instance_seed(scene_name, iid),
            })
            k += 1
            placed += 1
        if placed < 1:
            # 狗视角容错:近地带无命中的拍摄点跳过(hfield 壳区/开阔地常态),
            # 不像机载 register 硬失败——航线含若干无候选位是预期,如实计数
            print(f"[defect][dog] 拍摄点 {ph['id']} 近地带全脱靶,跳过", flush=True)
    if not instances:
        raise RuntimeError("[dog] 全部拍摄点近地带脱靶——航线/aim 需重调(0 实例不落盘)")
    meta["defects_dog"] = {
        "version": 1,
        "note": ("票 170A 狗视角近地缺陷实例(0~1.5m 带;id 前缀 G 独立编号;"
                 "band=ground 路面裂缝贴地/wall_base 墙基剥落渗水;"
                 "render=tools/defect_render/defect_render.py --dog)"),
        "types": list(DEFECT_TYPES),
        "instances": instances,
    }
    return instances


def _load_img_rgb(path):
    """→ (h,w,3) float32(0-1),行 0=图顶(bpy 像素自底向上;blender 内无 cv2/PIL)。"""
    img = bpy.data.images.load(str(path))
    w, h = img.size
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    bpy.data.images.remove(img)
    return buf.reshape(h, w, 4)[::-1, :, :3]


def _ring_contrast(lum: np.ndarray, solid: np.ndarray) -> float | None:
    """缺陷像素与外环邻域的亮度差(1/4 分辨率量,numpy 膨胀近似;审计弱对比样本用)。"""
    s4 = solid[::4, ::4]
    l4 = lum[::4, ::4]

    def dil(m, k):
        r = m.copy()
        for _ in range(k):
            r = r | np.roll(r, 1, 0) | np.roll(r, -1, 0) | np.roll(r, 1, 1) | np.roll(r, -1, 1)
        return r

    ring = dil(s4, 12) & ~dil(s4, 4)
    if s4.sum() < 2 or not ring.any():
        return None
    return float(l4[s4].mean() - l4[ring].mean())


def setup_render(scene, args, mask_pass: bool):
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 1 if mask_pass else args.samples
    scene.cycles.use_denoising = not mask_pass
    scene.render.resolution_x, scene.render.resolution_y = args.res
    scene.render.film_transparent = False
    scene.view_settings.view_transform = "Standard"
    scene.display.shading.background_type = "WORLD"


def setup_gpu():
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for dev_type in ("OPTIX", "CUDA"):
        try:
            prefs.compute_device_type = dev_type
            prefs.get_devices()
            gpus = [d for d in prefs.devices if d.type == dev_type]
            if gpus:
                for d in prefs.devices:
                    d.use = d.type == dev_type
                bpy.context.scene.cycles.device = "GPU"
                print(f"[defect] cycles GPU={dev_type}: {[d.name for d in gpus]}", flush=True)
                return
        except Exception as exc:
            print(f"[defect] GPU {dev_type} 不可用({exc}),回退下一档", flush=True)
    print("[defect] cycles 走 CPU", flush=True)


def render_rgb_pass(scene, route, instances, out: Path, args):
    """RGB:太阳光+灰天空;缺陷=alpha 贴花;逐拍摄点出图。"""
    world = bpy.data.worlds.new("sky")
    world.use_nodes = True
    bg = next(n for n in world.node_tree.nodes if n.type == "BACKGROUND")
    bg.inputs["Color"].default_value = (0.45, 0.5, 0.55, 1.0)
    bg.inputs["Strength"].default_value = 2.2  # 隧道内等背光面也要可辨(训练数据不留死黑)
    scene.world = world
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.energy = 2.5
    sun.data.angle = math.radians(15)
    sun.rotation_euler = (math.radians(50), 0, math.radians(30))
    bpy.context.collection.objects.link(sun)

    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    cam.data.lens = 24  # 36mm 全幅 → hfov≈73.7°
    cam.data.sensor_width = 36
    bpy.context.collection.objects.link(cam)
    scene.camera = cam
    # 机载探照灯(area 1.5m@150W 顺视角):封闭管道(隧道)内世界光进不去=物理性死黑,
    # 巡检机带灯照明语义真实,户外只作轻补光
    fill = bpy.data.objects.new("fill", bpy.data.lights.new("fill", "AREA"))
    fill.data.energy = 150.0
    fill.data.size = 1.5
    bpy.context.collection.objects.link(fill)

    manifest_photos = []
    for ph in route["photos"]:
        pos, dirv = photo_pose(route, ph)
        cam.location = pos
        cam.rotation_euler = dirv.to_track_quat("-Z", "Y").to_euler()
        fill.location = pos + dirv * 0.4
        fill.rotation_euler = dirv.to_track_quat("-Z", "Y").to_euler()
        bpy.context.view_layer.update()
        scene.render.filepath = str(out / f"{ph['id']}.rgb.png")
        bpy.ops.render.render(write_still=True)
        manifest_photos.append({
            "id": ph["id"], "pos_enu": [round(v, 2) for v in pos],
            "dir_enu": [round(v, 3) for v in dirv], "trig": ph["trig"],
            "rgb": f"{ph['id']}.rgb.png",
        })
        print(f"[defect] RGB {ph['id']} 完成", flush=True)
    return cam, manifest_photos


def render_mask_pass(scene, route, instances, out: Path, args, cam, manifest_photos):
    """mask:其余全黑 diffuse+缺陷 emission 平色(1 样本);遮挡/alpha 形状天然精确。"""
    scene.world = bpy.data.worlds.new("maskblack")
    scene.world.color = (0, 0, 0)
    for s in [o for o in bpy.data.objects if o.type == "LIGHT"]:
        s.hide_render = True
    black = bpy.data.materials.new("mask_black")
    black.use_nodes = True
    bsdf_of(black.node_tree).inputs["Base Color"].default_value = (0, 0, 0, 1)
    for o in bpy.data.objects:
        if o.type == "MESH" and not o.name.startswith("decal_"):
            o.data.materials.clear()
            o.data.materials.append(black)
    for i, inst in enumerate(instances):
        ob = bpy.data.objects[f"decal_{inst['id']}"]
        m = bpy.data.materials.new(f"mask_{inst['id']}")
        m.use_nodes = True
        m.blend_method = "BLEND"
        nt = m.node_tree
        nt.nodes.remove(bsdf_of(nt))
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (*MASK_PALETTE[i % len(MASK_PALETTE)], 1.0)
        em.inputs["Strength"].default_value = 1.0
        mix = nt.nodes.new("ShaderNodeMixShader")
        tr = nt.nodes.new("ShaderNodeBsdfTransparent")
        img = make_image(f"mask_tex_{inst['id']}", gen_texture(inst["type"], inst["seed"]))
        texn = nt.nodes.new("ShaderNodeTexImage")
        texn.image = img
        nt.links.new(texn.outputs["Alpha"], mix.inputs["Fac"])
        nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
        nt.links.new(em.outputs["Emission"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], out_of(nt).inputs["Surface"])
        ob.data.materials.clear()
        ob.data.materials.append(m)

    by_photo = {p["id"]: [] for p in manifest_photos}
    for inst in instances:
        if inst.get("from_photo") in by_photo:
            by_photo[inst["from_photo"]].append(inst["id"])
    for ph in manifest_photos:
        pos, dirv = photo_pose(route, next(p for p in route["photos"] if p["id"] == ph["id"]))
        cam.location = pos
        cam.rotation_euler = dirv.to_track_quat("-Z", "Y").to_euler()
        bpy.context.view_layer.update()
        scene.render.filepath = str(out / f"{ph['id']}.mask.png")
        bpy.ops.render.render(write_still=True)
        ph["mask"] = f"{ph['id']}.mask.png"
        ph["instances"] = by_photo[ph["id"]]
        print(f"[defect] MASK {ph['id']} 完成", flush=True)


def derive_instance(pos, dirv, kind, iid, scene_name, depsgraph, offset_start: int = 0,
                    ground_ok: bool = False):
    """从一位姿沿固定偏移表 raycast 派生单实例;全脱靶返回 None(约束同 register_instances)。
    offset_start=偏移表起点轮转(票91 刀6:同位姿多实例时错开起点,防两实例叠在同一命中点)。
    ground_ok=票 170A 狗数据集:crack 允许贴地(n.z>0.95,路面裂缝);缺省 False=机载口径零变化。"""
    up = Vector((0.0, 0.0, 1.0))
    if abs(dirv.dot(up)) > 0.98:
        up = Vector((1.0, 0.0, 0.0))
    right = dirv.cross(up).normalized()
    upv = right.cross(dirv).normalized()
    offs = PICK_OFFSETS[offset_start % len(PICK_OFFSETS):] + PICK_OFFSETS[:offset_start % len(PICK_OFFSETS)]
    for ax, ay in offs:
        d = (dirv + right * ax + upv * ay).normalized()
        hit, loc, nrm, _i, _o, _m = bpy.context.scene.ray_cast(depsgraph, pos + d * 0.5, d)
        if not hit:
            continue
        dist = (loc - pos).length
        if dist < 2.0 or dist > 80.0:
            continue
        n = Vector(nrm)
        if n.dot(d) > 0:
            n = -n
        if n.z < -0.35:
            continue
        if n.z > {"crack": 0.75, "seepage": 0.9, "spall": 0.95}[kind]:
            if not (ground_ok and kind == "crack" and n.z > DOG_GROUND_NZ):
                continue
        elif ground_ok and dist < 2.5:
            continue  # 票 170A 狗数据集:立面实例只取 ≥2.5m 面(<2.5m lump 岩面=贴花悬空,E2E 实勘)
        w, h = TYPE_BASE_SIZE[kind]
        s = min(1.8, max(0.6, dist / 10.0))
        if ground_ok:
            s = min(s, 1.0)  # 狗尺度贴花收紧(1.8m 板在狗视角过大/易悬空)
        return {"id": iid, "type": kind,
                "pos": [round(v, 2) for v in loc],
                "normal": [round(v, 3) for v in n.normalized()],
                "size": [round(w * s, 2), round(h * s, 2)], "seed": instance_seed(scene_name, iid)}
    return None


def render_dataset(scene, route, meta, scene_name, depsgraph, args, out):
    """刀2 数据集模式:N 轮 × 每拍摄点 1 图,位姿/光照/实例确定性抖动(seed 钉死=可复现)。
    票91 刀6 剥落假阳性治理:①多实例——主实例类型 (j+k)%3 轮转,50% 图追加一个异类副实例
    (偏移表错开起点,mask 按 MASK_PALETTE 逐实例配色=标签可分);②亮度感知——光照抖动域
    拉宽(elev 15-75°/world 1.2-3.2/fill 60-260)让同类缺陷横跨明暗背景,渲后逐图量
    缺陷区-邻域亮度对比写进 manifest(弱对比样本可审计,不剔除=不引入选择偏差)。
    mask→YOLO seg 多边形由后端侧 make_yolo_dataset.py 转换(blender 内无 cv2)。
    数据集实例=样本级临时标注,不写场景 meta(场景常驻注册=--register 口径,编辑器/报告用)。"""
    rng = np.random.default_rng(9090)
    ddir = out / "dataset"
    ddir.mkdir(parents=True, exist_ok=True)
    world = bpy.data.worlds.new("sky")
    world.use_nodes = True
    bg = next(n for n in world.node_tree.nodes if n.type == "BACKGROUND")
    scene.world = world
    sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
    sun.data.angle = math.radians(15)
    bpy.context.collection.objects.link(sun)
    fill = bpy.data.objects.new("fill", bpy.data.lights.new("fill", "AREA"))
    fill.data.size = 1.5
    bpy.context.collection.objects.link(fill)
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    cam.data.lens = 24
    cam.data.sensor_width = 36
    bpy.context.collection.objects.link(cam)
    scene.camera = cam

    plan = []
    for j in range(args.dataset):
        for k, ph in enumerate(route["photos"]):
            base_pos, base_dir = photo_pose(route, ph)
            tgt = base_pos + base_dir * 12.0
            pos = base_pos + Vector(rng.uniform(-0.35, 0.35, 3).tolist())
            tgt = tgt + Vector([rng.uniform(-1.2, 1.2), rng.uniform(-1.2, 1.2), rng.uniform(-0.4, 0.4)])
            kind = DEFECT_TYPES[(j + k) % 3]
            iid = f"D{j:03d}_{ph['id']}"
            gok = getattr(args, "dog", False)  # 票 170A:狗数据集 crack 允许贴地
            inst = derive_instance(pos, (tgt - pos).normalized(), kind, iid, scene_name,
                                   depsgraph, ground_ok=gok)
            if inst is None:
                print(f"[defect] dataset {iid} 全偏移脱靶,跳过", flush=True)
                continue
            insts, obs = [inst], [build_decal(inst)]
            if rng.random() < 0.5:  # 刀6:50% 图带异类副实例(多实例同框=学上下文判别)
                kind2 = DEFECT_TYPES[(DEFECT_TYPES.index(kind) + int(rng.uniform(1, 3))) % 3]
                iid2 = f"{iid}b"
                inst2 = derive_instance(pos, (tgt - pos).normalized(), kind2, iid2, scene_name,
                                        depsgraph, offset_start=2 + j % 3, ground_ok=gok)
                if inst2 is not None:
                    insts.append(inst2)
                    obs.append(build_decal(inst2))
                else:
                    print(f"[defect] dataset {iid2} 副实例脱靶,单实例图", flush=True)
            plan.append({"j": j, "ph_id": ph["id"], "pos": pos, "dir": (tgt - pos).normalized(),
                         "insts": insts, "obs": obs,
                         "elev": rng.uniform(15, 75), "az": rng.uniform(0, 360),
                         "world": rng.uniform(1.2, 3.2), "fill": rng.uniform(60, 260)})
    print(f"[defect] dataset 计划 {len(plan)} 图", flush=True)

    setup_render(scene, args, mask_pass=False)
    for item in plan:
        for other in plan:
            for ob in other["obs"]:
                ob.hide_render = other is not item
        bg.inputs["Strength"].default_value = item["world"]
        sun.data.energy = 2.5
        sun.rotation_euler = (math.radians(90 - item["elev"]), 0, math.radians(item["az"]))
        fill.data.energy = item["fill"]
        cam.location = item["pos"]
        cam.rotation_euler = item["dir"].to_track_quat("-Z", "Y").to_euler()
        fill.location = item["pos"] + item["dir"] * 0.4
        fill.rotation_euler = item["dir"].to_track_quat("-Z", "Y").to_euler()
        bpy.context.view_layer.update()
        scene.render.filepath = str(ddir / f"{item['insts'][0]['id']}.rgb.png")
        bpy.ops.render.render(write_still=True)

    # mask 遍历:全场景黑化一次,逐图逐实例 emission 配色(MASK_PALETTE 按图内序=标签可分)
    scene.world = bpy.data.worlds.new("maskblack")
    scene.world.color = (0, 0, 0)
    for s in [o for o in bpy.data.objects if o.type == "LIGHT"]:
        s.hide_render = True
    black = bpy.data.materials.new("mask_black")
    black.use_nodes = True
    bsdf_of(black.node_tree).inputs["Base Color"].default_value = (0, 0, 0, 1)
    for o in bpy.data.objects:
        if o.type == "MESH" and not o.name.startswith("decal_"):
            o.data.materials.clear()
            o.data.materials.append(black)
    setup_render(scene, args, mask_pass=True)
    for idx, item in enumerate(plan):
        for ii, inst in enumerate(item["insts"]):
            ob = item["obs"][ii]
            m = bpy.data.materials.new(f"mask_{inst['id']}")
            m.use_nodes = True
            m.blend_method = "BLEND"
            nt = m.node_tree
            nt.nodes.remove(bsdf_of(nt))
            em = nt.nodes.new("ShaderNodeEmission")
            em.inputs["Color"].default_value = (*MASK_PALETTE[ii % len(MASK_PALETTE)], 1.0)
            em.inputs["Strength"].default_value = 1.0
            mix = nt.nodes.new("ShaderNodeMixShader")
            tr = nt.nodes.new("ShaderNodeBsdfTransparent")
            texn = nt.nodes.new("ShaderNodeTexImage")
            texn.image = make_image(f"mask_tex_{inst['id']}", gen_texture(inst["type"], inst["seed"]))
            nt.links.new(texn.outputs["Alpha"], mix.inputs["Fac"])
            nt.links.new(tr.outputs["BSDF"], mix.inputs[1])
            nt.links.new(em.outputs["Emission"], mix.inputs[2])
            nt.links.new(mix.outputs["Shader"], out_of(nt).inputs["Surface"])
            ob.data.materials.clear()
            ob.data.materials.append(m)
        for other in plan:
            for ob in other["obs"]:
                ob.hide_render = other is not item
        cam.location = item["pos"]
        cam.rotation_euler = item["dir"].to_track_quat("-Z", "Y").to_euler()
        bpy.context.view_layer.update()
        scene.render.filepath = str(ddir / f"{item['insts'][0]['id']}.mask.png")
        bpy.ops.render.render(write_still=True)
        if idx % 20 == 19:
            print(f"[defect] dataset mask {idx + 1}/{len(plan)}", flush=True)

    # 亮度感知审计:逐图量缺陷像素与环形邻域的亮度差(弱对比=潜在标签噪声,留档不剔除)
    contrast = {}
    for item in plan:
        stem = f"{item['insts'][0]['id']}"
        img = _load_img_rgb(ddir / f"{stem}.rgb.png")
        msk = _load_img_rgb(ddir / f"{stem}.mask.png")
        solid = msk.max(axis=2) > 0.5
        contrast[stem] = _ring_contrast(img.mean(axis=2), solid) if solid.sum() >= 16 else None
    deltas = [abs(v) for v in contrast.values() if v is not None]
    if deltas:
        q = np.quantile(deltas, [0.05, 0.5, 0.95])
        weak = sum(1 for d in deltas if d < 0.02)
        print(f"[defect] 缺陷-邻域亮度对比 |Δ|:p5={q[0]:.3f} p50={q[1]:.3f} p95={q[2]:.3f} "
              f"弱对比(<2%)={weak}/{len(deltas)}", flush=True)

    manifest = {
        "ticket": "票91 刀6 数据集(多实例+亮度感知)",
        "scene": scene_name,
        "camera": {"lens_mm": 24, "sensor_mm": 36, "res": list(args.res)},
        "images": [{"rgb": f"{i['insts'][0]['id']}.rgb.png", "mask": f"{i['insts'][0]['id']}.mask.png",
                    "pos_enu": [round(v, 2) for v in i["pos"]], "dir_enu": [round(v, 3) for v in i["dir"]],
                    "instances": i["insts"],
                    "light": {"elev_deg": round(i["elev"], 1), "az_deg": round(i["az"], 1),
                              "world": round(i["world"], 2), "fill": round(i["fill"], 0)},
                    "contrast_delta": contrast.get(f"{i['insts'][0]['id']}")}
                   for i in plan],
    }
    (ddir / "dataset_manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[defect] dataset manifest → {ddir / 'dataset_manifest.json'}", flush=True)


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--glb", required=True)
    ap.add_argument("--route", required=True)
    ap.add_argument("--meta", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--register", action="store_true", help="由拍摄点视线 raycast 派生缺陷实例并写回 meta(已注册则覆写)")
    ap.add_argument("--dataset", type=int, default=0, help="数据集模式:生成 N 轮×每拍摄点 1 图(位姿/光照/实例抖动)")
    ap.add_argument("--res", default="1280x960")
    ap.add_argument("--samples", type=int, default=48)
    ap.add_argument("--dog", action="store_true",
                    help="票 170A 狗视角:register/render 走 meta['defects_dog'](id 前缀 G,"
                         "近地 0~1.5m 带+路面裂缝贴地);数据集模式 crack 允许贴地。缺省=机载口径零变化")
    ap.add_argument("--allow-empty", action="store_true",
                    help="无已注册实例也继续(纯场景探针渲染,资产适配勘察用)")
    args = ap.parse_args(argv)
    args.res = tuple(int(v) for v in args.res.lower().split("x"))
    out = Path(args.out).resolve()  # blender 渲染路径必须绝对(相对路径基准随进程漂)
    out.mkdir(parents=True, exist_ok=True)

    route = parse_route(Path(args.route).read_text(encoding="utf-8"))
    meta_path = Path(args.meta)
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    scene_name = meta.get("scene", meta_path.parent.name)

    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    import_scene_glb(args.glb)
    setup_gpu()
    depsgraph = bpy.context.evaluated_depsgraph_get()

    if args.dataset:
        render_dataset(scene, route, meta, scene_name, depsgraph, args, out)
        return

    if args.register:
        if args.dog:  # 票 170A:狗视角近地带实例(独立键/独立编号,无人机键零触碰)
            instances = register_dog_instances(route, meta, scene_name, depsgraph)
        else:
            instances = register_instances(route, meta, scene_name, depsgraph)
        meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        print(f"[defect] 已注册 {len(instances)} 实例 → {meta_path}", flush=True)
    else:
        key = "defects_dog" if args.dog else "defects"
        instances = (meta.get(key) or {}).get("instances") or []
        if not instances and not args.allow_empty:
            raise RuntimeError(f"meta 无已注册缺陷实例({key})——先跑 --register 派生")
        print(f"[defect] 读已注册实例 {len(instances)} 个", flush=True)

    for inst in instances:
        build_decal(inst)

    setup_render(scene, args, mask_pass=False)
    cam, manifest_photos = render_rgb_pass(scene, route, instances, out, args)
    setup_render(scene, args, mask_pass=True)
    render_mask_pass(scene, route, instances, out, args, cam, manifest_photos)

    manifest = {
        "ticket": "票90 刀1b",
        "scene": scene_name,
        "glb": args.glb,
        "route": args.route,
        "axis": "blender world = ENU m (x=E,y=N,z=U);glb 根 RotX(-90°) 后",
        "camera": {"lens_mm": 24, "sensor_mm": 36, "res": list(args.res)},
        "instances": instances,
        "photos": manifest_photos,
    }
    (out / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[defect] manifest → {out / 'manifest.json'}", flush=True)


main()
