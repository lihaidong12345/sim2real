# M4 I2 · 程序地形：特征条带库（平地/坡/台阶金字塔/碎石/混合），可变 geom 槽位实现逐回合随机化
# 思路：场景 XML 预置 N 个 box 槽位，reset 时改写 mjModel 的 geom_pos/quat/size/rgba（免重编译）
import numpy as np

from b2_common import write_scene

N_SLOTS = 32
PAD_START = 1.5  # 特征区起点（x>0 为出发平地）
STRIP_HALF_W = 1.25
FEATURES = ("flat", "ramp", "stairs", "rough", "mixed")


def feature_length(kind: str, p: dict) -> float:
    if kind == "flat":
        return 3.0
    if kind == "ramp":
        return 2 * p["ramp_len"]
    if kind == "stairs":
        return p["n_step"] * p["tread"] * 2 + p["platform"]
    if kind == "rough":
        return p["rough_len"]
    return p["ramp_len"] * 2 + 2.0 + p["rough_len"]  # mixed: ramp + 间隙 2m + rough


def sample_params(kind: str, rng: np.random.Generator) -> dict:
    p = {
        "ramp_len": float(rng.uniform(2.0, 2.6)),
        "n_step": int(rng.integers(3, 6)),
        "tread": float(rng.uniform(0.28, 0.34)),
        "platform": 1.2,
        "rough_len": float(rng.uniform(2.5, 3.5)),
    }
    if kind == "mixed":
        p["n_step"] = 3
    return p


def build_feature(kind: str, p: dict, rng: np.random.Generator) -> list[dict]:
    """返回 ≤N_SLOTS 个 box 描述 {pos,size,quat,rgba}（中心坐标）。"""
    boxes: list[dict] = []

    def box(cx, cz, sx, sz, quat=(1, 0, 0, 0), shade=0.55):
        boxes.append({
            "pos": (cx, 0.0, cz), "size": (sx / 2, STRIP_HALF_W, sz / 2),
            "quat": quat, "rgba": (0.45, shade, 0.35, 1.0),
        })

    if kind == "flat":
        return boxes
    if kind == "ramp":
        h = float(rng.uniform(0.25, 0.42))
        ang = float(np.arctan2(h, p["ramp_len"]))
        x0 = PAD_START
        box(x0 + p["ramp_len"] / 2, h / 2 - 0.01, p["ramp_len"], h / np.cos(ang) + 0.02,
            quat=(np.cos(ang / 2), 0, np.sin(ang / 2), 0))
        box(x0 + p["ramp_len"] * 1.5, h / 2 - 0.01, p["ramp_len"], h / np.cos(ang) + 0.02,
            quat=(np.cos(-ang / 2), 0, np.sin(-ang / 2), 0))
        return boxes
    if kind == "stairs":
        rise = float(rng.uniform(0.06, 0.09))
        x = PAD_START
        for k in range(1, p["n_step"] + 1):  # 上台阶
            box(x + p["tread"] / 2, rise * k / 2 - 0.005, p["tread"], rise * k + 0.01)
            x += p["tread"]
        box(x + p["platform"] / 2, rise * p["n_step"] / 2 - 0.005, p["platform"], rise * p["n_step"] + 0.01)
        x += p["platform"]
        for k in range(p["n_step"], 0, -1):  # 下台阶（悬浮静态箱）
            box(x + p["tread"] / 2, rise * k / 2 - 0.005, p["tread"], rise * k + 0.01)
            x += p["tread"]
        return boxes
    if kind == "rough":
        x = PAD_START
        while x < PAD_START + p["rough_len"]:
            w = float(rng.uniform(0.25, 0.45))
            h = float(rng.uniform(0.03, 0.08))
            y = float(rng.uniform(-0.6, 0.6))
            boxes.append({
                "pos": (x, y, h / 2 - 0.005), "size": (w / 2, w / 2, h / 2 + 0.005),
                "quat": (1, 0, 0, 0), "rgba": (0.55, 0.45, 0.3, 1.0),
            })
            x += float(rng.uniform(0.3, 0.5))
        return boxes
    if kind == "mixed":
        boxes += build_feature("ramp", p, rng)
        x_gap = PAD_START + p["ramp_len"] * 2 + 2.0
        for b in build_feature("rough", {**p, "rough_len": p["rough_len"]}, rng):
            bb = dict(b)
            bb["pos"] = (b["pos"][0] + x_gap - PAD_START, b["pos"][1], b["pos"][2])
            boxes.append(bb)
        return boxes
    raise ValueError(kind)


def slot_xml() -> str:
    return "\n".join(
        f'    <geom name="terrain_{i:02d}" type="box" size="0.001 0.001 0.001" pos="0 -5 0" rgba="0.5 0.5 0.5 1"/>'
        for i in range(N_SLOTS)
    )


def make_terrain_scene(name: str):
    """生成含槽位的场景 XML（生成在 B2_DIR 内，满足 include/meshdir 机制），返回路径。"""
    return write_scene(name, slot_xml(), statistic_extent=3.0)


def apply_feature(model, kind: str, rng: np.random.Generator) -> float:
    """把随机特征写入模型槽位，返回终点 x_finish。"""
    p = sample_params(kind, rng)
    boxes = build_feature(kind, p, rng)
    assert len(boxes) <= N_SLOTS, f"{kind} 需 {len(boxes)} 槽位 > {N_SLOTS}"
    for i in range(N_SLOTS):
        gid = model.geom(f"terrain_{i:02d}").id
        if i < len(boxes):
            b = boxes[i]
            model.geom_pos[gid] = b["pos"]
            model.geom_quat[gid] = b["quat"]
            model.geom_size[gid] = b["size"]
            model.geom_rgba[gid] = b["rgba"]
        else:
            model.geom_size[gid] = (0.001, 0.001, 0.001)
            model.geom_pos[gid] = (0, -5, 0)
    return PAD_START + feature_length(kind, p) + 1.2
