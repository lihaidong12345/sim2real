# M4 平台自持训练包 · 地形扩展（v1 特征库复用 + narrow 窄梁新增）
# v1 code/m4/terrain.py 的 build_feature/sample_params/feature_length 是纯几何（box 描述符），只读复用；
# narrow 窄梁 = 高 0.12m 抬面窄板（宽 0.45-0.65m），出梁（|y| 超半宽-余量）终局 off_beam。
import sys
from pathlib import Path

import numpy as np

M4_V1_DIR = next(p / "m4" for p in Path(__file__).resolve().parents if (p / "m4" / "terrain.py").exists())
if str(M4_V1_DIR) not in sys.path:
    sys.path.insert(0, str(M4_V1_DIR))

from terrain import (  # noqa: E402  (v1 只读复用)
    N_SLOTS,
    PAD_START,
    build_feature,
    feature_length,
    sample_params,
)

FEATURES = ("flat", "ramp", "stairs", "rough", "mixed", "narrow")

NARROW_H = 0.12      # 窄板抬面高
NARROW_MARGIN = 0.05  # 出梁判定余量（|y| > 半宽 - 余量 即 off_beam）


def narrow_params(rng: np.random.Generator) -> dict:
    return {"narrow_len": float(rng.uniform(3.0, 4.0)), "narrow_w": float(rng.uniform(0.45, 0.65))}


def build_narrow(p: dict, rng: np.random.Generator) -> list[dict]:
    """窄板 box 描述符（与 v1 build_feature 同构：{pos,size,quat,rgba}，中心坐标）。"""
    cx = PAD_START + p["narrow_len"] / 2
    return [{
        "pos": (cx, 0.0, NARROW_H / 2 - 0.005),
        "size": (p["narrow_len"] / 2, p["narrow_w"] / 2, NARROW_H / 2 + 0.005),
        "quat": (1, 0, 0, 0), "rgba": (0.5, 0.42, 0.3, 1.0),
    }]


def build_any(kind: str, rng: np.random.Generator) -> tuple[list[dict], dict]:
    """统一入口：返回 (box 列表, 信息 dict)。信息含 x_finish；narrow 另含 half_w。"""
    if kind == "narrow":
        p = narrow_params(rng)
        boxes = build_narrow(p, rng)
        info = {"x_finish": PAD_START + p["narrow_len"] + 1.2, "half_w": p["narrow_w"] / 2}
        return boxes, info
    p = sample_params(kind, rng)
    boxes = build_feature(kind, p, rng)
    return boxes, {"x_finish": PAD_START + feature_length(kind, p) + 1.2}
