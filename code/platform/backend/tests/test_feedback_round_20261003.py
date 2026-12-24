"""测试问题修复轮(2026-10-03,票90/92 域):锚框中文标注(报告叠框 chip)+ 相关联动回归。

- 锚框中文:cv2 Hershey 族无 CJK,`_annotate_photo` 标签 chip 走 PIL+系统字体
  (微软雅黑→黑体→Noto→文泉驿),全缺回退 ASCII 旧径——报告/导出 HTML 共用同一
  dataURL,后端画框口径不变。
"""

import cv2
import numpy as np
import pytest

from app.api import defects as api


def _seed_cache(scene: str) -> None:
    api._service._cache[scene] = {
        "photos": [{
            "photo_id": "P1",
            "detections": [{
                "class": "crack", "conf": 0.71, "box": [20, 20, 80, 60],
                "mask_poly": [[20, 20], [80, 20], [80, 60], [20, 60]],
                "instance_id": "D1",
            }],
        }],
    }


def _png() -> bytes:
    ok, buf = cv2.imencode(".png", np.zeros((120, 160, 3), np.uint8))
    assert ok
    return buf.tobytes()


def test_annotate_photo_draws_chinese_chip():
    """有 CJK 字体(Windows 实测雅黑/黑体在)→ 叠框出中文 chip,编码有效非纯原图。"""
    if api._cjk_font() is None:
        pytest.skip("本机没有中文字体；Linux 上装 fonts-noto-cjk 或 fonts-wqy-zenhei")
    scene = "ut93_chip"
    _seed_cache(scene)
    try:
        assert api._cjk_font() is not None  # 本机有 CJK 字体,不走 ASCII 旧径
        out = api._annotate_photo(scene, "P1", _png())
        assert out is not None
        img = cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR)
        assert img is not None and img.std() > 0  # 有叠加(框/描边/chip)
    finally:
        api._service._cache.pop(scene, None)


def test_annotate_photo_falls_back_without_cjk_font(monkeypatch):
    """全环境无 CJK 字体 → ASCII 旧径兜底,不抛不白图(报告口径不因缺字体坏)。"""
    scene = "ut93_fallback"
    _seed_cache(scene)
    monkeypatch.setattr(api, "_cjk_font", lambda size=20: None)
    try:
        out = api._annotate_photo(scene, "P1", _png())
        assert out is not None
        img = cv2.imdecode(np.frombuffer(out, np.uint8), cv2.IMREAD_COLOR)
        assert img is not None and img.std() > 0
    finally:
        api._service._cache.pop(scene, None)
