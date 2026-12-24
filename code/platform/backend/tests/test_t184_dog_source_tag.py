# 票 184 · DefectService dog 来源标 + 键化缓存(缓存键含权重路径)单测。
# 模型桩注入(_ensure_model 打桩,不触真实 YOLO 权重);demo manifest 最小件。
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from app.services.defects import DefectService


def _make_root(tmp_path: Path) -> tuple[Path, Path, Path]:
    """tmp 根:两个权重 run(在役 defects_v1_e40 / 狗视角 defects_dog3_e40)+
    kannonzaki defect_demo manifest(照片 1 张,推理走桩不出真实读图)。"""
    root = tmp_path
    w_drone = root / "code/yolo/runs/defects_v1_e40/weights"
    w_dog = root / "code/yolo/runs/defects_dog3_e40/weights"
    for d in (w_drone, w_dog):
        d.mkdir(parents=True)
        (d / "best.pt").write_bytes(b"stub")
    demo = root / "assets/scenes/kannonzaki/defect_demo"
    demo.mkdir(parents=True)
    manifest = {
        "camera": {"res": [800, 600], "sensor_mm": 10.0, "lens_mm": 24.0},
        "photos": [{"id": "P1", "rgb": "P1.rgb.png", "pos_enu": [0, 0, 10],
                    "dir_enu": [0, 1, -0.2]}],
        "instances": [],
    }
    (demo / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
    return root, w_drone / "best.pt", w_dog / "best.pt"


def _stub_model(res_box_len: int = 0):
    res = SimpleNamespace(orig_shape=(600, 800), boxes=[], masks=None)
    return SimpleNamespace(predict=lambda **kw: [res])


@pytest.fixture()
def stub(monkeypatch):
    svc = DefectService()
    monkeypatch.setattr(svc, "_ensure_model", lambda root, weights: _stub_model())
    return svc


def test_detect_source_tag_dog_vs_drone(stub, tmp_path):
    """票 184:权重名带 dog → photos[].source=dog_render;否则 render。"""
    root, w_drone, w_dog = _make_root(tmp_path)
    out_dog = stub.detect(root, "kannonzaki", weights=str(w_dog))
    assert all(p["source"] == "dog_render" for p in out_dog["photos"])
    out_drone = stub.detect(root, "kannonzaki", weights=str(w_drone))
    assert all(p["source"] == "render" for p in out_drone["photos"])


def test_cache_keyed_by_weights(stub, tmp_path):
    """票 184:缓存键含权重路径——两套权重同场景各自成键,互不清除。"""
    root, w_drone, w_dog = _make_root(tmp_path)
    a = stub.detect(root, "kannonzaki", weights=str(w_dog))
    b = stub.detect(root, "kannonzaki", weights=str(w_drone))
    assert len(stub._cache) == 2
    a2 = stub.detect(root, "kannonzaki", weights=str(w_dog))
    assert a2 is a  # 同键命中缓存(对象同一)
    assert b["model"] != a["model"]
