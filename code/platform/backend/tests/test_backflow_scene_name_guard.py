"""数据回流 import 的场景名守卫：请求里的 scene 会拼进队列文件路径，不能带出队列目录。"""
import asyncio
import io
import shutil
import uuid
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from app.core.config import get_settings
from app.services import backflow as bf
from app.services import backflow_labels as bl

_YOLO_TXT = "0 0.5 0.5 0.1 0.1 0.6 0.5 0.6 0.6 0.5 0.6 0.4 0.4 0.4\n"


@pytest.fixture
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


@pytest.fixture
def escaping_scene(monkeypatch):
    """落盘目录指进 assets/<name>/（项目根下两层），返回能越到项目根的 scene 值与它对应的文件。

    <项目根>/assets/<name>/label_queue/../../../<name>.json == <项目根>/<name>.json
    """
    root = Path(get_settings().project_root_win)
    name = f"backflow_b3_{uuid.uuid4().hex[:6]}"
    monkeypatch.setattr(bf, "BACKFLOW_ROOT", Path("assets") / name)
    monkeypatch.setattr(bl, "QUEUE_ROOT", Path("assets") / name / "label_queue")
    escaped = root / f"{name}.json"
    yield f"../../../{name}", escaped
    escaped.unlink(missing_ok=True)
    shutil.rmtree(root / "assets" / name, ignore_errors=True)


def _png_bytes() -> bytes:
    import cv2
    import numpy as np

    ok, buf = cv2.imencode(".png", np.zeros((4, 4, 3), np.uint8))
    assert ok
    return buf.tobytes()


def _upload(client, name: str, data: bytes) -> dict:
    res = client.post("/api/backflow/upload", files=[("files", (name, io.BytesIO(data)))])
    assert res.status_code == 201, res.text
    return res.json()["items"][0]


@pytest.mark.parametrize("scene", ["..", "../x", "a/b", "a\\b", "a.b", "a b", "", "x\n"])
def test_queue_path_rejects_scene_names_outside_the_whitelist(scene):
    with pytest.raises(ValueError):
        bl.queue_path(scene)


def test_queue_path_accepts_word_characters_and_hyphen():
    assert bl.queue_path("bridge-01").name == "bridge-01.json"
    assert bl.queue_path("桥头").name == "桥头.json"  # \w 含 Unicode：中文场景名合法


def test_label_import_rejects_scene_that_escapes_queue_directory(client, escaping_scene):
    scene, escaped = escaping_scene
    item = _upload(client, "ann.txt", _YOLO_TXT.encode())
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"], "params": {"scene": scene}})
    assert res.status_code == 422, res.text
    assert res.json()["detail"] == "非法场景名"
    assert not escaped.exists()


def test_import_rejects_params_that_are_not_an_object(client):
    """请求体在入口就解析成模型：params 不是对象时回 422，而不是在处理函数里抛异常。"""
    item = _upload(client, "ann.txt", _YOLO_TXT.encode())
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"], "params": "abc"})
    assert res.status_code == 422, res.text


def test_queue_read_and_review_use_the_same_name_rule_as_queue_path(client):
    """读取队列与复核两个接口的场景名检查必须和 queue_path 是同一条规则。否则「x\n」过了入口
    检查、在 queue_path 里抛 ValueError：读取队列变成 500，复核拿到的报错也换了。"""
    assert client.get("/api/backflow/labels/x%0A/queue").status_code == 400
    res = client.post("/api/backflow/labels/x%0A/review", json={"action": "accept", "qids": ["q1"]})
    assert res.status_code == 400
    assert res.json()["detail"] == "非法场景名"


def test_import_body_treats_missing_or_null_params_as_empty():
    """沿用改成模型之前的口径：不带 params、或 params 为 null，都按没有参数处理。"""
    from app.api.backflow import ImportBody

    assert ImportBody(item_id="x").params == {}
    assert ImportBody(item_id="x", params=None).params == {}
    assert ImportBody(item_id="x", params={"scene": "bridge-01"}).params == {"scene": "bridge-01"}


def test_import_still_explains_a_malformed_item_id(client):
    res = client.post("/api/backflow/import", json={"item_id": "not-a-uuid"})
    assert res.status_code == 422, res.text
    assert res.json()["detail"] == "item_id 须为 UUID"


def test_photo_import_rejects_scene_that_escapes_queue_directory(client, escaping_scene, monkeypatch):
    from app.api import backflow as api_bf
    from app.services.defects import defect_service

    detected: list[Path] = []

    def _detect(model, src: Path) -> list[dict]:
        detected.append(src)
        return [{"class": "crack", "conf": 0.9, "box": [0, 0, 1, 1], "mask_poly": [[0, 0], [1, 0], [1, 1]]}]

    monkeypatch.setattr(api_bf, "_pixel_detections", _detect)
    monkeypatch.setattr(defect_service, "_ensure_model", lambda root, weights=None: object())
    scene, escaped = escaping_scene
    item = _upload(client, "photo1.png", _png_bytes())
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"], "params": {"scene": scene}})
    assert res.status_code == 422, res.text
    assert detected == []  # 非法场景名在跑检出之前就被拒绝
    assert not escaped.exists()


async def _set_meta_scene(item_id: str, scene: str) -> None:
    """条目自带的 meta.scene：经 /collect 登记时写入，photo 导入没给 scene 就用它。"""
    from app.core.db import create_engine, make_session_factory
    from app.models import BackflowItem

    engine = create_engine()
    try:
        async with make_session_factory(engine)() as session:
            item = await session.get(BackflowItem, uuid.UUID(item_id))
            item.meta = {**(item.meta or {}), "scene": scene}
            await session.commit()
    finally:
        await engine.dispose()


def test_photo_import_rejects_scene_inherited_from_item_meta(client, escaping_scene, monkeypatch):
    """请求里不带 scene 时，photo 导入用条目自带的 meta.scene，这条路同样过不了白名单。"""
    from app.api import backflow as api_bf
    from app.services.defects import defect_service

    detected: list[Path] = []

    def _detect(model, src: Path) -> list[dict]:
        detected.append(src)
        return [{"class": "crack", "conf": 0.9, "box": [0, 0, 1, 1], "mask_poly": [[0, 0], [1, 0], [1, 1]]}]

    monkeypatch.setattr(api_bf, "_pixel_detections", _detect)
    monkeypatch.setattr(defect_service, "_ensure_model", lambda root, weights=None: object())
    scene, escaped = escaping_scene
    item = _upload(client, "photo1.png", _png_bytes())
    asyncio.run(_set_meta_scene(item["item_id"], scene))
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 422, res.text
    assert detected == []
    assert not escaped.exists()
