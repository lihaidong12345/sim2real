"""票 115 · 刀 2：网格全链接线（scene_import mesh 模式 + scene_convert 接线）+
检出升标签 L2 待确认队列 + 运行时回流源（票 115 §7：网关 CSV / 裸产物 collect）。"""
import io
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from app.core.config import get_settings
from app.services import backflow as bf
from app.services import backflow_labels as bl


@pytest.fixture
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


@pytest.fixture(autouse=True)
def _bf_env(tmp_path, monkeypatch):
    import shutil

    root = Path(get_settings().project_root_win) / "assets" / f"backflow_t115c2_{uuid4_hex()}"
    root.mkdir(parents=True)
    monkeypatch.setattr(bf, "BACKFLOW_ROOT", Path("assets") / root.name)
    monkeypatch.setattr(bf, "DERIVED_ROOT", Path("assets") / root.name / "derived")
    monkeypatch.setattr(bf, "DATASETS_ROOT", Path("assets") / root.name / "datasets")
    monkeypatch.setattr(bl, "QUEUE_ROOT", Path("assets") / root.name / "label_queue")
    monkeypatch.setattr(bl, "DATASETS_ROOT", Path("assets") / root.name / "datasets")
    yield root
    shutil.rmtree(root, ignore_errors=True)


def uuid4_hex() -> str:
    import uuid

    return uuid.uuid4().hex[:6]


@pytest.fixture(autouse=True)
def _clean_table(client):
    from sqlalchemy import text

    from app.main import app_state

    async def _truncate():
        async with app_state.session_factory() as session:
            await session.execute(text(
                "TRUNCATE backflow_items, task_artifacts, events, tasks RESTART IDENTITY CASCADE"))
            await session.commit()

    client.portal.call(_truncate)
    yield


@pytest.fixture(autouse=True)
def _stub_orch_submit(monkeypatch):
    from app.main import app_state
    from app.models import Task, TaskStatus

    async def _fake_submit(kind, name, params, tokens, device_id=None, device_name=None):
        async with app_state.session_factory() as session:
            task = Task(kind="fake", name=name, params=params,
                        resource_tokens=tokens, status=TaskStatus.queued)
            session.add(task)
            await session.commit()
            await session.refresh(task)
        return task

    monkeypatch.setattr(app_state.orchestrator, "submit", _fake_submit)


def _png_bytes(w=4, h=4) -> bytes:
    import cv2
    import numpy as np

    ok, buf = cv2.imencode(".png", np.zeros((h, w, 3), np.uint8))
    assert ok
    return buf.tobytes()


def _glb_bytes() -> bytes:
    import trimesh

    return trimesh.exchange.gltf.export_glb(trimesh.creation.box(extents=(2.0, 2.0, 2.0)))


def _upload(client, files: dict[str, bytes]):
    parts = [("files", (name, io.BytesIO(data))) for name, data in files.items()]
    return client.post("/api/backflow/upload", files=parts)


# ---------- 网格全链（scene_import mesh 模式） ----------


def test_scene_import_mesh_validate_params(tmp_path):
    from app.runners.scene_import import validate_params

    glb = tmp_path / "Ring42.mesh.glb"
    glb.write_bytes(_glb_bytes())
    cfg = validate_params({"source": "mesh", "mesh_path": str(glb)}, tmp_path)
    assert cfg.scene_name == "ring42_mesh" and cfg.source == "mesh" and cfg.dataset == "backflow"
    cfg2 = validate_params({"source": "mesh", "mesh_path": str(glb), "scene_name": "ring42"}, tmp_path)
    assert cfg2.scene_name == "ring42"
    with pytest.raises(ValueError):
        validate_params({"source": "mesh", "mesh_path": str(tmp_path / "nope.glb")}, tmp_path)


def test_import_mesh_dispatches_scene_import(client):
    item = _upload(client, {"part.glb": _glb_bytes()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["item"]["status"] == "imported"
    assert body["item"]["dest"] == "scene"
    assert body["item"]["dest_ref"] == "part"
    assert body["item"]["task_id"]


def test_scene_registry_partial_vs_ready(tmp_path, monkeypatch):
    """票 101 §3：只有 visual.glb 的半成品 = partial（不得 ready）；全链产物 = ready。"""
    from app.services import scene_registry

    monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
    base = tmp_path / "assets" / "scenes"
    (base / "bare1").mkdir(parents=True)
    (base / "bare1" / "visual.glb").write_bytes(_glb_bytes())
    full = base / "full1"
    (full / "model" / "meshes" / "collision").mkdir(parents=True)
    (full / "visual.glb").write_bytes(_glb_bytes())
    (full / "flight_plan.json").write_text("{}", encoding="utf-8")
    (full / "model" / "model.sdf").write_text("<sdf/>", encoding="utf-8")
    (full / "model" / "meshes" / "collision" / "part_0.obj").write_text("v 0 0 0\n", encoding="utf-8")
    rows = {r["name"]: r for r in scene_registry.scan_platform_scenes()}
    assert rows["bare1"]["status"] == "partial"
    assert rows["full1"]["status"] == "ready"


# ---------- 运行时回流源（票 115 §7） ----------


def test_collect_bare_scenes_then_import(client, tmp_path, monkeypatch):
    """scene_convert 裸产物 → collect 登记 → mesh 导入全链派发（G-04 死端闭合）。"""
    scenes = tmp_path / "assets" / "scenes" / "replica_office_9"
    scenes.mkdir(parents=True)
    (scenes / "visual.glb").write_bytes(_glb_bytes())
    monkeypatch.setattr(type(get_settings()), "project_root_win",
                        property(lambda self: str(tmp_path)))
    res = client.post("/api/backflow/collect", json={"source": "bare_scenes"})
    assert res.status_code == 200, res.text
    assert res.json()["registered"] and res.json()["registered"][0]["kind"] == "mesh"
    # 幂等：再 collect 不重复登记
    assert client.post("/api/backflow/collect", json={"source": "bare_scenes"}).json()["skipped"] == 1
    item = client.get("/api/backflow/items?kind=mesh").json()["items"][0]
    res2 = client.post("/api/backflow/import", json={"item_id": item["id"],
                                                     "params": {"scene_name": "office9_fly"}})
    assert res2.status_code == 200, res2.text
    assert res2.json()["scene_name"] == "office9_fly"


def test_collect_gateway_unreachable_409(client):
    res = client.post("/api/backflow/collect", json={"source": "gateway", "gateway_port": 8791})
    assert res.status_code == 409
    assert "不可达" in res.json()["detail"]


def test_collect_gateway_registers_csv(client, monkeypatch):
    """网关 CSV 拉回登记（遥操作执行日志 → 血缘表 → 可走指标链）。幂等按 sha256。"""
    import httpx

    csv_data = b"t,vx\n0,0.1\n0.5,0.2\n"

    class _FakeResp:
        content = csv_data

        def raise_for_status(self):
            return None

    class _FakeClient:
        def __init__(self, **kw):
            pass

        async def __aenter__(self):
            return self

        async def __aexit__(self, *a):
            return False

        async def get(self, url):
            assert ":8420" in url and "logs/export" in url
            return _FakeResp()

    monkeypatch.setattr(httpx, "AsyncClient", _FakeClient)
    res = client.post("/api/backflow/collect", json={"source": "gateway"})
    assert res.status_code == 200, res.text
    assert res.json()["registered"][0]["kind"] == "telemetry"
    assert client.post("/api/backflow/collect", json={"source": "gateway"}).json()["skipped"] == 1


def test_collect_unknown_source_422(client):
    assert client.post("/api/backflow/collect", json={"source": "wat"}).status_code == 422


# ---------- L2 待确认队列 ----------


def test_label_queue_sync_review_accept_batch(client):
    """检出 → 队列 → 批量 accept → labels/*.txt（YOLO-seg）+ data.yaml + 血缘。"""
    img = Path(get_settings().project_root_win) / bf.BACKFLOW_ROOT / "shot.png"
    img.parent.mkdir(parents=True, exist_ok=True)
    img.write_bytes(_png_bytes(100, 50))
    img_rel = str(img.relative_to(get_settings().project_root_win)).replace("\\", "/")
    cache = {"photos": [{
        "photo_id": "live_1", "rgb": "shot.png", "source": "real",
        "image_rel": img_rel,
        "detections": [
            {"class": "crack", "conf": 0.81, "box": [10, 10, 30, 20],
             "mask_poly": [[10, 10], [30, 10], [30, 20], [10, 20]]},
            {"class": "spall", "conf": 0.55, "box": [40, 5, 60, 25], "mask_poly": []},
        ],
    }]}
    queue = bl.sync_from_cache("t115-scene", cache)
    assert len(queue["items"]) == 2
    qids = [i["qid"] for i in queue["items"] if i["class"] == "crack"]
    assert len(bl.sync_from_cache("t115-scene", cache)["items"]) == 2  # 幂等不重挂

    res = client.post("/api/backflow/labels/t115-scene/review",
                      json={"action": "accept", "qids": qids, "reviewer": "张工",
                            "dataset": "ds_t115"})
    assert res.status_code == 200, res.text
    out = res.json()
    assert out["touched"] == 1 and out["counts"]["accepted"] == 1
    root = Path(get_settings().project_root_win)
    lbl = root / bf.BACKFLOW_ROOT / "datasets" / "ds_t115" / "labels" / "shot.txt"
    assert lbl.is_file()
    lines = lbl.read_text().strip().splitlines()
    assert lines and lines[0].startswith("0 ")  # crack=类 0
    pts = [float(v) for v in lines[0].split()[1:]]
    assert len(pts) >= 6 and all(0.0 <= v <= 1.0 for v in pts)
    assert (lbl.parent.parent / "data.yaml").is_file()
    assert (lbl.parent.parent / "images" / "shot.png").is_file()
    lineage = json.loads((lbl.parent.parent / "labels_lineage.json").read_text(encoding="utf-8"))
    assert lineage[0]["reviewer"] == "张工" and lineage[0]["conf"] == 0.81
    assert lineage[0]["source_file"] == img_rel


def test_label_review_reject_reclassify_delete(client):
    cache = {"photos": [{"photo_id": "p1", "rgb": "a.png", "source": "render",
                         "detections": [
                             {"class": "crack", "conf": 0.5, "box": [0, 0, 1, 1], "mask_poly": []},
                             {"class": "seepage", "conf": 0.6, "box": [0, 0, 1, 1], "mask_poly": []},
                             {"class": "spall", "conf": 0.7, "box": [0, 0, 1, 1], "mask_poly": []},
                         ]}]}
    queue = bl.sync_from_cache("t115-r", cache)
    q_crack, q_seep, q_spall = (i["qid"] for i in queue["items"])
    res = client.post("/api/backflow/labels/t115-r/review",
                      json={"action": "reject", "qids": [q_crack], "reviewer": "李工"})
    assert res.status_code == 200 and res.json()["counts"]["rejected"] == 1
    res = client.post("/api/backflow/labels/t115-r/review",
                      json={"action": "reclassify", "qids": [q_spall], "target_class": "crack"})
    assert res.status_code == 200
    items = {i["qid"]: i for i in bl._load("t115-r")["items"]}
    assert items[q_spall]["class"] == "crack" and items[q_spall]["status"] == "pending"
    # 已复核项不可改类别（幂等跳过）
    res = client.post("/api/backflow/labels/t115-r/review",
                      json={"action": "reclassify", "qids": [q_crack], "target_class": "spall"})
    assert res.status_code == 200 and res.json()["touched"] == 0
    res = client.post("/api/backflow/labels/t115-r/review",
                      json={"action": "delete", "qids": [q_seep]})
    assert res.json()["counts"]["deleted"] == 1
    # 非法 action / 未知 qid
    assert client.post("/api/backflow/labels/t115-r/review",
                       json={"action": "auto", "qids": [q_spall]}).status_code == 422
    assert client.post("/api/backflow/labels/t115-r/review",
                       json={"action": "accept", "qids": ["nope"]}).status_code == 422


def test_label_file_import_yolo_and_coco(client):
    """外部标注文件 → 队列（origin=file）：YOLO txt 整文件；COCO json 转换+未知类跳过。"""
    yolo_txt = "0 0.5 0.5 0.1 0.1 0.6 0.5 0.6 0.6 0.5 0.6 0.4 0.4 0.4\n"
    item = _upload(client, {"ann.txt": yolo_txt.encode()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"],
                                                    "params": {"scene": "t115-files"}})
    assert res.status_code == 200, res.text
    assert res.json()["lines"] == 1 and res.json()["classes"] == ["crack"]

    coco = {
        "categories": [{"id": 1, "name": "crack"}, {"id": 2, "name": "rust"}],
        "images": [{"id": 1, "width": 100, "height": 50}],
        "annotations": [
            {"image_id": 1, "category_id": 1, "segmentation": [[10, 10, 30, 10, 30, 20, 10, 20]]},
            {"image_id": 1, "category_id": 2, "segmentation": [[0, 0, 5, 0, 5, 5]]},
        ],
    }
    item2 = _upload(client, {"ann2.json": json.dumps(coco).encode()}).json()["items"][0]
    res2 = client.post("/api/backflow/import", json={"item_id": item2["item_id"],
                                                     "params": {"scene": "t115-files"}})
    assert res2.status_code == 200, res2.text
    body = res2.json()
    assert body["lines"] == 1 and body["skipped"] == 1  # rust 未知类跳过
    items = bl._load("t115-files")["items"]
    assert len(items) == 2
    assert all(i["origin"] == "file" and i["status"] == "pending" for i in items)
    # 文件标注 accept → 整文件并入数据集 labels/
    res3 = client.post("/api/backflow/labels/t115-files/review",
                       json={"action": "accept", "qids": [items[0]["qid"]], "dataset": "ds_files"})
    assert res3.status_code == 200
    merged = Path(get_settings().project_root_win) / bf.BACKFLOW_ROOT / "datasets" / "ds_files" / "labels" / "ann.txt"
    assert merged.is_file()


def test_photo_import_pixel_detect_to_queue(client, monkeypatch):
    """统一入口照片 → 检出（stub 模型）→ 队列 pending；权重缺位 409 不假通过。"""
    from app.api import backflow as api_bf
    from app.services.defects import defect_service

    dets = [{"class": "crack", "conf": 0.77, "box": [1, 2, 3, 4],
             "mask_poly": [[0, 0], [4, 0], [4, 4]]}]
    monkeypatch.setattr(api_bf, "_pixel_detections", lambda model, src: dets)
    monkeypatch.setattr(
        defect_service, "_ensure_model",
        lambda root, weights=None: SimpleNamespace(predict=lambda **kw: None))
    item = _upload(client, {"photo1.png": _png_bytes()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["detections"] == 1 and body["item"]["dest"] == "defect"
    queue = client.get("/api/backflow/labels/upload/queue").json()
    assert len(queue["items"]) == 1 and queue["items"][0]["source"] == "upload"
    assert queue["items"][0]["status"] == "pending"

    # 权重缺位：409 且项保持 staged（可重试），不产生假通过
    def _no_model(root, weights=None):
        raise RuntimeError("无可用 YOLO 权重(code/yolo/runs/*/weights/best.pt)——先跑微调")

    monkeypatch.setattr(defect_service, "_ensure_model", _no_model)
    item2 = _upload(client, {"photo2.png": _png_bytes()}).json()["items"][0]
    res2 = client.post("/api/backflow/import", json={"item_id": item2["item_id"]})
    assert res2.status_code == 409
    detail = client.get(f"/api/backflow/items/{item2['item_id']}").json()
    assert detail["status"] == "staged"


def test_label_file_dedupe_by_content(client):
    """同内容标注重复上传（不同批次路径）→ 队列只挂一条（幂等键=内容哈希）。"""
    yolo_txt = "0 0.5 0.5 0.1 0.1 0.6 0.5 0.6 0.6 0.5 0.6 0.4 0.4 0.4\n"
    for name in ("a1.txt", "a2.txt"):
        item = _upload(client, {name: yolo_txt.encode()}).json()["items"][0]
        res = client.post("/api/backflow/import", json={"item_id": item["item_id"],
                                                        "params": {"scene": "t115-dedup"}})
        assert res.status_code == 200, res.text
    items = bl._load("t115-dedup")["items"]
    assert len(items) == 1
