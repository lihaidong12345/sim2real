"""票 115 · 数据回流统一入口（刀 1：multipart 上传 + 血缘登记 + 白名单路由 + 轻链优化）。

覆盖票面验收（刀 1 范围）：白名单/魔数嗅探（不符拒绝）、流式落盘 sha256/大小、
L0 仅登记可下载、遥测 csv/ulog 指标聚合、视频抽帧、zip/7z 安全解压（路径穿越用例）、
数据集目录路由（YOLO 直跑/COLMAP 复制进 datasets/）、JPEG dataURL 放行（票 101 G-03）。
"""
import hashlib
import io
from pathlib import Path
import json
import struct
import uuid
import zipfile

import cv2
import numpy as np
import pytest
from fastapi.testclient import TestClient
from sqlalchemy import delete

from app.core.config import get_settings
from app.services import backflow as bf

# ---------- 夹具 ----------


@pytest.fixture
def client():
    from app.main import app

    with TestClient(app) as c:
        yield c


@pytest.fixture(autouse=True)
def _bf_env(tmp_path, monkeypatch):
    """回流落盘目录指进 assets/backflow_t115_<hex>（仍在本机项目根内——_rel() 相对化依赖），
    测完即删；datasets 派发/标签队列同样收进来，不污染真实 datasets/ 与 label_queue/。"""
    import shutil
    from pathlib import Path

    from app.services import backflow_labels as bl

    root = Path(get_settings().project_root_win) / "assets" / f"backflow_t115_{uuid.uuid4().hex[:6]}"
    root.mkdir(parents=True)
    monkeypatch.setattr(bf, "BACKFLOW_ROOT", Path("assets") / root.name)
    monkeypatch.setattr(bf, "DERIVED_ROOT", Path("assets") / root.name / "derived")
    monkeypatch.setattr(bf, "DATASETS_ROOT", Path("assets") / root.name / "datasets")
    monkeypatch.setattr(bl, "QUEUE_ROOT", Path("assets") / root.name / "label_queue")
    monkeypatch.setattr(bl, "DATASETS_ROOT", Path("assets") / root.name / "datasets")
    yield root
    shutil.rmtree(root, ignore_errors=True)


@pytest.fixture(autouse=True)
def _clean_table(client):
    """清 backflow_items——经 TestClient 的 portal 在应用自身事件循环里执行
    （asyncpg 连接绑定创建它的 loop，跨 loop 直接 asyncio.run 会死锁）。"""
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
    """重链派发只验接线：stub submit 落一行真 Task（满足 backflow_items.task_id FK），
    不真跑训练/重建（真 runner 语义归各自票的测试）。"""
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


# ---------- 造数据 ----------


def _png_bytes(w=4, h=4) -> bytes:
    ok, buf = cv2.imencode(".png", np.zeros((h, w, 3), np.uint8))
    assert ok
    return buf.tobytes()


def _jpg_bytes(w=4, h=4) -> bytes:
    ok, buf = cv2.imencode(".jpg", np.zeros((h, w, 3), np.uint8))
    assert ok
    return buf.tobytes()


def _mp4_bytes(frames=12) -> bytes:
    import os
    import tempfile

    p = os.path.join(tempfile.mkdtemp(), "t115.mp4")
    w = cv2.VideoWriter(p, cv2.VideoWriter_fourcc(*"mp4v"), 10, (64, 48))
    assert w.isOpened()
    for i in range(frames):
        w.write(np.full((48, 64, 3), i * 8, np.uint8))
    w.release()
    data = open(p, "rb").read()
    os.unlink(p)
    return data


_CSV = "t,vx,vy\n0,0.1,0.0\n0.5,0.2,0.1\n1.0,0.3,0.2\n"
_YOLO_TXT = "0 0.5 0.5 0.1 0.1 0.6 0.5 0.6 0.6 0.5 0.6 0.4 0.4 0.4\n"


def _ulog_bytes(n=3) -> bytes:
    def msg(mtype, payload):
        return struct.pack("<HB", len(payload), ord(mtype)) + payload

    buf = b"ULog\x01\x12\x35" + struct.pack("<BQ", 1, 1_000_000)
    flag = struct.pack("<B", 1) + b"\x00" * 8 + b"\x00" * 8 + b"\x00" * 3
    buf += msg("B", flag + b"\x00" * (40 - len(flag)))
    buf += msg("F", b"test_topic:uint64_t timestamp;float val;float val2")
    buf += msg("A", struct.pack("<BH", 0, 0) + b"test_topic")
    for i in range(n):
        buf += msg("D", struct.pack("<BBQff", 0, 0, 1_000_000 + i * 10_000, 1.5 * i, 2.0 * i))
    return buf


def _yolo_zip() -> bytes:
    """zip 内一层根目录的 YOLO 数据集（<name>/data.yaml + images + labels）。"""
    bio = io.BytesIO()
    with zipfile.ZipFile(bio, "w") as zf:
        zf.writestr("ds/data.yaml", "names: [crack, spall, seepage]\nnc: 3\n")
        for i in range(2):
            zf.writestr(f"ds/images/img{i}.png", _png_bytes())
            zf.writestr(f"ds/labels/img{i}.txt", _YOLO_TXT)
    return bio.getvalue()


def _traversal_zip() -> bytes:
    bio = io.BytesIO()
    with zipfile.ZipFile(bio, "w") as zf:
        zf.writestr("../t115_evil.txt", "pwned")
        zf.writestr("ok.txt", "fine")
    return bio.getvalue()


def _7z_bytes(tmp_path) -> bytes:
    import py7zr

    src = tmp_path / "t115_7z_src"
    src.mkdir(exist_ok=True)
    (src / "shot.png").write_bytes(_png_bytes())
    (src / "note.txt").write_text(_YOLO_TXT, encoding="utf-8")
    out = tmp_path / "t115.7z"
    with py7zr.SevenZipFile(out, "w") as zf:
        zf.writeall(src, "bundle")
    return out.read_bytes()


def _upload(client, files: dict[str, bytes]):
    parts = []
    for name, data in files.items():
        parts.append(("files", (name, io.BytesIO(data))))
    return client.post("/api/backflow/upload", files=parts)


# ---------- 用例 ----------


def test_upload_whitelist_sha256_and_levels(client):
    res = _upload(client, {"a.png": _png_bytes(), "b.csv": _CSV.encode(),
                           "c.someext": b"whatever", "d.ulg": _ulog_bytes()})
    assert res.status_code == 201, res.text
    body = res.json()
    assert body["rejected"] == []
    kinds = {i["filename"]: i for i in body["items"]}
    assert kinds["a.png"]["kind"] == "photo" and kinds["a.png"]["level"] == "L1"
    assert kinds["a.png"]["sniffed_type"] == "image/png"
    assert kinds["a.png"]["sha256"] == hashlib.sha256(_png_bytes()).hexdigest()
    assert kinds["b.csv"]["kind"] == "telemetry" and kinds["b.csv"]["level"] == "L1"
    assert kinds["c.someext"]["kind"] == "unknown" and kinds["c.someext"]["level"] == "L0"
    assert kinds["d.ulg"]["kind"] == "ulog" and kinds["d.ulg"]["level"] == "L1"
    # 状态：L0=indexed，L1=staged
    listing = client.get("/api/backflow/items").json()["items"]
    by_name = {i["path"].split("/")[-1]: i for i in listing}
    assert by_name["c.someext"]["status"] == "indexed"
    assert by_name["b.csv"]["status"] == "staged"


def test_upload_content_mismatch_rejected(client):
    """png 扩展名 + zip 内容 → 拒绝且不留档（防伪装上传）。"""
    res = _upload(client, {"evil.png": b"PK\x03\x04notapng"})
    assert res.status_code == 400
    assert res.json()["detail"]["rejected"][0]["filename"] == "evil.png"
    assert client.get("/api/backflow/items").json()["items"] == []


def test_upload_label_l2_pending_review(client):
    res = _upload(client, {"lbl.txt": _YOLO_TXT.encode()})
    assert res.status_code == 201
    item = res.json()["items"][0]
    assert item["kind"] == "label" and item["level"] == "L2"
    listing = client.get("/api/backflow/items").json()["items"]
    assert listing[0]["status"] == "pending_review"


def test_import_telemetry_csv_metrics(client):
    item = _upload(client, {"t.csv": _CSV.encode()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["item"]["status"] == "imported"
    assert body["item"]["dest"] == "metrics"
    m = body["metrics"]
    assert m["rows"] == 3 and abs(m["duration_s"] - 1.0) < 1e-6
    assert abs(m["columns"]["vx"]["mean"] - 0.2) < 1e-6
    # 子项血缘：metrics 派生物 parent=csv 项
    detail = client.get(f"/api/backflow/items/{body['item']['id']}").json()
    assert len(detail["children"]) == 1
    assert detail["children"][0]["kind"] == "metrics"
    assert detail["children"][0]["parent_id"] == detail["id"]
    # 幂等：重复导入 409
    assert client.post("/api/backflow/import", json={"item_id": item["item_id"]}).status_code == 409


def test_import_ulog_metrics(client):
    item = _upload(client, {"log.ulg": _ulog_bytes()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    m = res.json()["metrics"]
    assert any(t["name"] == "test_topic" and t["samples"] == 3 for t in m["topics"])
    assert abs(m["duration_s"] - 0.02) < 1e-6
    assert abs(m["columns"]["test_topic.val"]["max"] - 3.0) < 1e-6


def test_import_video_frames(client):
    item = _upload(client, {"clip.mp4": _mp4_bytes(12)}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["item"]["dest"] == "frames"
    assert len(body["children"]) >= 2
    assert all(c["kind"] == "photo" and c["status"] == "staged" for c in body["children"])
    # 帧文件真实落盘
    root = Path(get_settings().project_root_win)
    first = root / body["children"][0]["path"]
    assert first.is_file() and first.stat().st_size > 0


def test_import_archive_zip_routes_yolo_dataset(client):
    item = _upload(client, {"ds.zip": _yolo_zip()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    body = res.json()
    assert body["item"]["dest"] == "dataset"
    ds_children = [c for c in body["children"] if c["kind"] == "dataset_yolo"]
    assert len(ds_children) == 1
    assert ds_children[0]["task_id"]  # 编排任务已派发（stub）
    assert ds_children[0]["meta"]["task_kind"] == "yolo_finetune"
    assert ds_children[0]["path"].endswith("data.yaml") or "/ds" in ds_children[0]["path"]


def test_import_archive_zip_traversal_rejected(client):
    """zip 路径穿越（../）：import 拒绝、项标 failed、越目录文件不落盘。"""
    item = _upload(client, {"evil.zip": _traversal_zip()}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 422
    assert "不安全路径" in res.json()["detail"]
    detail = client.get(f"/api/backflow/items/{item['item_id']}").json()
    assert detail["status"] == "failed"
    evil = Path(get_settings().project_root_win) / "t115_evil.txt"
    assert not evil.exists()


def test_import_archive_7z_routes_flat_files(client, tmp_path):
    data = _7z_bytes(tmp_path)
    item = _upload(client, {"bundle.7z": data}).json()["items"][0]
    res = client.post("/api/backflow/import", json={"item_id": item["item_id"]})
    assert res.status_code == 200, res.text
    children = {c["path"].split("/")[-1]: c for c in res.json()["children"]}
    assert children["shot.png"]["kind"] == "photo"
    assert children["note.txt"]["kind"] == "label" and children["note.txt"]["status"] == "pending_review"


def test_import_l0_rejected_and_download(client):
    """点云 L0：导入拒绝（仅索引），但登记 + 下载可用。"""
    pcd = b"# .PCD v0.7 - Point Cloud Data file format\n" + b"\x00" * 32
    item = _upload(client, {"scan.pcd": pcd}).json()["items"][0]
    assert item["kind"] == "pointcloud" and item["level"] == "L0"
    assert client.post("/api/backflow/import", json={"item_id": item["item_id"]}).status_code == 422
    dl = client.get(f"/api/backflow/items/{item['item_id']}/download")
    assert dl.status_code == 200 and dl.content == pcd


def test_import_ply_pointcloud_l0_vs_mesh(client):
    """PLY 二分：纯点 → pointcloud L0；带 face → mesh L1。"""
    mesh_ply = b"ply\nformat ascii 1.0\nelement vertex 1\nelement face 1\nend_header\n"
    cloud_ply = b"ply\nformat ascii 1.0\nelement vertex 1\nend_header\n"
    res = _upload(client, {"m.ply": mesh_ply, "c.ply": cloud_ply}).json()["items"]
    kinds = {i["filename"]: i for i in res}
    assert kinds["m.ply"]["kind"] == "mesh"
    assert kinds["c.ply"]["kind"] == "pointcloud" and kinds["c.ply"]["level"] == "L0"


def test_jpeg_dataurl_ingest_accepted(client, monkeypatch):
    """票 101 G-03：JPEG dataURL 不再 400（解码器本就支持，正则一处修）。"""
    from app.api import defects as defects_api

    called = {}

    def _fake_ingest(root, scene, png, pos_enu, dir_enu, vfov_deg=60.0):
        called["len"] = len(png)
        return {"photo_id": "live_x", "detections": [], "totals": {}}

    monkeypatch.setattr(defects_api._service, "ingest", _fake_ingest)
    b64 = __import__("base64").b64encode(_jpg_bytes()).decode()
    res = client.post("/api/defects/ingest", json={
        "scene": "t115-scene", "image": f"data:image/jpeg;base64,{b64}",
        "pos_enu": [0, 0, 1], "dir_enu": [0, 1, 0],
    })
    assert res.status_code == 200, res.text
    assert called["len"] == len(_jpg_bytes())
