"""票95:航线实飞拍照→检出→报告真闭环——PHOTO 解析/到点判定/贴花端点。

SITL 全链(kannonzaki-defect-tour 飞行+到点截帧回灌)为 probe 级(真链 WSL,不在 pytest);
此处钉编译层纯逻辑与 HTTP 契约。
"""
import importlib.util
import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

ROOT = Path(__file__).resolve().parents[4]  # 仓库根


def _load_photo_points():
    spec = importlib.util.spec_from_file_location(
        "t95_photo_points", ROOT / "code/platform/backend/app/runners/photo_points.py"
    )
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_photo_parse_hover_with_p_marker(tmp_path):
    pp = _load_photo_points()
    f = tmp_path / "r.waypoints"
    f.write_text(
        "# SCENE kannonzaki\n"
        "WP 1 2 3 0\n"
        "# PHOTO P1 FREE 64.0 -13.6 2.4 TGT 60.45 -12.07 1.96 TRIG hover P 3\n",
        encoding="utf-8",
    )
    pts = pp.parse_photo_points(f)
    assert len(pts) == 1
    p = pts[0]
    assert p.pid == "P1"
    assert p.pos == (64.0, -13.6, 2.4)
    assert p.tgt == (60.45, -12.07, 1.96)
    assert p.trig == "hover"
    assert p.param == 3.0  # `hover P 3` 的 P 标记可选语义


def test_photo_parse_arrive_default_and_bare_number(tmp_path):
    pp = _load_photo_points()
    f = tmp_path / "r.waypoints"
    f.write_text(
        "# PHOTO A FREE 0 0 1 TGT 1 1 1 TRIG arrive\n"
        "# PHOTO B FREE 0 0 2 TGT 1 1 1 TRIG hover 5\n"
        "# PHOTO C FREE 0 0 3 TGT 1 1 1\n",
        encoding="utf-8",
    )
    pts = pp.parse_photo_points(f)
    assert [(p.pid, p.trig, p.param) for p in pts] == [
        ("A", "arrive", 0.0),
        ("B", "hover", 5.0),  # 裸数字形态
        ("C", "arrive", 0.0),  # 无 TRIG=缺省 arrive
    ]


def test_photo_hits_radius_and_once():
    pp = _load_photo_points()
    pts = [
        pp.PhotoPoint("P1", (10.0, 0.0, 2.0), (0, 0, 0), "hover", 3.0),
        pp.PhotoPoint("P2", (30.0, 0.0, 2.0), (0, 0, 0), "arrive", 0.0),
    ]
    assert [p.pid for p in pp.hits(pts, (11.0, 0.0, 2.0), 2.5, set())] == ["P1"]
    assert pp.hits(pts, (11.0, 0.0, 2.0), 2.5, {"P1"}) == []  # 已触发不重发
    assert pp.hits(pts, (20.0, 0.0, 2.0), 2.5, set()) == []  # 半径外


def test_decal_instances_and_png_endpoints():
    from app.main import app

    client = TestClient(app)
    r = client.get("/api/defects/scenes/kannonzaki/instances")
    assert r.status_code == 200
    insts = r.json()["instances"]
    assert {i["id"] for i in insts} == {"D1", "D2", "D3"}
    for i in insts:
        assert i["type"] in ("crack", "spall", "seepage")
        assert len(i["pos"]) == 3 and len(i["normal"]) == 3 and len(i["size"]) == 2

    r2 = client.get("/api/defects/scenes/kannonzaki/decals/D1.png")
    assert r2.status_code == 200
    assert r2.headers["content-type"] == "image/png"
    assert r2.content[:8] == b"\x89PNG\r\n\x1a\n"
    # 缓存落盘:二次请求直读同文件
    cache = ROOT / "assets/scenes/kannonzaki/defects/decals/D1.png"
    assert cache.is_file() and cache.read_bytes() == r2.content

    assert client.get("/api/defects/scenes/kannonzaki/decals/NOPE.png").status_code == 404
    assert client.get("/api/defects/scenes/no-such-scene/instances").status_code == 404
    # 场景名守卫(httpx 会预归一化裸 ../,用编码形态过路由进 regex 拒绝)
    assert client.get("/api/defects/scenes/%2E%2E/instances").status_code == 400
