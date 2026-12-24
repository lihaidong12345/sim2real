# 票 189 · onboarding 注册链 API 化(catalog.py /api/scenes/{id}/onboard)端点层测试。
# 门判本体=onboard() 消费端直连(CLI 5 跑验收过,票 188);本文件只测端点层行为:
# 路由/参数校验/404 面/载荷形状/write 落包文件面(onboard 本体以桩替,免重资产 fixture)。
import json

import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def client(tmp_path, monkeypatch):
    from app.services import scene_registry

    monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
    from app.main import app

    return TestClient(app)


@pytest.fixture
def scenes_root_dir(tmp_path, monkeypatch):
    """catalog._scene_pkg_dir 走 get_settings().project_root_win——与 scene_registry 同根。
    conftest 无 tmp 根注入时以 monkeypatch settings 属性为唯一通路。"""
    from app.core.config import get_settings

    monkeypatch.setattr(type(get_settings()), "project_root_win", property(lambda self: tmp_path))
    return tmp_path / "assets" / "scenes"


def _stub_module(monkeypatch, rep):
    """onboard 本体桩:端点层直连行为的可判定替身(形态与 tools/scan_pipeline/onboard_scene 一致)。"""
    from types import SimpleNamespace

    from app.api import catalog

    stub = SimpleNamespace(
        onboard=lambda pkg, scene_name: rep,
        to_md=lambda r: f"# stub {r.get('scene')}",
    )
    monkeypatch.setattr(catalog, "_load_onboard_module", lambda: stub)


REP = {
    "tool": "stub", "scene": "scn_a", "registered": True, "pass": True,
    "gates": [{"id": "G1", "name": "四件套", "ok": True, "detail": "stub"}],
    "calibration": {}, "recipe": {"l0_ground": {"recommended": "terrain"}},
    "pre_registered": {},
}


def test_onboard_post_ok_and_payload_shape(client, scenes_root_dir, monkeypatch):
    (scenes_root_dir / "scn_a").mkdir(parents=True)
    _stub_module(monkeypatch, REP)
    r = client.post("/api/scenes/scn_a/onboard", json={"write": False})
    assert r.status_code == 200
    data = r.json()
    assert data["pass"] is True and data["written"] == []
    assert data["report"]["gates"][0]["id"] == "G1"
    # 只读预检:包内零新增文件
    assert not any(scenes_root_dir.joinpath("scn_a").iterdir())


def test_onboard_post_write_writes_package_files(client, scenes_root_dir, monkeypatch):
    pkg = scenes_root_dir / "scn_a"
    pkg.mkdir(parents=True)
    _stub_module(monkeypatch, REP)
    r = client.post("/api/scenes/scn_a/onboard", json={"write": True})
    assert r.status_code == 200
    assert set(r.json()["written"]) == {"recipe.json", "onboarding_report_scn_a.json", "onboarding_report_scn_a.md"}
    assert json.loads((pkg / "recipe.json").read_text(encoding="utf-8"))["l0_ground"]["recommended"] == "terrain"


def test_onboard_gate_fail_still_200(client, scenes_root_dir, monkeypatch):
    (scenes_root_dir / "scn_bad").mkdir(parents=True)
    rep = dict(REP, scene="scn_bad",
               gates=[{"id": "G4", "name": "spawn 可走", "ok": False, "detail": "出域"}])
    rep["pass"] = False
    _stub_module(monkeypatch, rep)
    r = client.post("/api/scenes/scn_bad/onboard")
    assert r.status_code == 200  # 预检结论=载荷本体,非传输错误
    assert r.json()["pass"] is False and r.json()["report"]["gates"][0]["ok"] is False


def test_onboard_scene_validation(client, scenes_root_dir):
    (scenes_root_dir / "ok").mkdir(parents=True)
    assert client.post("/api/scenes/bad name!/onboard").status_code == 422
    assert client.post("/api/scenes/no_such_scene/onboard").status_code == 404
    assert client.get("/api/scenes/no_such_scene/onboard").status_code == 404


def test_onboard_get_latest_report(client, scenes_root_dir):
    pkg = scenes_root_dir / "scn_a"
    pkg.mkdir(parents=True)
    (pkg / "onboarding_report_scn_a.json").write_text(
        json.dumps({"pass": True, "gates": []}, ensure_ascii=False), encoding="utf-8")
    r = client.get("/api/scenes/scn_a/onboard")
    assert r.status_code == 200
    assert r.json()["file"] == "onboarding_report_scn_a.json"
    (pkg / "onboarding_report_scn_a2.json").write_text(
        json.dumps({"pass": False, "gates": []}, ensure_ascii=False), encoding="utf-8")
    assert client.get("/api/scenes/scn_a/onboard").json()["file"] == "onboarding_report_scn_a2.json"


def test_onboard_get_404_when_never_run(client, scenes_root_dir):
    (scenes_root_dir / "scn_a").mkdir(parents=True)
    assert client.get("/api/scenes/scn_a/onboard").status_code == 404
