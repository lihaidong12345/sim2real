"""票97:编辑器拖拽出生点 → PUT /api/scenes/{scene}/spawn 写回共用源。

钉住:flight_plan+meta 双写、z 保持原值(ground_spawn 钉 0.2,z 名义)、作业域矩形自动
扩界(围栏必须含出生点)、bbox ±15m 钳幅、非法场景名 422/缺 flight_plan 404。
"""
import json
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from app.services import scene_registry


@pytest.fixture
def client(tmp_path, monkeypatch):
    scene = tmp_path / "assets" / "scenes" / "testscene"
    scene.mkdir(parents=True)
    (scene / "flight_plan.json").write_text(json.dumps({
        "spawn_enu": [56.0, -10.0, 0.3], "waypoints_enu": [[0, 0, 1]] * 4,
    }, ensure_ascii=False), encoding="utf-8")
    (scene / "meta.json").write_text(json.dumps({
        "bbox_local_m": {"min": [-72.94, -32.52, 0.0], "max": [72.94, 32.52, 17.88]},
        "flight": {"spawn_enu": [56.0, -10.0, 0.3],
                   "operation_domain_enu": {"e": [-52.0, 83.0], "n": [-26.0, 16.0]}},
    }, ensure_ascii=False), encoding="utf-8")
    monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
    from app.main import app
    return TestClient(app)


def test_put_spawn_writes_both_sources_and_expands_domain(client, tmp_path):
    r = client.put("/api/scenes/testscene/spawn", json={"e": 77.0, "n": -12.0})
    assert r.status_code == 200
    body = r.json()
    assert body["spawn_enu"] == [77.0, -12.0, 0.2]  # z=地面派生(夹具无碰撞网格=空洞→world 面 0.2 档)
    assert body["operation_domain_enu"]["e"] == [-52.0, 83.0]  # 77+6=83 已含
    base = tmp_path / "assets" / "scenes" / "testscene"
    plan = json.loads((base / "flight_plan.json").read_text(encoding="utf-8"))
    meta = json.loads((base / "meta.json").read_text(encoding="utf-8"))
    assert plan["spawn_enu"] == [77.0, -12.0, 0.2]
    assert meta["flight"]["spawn_enu"] == [77.0, -12.0, 0.2]


def test_put_spawn_expands_domain_when_outside(client, tmp_path):
    """出生拖到域外 → 矩形扩到含 ±6m(围栏外出生=ENGAGED 交接即被拽回,必须防)。"""
    r = client.put("/api/scenes/testscene/spawn", json={"e": 90.0, "n": 20.0})
    assert r.status_code == 200
    body = r.json()
    assert body["spawn_enu"][0] == 87.9  # 72.94+15 钳幅先行
    dom = body["operation_domain_enu"]
    assert dom["e"] == [-52.0, 93.9]  # 87.9+6
    assert dom["n"] == [-26.0, 26.0]  # 20+6


def test_put_spawn_clamped_to_bbox_plus_15(client):
    r = client.put("/api/scenes/testscene/spawn", json={"e": 500.0, "n": -500.0})
    assert r.status_code == 200
    e, n = r.json()["spawn_enu"][:2]
    assert e == pytest.approx(72.94 + 15.0, abs=0.1)
    assert n == pytest.approx(-32.52 - 15.0, abs=0.1)


def test_put_spawn_rejects_bad_scene(client):
    assert client.put("/api/scenes/../etc/spawn", json={"e": 0, "n": 0}).status_code in (404, 405, 422)
    assert client.put("/api/scenes/ghost_scene/spawn", json={"e": 0, "n": 0}).status_code == 404


def test_put_spawn_derives_ground_z_from_collision_mesh(client, tmp_path):
    """票97 追加③:出生 z=当地地面+0.2(下探碰撞网格;修「从地面下方起飞」)。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    (base / "model" / "meshes" / "collision").mkdir(parents=True)
    # 一个 z=4.0 的方片(两三角)
    (base / "model" / "meshes" / "collision" / "part_001.obj").write_text(
        "v -5 -5 4.0\nv 5 -5 4.0\nv 5 5 4.0\nv -5 5 4.0\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    (base / "model" / "model.sdf").write_text(
        "<sdf><model><link><collision name='c'><geometry><mesh>"
        "<uri>meshes/collision/part_001.obj</uri></mesh></geometry></collision></link></model></sdf>",
        encoding="utf-8")
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.5, "n": 0.5})
    assert r.status_code == 200
    body = r.json()
    assert body["ground_z"] == pytest.approx(4.0, abs=0.01)
    assert body["spawn_enu"][2] == pytest.approx(4.2, abs=0.01)  # 地面+0.2
    plan = json.loads((base / "flight_plan.json").read_text(encoding="utf-8"))
    assert plan["spawn_ground_z"] == pytest.approx(4.2, abs=0.01)


def test_put_spawn_hole_falls_back_world_plane(client, tmp_path):
    """空洞(无碰撞命中)→ world 面 0.2 档,与 legacy 行为一致。"""
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.0, "n": 0.0})
    assert r.status_code == 200
    body = r.json()
    assert body["ground_z"] is None
    assert body["spawn_enu"][2] == 0.2


def test_ground_spawn_honors_spawn_ground_z():
    """ground_spawn:plan 带 spawn_ground_z=实测地面+0.2 则启用;缺省回退 0.2 档(legacy 零改动)。"""
    from app.runners.scene_support import ground_spawn
    assert ground_spawn({"spawn_enu": [69.2, -14.9, 4.21], "spawn_ground_z": 4.21}) == [69.2, -14.9, 4.21]
    assert ground_spawn({"spawn_enu": [56.0, -10.0, 0.3]}) == [56.0, -10.0, 0.2]
    assert ground_spawn({"spawn_enu": [1, 2, 99]}, gz_spawn=[3, 4, 5]) == [3, 4, 5]  # 操作员覆盖优先


# ---- 票97 追加⑦:空洞环测回退(重建洞区直下无命中) ----

def _write_ring_scene(base: Path, with_visual: bool, phantom_quadrants: int):
    """中心洞的碰撞环片(z=1.0,内孔 ±0.2,环测射线全部命中)+ 可选虚壳片
    (z=5.0,phantom_quadrants 个象限)+ 可选视觉整片(z=1.0)。"""
    (base / "model" / "meshes" / "collision").mkdir(parents=True, exist_ok=True)
    quads = {
        "east":  (0.2, 6.0, -6.0, 6.0),    # x0,x1,y0,y1
        "west":  (-6.0, -0.2, -6.0, 6.0),
        "north": (-0.2, 0.2, 0.2, 6.0),
        "south": (-0.2, 0.2, -6.0, -0.2),
    }

    def write_obj(name, plates, z):
        vs, fs = [], []
        for x0, x1, y0, y1 in plates:
            off = len(vs)
            vs += [f"v {x0} {y0} {z}", f"v {x1} {y0} {z}", f"v {x1} {y1} {z}", f"v {x0} {y1} {z}"]
            fs += [f"f {off + 1} {off + 2} {off + 3}", f"f {off + 1} {off + 3} {off + 4}"]
        (base / "model" / "meshes" / "collision" / name).write_text(
            "\n".join(vs + fs) + "\n", encoding="utf-8")

    write_obj("part_001.obj", list(quads.values()), 1.0)
    extra = []
    if phantom_quadrants:
        write_obj("part_002.obj", [quads[k] for k in ["east", "north", "south"][:phantom_quadrants]], 5.0)
        extra = ["part_002.obj"]
    sdf_cols = "".join(
        f"<collision name='c{i}'><geometry><mesh><uri>meshes/collision/{n}</uri>"
        f"</mesh></geometry></collision>"
        for i, n in enumerate(["part_001.obj"] + extra))
    if with_visual:
        (base / "model" / "meshes").mkdir(parents=True, exist_ok=True)
        (base / "model" / "meshes" / "visual.obj").write_text(
            "\n".join(["v -6 -6 1.0", "v 6 -6 1.0", "v 6 6 1.0", "v -6 6 1.0",
                       "f 1 2 3", "f 1 3 4"]) + "\n", encoding="utf-8")
        sdf_cols += "<visual name='v'><geometry><mesh><uri>meshes/visual.obj</uri></mesh></geometry></visual>"
    (base / "model" / "model.sdf").write_text(
        f"<sdf><model><link>{sdf_cols}</link></model></sdf>", encoding="utf-8")


def test_put_spawn_hole_ring_falls_back_collision_ring(client, tmp_path):
    """空洞但环上有碰撞片 → 环测中位(无视觉网格时不过滤)。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    _write_ring_scene(base, with_visual=False, phantom_quadrants=0)
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.0, "n": 0.0})
    assert r.status_code == 200
    body = r.json()
    assert body["ground_z"] == pytest.approx(1.0, abs=0.01)
    assert body["spawn_enu"][2] == pytest.approx(1.2, abs=0.01)


def test_put_spawn_phantom_ring_filtered_by_visual(client, tmp_path):
    """环测虚壳过滤:3/4 象限的 z=5.0 虚壳片(比视觉地高 4m)被视觉对质剔除,
    中位=真地面 1.0 而非虚壳——修「洞缘悬空凸包污染环测」。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    _write_ring_scene(base, with_visual=True, phantom_quadrants=3)
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.0, "n": 0.0})
    assert r.status_code == 200
    body = r.json()
    assert body["ground_z"] == pytest.approx(1.0, abs=0.01)
    assert body["spawn_enu"][2] == pytest.approx(1.2, abs=0.01)


def test_put_spawn_collision_ring_empty_falls_visual_ring(client, tmp_path):
    """碰撞环全空(碰撞缺失、视觉存在)→ 视觉环测中位。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    (base / "model" / "meshes" / "collision").mkdir(parents=True)
    (base / "model" / "meshes" / "collision" / "part_001.obj").write_text(
        "v 49 49 2\nv 51 49 2\nv 51 51 2\nv 49 51 2\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    (base / "model" / "meshes" / "visual.obj").write_text(
        "v -6 -6 1.0\nv 6 -6 1.0\nv 6 6 1.0\nv -6 6 1.0\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    (base / "model" / "model.sdf").write_text(
        "<sdf><model><link><collision name='c'><geometry><mesh>"
        "<uri>meshes/collision/part_001.obj</uri></mesh></geometry></collision>"
        "<visual name='v'><geometry><mesh><uri>meshes/visual.obj</uri></mesh></geometry></visual>"
        "</link></model></sdf>", encoding="utf-8")
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.0, "n": 0.0})
    assert r.status_code == 200
    body = r.json()
    assert body["ground_z"] == pytest.approx(1.0, abs=0.01)
    assert body["spawn_enu"][2] == pytest.approx(1.2, abs=0.01)


KAN = Path(__file__).resolve().parents[4] / "assets" / "scenes" / "kannonzaki"


@pytest.mark.skipif(not (KAN / "model" / "model.sdf").is_file(), reason="无 kannonzaki 资产")
def test_scene_ground_z_kannonzaki_spawn_area():
    """票97 追加⑦ 真仓冒烟:虚壳停用+补丁后,旧出生点 (69.2,-14.9)(视觉/碰撞双洞)
    环测回退洞缘真地面(原=虚壳顶 4.01);现出生点 (68.2,-25.1)(part_008 真地面)直下 1.77。
    票98 刀A:wrap 封旧双洞 → (69.2,-14.9) 直下 1.89(包络面=视觉地+0.2,物理接管);
    part_006/007/008 承托豁免件 keep 钉 1.77 不变;(65,-26.5) wrap 树冠盖(4.47)由
    直下对质剔除(比视觉高 >0.7)→ 环测回台地 2.31——冠层壳不入出生地面派生。"""
    from app.services.scene_siting import ground_z
    g_old = ground_z(KAN, 69.2, -14.9)
    assert g_old is not None and 1.6 <= g_old <= 2.2
    g_cur = ground_z(KAN, 68.2, -25.1)
    assert g_cur is not None and 1.5 <= g_cur <= 2.1
    g_lawn = ground_z(KAN, 65.0, -26.5)
    assert g_lawn is not None and 1.9 <= g_lawn <= 2.7


# ---- 票97 追加⑧补测:出生点落坡=PX4 拒解锁(实飞「已完成未飞」根因) ----

def test_put_spawn_rejects_steep_slope(client, tmp_path):
    """坡度门:当地地面 >10° 拒绝保存,文案点名坡度与出路。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    (base / "model" / "meshes" / "collision").mkdir(parents=True, exist_ok=True)
    # 30° 斜坡:dz/dy=0.6(v 前排 y=-5 高 1.0,后排 y=5 高 7.0)
    (base / "model" / "meshes" / "collision" / "part_001.obj").write_text(
        "v -5 -5 1.0\nv 5 -5 1.0\nv 5 5 7.0\nv -5 5 7.0\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    (base / "model" / "model.sdf").write_text(
        "<sdf><model><link><collision name='c'><geometry><mesh>"
        "<uri>meshes/collision/part_001.obj</uri></mesh></geometry></collision></link></model></sdf>",
        encoding="utf-8")
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.0, "n": 0.0})
    assert r.status_code == 400
    assert "坡度" in r.json()["detail"] and "10°" in r.json()["detail"]


def test_put_spawn_flat_ground_passes_tilt_gate(client, tmp_path):
    """平地(同前例 z=4 平片)不受坡度门影响,地面派生照常。"""
    base = tmp_path / "assets" / "scenes" / "testscene"
    (base / "model" / "meshes" / "collision").mkdir(parents=True, exist_ok=True)
    (base / "model" / "meshes" / "collision" / "part_001.obj").write_text(
        "v -5 -5 4.0\nv 5 -5 4.0\nv 5 5 4.0\nv -5 5 4.0\nf 1 2 3\nf 1 3 4\n", encoding="utf-8")
    (base / "model" / "model.sdf").write_text(
        "<sdf><model><link><collision name='c'><geometry><mesh>"
        "<uri>meshes/collision/part_001.obj</uri></mesh></geometry></collision></link></model></sdf>",
        encoding="utf-8")
    r = client.put("/api/scenes/testscene/spawn", json={"e": 0.5, "n": 0.5})
    assert r.status_code == 200
    assert r.json()["spawn_enu"][2] == pytest.approx(4.2, abs=0.01)


def test_assert_flew_guard(tmp_path):
    """实飞门:trace 全程最大相对高 <1m 判失败(不误报 done);爬升 trace/缺文件放行。"""
    from app.runners.m2b import _assert_flew_at
    p = tmp_path / "trace.csv"
    p.write_text("t,x,y,z\n" + "".join(f"{i},0,0,0.0{i%3}\n" for i in range(10)), encoding="utf-8")
    with pytest.raises(RuntimeError, match="未离地"):
        _assert_flew_at(p)
    p.write_text("t,x,y,z\n" + "".join(f"{i},0,0,{0.2 + i * 0.5:.2f}\n" for i in range(10)),
                 encoding="utf-8")
    _assert_flew_at(p)  # 爬到 4.7m 放行
    _assert_flew_at(tmp_path / "ghost.csv")  # 缺文件不判


def test_capacity_names_low_waypoint(monkeypatch):
    """票97 追加④:z 下限校验必须点名 offending 航点(坐标+低于出生地面多少),
    「是哪个航点低于地面」不再靠猜;复刻用户实测:出生 (69.2,-14.9,4.21) + WP1 高 3.5。"""
    from pathlib import Path
    import app.services.route_router as rr
    from app.main import app
    from fastapi.testclient import TestClient

    meta_path = (Path(__file__).resolve().parents[4]
                 / "assets" / "scenes" / "kannonzaki" / "meta.json")
    monkeypatch.setattr(
        rr, "scene_flight_context",
        lambda scene: ([69.2, -14.9, 4.21], meta_path, False))
    client = TestClient(app)
    text = ("# SCENE kannonzaki\n"
            "WP 68.5 -15.1 3.5 0\n"
            "WP -10.3 -10.7 6 0\n")
    r = client.put("/api/waypoints/t97-low-wp", json={"text": text})
    assert r.status_code == 422
    detail = r.json()["detail"]
    assert "WP1(东68.5,北-15.1,高3.5m,比出生地面低 0.71m)" in detail
    assert "出生点地面 z=4.2m" in detail
    assert "WP2" not in detail.split("：")[-1].split("——")[0]  # 达标航点不点名
