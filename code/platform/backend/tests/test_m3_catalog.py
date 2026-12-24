"""M3′ 批 1 单测：航线解析/模板、场景注册扫描、证据浏览、行业包（纯函数，不依赖 PG）。"""
import json

import pytest

from app.services import evidence, industry, scene_registry, waypoints as wp_svc
from app.services.waypoints import WaypointsFile, build_corridor_sweep, build_tower_ring, parse_text, serialize

V1_BASELINE = """# v1 基线样例
ORIGIN 30.0 114.0 50.0
TAKEOFF_ALT 27.0
SPEED_DEFAULT 8.0
ACCEPT_RADIUS 0.8
WP 100.0 -8.0 27.0 0 8.0 1
WP 100.0 0 21.0 4.0 3.0 0
"""


class TestWaypoints:
    def test_parse_roundtrip(self):
        wf = parse_text(V1_BASELINE, name="t")
        assert wf.origin == (30.0, 114.0, 50.0)
        assert wf.takeoff_alt == 27.0
        assert wf.accept_radius == 0.8
        assert len(wf.wps) == 2
        assert wf.wps[0].fly is True and wf.wps[0].speed == 8.0
        assert wf.wps[1].hold == 4.0 and wf.wps[1].speed == 3.0
        again = parse_text(serialize(wf), name="t")
        assert again.wps == wf.wps
        assert again.accept_radius == 0.8

    def test_serialize_fly_needs_speed_column(self):
        """fly 列前必须有 speed 列：speed 缺省 + fly_through → 显式写出 SPEED_DEFAULT。"""
        from app.services.waypoints import Waypoint

        wf = WaypointsFile(name="t", speed_default=6.0, wps=[Waypoint(x=1, y=2, z=3, hold=0, speed=None, fly=True)])
        text = serialize(wf)
        again = parse_text(text, name="t")
        assert again.wps[0].fly is True
        assert again.wps[0].speed == 6.0  # 显式默认速度，roundtrip 语义一致
        # speed 缺省且非 fly：只 5 列，不得尾随孤立 " 0"（曾被解析成 speed=0）
        wf2 = WaypointsFile(name="t2", wps=[Waypoint(x=1, y=2, z=3, hold=0, speed=None, fly=False)])
        line = serialize(wf2).strip().splitlines()[-1]
        assert len(line.split()) == 5
        assert parse_text(text=line, name="t2").wps[0].speed is None

    def test_parse_rejects_unknown_and_bad(self):
        with pytest.raises(ValueError, match="未知关键字"):
            parse_text("WXP 1 2 3 0\n")
        with pytest.raises(ValueError, match="没有任何 WP"):
            parse_text("ORIGIN 30 114 50\n")

    def test_stats(self):
        wf = parse_text(V1_BASELINE)
        st = wp_svc.stats(wf)
        assert st["n_wp"] == 2
        assert st["total_length_m"] > 6.0  # 起飞段 + 竖直下降
        assert st["est_time_s"] >= 4.0
        assert st["alt_max_m"] == 27.0

    def test_templates(self):
        ring = build_tower_ring("r1", radius_m=50, n_points=6, alt_m=25)
        assert len(ring.wps) == 6
        xs = [w.x for w in ring.wps]
        assert max(xs) <= 50.0 and min(xs) >= -50.0
        corr = build_corridor_sweep("c1", length_m=60, tower_gap_m=60)
        # 两座塔（length/gap+1 且 ≥2）：塔 0 走 3 点，塔 1 加跨塔巡航共 4 点 → 7
        assert len(corr.wps) == 7
        assert all(w.z >= 21.0 for w in corr.wps)

    def test_safe_name(self):
        assert wp_svc.safe_name("巡检-v1_2.0") == "巡检-v1_2.0"
        with pytest.raises(ValueError):
            wp_svc.safe_name("../evil")
        with pytest.raises(ValueError):
            wp_svc.safe_name("a" * 100)


class TestSceneRegistry:
    def test_scan_real_repo(self):
        entries = scene_registry.scan_all()
        names = {e["name"] for e in entries}
        # 真仓库：程序化走廊 + 平台重建条目（票据 29：local Replica 引用被重建条目取代，不再注册）
        assert scene_registry.PROCEDURAL_CORRIDOR in names
        assert "Replica office_0" not in names and "Replica hotel_0" not in names
        office = next(e for e in entries if e["name"] == "replica_office_0")
        assert office["status"] == "ready" and office["source"] == "reconstructed"
        # ETH3D/BlendedMVS 原始数据集登记为 raw
        assert any(e["status"] == "raw" for e in entries)

    def test_hotel_glb_absent_means_raw(self, tmp_path, monkeypatch):
        monkeypatch.setattr(scene_registry, "project_root", lambda: tmp_path)
        (tmp_path / "datasets" / "replica" / "hotel_0").mkdir(parents=True)
        (tmp_path / "datasets" / "replica" / "hotel_0" / "mesh.ply").write_bytes(b"x")
        entries = scene_registry.scan_replica_datasets()
        assert entries[0]["status"] == "raw"
        assert entries[0]["meta"]["glb"] is None


class TestEvidence:
    def test_path_safety(self, tmp_path, monkeypatch):
        monkeypatch.setattr(evidence, "evidence_root", lambda: tmp_path)
        with pytest.raises(ValueError):
            evidence.list_dir("../../..")
        with pytest.raises(ValueError):
            evidence.read_file("a/../../../etc/passwd")

    def test_list_and_read(self, tmp_path, monkeypatch):
        monkeypatch.setattr(evidence, "evidence_root", lambda: tmp_path)
        (tmp_path / "run1").mkdir()
        (tmp_path / "run1" / "metrics.json").write_text('{"pass": 15}', encoding="utf-8")
        (tmp_path / "run1" / "chart.png").write_bytes(b"\x89PNG fake")
        root = evidence.list_dir("")
        assert root["entries"][0]["name"] == "run1" and root["entries"][0]["is_dir"]
        sub = evidence.list_dir("run1")
        assert len(sub["entries"]) == 2
        txt = evidence.read_file("run1/metrics.json")
        assert txt["kind"] == "text" and json.loads(txt["content"])["pass"] == 15
        img = evidence.read_file("run1/chart.png")
        assert img["kind"] == "image" and img["data_url"].startswith("data:image/png")

    def test_ulog_is_binary_not_text(self, tmp_path, monkeypatch):
        """票据 31：.ulog 是 PX4 二进制日志，不再按文本预览（乱码），统一走下载。"""
        monkeypatch.setattr(evidence, "evidence_root", lambda: tmp_path)
        (tmp_path / "run.ulog").write_bytes(b"\x00\x01ULog\x00fake-binary")
        info = evidence.read_file("run.ulog")
        assert info["kind"] == "binary"
        assert ".ulog" not in evidence.TEXT_EXTS

    def test_download_path_safety(self, tmp_path, monkeypatch):
        """票据 31：完整文件下载的路径安全同 read_file。"""
        monkeypatch.setattr(evidence, "evidence_root", lambda: tmp_path)
        (tmp_path / "big.log").write_text("x" * 32, encoding="utf-8")
        assert evidence.download_path("big.log").is_file()
        with pytest.raises(ValueError):
            evidence.download_path("../../etc/passwd")
        with pytest.raises(LookupError):
            evidence.download_path("missing.log")


class TestIndustry:
    def test_power_pack(self):
        packs = industry.list_packs()
        assert any(p["id"] == "power_inspection" and p["current"] for p in packs)
        pack = industry.load_pack("power_inspection")
        kinds = {(m["task_kind"], m["task_params"].get("case")) for m in pack["fault_modes"]}
        assert ("m4f", "gps") in kinds and ("m4f", "motor") in kinds
        by_kind = {m["task_kind"] for m in pack["fault_modes"]}
        assert {"m4f", "m2b", "m4"} <= by_kind

    def test_missing_pack(self):
        with pytest.raises(LookupError):
            industry.load_pack("nope")


class TestWaypointValidationApi:
    def test_serialize_template_text_parses(self):
        text = serialize(build_tower_ring("api-t"))
        wf = parse_text(text)
        assert isinstance(wf, WaypointsFile)


class TestPhotoPoints:
    """票90 刀1:拍摄点(# PHOTO 行)解析/序列化/roundtrip/兼容。"""

    def test_roundtrip_all_semantics(self):
        from app.services.waypoints import PhotoPoint
        text = "\n".join([
            "# 平台航线编辑器导出 · p90",
            "# SCENE kannonzaki",
            "ORIGIN 30.0 114.0 50.0",
            "TAKEOFF_ALT 20",
            "SPEED_DEFAULT 8",
            "WP 0 0 20 0",
            "WP 40 0 20 3",
            "# PHOTO P1 T 0.5 TGT 12.0 4.0 8.0 TRIG arrive",
            "# PHOTO P2 FREE 5 3 12 YAW 90 PITCH -15 TRIG hover P 4",
            "# PHOTO P3 T 0.9 YAW 180 PITCH 0 TRIG timer P 2.5",
        ]) + "\n"
        wf = parse_text(text, "p90")
        assert [p.id for p in wf.photos] == ["P1", "P2", "P3"]
        p1, p2, p3 = wf.photos
        assert p1.place_t == 0.5 and p1.tgt == (12.0, 4.0, 8.0) and p1.trig == "arrive"
        assert p2.free == (5.0, 3.0, 12.0) and p2.yaw_pitch == (90.0, -15.0)
        assert p2.trig == "hover" and p2.period_s == 4.0
        assert p3.trig == "timer" and p3.period_s == 2.5
        # roundtrip:序列化再解析逐字段一致
        wf2 = parse_text(serialize(wf), "p90")
        assert [(p.id, p.place_t, p.free, p.tgt, p.yaw_pitch, p.trig, p.period_s) for p in wf2.photos] == \
               [(p.id, p.place_t, p.free, p.tgt, p.yaw_pitch, p.trig, p.period_s) for p in wf.photos]
        assert wf2.wps == wf.wps and wf2.scene == "kannonzaki"
        # 括号装饰(票87 原型预览形态)同样可解析
        wf3 = parse_text(text.replace("T 0.5 TGT 12.0 4.0 8.0", "(T 0.5) (TGT 12.0 4.0 8.0)"), "p90")
        assert wf3.photos[0].place_t == 0.5 and wf3.photos[0].tgt == (12.0, 4.0, 8.0)
        assert isinstance(PhotoPoint(id="x"), PhotoPoint)

    def test_legacy_text_ignores_photo_lines(self):
        """v1 兼容口径(票87 结论):无 PHOTO 行的旧文件原样;未知注释行仍忽略。"""
        text = "# SCENE kannonzaki\nORIGIN 30 114 50\nTAKEOFF_ALT 20\nSPEED_DEFAULT 8\nWP 0 0 20 0\nWP 10 0 20 0\n"
        wf = parse_text(text, "legacy")
        assert wf.photos == [] and len(wf.wps) == 2
        # 非 PHOTO 的其它 # 注释行不 受影响
        wf2 = parse_text(text + "# FOO bar baz\n", "legacy")
        assert wf2.photos == [] and len(wf2.wps) == 2

    def test_photo_errors(self):
        from app.services.waypoints import parse_photo
        with pytest.raises(ValueError):  # hover 缺 P 参数
            parse_photo("PX T 0.5 YAW 0 PITCH 0 TRIG hover".split(), 1)
        with pytest.raises(ValueError):  # trig 非法
            parse_photo("PX T 0.5 YAW 0 PITCH 0 TRIG burst".split(), 1)
        with pytest.raises(ValueError):  # 缺机位
            parse_photo("PX YAW 0 PITCH 0 TRIG arrive".split(), 1)
        with pytest.raises(ValueError):  # 记号无法识别
            parse_photo("PX T 0.5 FOO 1 YAW 0 PITCH 0 TRIG arrive".split(), 1)
