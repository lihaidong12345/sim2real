#!/usr/bin/env python3
"""Mock 伴飞机网关（票 123 · 无人机侧真下发载体，风格对齐 m4_platform/gateway_velocity.py）。

边界拍板（2026-10-24，map.md）：「不做硬件」=无真机接入，但 Mock 网关以下全链真功能——
本网关顶替伴飞机（companion computer）接收平台真字节下发：POST /api/v1/mission/upload
（.waypoints 文本 / flight_plan.json 原始字节）→ 服务端解析校验 → 装载内存态 +
落盘 assets/waypoints/mock_gateway/（重启回读）→ GET /api/v1/mission/loaded 回读对账。
真机 mission upload（MAVSDK upload_mission，run_mission.py）/ OFFBOARD 流（m2b）不做；
DDS 本体段不做（硬件项）。狗端 npz 语义不进本网关（狗载体 = :8420 gateway_velocity）。

解析口径 = services/waypoints.parse_text / run_mission.parse_waypoints 同源：
ORIGIN/TAKEOFF_ALT/SPEED_DEFAULT/ACCEPT_RADIUS/WP，行内 # 注释，未知关键字报错，
# SCENE 识别；# PHOTO 等注释行按飞控口径忽略（无人机/飞控不读注释行，任务编译层展开）。
flight_plan 结构检查：JSON 对象 + waypoints_enu 非空三维数值点（飞行段必需字段）。

用法：python gateway_drone_mock.py [port] [--store DIR]（默认端口 8422；
store 默认 <项目根>/assets/waypoints/mock_gateway）。
"""
import argparse
import hashlib
import json
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs

ROOT = Path(__file__).resolve().parents[2]
STORE_DEFAULT = ROOT / "assets" / "waypoints" / "mock_gateway"

VARIANT = "platform-drone-mock"
KIND_EXTS = {"waypoints": ".waypoints", "flight_plan": ".flight_plan.json"}
_NAME_RE = re.compile(r"^[\w\u4e00-\u9fff.-]{1,64}$")


def _now() -> str:
    return time.strftime("%Y-%m-%d %H:%M:%S")


def sanitize_name(name: str) -> str:
    """装载名净化：路径分隔/.. 拒绝（落盘文件名安全），口径同平台 safe_name。

    name 已由 parse_qs 完成 percent-decode（httpx params 侧编码），此处不再 unquote。
    """
    name = (name or "").strip()
    if not name or not _NAME_RE.fullmatch(name) or ".." in name:
        raise ValueError(f"非法任务名: {name!r}")
    return name


def parse_waypoints_text(text: str) -> dict:
    """严格解析 .waypoints v1 文本；任何未知/缺参行抛 ValueError（宁可失败不静默）。"""
    scene = None
    wps = []
    for ln, raw in enumerate(text.splitlines(), 1):
        stripped = raw.strip()
        if stripped.startswith("#"):
            head = stripped.lstrip("#").split()
            if len(head) >= 2 and head[0] == "SCENE":
                scene = head[1]
            continue  # 注释行（含 PHOTO）飞控不读
        line = raw.split("#")[0].strip()
        if not line:
            continue
        tok = line.split()
        key = tok[0]
        try:
            if key == "ORIGIN":
                tuple(float(v) for v in tok[1:4])
            elif key == "TAKEOFF_ALT":
                float(tok[1])
            elif key == "SPEED_DEFAULT":
                float(tok[1])
            elif key == "ACCEPT_RADIUS":
                float(tok[1])
            elif key == "WP":
                x, y, z, hold = (float(v) for v in tok[1:5])
                speed = float(tok[5]) if len(tok) > 5 else None
                fly = bool(int(tok[6])) if len(tok) > 6 else False
                wps.append({"x": x, "y": y, "z": z, "hold": hold, "speed": speed, "fly": fly})
            else:
                raise ValueError(f"未知关键字 {key}")
        except (ValueError, IndexError) as exc:
            raise ValueError(f"第 {ln} 行解析失败：{exc}（原文：{raw.rstrip()}）") from exc
    if not wps:
        raise ValueError("航线没有任何 WP 行")
    return {"items": len(wps), "scene": scene}


def check_flight_plan_text(text: str) -> dict:
    """flight_plan.json 结构检查：JSON 对象 + waypoints_enu 非空三维数值点（可飞行段）。"""
    try:
        doc = json.loads(text)
    except ValueError as exc:
        raise ValueError(f"flight_plan JSON 解析失败: {exc}") from exc
    if not isinstance(doc, dict):
        raise ValueError("flight_plan 顶层应为 JSON 对象")
    wps = doc.get("waypoints_enu")
    if not isinstance(wps, list) or not wps:
        raise ValueError("flight_plan 缺 waypoints_enu 或为空（无可飞行段）")
    for i, wp in enumerate(wps):
        if not (isinstance(wp, list) and len(wp) == 3
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in wp)):
            raise ValueError(f"waypoints_enu[{i}] 非三维数值点: {wp!r}")
    return {"items": len(wps), "scene": doc.get("scene")}


class MissionStore:
    """伴飞机装载态：内存索引 + 磁盘落盘（重启回读）。线程锁护 ThreadingHTTPServer。"""

    def __init__(self, store_dir: Path):
        self.dir = store_dir
        self.lock = threading.Lock()
        self.loaded: dict[tuple[str, str], dict] = {}  # (kind, name) → entry
        self.dir.mkdir(parents=True, exist_ok=True)
        self._reload()

    def _reload(self) -> None:
        for kind, ext in KIND_EXTS.items():
            for p in sorted(self.dir.glob(f"*{ext}")):
                try:
                    items = (parse_waypoints_text if kind == "waypoints"
                             else check_flight_plan_text)(p.read_text(encoding="utf-8"))["items"]
                except (ValueError, OSError):
                    continue  # 磁盘残缺件不进装载态（重启回读宁缺毋错）
                self.loaded[(kind, p.name[: -len(ext)])] = {
                    "name": p.name[: -len(ext)], "kind": kind, "items": items,
                    "sha256": hashlib.sha256(p.read_bytes()).hexdigest(),
                    "at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(p.stat().st_mtime)),
                }

    def upload(self, name: str, kind: str, body: bytes) -> dict:
        if kind not in KIND_EXTS:
            raise ValueError(f"未知 kind: {kind!r}（waypoints|flight_plan）")
        check = (parse_waypoints_text if kind == "waypoints" else check_flight_plan_text)(
            body.decode("utf-8"))
        entry = {"name": name, "kind": kind, "items": check["items"],
                 "sha256": hashlib.sha256(body).hexdigest(), "at": _now(),
                 "scene": check.get("scene")}
        path = self.dir / f"{name}{KIND_EXTS[kind]}"
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_bytes(body)
        os.replace(tmp, path)
        with self.lock:
            self.loaded[(kind, name)] = entry
        print(f"[gateway] mission upload: {kind}/{name} items={entry['items']} "
              f"sha256={entry['sha256'][:12]}…", flush=True)
        return entry

    def snapshot(self) -> list[dict]:
        with self.lock:
            return sorted(self.loaded.values(), key=lambda e: (e["kind"], e["name"]))


STORE: MissionStore | None = None  # serve() 内构造（import 无副作用：不 mkdir/不扫盘）


class Handler(BaseHTTPRequestHandler):
    def _send(self, code: int, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):  # 静默默认访问日志
        pass

    def do_GET(self):
        path, _, query = self.path.partition("?")
        if path == "/health":
            loaded = STORE.snapshot()
            self._send(200, {"device_id": "px4-sitl-companion-001", "mode": "mock-companion",
                             "variant": VARIANT, "status": "running", "protocol": "v1",
                             "loaded": len(loaded), "store": str(STORE.dir)})
        elif path == "/api/v1/mission/loaded":
            loaded = STORE.snapshot()
            kind = parse_qs(query).get("kind", [None])[0]
            if kind:
                loaded = [e for e in loaded if e["kind"] == kind]
            self._send(200, {"ok": True, "count": len(loaded), "loaded": loaded})
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        path, _, query = self.path.partition("?")
        length = int(self.headers.get("Content-Length", 0))
        body = self.rfile.read(length) if length else b""
        if path == "/api/v1/mission/upload":
            q = parse_qs(query)
            try:
                name = sanitize_name(q.get("name", [""])[0])
                kind = q.get("kind", [""])[0]
                if kind not in KIND_EXTS:
                    raise ValueError(f"未知 kind: {kind!r}（waypoints|flight_plan）")
                if not body:
                    raise ValueError("空 body（需任务字节）")
                entry = STORE.upload(name, kind, body)
            except ValueError as exc:
                self._send(400, {"error": str(exc)})
                return
            self._send(200, {"ok": True, **entry})
        else:
            self._send(404, {"error": "not found"})


def serve(port: int = 8422, store_dir: Path | None = None):
    global STORE
    STORE = MissionStore(store_dir or STORE_DEFAULT)
    httpd = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(f"[gateway] Mock 伴飞机网关 http://127.0.0.1:{port} (store {STORE.dir})", flush=True)
    httpd.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?", type=int, default=8422)
    ap.add_argument("--store", type=Path, default=None, help="装载落盘目录（默认 assets/waypoints/mock_gateway）")
    a = ap.parse_args()
    serve(port=a.port, store_dir=a.store)
