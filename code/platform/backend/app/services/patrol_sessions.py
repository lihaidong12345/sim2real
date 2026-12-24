"""票 206 件① · 巡检会话回放数据源(平台侧录制)+ 件② coverage npz 读数面。

实勘(2026-11-16,票 206 执行记录「刀1」节):网关 8424(gateway_velocity.py)纯
内存态——STATE 含 x/y/quat/nav 但 log_rows 无位姿列,任务终局不落盘;平台后端
PatrolManager 只轮询推流,零持久化。缺口在平台侧补:录制器复用 PatrolManager
既有轮询数据源(read_state/read_map = live 视图 WS 同源),按会话落 JSON 到
eval_out/patrol_sessions/(eval_out/ = 运行期产物 gitignore 口径)。网关端点/WS
帧零改动——录制=既有 REST 读数的落盘,不新造协议。

会话 JSON schema(patrol_session_v1):
  meta    场景/模式/策略/雷达/航点计划/spawn/预算(会话快照);
  samples [{t,x,y,z,q[4],tilt,vx,vy,j[12]|缺,wp,laps,wdist}](~10Hz,STATE t=sim 时钟);
  events  [{t,kind:"waypoint_arrive",wp,laps,x,y}](nav wp_index/laps 沿检测);
  coverage[{t,observed_frac,free,occupied}](~2s,map stats 快照);
  final_map 最近一次三态栅格快照(res/x0/y0/nx/ny/stats/cells_b64,已知位姿建图)。
"""
import asyncio
import contextlib
import json
import re
import time
from pathlib import Path
from typing import Awaitable, Callable

from app.core.config import get_settings

SESSION_SCHEMA = "patrol_session_v1"
STATE_POLL_S = 0.1     # 与 /ws/patrol state 轮询同节拍(10Hz,网关同源)
COVERAGE_EVERY_S = 2.0  # 与 /ws/patrol map 帧同节拍(2s)
_SID_RE = re.compile(r"[A-Za-z0-9_\-]+")
_SCENE_RE = re.compile(r"[A-Za-z0-9_\-]+")


def sessions_root() -> Path:
    return Path(get_settings().project_root_win) / "eval_out" / "patrol_sessions"


def _scenes_root() -> Path:
    """场景库根(口径同 services/patrol.scenes_root;本地复刻避免环导)。"""
    return Path(get_settings().project_root_win) / "assets" / "scenes"


class PatrolSessionRecorder:
    """巡检会话录制器:轮询网关读数→航点到达事件/覆盖率快照→JSON 落盘。

    state_fn/map_fn = PatrolManager.read_state/read_map(与 live WS 同源);
    alive_fn = PatrolManager.running。终局三条路:state.result 已置(预算/卡滞/
    跌倒/完成)→以该值收口;进程死→gateway_lost;外部 stop→stopped。
    """

    def __init__(
        self,
        state_fn: Callable[[], Awaitable[dict | None]],
        map_fn: Callable[[], Awaitable[dict | None]],
        alive_fn: Callable[[], bool],
        poll_s: float = STATE_POLL_S,
        coverage_every_s: float = COVERAGE_EVERY_S,
        root: Path | None = None,
    ):
        self._state_fn = state_fn
        self._map_fn = map_fn
        self._alive_fn = alive_fn
        self._poll_s = poll_s
        self._coverage_every_s = coverage_every_s
        self._root = root or sessions_root()
        self._task: asyncio.Task | None = None
        self._stop_reason: str | None = None
        self._finalized = False
        self._data: dict = {}
        self._last_wp: int | None = None
        self._last_laps: int = 0
        self._last_cov_mono = float("-inf")

    # ---- 生命周期 ----

    def begin(self, meta: dict) -> str:
        """建会话(start 成功后调用);返回会话 id。"""
        ts = time.time()
        scene = str(meta.get("scene") or "scene")
        sid = f"{time.strftime('%Y%m%d_%H%M%S', time.localtime(ts))}_{scene}"
        self._data = {
            "id": sid,
            "schema": SESSION_SCHEMA,
            "meta": dict(meta),
            "result": None,
            "started_at": ts,
            "ended_at": None,
            "duration_s": None,
            "samples": [],
            "events": [],
            "coverage": [],
            "final_map": None,
        }
        self._stop_reason = None
        self._finalized = False
        self._last_wp = None
        self._last_laps = 0
        self._last_cov_mono = float("-inf")
        return sid

    def start(self) -> None:
        if self._task is None and self._data:
            self._task = asyncio.create_task(self._run(), name=f"patrol-recorder-{self._data['id']}")

    async def stop(self, reason: str) -> None:
        """外部停止(stop/收口):置因→取消轮询→等 finally 落盘。"""
        self._stop_reason = self._stop_reason or reason
        if self._task is not None:
            self._task.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await self._task
            self._task = None
        else:
            self.finalize()

    @property
    def active(self) -> bool:
        return self._task is not None and not self._task.done() and not self._finalized

    # ---- 轮询主体 ----

    async def _run(self) -> None:
        try:
            while True:
                try:
                    st = await self._state_fn()
                except Exception:
                    st = None
                if st is not None:
                    self._ingest_state(st)
                    if st.get("result"):
                        self._stop_reason = self._stop_reason or str(st["result"])
                elif not self._alive_fn():
                    self._stop_reason = self._stop_reason or "gateway_lost"
                if self._stop_reason:
                    break
                await self.poll_coverage()  # 内部按节拍自限(失败静默=地图面缺席)
                await asyncio.sleep(self._poll_s)
        except asyncio.CancelledError:
            pass
        finally:
            self.finalize()

    def _ingest_state(self, st: dict) -> None:
        t = st.get("t")
        if not isinstance(t, (int, float)):
            return
        q = st.get("quat") if isinstance(st.get("quat"), list) else None
        nav = st.get("nav") if isinstance(st.get("nav"), dict) else None
        sample: dict = {
            "t": round(float(t), 2),
            "x": round(float(st.get("x") or 0.0), 3),
            "y": round(float(st.get("y") or 0.0), 3),
            "z": round(float(st.get("base_z") or 0.0), 3),
            "q": [round(float(v), 4) for v in q[:4]] if q and len(q) >= 4 else None,
            "tilt": round(float(st.get("tilt_deg") or 0.0), 1),
            "vx": round(float(st.get("vx") or 0.0), 3),
            "vy": round(float(st.get("vy") or 0.0), 3),
            "wp": nav.get("wp_index") if nav else None,
            "laps": nav.get("laps") if nav else None,
            "wdist": nav.get("wp_dist") if nav else None,
        }
        j = st.get("joint_pos")
        if isinstance(j, list) and len(j) == 12:
            sample["j"] = [round(float(v), 3) for v in j]
        self._data["samples"].append(sample)
        self._detect_arrival(sample)

    def _detect_arrival(self, sample: dict) -> None:
        """航点到达沿:wp_index/laps 任一变化=前一目标已抵达(follower 先 append
        reached 再推进,waypoint_nav.update 口径)。环线回绕(wp_index 0+laps+1)
        =末航点抵达,同一事件口径。"""
        wp, laps = sample.get("wp"), sample.get("laps") or 0
        if wp is None:
            return
        if self._last_wp is None:
            self._last_wp, self._last_laps = wp, laps
            return
        if wp != self._last_wp or laps != self._last_laps:
            self._data["events"].append({
                "t": sample["t"], "kind": "waypoint_arrive",
                "wp": self._last_wp, "laps": self._last_laps,
                "x": sample["x"], "y": sample["y"],
            })
            self._last_wp, self._last_laps = wp, laps

    # ---- 覆盖率/终图 ----

    async def poll_coverage(self) -> None:
        """拉一次 map 读数→覆盖率样本+终图快照(按 COVERAGE_EVERY_S 节拍自限)。"""
        now_mono = time.monotonic()
        if now_mono - self._last_cov_mono < self._coverage_every_s:
            return
        self._last_cov_mono = now_mono
        try:
            m = await self._map_fn()
        except Exception:
            return
        if not m or not m.get("enabled"):
            return
        self._data["coverage"].append({
            "t": self._data["samples"][-1]["t"] if self._data["samples"] else None,
            "observed_frac": m.get("observed_frac"),
            "free": m.get("free"),
            "occupied": m.get("occupied"),
        })
        self._data["final_map"] = {
            "res": m.get("res"), "x0": m.get("x0"), "y0": m.get("y0"),
            "nx": m.get("nx"), "ny": m.get("ny"),
            "unknown": m.get("unknown"), "free": m.get("free"),
            "occupied": m.get("occupied"), "observed_frac": m.get("observed_frac"),
            "layout": m.get("layout"),
            "cells_b64": m.get("cells_b64"),
        }

    # ---- 收口 ----

    def finalize(self) -> dict:
        if self._finalized:
            return self.summary()
        self._finalized = True
        self._data["result"] = self._stop_reason
        self._data["ended_at"] = time.time()
        samples = self._data["samples"]
        self._data["duration_s"] = samples[-1]["t"] if samples else 0.0
        try:
            self._root.mkdir(parents=True, exist_ok=True)
            out = self._root / f"{self._data['id']}.json"
            out.write_text(json.dumps(self._data, ensure_ascii=False), encoding="utf-8")
        except OSError:
            pass  # 落盘失败不阻断会话停止路径(读数面列表如实缺件)
        return self.summary()

    def summary(self) -> dict:
        d = self._data
        cov = d.get("coverage") or []
        return {
            "id": d.get("id"),
            "schema": d.get("schema"),
            "scene": (d.get("meta") or {}).get("scene"),
            "mode": (d.get("meta") or {}).get("mode"),
            "policy": (d.get("meta") or {}).get("policy"),
            "started_at": d.get("started_at"),
            "ended_at": d.get("ended_at"),
            "duration_s": d.get("duration_s"),
            "result": d.get("result"),
            "waypoint_count": (d.get("meta") or {}).get("waypoint_count"),
            "n_samples": len(d.get("samples") or []),
            "n_events": len(d.get("events") or []),
            "cov_final": (cov[-1].get("observed_frac") if cov else None),
            "final": self._finalized,
        }


# ---- 读数面(REST 用) ----


def list_session_summaries(root: Path | None = None) -> list[dict]:
    """会话列表(新→旧;坏件跳过不炸清单,如实缺件)。"""
    base = root or sessions_root()
    if not base.is_dir():
        return []
    out = []
    for p in sorted(base.glob("*.json"), reverse=True):
        try:
            d = json.loads(p.read_text(encoding="utf-8"))
            cov = d.get("coverage") or []
            out.append({
                "id": d.get("id") or p.stem,
                "schema": d.get("schema"),
                "scene": (d.get("meta") or {}).get("scene"),
                "mode": (d.get("meta") or {}).get("mode"),
                "policy": (d.get("meta") or {}).get("policy"),
                "started_at": d.get("started_at"),
                "ended_at": d.get("ended_at"),
                "duration_s": d.get("duration_s"),
                "result": d.get("result"),
                "waypoint_count": (d.get("meta") or {}).get("waypoint_count"),
                "n_samples": len(d.get("samples") or []),
                "n_events": len(d.get("events") or []),
                "cov_final": (cov[-1].get("observed_frac") if cov else None),
            })
        except (json.JSONDecodeError, OSError, KeyError):
            continue
    return out


def load_session(sid: str, root: Path | None = None) -> dict:
    if not sid or not _SID_RE.fullmatch(sid):
        raise ValueError(f"非法会话 id: {sid!r}")
    p = (root or sessions_root()) / f"{sid}.json"
    if not p.is_file():
        raise FileNotFoundError(sid)
    return json.loads(p.read_text(encoding="utf-8"))


def read_coverage_grid(scene: str) -> dict:
    """件②:场景 coverage_walk.npz → JSON(177 资产包契约;rows 口径=票 175
    range_mask 同款 '0'/'1' 行串,行=y 增列=x 增,walk[iy,ix])。"""
    import numpy as np

    if not scene or not _SCENE_RE.fullmatch(scene):
        raise ValueError(f"非法场景名: {scene!r}")
    npz = _scenes_root() / scene / "coverage_walk.npz"
    if not npz.is_file():
        raise FileNotFoundError(scene)
    z = np.load(npz, allow_pickle=False)
    walk = z["walk"].astype(bool)
    rows = ["".join("1" if v else "0" for v in walk[iy]) for iy in range(walk.shape[0])]
    return {
        "scene": scene,
        "source": "coverage_walk.npz",
        "res": float(z["meta_res"]),
        "x0": float(z["meta_x0"]),
        "y0": float(z["meta_y0"]),
        "nx": int(walk.shape[1]),
        "ny": int(walk.shape[0]),
        "n_walk": int(walk.sum()),
        "walk_rows": rows,
        "note": str(z["meta_note"]) if "meta_note" in z.files else None,
        "walk_z_max": float(z["meta_walk_z_max"]) if "meta_walk_z_max" in z.files else None,
        "schema_note": "行=y 增列=x 增(ix=(x-x0)/res, iy=(y-y0)/res);177 资产包契约",
    }
