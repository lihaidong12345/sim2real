#!/usr/bin/env python
"""票 188 · 新场景 onboarding 流水线:地形闸门预检→可走定标→配方推荐→预注册模板。

177 场景包管线(tools/scan_pipeline)的下游验收面——177 产「包」,本工具管「进门」。
四段一刀:
  G1 四件套完整性 / G2 ground_terrain 128b schema / G3 活动域覆盖(运行时契约面
  spawn∪dog_loop 环线 ±3m ⊆ 云足迹域,177 探针①口径;coverage_patrol 航线与
  terrain 网格域溢出=advisory,l0_ground=terrain 声明时 terrain 溢出升级硬门)
  / G4 spawn 可走(已注册场景追加消费端 patrol.validate_spawn_walkable 直连=
  票 172 链双口径) / G5 航点全可走(带外 0,177 探针③同口径);横坡/z_max/
  可走面积=advisory 指标不硬门。
衔接面:消费端函数直连复用(scene_l0.load_ground_terrain / patrol.validate_spawn_
walkable / cull_ground_hulls 预览)——onboarding 判定=运行时行为,无第二实现漂移面。
栅格可走式与 patrol.validate_spawn_walkable 同式内联(--pkg 模式无场景名时用)。

用法:
  python onboard_scene.py --scene hautefort_scan --in-place
  python onboard_scene.py --pkg <路径> --out <报告目录>
退出码: 0=全门 PASS / 1=有门 FAIL / 2=用法或装载错误。
全 CPU 零 GPU 零训练;产品代码零触碰(产物=包内 recipe.json+onboarding_report.json+md)。
"""
import argparse
import datetime
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
BACKEND = REPO / "code" / "platform" / "backend"
M4P = BACKEND / "app" / "runners" / "assets" / "m4_platform"
sys.path.insert(0, str(BACKEND))
sys.path.insert(0, str(M4P))  # env_scene 同目录裸导入约定(见 t177 探针;本工具不建世界,保持路径一致)

from app.runners.assets.m4_platform import scene_l0  # noqa: E402
from app.services.patrol import PatrolError, scenes_root, validate_spawn_walkable  # noqa: E402

DATA_128B_HARD = ("res", "lo", "hi", "nrow", "ncol", "z_max", "heights", "src")  # scene_l0.load_ground_terrain 同键面
COVERAGE_MARGIN_M = 3.0  # 177 探针①:活动域 bbox∪航点±3 ⊆ 覆盖域


def md5_of(p: Path) -> str:
    h = hashlib.md5()
    h.update(p.read_bytes())
    return h.hexdigest()


def load_json(p: Path):
    return json.loads(p.read_text(encoding="utf-8"))


# —— 栅格可走:与 app/services/patrol.validate_spawn_walkable 同式内联(--pkg 模式无场景名) ——
def grid_ok(walk: np.ndarray, res: float, x0: float, y0: float, x: float, y: float) -> bool:
    ix, iy = int((x - x0) / res), int((y - y0) / res)
    return 0 <= ix < walk.shape[1] and 0 <= iy < walk.shape[0] and bool(walk[iy, ix])


def load_walk_grid(npz_path: Path):
    z = np.load(npz_path, allow_pickle=False)
    return z["walk"], float(z["meta_res"]), float(z["meta_x0"]), float(z["meta_y0"])


def load_terrain_pkg(npz_path: Path) -> dict | None:
    """128b 直读(包路径版;键面=scene_l0.load_ground_terrain 同集)。"""
    if not npz_path.is_file():
        return None
    z = np.load(npz_path)
    missing = [k for k in DATA_128B_HARD if k not in z]
    if missing:
        return {"schema_fail": missing}
    nrow, ncol = int(z["nrow"]), int(z["ncol"])
    if z["heights"].shape != (nrow, ncol):
        return {"schema_fail": ["heights shape"]}
    return {"res": float(z["res"]), "lo": np.asarray(z["lo"], float), "hi": np.asarray(z["hi"], float),
            "nrow": nrow, "ncol": ncol, "z_max": float(z["z_max"]), "heights": z["heights"],
            "src": z["src"], "note": str(z["note"]) if "note" in z else "",
            "extra_keys": [k for k in z.keys() if k not in DATA_128B_HARD]}


def terrain_z(gt: dict, x: float, y: float) -> float:
    return float(scene_l0.ground_z_at(gt, x, y))


def slope_deg_at(gt: dict, x: float, y: float) -> float | None:
    """advisory:terrain 高度场中心差分坡度(格距=res)。"""
    res, lo = gt["res"], gt["lo"]
    zc = terrain_z(gt, x, y)
    zx1, zx0 = terrain_z(gt, x + res, y), terrain_z(gt, x - res, y)
    zy1, zy0 = terrain_z(gt, x, y + res), terrain_z(gt, x, y - res)
    gx, gy = (zx1 - zx0) / (2 * res), (zy1 - zy0) / (2 * res)
    if not all(math.isfinite(v) for v in (zc, gx, gy)):
        return None
    return math.degrees(math.hypot(gx, gy))


def onboard(pkg: Path, scene_name: str | None) -> dict:
    rep: dict = {"tool": "tools/scan_pipeline/onboard_scene.py(票 188)",
                 "at": datetime.datetime.now().isoformat(timespec="seconds"),
                 "pkg": str(pkg), "scene": scene_name, "registered": scene_name is not None}
    gates: list[dict] = []
    calib: dict = {}

    # —— G1 四件套完整性 ——
    need = {"dog_loop.json": pkg / "dog_loop.json", "coverage_walk.npz": pkg / "coverage_walk.npz",
            "coverage_patrol.json": pkg / "coverage_patrol.json", "ground_terrain.npz": pkg / "ground_terrain.npz",
            "meta.json": pkg / "meta.json"}
    have_visual = any((pkg / n).is_file() for n in ("visual.glb", "visual.ply"))
    missing = [k for k, p in need.items() if not p.is_file()]
    if not have_visual:
        missing.append("visual.glb|visual.ply")
    gates.append({"id": "G1", "name": "四件套完整性", "ok": not missing,
                  "detail": (f"缺 {missing}" if missing else "dog_loop/coverage_walk/coverage_patrol/ground_terrain/meta/visual 齐")})
    if missing:
        rep["gates"] = gates
        return rep  # 后续门无输入,短路(G2 依赖 terrain,G4/G5 依赖 dog_loop)

    loop = load_json(pkg / "dog_loop.json")
    patrol_json = load_json(pkg / "coverage_patrol.json")
    spawn = loop.get("spawn_enu")
    wps_loop = loop.get("waypoints_enu") or []
    wps_patrol = patrol_json.get("waypoints_enu") or []

    # —— G2 ground_terrain 128b schema(消费端键面;已注册场景走 scene_l0 直连) ——
    gt = load_terrain_pkg(pkg / "ground_terrain.npz")
    consumer_gt = None
    g2_note = ""
    if scene_name is not None:
        try:
            consumer_gt = scene_l0.load_ground_terrain(scene_name)
            gt = {**gt, **{k: consumer_gt[k] for k in ("res", "lo", "hi", "nrow", "ncol", "z_max", "heights", "src", "note")}}
            g2_note = "scene_l0.load_ground_terrain 直连 OK"
        except Exception as e:  # FileNotFoundError/ValueError=消费端拒绝
            gates.append({"id": "G2", "name": "ground_terrain 128b schema", "ok": False,
                          "detail": f"消费端拒绝: {e}"})
            rep["gates"] = gates
            return rep
    if gt is None or "schema_fail" in gt:
        gates.append({"id": "G2", "name": "ground_terrain 128b schema", "ok": False,
                      "detail": f"缺键/坏形: {gt.get('schema_fail') if gt else '文件缺失'}"})
        rep["gates"] = gates
        return rep
    gates.append({"id": "G2", "name": "ground_terrain 128b schema", "ok": True,
                  "detail": f"res={gt['res']} nrow×ncol={gt['nrow']}×{gt['ncol']} z_max={gt['z_max']:.3f} {g2_note}".strip()})

    # —— G3 活动域覆盖(运行时契约面=spawn∪dog_loop 环线 ±3m ⊆ 云足迹域;177 探针①口径) ——
    #   coverage_patrol 航线自带 fallback 语义(mode/fallback_reason),其域溢出=advisory;
    #   terrain 网格域溢出=advisory(消费端 ground_z_at 域外=0 兜底面);
    #   仅 dog_loop 显式 l0_ground=terrain 时 terrain 域溢出升级硬门(hfield 即地面)。
    walk, wres, wx0, wy0 = load_walk_grid(pkg / "coverage_walk.npz")
    act: list[list[float]] = ([spawn[:2]] if spawn else []) + [[float(a), float(b)] for a, b, *_ in wps_loop]
    act_patrol = [[float(a), float(b)] for a, b, *_ in wps_patrol]
    lo, hi = gt["lo"], gt["hi"]
    w_lo = [wx0, wy0]
    w_hi = [wx0 + walk.shape[1] * wres, wy0 + walk.shape[0] * wres]
    out_dom = [[round(x, 2), round(y, 2)] for x, y in act
               if not (w_lo[0] - COVERAGE_MARGIN_M <= x <= w_hi[0] + COVERAGE_MARGIN_M
                       and w_lo[1] - COVERAGE_MARGIN_M <= y <= w_hi[1] + COVERAGE_MARGIN_M)]
    t_out = [[round(x, 2), round(y, 2)] for x, y in act
             if not (lo[0] - COVERAGE_MARGIN_M <= x <= hi[0] + COVERAGE_MARGIN_M
                     and lo[1] - COVERAGE_MARGIN_M <= y <= hi[1] + COVERAGE_MARGIN_M)]
    pat_out = [[round(x, 2), round(y, 2)] for x, y in act_patrol
               if not (w_lo[0] - COVERAGE_MARGIN_M <= x <= w_hi[0] + COVERAGE_MARGIN_M
                       and w_lo[1] - COVERAGE_MARGIN_M <= y <= w_hi[1] + COVERAGE_MARGIN_M)]
    terrain_declared = loop.get("l0_ground") == "terrain"
    g3_ok = not out_dom and not (terrain_declared and t_out)
    g3_detail = (f"活动域(契约面) {len(act)} 点:足迹域外 {len(out_dom)}"
                 f",terrain 域外 {len(t_out)}({('l0_ground=terrain 硬门' if terrain_declared else 'l0 未声明→z=0 兜底面 advisory')})"
                 f";coverage_patrol 航线域外 {len(pat_out)}/{len(act_patrol)}(advisory,fallback 语义)")
    if out_dom:
        g3_detail += f" 契约面域外样例: {out_dom[:5]}"
    gates.append({"id": "G3", "name": "活动域覆盖(±3m)", "ok": g3_ok, "detail": g3_detail})

    # —— G4/G5 栅格可走(spawn+航点;已注册场景 spawn 加消费端直连) ——
    g4 = {"id": "G4", "name": "spawn 可走"}
    if spawn is None:
        g4["ok"], g4["detail"] = False, "dog_loop.spawn_enu 缺失"
    else:
        sx, sy = float(spawn[0]), float(spawn[1])
        ok_grid = grid_ok(walk, wres, wx0, wy0, sx, sy)
        gz = terrain_z(gt, sx, sy)
        consumer_line = ""
        if scene_name is not None:
            try:
                validate_spawn_walkable(scene_name, spawn)
                consumer_line = " | validate_spawn_walkable 直连 PASS"
            except PatrolError as e:
                consumer_line = f" | 消费端拒绝: {e}"
                ok_grid = False
        g4["ok"] = ok_grid
        g4["detail"] = f"spawn ({sx:.2f},{sy:.2f}) 栅格{'可走' if ok_grid else '拒绝'} ground_z={gz:.3f}{consumer_line}"
    gates.append(g4)

    def wp_check(wps: list) -> tuple[int, list[str]]:
        bad = []
        for i, wp in enumerate(wps):
            x, y = float(wp[0]), float(wp[1])
            if not grid_ok(walk, wres, wx0, wy0, x, y):
                bad.append(f"#{i}({x:.1f},{y:.1f})")
        return len(wps) - len(bad), bad

    ok_l, bad_l = wp_check(wps_loop)
    gates.append({"id": "G5", "name": "航点全可走", "ok": not bad_l,
                  "detail": f"loop {ok_l}/{len(wps_loop)} 带外" + (f": {bad_l[:6]}" if bad_l else " 0")})

    # —— advisory:定标数(非硬门) ——
    cells = int(np.count_nonzero(walk))
    area = cells * wres * wres
    span = (walk.shape[0] * wres) * (walk.shape[1] * wres)
    slopes = [s for s in (slope_deg_at(gt, float(wp[0]), float(wp[1])) for wp in wps_loop) if s is not None]
    calib.update({
        "walkable": {"cells": cells, "res_m": wres, "area_m2": round(area, 1),
                     "grid_ratio": round(cells / max(1, walk.size), 3), "extent_area_m2": round(span, 1)},
        "l0_mode": {"terrain_loadable": True, "recommended": "terrain",
                    "note": "ground_terrain 128b 可载→terrain;mesh 场景/室内小场景由运行时缺省兜底"},
        "slope_advisory_deg": {"max": round(max(slopes), 1) if slopes else None,
                               "p90": round(float(np.percentile(slopes, 90)), 1) if slopes else None,
                               "note": "advisory 不硬门(181:走廊横坡≤6° 为观察值非普适闸门;策略可走性归 179/181 域)"},
        "patrol_plan": {"mode": patrol_json.get("mode"), "fallback_reason": patrol_json.get("fallback_reason"),
                        "n_waypoints": len(wps_patrol), "note": "scan_route=扫描航迹实走覆盖路径(177 刀 3 口径)"},
        "terrain_domain": {"out_count": len(t_out), "grid": f"{gt['nrow']}×{gt['ncol']}@{gt['res']}m",
                           "note": "域外点运行时 ground_z=0 兜底面(消费端语义);l0_ground=terrain 声明场景升级硬门"},
        "patrol_route_domain": {"out_count": len(pat_out), "n_waypoints": len(act_patrol),
                                "note": "coverage_patrol 航线足迹域溢出(advisory);coverage 模式自带 fallback(扫航迹回退)语义"},
    })

    # —— 配方推荐(recipe) ——
    cull_line = ""
    if scene_name is not None:
        try:
            objs = scene_l0.collision_obj_paths(scene_name)  # 绝对 Path 列表,cull 直用
            kept, culled = scene_l0.cull_ground_hulls(objs, gt)
            cull_line = f"cull 预览 {len(culled)}/{len(kept) + len(culled)} 地面型凸包可剔"
        except Exception as e:  # noqa: BLE001 — cull 预览失败不阻 onboarding,如实注记
            cull_line = f"cull 预览跳过({e.__class__.__name__})"
    rec = {
        "l0_ground": {"recommended": "terrain", "in_registry": loop.get("l0_ground"),
                      "agree": loop.get("l0_ground") == "terrain",
                      "note": "未声明场景运行时按缺省(127 口径)——建议显式写入"},
        "cull_ground_hulls": {"recommended": True, "in_registry": loop.get("cull_ground_hulls"),
                              "note": cull_line or "混合世界=街面归 terrain,凸包近似鼓包不进脚底(票 131 教训)"},
        "patrol_plan": {"mode": patrol_json.get("mode") or "loop",
                        "fallback": patrol_json.get("fallback_reason")},
        "lidar_preset": {"default": "2D 线扫(174 现役档)",
                         "offline_mapping": "offline_only 48×720@2Hz 12m(174/176 冻结参数)",
                         "online_3d": "no-go(169)"},
        "policy_note": "策略域边界(181):直段地平线>10m 超纠偏带宽,航点建议曲率连续;转体态侧翻域=175 挂账",
    }
    rep["gates"] = gates
    rep["calibration"] = calib
    rep["recipe"] = rec
    rep["pre_registered"] = pre_registered_template()
    rep["pass"] = all(g["ok"] for g in gates)
    return rep


def pre_registered_template() -> dict:
    """预注册验收模板(177 刀 4 口径冻结,fill-in 前 A/B 不预跑)。"""
    return {
        "ab_walk_gate": {
            "protocol": "同 spawn+同航点 A/B:原在役场景 vs 新场景,同策略同预算",
            "judge": "fall 签名同族→策略域判责(非场景面);nav_completed 双 completed 且终点差 ≤10cm=场景面可走",
            "source": "票 177 刀 4 E2E 判责口径(终点差 1cm 实证)",
        },
        "e2e_checklist": [
            "场景清单命中(GET /scenes glb/spawn_enu/has_coverage)",
            "start spawn 可走校验通过(票 172 链)",
            "雷达页 glb 装载 glbLoaded=true",
            "WS 推流(遥测/扫描帧)通",
            "点云地形图面板建图(格数/z 带/覆盖%)",
            "轨迹零扰动收据(扫描源场景,array_equal 口径)",
        ],
    }


def to_md(rep: dict) -> str:
    L = [f"# Onboarding 报告 · {rep.get('scene') or rep.get('pkg')}", "",
         f"- 工具: {rep['tool']}", f"- 时间: {rep['at']}", f"- 模式: {'已注册(--scene)' if rep.get('registered') else '包路径(--pkg,注册前预检)'}",
         f"- 结论: **{'PASS' if rep.get('pass') else 'FAIL'}**", "", "## 闸门", ""]
    for g in rep.get("gates", []):
        L.append(f"- [{'x' if g['ok'] else ' '}] **{g['id']} {g['name']}** — {g['detail']}")
    c = rep.get("calibration", {})
    if c:
        w = c.get("walkable", {})
        s = c.get("slope_advisory_deg", {})
        L += ["", "## 可走定标", "",
              f"- 可走格 {w.get('cells')} @ {w.get('res_m')}m = {w.get('area_m2')}m²(格占比 {w.get('grid_ratio')},网格域 {w.get('extent_area_m2')}m²)",
              f"- l0_mode 推荐: {c.get('l0_mode', {}).get('recommended')}",
              f"- 横坡 advisory: max {s.get('max')}° / p90 {s.get('p90')}°(不硬门)",
              f"- patrol_plan: mode={c.get('patrol_plan', {}).get('mode')} wp={c.get('patrol_plan', {}).get('n_waypoints')}"]
    r = rep.get("recipe", {})
    if r:
        L += ["", "## 配方推荐", ""]
        for k in ("l0_ground", "cull_ground_hulls", "patrol_plan", "lidar_preset"):
            L.append(f"- **{k}**: {json.dumps(r.get(k), ensure_ascii=False)}")
        L.append(f"- 策略注记: {r.get('policy_note')}")
    p = rep.get("pre_registered", {})
    if p:
        L += ["", "## 预注册验收模板(E2E 前冻结,fill-in 后回填)", "",
              f"- A/B 判责: {p['ab_walk_gate']['protocol']}", f"- 判据: {p['ab_walk_gate']['judge']}", "", "E2E checklist:", ""]
        L += [f"- [ ] {it}" for it in p["e2e_checklist"]]
    return "\n".join(L) + "\n"


def main() -> int:
    ap = argparse.ArgumentParser(description="票 188 新场景 onboarding 流水线")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--scene", help="已注册场景名(assets/scenes/<name>;消费端直连可用)")
    src.add_argument("--pkg", help="场景包路径(注册前预检)")
    out = ap.add_mutually_exclusive_group(required=True)
    out.add_argument("--in-place", action="store_true", help="报告落包内(recipe.json/onboarding_report.json+md)")
    out.add_argument("--out", help="报告落指定目录(旁路,不触包)")
    a = ap.parse_args()

    pkg = (scenes_root() / a.scene) if a.scene else Path(a.pkg)
    if not pkg.is_dir():
        print(f"[onboard] 包不存在: {pkg}", file=sys.stderr)
        return 2
    try:
        rep = onboard(pkg, a.scene)
    except Exception as e:  # noqa: BLE001
        print(f"[onboard] 装载失败: {e.__class__.__name__}: {e}", file=sys.stderr)
        return 2

    outdir = pkg if a.in_place else Path(a.out)
    outdir.mkdir(parents=True, exist_ok=True)
    name = a.scene or pkg.name
    (outdir / "recipe.json").write_text(json.dumps(rep.get("recipe", {}), ensure_ascii=False, indent=1), encoding="utf-8")
    (outdir / f"onboarding_report_{name}.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    (outdir / f"onboarding_report_{name}.md").write_text(to_md(rep), encoding="utf-8")

    for g in rep.get("gates", []):
        print(f"{'PASS' if g['ok'] else 'FAIL'} {g['id']} {g['name']} — {g['detail']}")
    print(f"[onboard] {name}: {'PASS' if rep.get('pass') else 'FAIL'} → {outdir}")
    return 0 if rep.get("pass") else 1


if __name__ == "__main__":
    sys.exit(main())
