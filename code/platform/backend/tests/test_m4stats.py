"""票88 m4stats 聚合端点纯逻辑：progress/log CSV 解析（旧 5 列/新 7 列自适应、空串→null）
+ 票 112.2.1 实验管理（notes 边车 / 超参透出 / 检索）。"""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

BACKEND = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("m4stats_mod", BACKEND / "app" / "api" / "m4stats.py")
m4stats = importlib.util.module_from_spec(spec)
sys.modules["m4stats_mod"] = m4stats
spec.loader.exec_module(m4stats)


def test_read_progress_legacy_5col(tmp_path):
    p = tmp_path / "progress.csv"
    p.write_text("t_s,episodes,success_rate,fall_rate,mean_progress\n"
                 "1.6,1,0.0,1.0,0.0\n31.6,231,0.0,0.24,0.134\n", encoding="utf-8")
    cols, rows = m4stats._read_progress(p)
    assert cols == ["t_s", "episodes", "success_rate", "fall_rate", "mean_progress"]
    assert rows[1] == [31.6, 231.0, 0.0, 0.24, 0.134]


def test_read_progress_ticket88_7col_with_blank(tmp_path):
    """票88 新列：首个 rollout 前无值写空串 → 解析为 None（前端断线点）。"""
    p = tmp_path / "progress.csv"
    p.write_text("t_s,episodes,success_rate,fall_rate,mean_progress,ep_rew_mean,loss\n"
                 "5.0,10,0.1,0.9,0.05,,\n35.0,240,0.5,0.2,0.4,1.234,0.01234\n", encoding="utf-8")
    cols, rows = m4stats._read_progress(p)
    assert cols[-2:] == ["ep_rew_mean", "loss"]
    assert rows[0][-2:] == [None, None]
    assert rows[1][-2:] == [1.234, 0.01234]


def test_read_progress_empty_and_garbage(tmp_path):
    assert m4stats._read_progress(tmp_path / "missing.csv") == ([], [])
    p = tmp_path / "empty.csv"
    p.write_text("a,b\n", encoding="utf-8")
    assert m4stats._read_progress(p) == ([], [])


def test_gateway_log_schema_ticket88():
    """刀2 回放契约：gateway log.csv 旧前缀不变 + 新列尾追加（基座完整位姿）。

    gateway.py 依赖 mujoco（code/.venv 才有，backend venv 无）——AST 抽 ARTIFACT_HEADer 常量，不导入。
    """
    import ast

    src = (BACKEND.parent.parent / "m4" / "gateway.py").read_text(encoding="utf-8")
    tree = ast.parse(src)

    def ev(node):  # 支持常量列表与其 + 拼接（ARTIFACT_HEADER = [旧列] + [q 列] + [新列]）
        if isinstance(node, ast.List):
            return [ast.literal_eval(e) for e in node.elts]
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
            return ev(node.left) + ev(node.right)
        return ast.literal_eval(node)

    cols = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "ARTIFACT_HEADER" for t in node.targets):
            cols = ev(node.value)
    assert cols, "gateway.py 未找到 ARTIFACT_HEADER 常量"
    assert cols[:6] == ["t", "cmd_vx", "est_vx", "base_z", "tilt_deg", "progress"], "旧 6 列前缀必须不变（旧 CSV 消费方兼容）"
    assert cols[6:18] == [f"q{i}" for i in range(12)]
    assert cols[18:26] == ["cmd_vy", "cmd_wyaw", "base_x", "base_y", "quat_w", "quat_x", "quat_y", "quat_z"]
    assert cols[26:] == ["fc0", "fc1", "fc2", "fc3"], "足接触列（步态图数据源）"


# ---- 票 112.2.1 实验管理：notes 边车 + 超参透出 + 检索 ----

def _mk_run(base: Path, name: str, meta: dict | None = None, notes: dict | None = None) -> Path:
    d = base / name
    d.mkdir(parents=True)
    (d / "progress.csv").write_text(
        "t_s,episodes,success_rate,fall_rate,mean_progress\n1.0,1,0.5,0.5,0.2\n", encoding="utf-8")
    if meta is not None:
        (d / "train_meta.json").write_text(json.dumps(meta), encoding="utf-8")
    if notes is not None:
        (d / "run_notes.json").write_text(json.dumps(notes), encoding="utf-8")
    return d


def test_notes_roundtrip_and_defaults(tmp_path):
    """写 → 读回（局部更新合并）+ 缺文件默认 + 坏 JSON 容忍。"""
    d = _mk_run(tmp_path, "r1")
    assert m4stats._read_notes(d) == {"label": None, "tags": [], "note": None, "updated_at": None}
    (d / "run_notes.json").write_text("{broken", encoding="utf-8")
    assert m4stats._read_notes(d)["label"] is None

    cur = m4stats._read_notes(d)
    from app.api.m4stats import RunNotesIn
    merged = m4stats._merge_notes(cur, RunNotesIn(label="nav4 终局", tags=["环线", "lin_frame"]))
    m4stats._write_notes(d, merged)
    back = m4stats._read_notes(d)
    assert back["label"] == "nav4 终局" and back["tags"] == ["环线", "lin_frame"]
    assert back["updated_at"] == merged["updated_at"]

    # 局部更新：只改 note，label/tags 保持
    merged2 = m4stats._merge_notes(back, RunNotesIn(note="6 圈走通"))
    assert merged2["label"] == "nav4 终局" and merged2["tags"] == ["环线", "lin_frame"]
    assert merged2["note"] == "6 圈走通"


def test_notes_validation(tmp_path):
    from fastapi import HTTPException

    from app.api.m4stats import RunNotesIn
    base = {"label": None, "tags": [], "note": None, "updated_at": None}
    with pytest.raises(HTTPException) as e:
        m4stats._merge_notes(base, RunNotesIn(label="x" * 65))
    assert e.value.status_code == 422
    with pytest.raises(HTTPException):
        m4stats._merge_notes(base, RunNotesIn(tags=["t" * 25]))  # 单标签超长
    with pytest.raises(HTTPException):
        m4stats._merge_notes(base, RunNotesIn(tags=[f"t{i}" for i in range(9)]))  # 超 8 个
    ok = m4stats._merge_notes(base, RunNotesIn(tags=["a", "a", " ", "b"]))  # 去重 + 空白丢弃
    assert ok["tags"] == ["a", "b"]
    stripped = m4stats._merge_notes(base, RunNotesIn(label="  "))  # 空白 label → null
    assert stripped["label"] is None


def test_run_summary_hyper_and_query(tmp_path):
    """票 112.2.1：超参表从 train_meta 透出 + ?q= 检索命中 name/label/tags。"""
    meta = {"robot": "b2", "steps": 3000000, "seed": 0, "learning_rate": 3e-4,
            "feature_probs": {"flat": 1.0}, "reward": {"w_track_lin": 1.5, "lin_frame": "body"},
            "dr": {"friction": [0.5, 1.25], "mass": None}}
    _mk_run(tmp_path, "m4_vel_b2_nav4", meta=meta,
            notes={"label": "环线终局", "tags": ["lin_frame"], "note": None, "updated_at": "t"})
    _mk_run(tmp_path, "m4_vel_b2_nav1")
    s = m4stats._run_summary("platform", "velocity", tmp_path / "m4_vel_b2_nav4")
    assert s["hyper"]["seed"] == 0 and s["hyper"]["reward"]["lin_frame"] == "body"
    assert s["label"] == "环线终局" and s["tags"] == ["lin_frame"]
    s_old = m4stats._run_summary("platform", "velocity", tmp_path / "m4_vel_b2_nav1")
    assert s_old["hyper"]["seed"] is None and s_old["tags"] == []  # 旧 run 无 meta 键容忍

    assert m4stats._match_query(s, "nav4")          # name
    assert m4stats._match_query(s, "环线")           # label
    assert m4stats._match_query(s, "LIN_FRAME")     # tag 大小写不敏感
    assert not m4stats._match_query(s, "不存在词")
    assert m4stats._match_query(s_old, "nav1")
