"""票92:yolo 训练完成自动刷新缺陷报告——单例共享 + refresh_ready_scenes 场景隔离 + runner 挂钩。

背景:缺陷报告(/api/defects/report)只认检出缓存,此前缓存仅「编辑器手点检出」填充——
用户训完 yolo 看不到报告。修法=runner 训练完以最新 best.pt 重跑 defect_demo 场景检出,
写回进程级单例缓存(api 与 runner 共用)。
"""

import uuid
from pathlib import Path

import app.runners.yolo_finetune as yf
from app.services.defects import DefectService, defect_service


def test_api_and_runner_share_singleton():
    """api/defects 的检出缓存与 runner 刷新写的是同一份(报告页立即可见)。"""
    from app.api.defects import _service

    assert _service is defect_service
    assert isinstance(_service, DefectService)


def _make_demo(root: Path, scene: str) -> Path:
    demo = root / "assets" / "scenes" / scene / "defect_demo"
    demo.mkdir(parents=True)
    (demo / "manifest.json").write_text('{"photos": [], "instances": []}', encoding="utf-8")
    return demo


async def test_refresh_ready_scenes_iterates_and_isolates(tmp_path: Path, monkeypatch):
    """逐 defect_demo 场景刷新;单场景失败只记 reason 不拖垮其余;refresh=True 传透。"""
    _make_demo(tmp_path, "scene_a")
    _make_demo(tmp_path, "scene_b")
    (tmp_path / "assets" / "scenes" / "empty").mkdir()  # 无 defect_demo → 不参与

    svc = DefectService()
    calls: list[tuple[str, bool]] = []

    async def _noop():
        return None

    def fake_detect(root, scene, weights=None, refresh=False):
        calls.append((scene, refresh))
        if scene == "scene_b":
            raise RuntimeError("boom")
        return {"totals": {"crack": 1}, "model": "m.pt"}

    monkeypatch.setattr(svc, "detect", fake_detect)
    out = svc.refresh_ready_scenes(tmp_path)
    assert calls == [("scene_a", True), ("scene_b", True)]
    assert out == {
        "scene_a": {"ok": True, "totals": {"crack": 1}, "model": "m.pt"},
        "scene_b": {"ok": False, "reason": "boom"},
    }


def _fake_ctx(tokens: list[str]):
    class _Ctx:
        def __init__(self):
            self.task_id = uuid.uuid4()
            self.params: dict = {}
            self.resource_tokens = tokens
            self.lines: list[str] = []
            self.artifacts: list[str] = []

        async def log(self, message: str, level: str = "info") -> None:
            self.lines.append(message)

        async def progress(self, value: float, stage: str | None = None) -> None:
            return None

        async def artifact(self, path: str, size: int, kind: str = "file") -> None:
            self.artifacts.append(path)

    return _Ctx()


async def test_runner_refreshes_report_after_training(tmp_path: Path, monkeypatch):
    """训练命令跑完且 best.pt 落地 → 以新权重刷新缺陷报告(写日志,失败不爆炸)。"""
    # 场景包:demo + 数据集 data.yaml(参数校验用)
    _make_demo(tmp_path, "kannonzaki")
    data = tmp_path / "ds"
    data.mkdir()
    (data / "data.yaml").write_text("train: .\n", encoding="utf-8")
    # 预置训练产物 best.pt(runner 只 check is_file)
    best_dir = tmp_path / "code" / "yolo" / "runs" / "fixed"
    (best_dir / "weights").mkdir(parents=True)
    (best_dir / "weights" / "best.pt").write_bytes(b"fake")

    ctx = _fake_ctx(["gpu"])
    ctx.params = {"dataset": str(data), "epochs": 5}
    monkeypatch.setattr(yf, "RUNS_REL", Path("code") / "yolo" / "runs")

    async def _fake_run_command(ctx, argv, timeout_s=0):
        # 模拟训练脚本产物:写到 run_dir(run 目录名=task_id)
        rd = tmp_path / "code" / "yolo" / "runs" / str(ctx.task_id)
        (rd / "weights").mkdir(parents=True, exist_ok=True)
        (rd / "weights" / "best.pt").write_bytes(b"new-weights")
        return 0

    monkeypatch.setattr(yf, "run_command", _fake_run_command)

    refreshed: list[Path] = []

    def fake_refresh(root: Path):
        refreshed.append(root)
        return {"kannonzaki": {"ok": True, "totals": {"crack": 2}, "model": "new-weights"}}

    monkeypatch.setattr(defect_service, "refresh_ready_scenes", fake_refresh)

    class _S:
        project_root_win = str(tmp_path)

    monkeypatch.setattr(yf, "get_settings", lambda: _S)

    await yf.run_yolo_finetune(ctx)

    assert refreshed == [tmp_path]
    assert any("缺陷报告已刷新" in l for l in ctx.lines)
    assert any(l.endswith("best.pt") for l in ctx.artifacts)


async def test_runner_refresh_failure_logged_not_raised(tmp_path: Path, monkeypatch):
    """报告刷新失败(如无 GPU/无 demo)→ 记日志,训练任务本身照常 done。"""
    data = tmp_path / "ds"
    data.mkdir()
    (data / "data.yaml").write_text("train: .\n", encoding="utf-8")

    ctx = _fake_ctx(["gpu"])
    ctx.params = {"dataset": str(data), "epochs": 5}

    async def _fake_run_command(ctx, argv, timeout_s=0):
        rd = tmp_path / "code" / "yolo" / "runs" / str(ctx.task_id)
        (rd / "weights").mkdir(parents=True, exist_ok=True)
        (rd / "weights" / "best.pt").write_bytes(b"new-weights")
        return 0

    monkeypatch.setattr(yf, "run_command", _fake_run_command)
    monkeypatch.setattr(yf, "RUNS_REL", Path("code") / "yolo" / "runs")

    def fake_refresh(root: Path):
        raise RuntimeError("CUDA OOM")

    monkeypatch.setattr(defect_service, "refresh_ready_scenes", fake_refresh)

    class _S:
        project_root_win = str(tmp_path)

    monkeypatch.setattr(yf, "get_settings", lambda: _S)

    await yf.run_yolo_finetune(ctx)  # 不抛
    assert any("刷新失败" in l or "失败" in l for l in ctx.lines)
