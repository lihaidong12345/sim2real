"""票 113.1 训练实时遥测测试：progress.csv 列自适应解析（9/7/5 列）/派生指标/1Hz 采样循环发布。"""
import asyncio

from app.services.telemetry_bridge import TelemetryHub
from app.services.train_metrics import (
    POLL_INTERVAL_S,
    latest_metrics,
    parse_progress_csv,
    watch_train_metrics,
)

HDR9 = "t_s,episodes,success_rate,fall_rate,mean_progress,ep_rew_mean,loss,steps,fall_count"
ROW9 = "12.5,40,0.55,0.20,0.72,3.141,0.0123,37500,8"
ROW9B = "15.0,44,0.60,0.15,0.80,3.500,0.0100,42000,8"


def test_parse_nine_columns():
    rows = parse_progress_csv(f"{HDR9}\n{ROW9}\n")
    assert len(rows) == 1
    r = rows[0]
    assert r["t"] == 12.5 and r["ep"] == 40
    assert r["reward"] == 3.141 and r["loss"] == 0.0123
    assert r["steps"] == 37500 and r["fall_count"] == 8
    # 步频 = steps / t_s
    assert r["step_rate"] == round(37500 / 12.5, 1)
    # 跟踪 RMS = (1-quality)×0.5（tracking_quality 逆映射）
    assert r["track_rms"] == round((1.0 - 0.72) * 0.5, 4)


def test_parse_seven_columns_no_steps():
    """票88 起 7 列（无 steps/fall_count）：步频/跌倒计数=None，reward 在。"""
    rows = parse_progress_csv(
        "t_s,episodes,success_rate,fall_rate,mean_progress,ep_rew_mean,loss\n"
        "10.0,20,0.5,0.25,0.6,2.0,\n"
    )
    assert len(rows) == 1
    r = rows[0]
    assert r["reward"] == 2.0
    assert r["steps"] is None and r["fall_count"] is None and r["step_rate"] is None
    assert r["track_rms"] == round((1.0 - 0.6) * 0.5, 4)


def test_parse_five_columns_v1_legacy():
    """v1 旧 5 列：reward/loss 缺列=None（监控侧如实降级），质量/RMS 同口径可得。"""
    rows = parse_progress_csv(
        "t_s,episodes,success_rate,fall_rate,mean_progress\n1.6,1,0.0,1.0,0.0\n"
    )
    assert len(rows) == 1
    r = rows[0]
    assert r["reward"] is None and r["loss"] is None
    assert r["steps"] is None and r["fall_count"] is None
    assert r["track_rms"] == 0.5  # quality=0 → RMS 上界


def test_parse_bad_rows_skipped_and_empty():
    assert parse_progress_csv("") == []
    assert parse_progress_csv("t_s,episodes\n") == []
    rows = parse_progress_csv(f"{HDR9}\n{ROW9}\nbad,row\n{ROW9B}\ncol1,col2\n")
    assert len(rows) == 2 and rows[1]["ep"] == 44


def test_latest_metrics_empty_and_tail():
    assert latest_metrics([]) == {}
    rows = parse_progress_csv(f"{HDR9}\n{ROW9}\n{ROW9B}\n")
    snap = latest_metrics(rows)
    assert snap["episodes"] == 44 and snap["reward"] == 3.5
    assert snap["step_rate"] == round(42000 / 15.0, 1)
    assert snap["fall_count"] == 8 and snap["track_rms"] == 0.1


async def test_watch_publishes_sample_at_1hz(tmp_path):
    csv_path = tmp_path / "progress.csv"
    csv_path.write_text(f"{HDR9}\n{ROW9}\n", encoding="utf-8")
    hub = TelemetryHub()
    stop = asyncio.Event()
    watcher = asyncio.create_task(watch_train_metrics("t1", csv_path, hub, stop))
    try:
        q = hub.subscribe("t1")
        sample = await asyncio.wait_for(q.get(), timeout=POLL_INTERVAL_S * 3)
        assert sample["kind"] == "train_metrics"
        assert sample["latest"]["episodes"] == 40
        assert sample["rows"][0]["step_rate"] == round(37500 / 12.5, 1)
        # 追加一行 → 下一拍样本反映新末行（1Hz 轮询=文件尾随）
        with open(csv_path, "a", encoding="utf-8") as f:
            f.write(ROW9B + "\n")
        sample2 = await asyncio.wait_for(q.get(), timeout=POLL_INTERVAL_S * 4)
        assert sample2["latest"]["episodes"] == 44
        assert len(sample2["rows"]) == 2
    finally:
        stop.set()
        watcher.cancel()
        await asyncio.gather(watcher, return_exceptions=True)


async def test_watch_silent_when_file_missing(tmp_path):
    """文件缺席（训练未落首行）→ 不发布、不抛；落首行后恢复发布。"""
    csv_path = tmp_path / "progress.csv"
    hub = TelemetryHub()
    stop = asyncio.Event()
    watcher = asyncio.create_task(watch_train_metrics("t2", csv_path, hub, stop))
    try:
        q = hub.subscribe("t2")
        with pytest_raises(asyncio.TimeoutError):
            await asyncio.wait_for(q.get(), timeout=POLL_INTERVAL_S * 2 + 0.3)
        csv_path.write_text(f"{HDR9}\n{ROW9}\n", encoding="utf-8")
        sample = await asyncio.wait_for(q.get(), timeout=POLL_INTERVAL_S * 3)
        assert sample["latest"]["episodes"] == 40
    finally:
        stop.set()
        watcher.cancel()
        await asyncio.gather(watcher, return_exceptions=True)


def pytest_raises(exc):
    import pytest

    return pytest.raises(exc)
