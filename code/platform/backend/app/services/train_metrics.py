"""票 113.1 训练实时遥测：progress.csv 1Hz 采样 → 进程内 TelemetryHub（不进 DB/outbox）。

指标面（列自适应：velocity 9 列 / 票 88 起 7 列 / v1 旧 5 列）：
- reward = ep_rew_mean（旧 5 列 CSV 缺列 → None，前端如实注）
- 步频 = steps / t_s（steps 列缺席 → None；velocity profile 由 train_velocity 写入）
- 跌倒计数 = fall_count（列缺席 → None；不按窗口 fall_rate 折算累计值=口径诚实）
- 跟踪 RMS = (1 - mean_progress) × 0.5（reward.py tracking_quality 逆映射，两 profile 同口径）

发布通道复用 TelemetryHub（telemetry_bridge 同一进程内中枢，/ws/tasks/{id}/telemetry
端点送出；样本 kind="train_metrics" 区别于无人机 trace 样本）。运行中任务才有流；
历史曲线由前端从 rows 数组整体替换累积——发布不落库，不参与 /ws/events 回放
（1Hz 落 outbox 会再造票 41 事件洪泛，见模块头注记）。
"""
import asyncio
import csv
import io
from pathlib import Path

from app.services.telemetry_bridge import TelemetryHub

# 1Hz = 票面「低频推」节拍；CSV 本体 ~30s/行（SuccessRateCB.log_every_s=30），
# 采样间隔内的样本携带最新行（值平坦属训练侧写入节拍，非发布缺陷）。
POLL_INTERVAL_S = 1.0
# 行上限：30s/行 × 720 = 6h 训练窗全覆盖；超出按末窗截断（曲线只画末 6h）。
MAX_ROWS = 720


def parse_progress_csv(text: str) -> list[dict]:
    """列自适应解析 progress.csv（9/7/5 列均兼容）；坏行跳过不抛。

    行结构 = {t, ep, success, fall_rate, quality, reward, loss, steps, fall_count,
              track_rms, step_rate}（派生两列见模块头注记）。
    """
    lines = [l for l in text.strip().splitlines() if l.strip()]
    if len(lines) < 2:
        return []
    header = next(csv.reader(io.StringIO(lines[0])), None)
    if not header:
        return []
    rows: list[dict] = []
    for line in lines[1:]:
        vals = next(csv.reader(io.StringIO(line)), None)
        if vals is None or len(vals) != len(header):
            continue
        rec = dict(zip(header, vals))

        def _f(key: str) -> float | None:
            v = rec.get(key)
            try:
                return float(v) if v not in (None, "") else None
            except (TypeError, ValueError):
                return None

        def _i(key: str) -> int | None:
            v = _f(key)
            return None if v is None else int(v)

        try:
            row = {
                "t": _f("t_s") or 0.0,
                "ep": int(_f("episodes") or 0),
                "success": _f("success_rate") or 0.0,
                "fall_rate": _f("fall_rate") or 0.0,
                "quality": _f("mean_progress") or 0.0,
                "reward": _f("ep_rew_mean"),
                "loss": _f("loss"),
                "steps": _i("steps"),
                "fall_count": _i("fall_count"),
            }
        except (TypeError, ValueError):
            continue
        # 派生：跟踪 RMS（tracking_quality 逆映射）与步频（steps/t_s）
        row["track_rms"] = round((1.0 - row["quality"]) * 0.5, 4)
        row["step_rate"] = None if row["steps"] is None or row["t"] <= 0 else round(row["steps"] / row["t"], 1)
        rows.append(row)
    return rows


def latest_metrics(rows: list[dict]) -> dict:
    """末行快照（chips 直读；rows 空 → {}）。"""
    if not rows:
        return {}
    r = rows[-1]
    return {
        "t_s": r["t"],
        "episodes": r["ep"],
        "success_rate": r["success"],
        "fall_rate": r["fall_rate"],
        "reward": r["reward"],
        "step_rate": r["step_rate"],
        "fall_count": r["fall_count"],
        "track_rms": r["track_rms"],
    }


async def watch_train_metrics(
    task_id: str, csv_path: Path, hub: TelemetryHub, stop: asyncio.Event
) -> None:
    """1Hz 采样循环：全量读 csv（文件 KB 级）→ 样本发布到 hub（kind=train_metrics）。

    文件缺席（训练未落第一行）静默；停止经 stop Event（runner finally 置位）。
    """
    while not stop.is_set():
        try:
            text = csv_path.read_text(encoding="utf-8", errors="replace")
        except OSError:
            text = ""
        rows = parse_progress_csv(text)
        if rows:
            hub.publish(
                task_id,
                {
                    "kind": "train_metrics",
                    "rows": rows[-MAX_ROWS:],
                    "latest": latest_metrics(rows),
                },
            )
        try:
            await asyncio.wait_for(stop.wait(), timeout=POLL_INTERVAL_S)
        except asyncio.TimeoutError:
            continue
