# 票90 刀2:YOLO11-seg 缺陷分割微调(平台后端 venv 本机 GPU;由 runners/yolo_finetune.py 拉起,
# 也可手动直跑)。progress.csv 列名对齐 m4stats 曲线口径(success_rate/fall_rate/mean_progress/
# ep_rew_mean/loss ← precision/(1-recall)/mAP50/mAP50-95/总损失),训练监控曲线 UI 零改动复用。
import argparse
import csv
import json
import time
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="YOLO 数据集目录(含 data.yaml)")
    ap.add_argument("--out", required=True, help="run 目录(progress.csv+weights 落这里)")
    ap.add_argument("--epochs", type=int, default=40)
    ap.add_argument("--model", default="yolo11s-seg.pt")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", default=0)
    args = ap.parse_args()

    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    from ultralytics import YOLO

    t0 = time.time()

    def _total_loss(trainer) -> float:
        # on_fit_epoch_end 时损失在 trainer.metrics 的 val/* 键(trainer.py:559 label_loss_items('val'));
        # loss_items/tloss 为 dict/tensor 的路径作兜底
        vals = [v for k, v in (trainer.metrics or {}).items() if k.startswith("val/") and isinstance(v, (int, float))]
        if vals:
            return float(sum(vals))
        for cand in (trainer.loss_items, getattr(trainer, "tloss", None)):
            if isinstance(cand, dict):
                dv = [v for v in cand.values() if isinstance(v, (int, float))]
                if dv:
                    return float(sum(dv))
            elif cand is not None and hasattr(cand, "sum"):
                try:
                    return float(cand.sum())
                except TypeError:
                    continue
        return 0.0

    def on_epoch(trainer):
        m = trainer.metrics or {}
        row = {
            "epoch": trainer.epoch,
            "episodes": trainer.epoch,
            "t_s": round(time.time() - t0, 1),
            "success_rate": m.get("metrics/precision(B)", 0.0),
            "fall_rate": 1.0 - m.get("metrics/recall(B)", 0.0),
            "mean_progress": m.get("metrics/mAP50(B)", 0.0),
            "ep_rew_mean": m.get("metrics/mAP50-95(M)", m.get("metrics/mAP50-95(B)", 0.0)),
            "loss": _total_loss(trainer),
        }
        new = not (out / "progress.csv").exists()
        with open(out / "progress.csv", "a", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(row))
            if new:
                w.writeheader()
            w.writerow(row)

    model = YOLO(args.model)
    model.add_callback("on_fit_epoch_end", on_epoch)
    model.train(
        data=str(Path(args.data) / "data.yaml"),
        epochs=args.epochs,
        imgsz=args.imgsz,
        device=args.device,
        project=str(out.parent),
        name=out.name,
        exist_ok=True,
        seed=0,
        verbose=True,
    )
    meta = {
        "profile": "yolo",
        "robot": args.model,
        "steps": args.epochs,
        "episodes": args.epochs,
        "dataset": str(args.data),
        "wall_time_s": round(time.time() - t0, 1),
    }
    (out / "train_meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    best = out / "weights" / "best.pt"
    print(f"[yolo] done best={best} exists={best.exists()}", flush=True)


if __name__ == "__main__":
    main()
