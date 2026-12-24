#!/usr/bin/env bash
# M3 真值指标生成（对新 ulog 跑 gt_metrics 并回拷证据）
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
EV_NAME=${M3_EV_NAME:-m3_ring_run3}
U=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
echo "ULG=$U"
python3 "$ROOT/code/m3/gt_metrics.py" "$U" --out ~/sim2real/m3_ev/run_gt_metrics.json || exit 1
cp ~/sim2real/m3_ev/run_gt_metrics.json "$ROOT/.scratch/evidence/$EV_NAME/metrics_gt.json"
echo "COPIED -> $ROOT/.scratch/evidence/$EV_NAME/metrics_gt.json"
