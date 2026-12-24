#!/usr/bin/env bash
# 票 177 · 仿真扫描场景资产生成管线 · 一键入口(刀 1→2→3;刀 4 导入验收 E2E 独立跑)。
# 全 CPU 零 GPU、零训练、不碰 8421/5173 服务、不写 assets/scenes(场景包落 --out-dir)。
# 契约:RL 主线零触碰(扫描器直连 mj_ray 绕过在线校验域=票 174 离线档口径;
# 附轨迹零扰动收据);质量门 GT 口径=传感器可见面(票 176 冻结)。
# 用法: bash tools/scan_pipeline/run_pipeline.sh <scene> <ckpt_dir> <out_dir> [budget_s]
#   例: bash tools/scan_pipeline/run_pipeline.sh hautefort \
#         .scratch/scripts/t135/ckpt_t135terrain/K03.8 .scratch/tmp/t177/hautefort_pkg 600
set -eu
SCENE="${1:?scene}"
CKPT="${2:?ckpt dir}"
OUT="${3:?out dir}"
BUDGET="${4:-600}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PY_M4="$ROOT/code/.venv/Scripts/python.exe"
PY_BK="$ROOT/code/platform/backend/.venv/Scripts/python.exe"
REF_TRAJ="$ROOT/code/platform/backend/app/runners/assets/m4_platform/eval_out/coverage_t169_hf50ml4_K03.8_yaw0/trajectory_ep0.csv"

echo "=== [1/4] 离线扫描(48环x720@2Hz 12m 冻结档;轨迹零扰动收据)==="
"$PY_M4" -I -X utf8 "$ROOT/tools/scan_pipeline/sweep_scan.py" \
  --scene "$SCENE" --ckpt "$CKPT" --out "$OUT/scan" --budget-s "$BUDGET" \
  --ref-traj "$REF_TRAJ"

echo "=== [2/4] 重建(统计离群→法线→COLMAP poisson depth11→减面 10 万)==="
"$PY_M4" -I -X utf8 "$ROOT/tools/scan_pipeline/recon_mesh.py" \
  --cloud "$OUT/scan/cloud_raw.ply" --frames "$OUT/scan/frames.npz" --out-dir "$OUT/recon"

echo "=== [3/4] CoACD 凸包分解 + 场景包(collision/visual/meta)==="
# 刀 4 校准:包内 visual 用减面后网格(与 meta mesh_faces/CoACD 输入一致;
# 烟测曾误用 poisson 全量 241.7 万面,包内 60MB/声明 10 万面不一致)
"$PY_BK" -I -X utf8 "$ROOT/tools/scan_pipeline/coacd_pack.py" \
  --mesh "$OUT/recon/meshed-poisson-simplified.ply" --out-dir "$OUT/collision" \
  --pkg-dir "$OUT/scene_pkg" --visual "$OUT/recon/meshed-poisson-simplified.ply" --scene-name "${SCENE}_scan"

echo "=== [4/4] 狗端数据件四件套(dog_loop/coverage_walk/coverage_patrol/ground_terrain)==="
"$PY_BK" -I -X utf8 "$ROOT/tools/scan_pipeline/make_dog_data.py" \
  --traj "$OUT/scan/trajectory_ep0.csv" --cloud "$OUT/scan/cloud_voxel.ply" \
  --out-dir "$OUT/scene_pkg" --scene-name "${SCENE}_scan"
echo "PIPELINE_DONE → $OUT/scene_pkg(刀 4 导入验收 E2E 另跑:场景包注册→雷达页加载→会话全链)"
